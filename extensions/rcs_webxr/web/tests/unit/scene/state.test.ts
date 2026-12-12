import * as THREE from "three";
import { beforeEach, describe, expect, it } from "vitest";

import type { SceneManifest, ToBrowserMessage } from "../../../src/protocol/codec";
import { AssetCache } from "../../../src/scene/asset-cache";
import { SceneController, sceneStatusText } from "../../../src/scene/controller";
import { RATE_WINDOW_MS, StateBuffer, applyPoses } from "../../../src/scene/state";
import {
  ALPHA_TEXTURE_ID,
  BARE_MESH_ID,
  FakeImage,
  MESH_ID,
  TEXTURE_ID,
  meshAsset,
  sceneManifest,
  stateFrame,
  textureAsset,
} from "./scene-fixtures";

const Q_X90 = [Math.SQRT1_2, 0, 0, Math.SQRT1_2];

function groups(n: number): THREE.Group[] {
  return Array.from({ length: n }, () => new THREE.Group());
}

describe("applyPoses", () => {
  it("writes positions and quaternions in place, row by row", () => {
    const bodies = groups(2);
    const positions = bodies.map((b) => b.position);
    const quaternions = bodies.map((b) => b.quaternion);
    applyPoses(new Float32Array([1, 2, 3, 0, 0, 0, 1, 4, 5, 6, ...Q_X90]), bodies);
    expect(bodies[1]?.position.toArray()).toEqual([4, 5, 6]);
    expect(bodies[1]?.quaternion.x).toBeCloseTo(Math.SQRT1_2, 6);
    expect(bodies[0]?.position.toArray()).toEqual([1, 2, 3]);
    // the same objects, not new ones
    expect(bodies.map((b) => b.position)).toEqual(positions);
    expect(bodies[0]?.position).toBe(positions[0]);
    expect(bodies[1]?.quaternion).toBe(quaternions[1]);
  });

  it("writes only as many rows as there are bodies and full rows", () => {
    const bodies = groups(1);
    applyPoses(new Float32Array([1, 2, 3, 0, 0, 0, 1, 9, 9]), bodies);
    expect(bodies[0]?.position.toArray()).toEqual([1, 2, 3]);
  });
});

describe("StateBuffer", () => {
  let buffer: StateBuffer;
  const m = sceneManifest(7);

  beforeEach(() => {
    buffer = new StateBuffer();
  });

  it("keeps only the newest frame and applies it once", () => {
    const bodies = groups(3);
    buffer.push(stateFrame(m, { 1: [0, 0, 1, 0, 0, 0, 1] }, 1), 0);
    const newest = stateFrame(m, { 1: [0, 0, 2, 0, 0, 0, 1] }, 2);
    buffer.push(newest, 1);
    expect(buffer.latest).toBe(newest);
    expect(buffer.appliedSeq).toBeNull();
    expect(buffer.apply(7, bodies)).toBe(true);
    expect(buffer.appliedSeq).toBe(2);
    expect(bodies[1]?.position.z).toBe(2);
    expect(buffer.apply(7, bodies)).toBe(false);
    buffer.sceneChanged();
    expect(buffer.apply(7, bodies)).toBe(true);
    expect(buffer.received).toBe(2);
  });

  it("ignores frames of another scene or with another row count when applying", () => {
    const bodies = groups(3);
    buffer.push(stateFrame(m, {}, 1, 8), 0);
    expect(buffer.apply(7, bodies)).toBe(false);
    buffer.push(stateFrame({ ...m, bodies: m.bodies.slice(0, 2) }, {}, 2), 0);
    expect(buffer.apply(7, bodies)).toBe(false);
    expect(buffer.apply(7, groups(2))).toBe(true);
  });

  it("drops frames of scenes it does not accept", () => {
    buffer.accept(8);
    buffer.push(stateFrame(m, {}, 1, 7), 0);
    expect(buffer.latest).toBeNull();
    expect(buffer.ignored).toBe(1);
    buffer.push(stateFrame(m, {}, 2, 8), 0);
    expect(buffer.latest?.scene_id).toBe(8);
    // a frame of the accepted scene is applied only to that scene
    expect(buffer.apply(7, groups(3))).toBe(false);
    buffer.accept(9);
    expect(buffer.latest).toBeNull();
    buffer.accept(null);
    buffer.push(stateFrame(m, {}, 3, 7), 0);
    expect(buffer.apply(7, groups(3))).toBe(true);
  });

  it("measures the frame rate per window", () => {
    expect(buffer.rate).toBeNull();
    let changed = 0;
    for (let i = 0; i <= 60; i++) if (buffer.push(stateFrame(m, {}, i), (i * RATE_WINDOW_MS) / 60)) changed += 1;
    expect(changed).toBe(1);
    expect(buffer.rate).toBeCloseTo(60, 6);
    buffer.reset();
    expect(buffer.rate).toBeNull();
    expect(buffer.latest).toBeNull();
  });
});

function transfer(manifest: SceneManifest): ToBrowserMessage[] {
  const assets = [meshAsset(MESH_ID), meshAsset(BARE_MESH_ID, false), textureAsset(TEXTURE_ID), textureAsset(ALPHA_TEXTURE_ID, "png")];
  return [
    { type: "scene_begin", manifest },
    ...assets.map((asset): ToBrowserMessage => ({ type: "asset", asset })),
    { type: "scene_end", scene_id: manifest.scene_id },
  ];
}

describe("SceneController state frames", () => {
  let controller: SceneController;
  let clock: number;
  let notified: number;

  beforeEach(() => {
    clock = 0;
    notified = 0;
    controller = new SceneController({
      parent: new THREE.Group(),
      cache: new AssetCache(),
      decodeTexture: () => Promise.resolve(new FakeImage()),
      now: () => clock,
      onState: () => (notified += 1),
    });
  });

  async function show(manifest: SceneManifest): Promise<void> {
    for (const msg of transfer(manifest)) controller.handle(msg);
    await controller.settled();
  }

  function state(manifest: SceneManifest, rows: Record<number, readonly number[]>, seq = 0, sceneId?: number): void {
    controller.handle({ type: "state", frame: stateFrame(manifest, rows, seq, sceneId) });
  }

  it("draws bodies at their initial pose until the first frame, then at the newest frame", async () => {
    const m = sceneManifest(7);
    await show(m);
    expect(controller.applyState()).toBe(false);
    const link = controller.scene?.bodies[2];
    expect(link?.position.toArray()).toEqual([1, 0, 0.5]);
    state(m, { 2: [0, 1, 2, ...Q_X90] }, 1);
    state(m, { 2: [0, 1, 3, ...Q_X90] }, 2);
    expect(notified).toBe(2);
    expect(controller.applyState()).toBe(true);
    expect(link?.position.toArray()).toEqual([0, 1, 3]);
    expect(link?.quaternion.x).toBeCloseTo(Math.SQRT1_2, 6);
    expect(controller.applyState()).toBe(false);
    // geoms follow their body: the mesh 0.1 above the link's origin, rotated with it
    const mesh = controller.scene?.geoms[8];
    controller.scene?.root.updateMatrixWorld(true);
    const p = mesh?.getWorldPosition(new THREE.Vector3());
    expect(p?.x).toBeCloseTo(0, 6);
    expect(p?.y).toBeCloseTo(0.9, 6);
    expect(p?.z).toBeCloseTo(3, 6);
  });

  it("applies without scene, and ignores frames of other scenes", async () => {
    const m = sceneManifest(7);
    expect(controller.applyState()).toBe(false);
    await show(m);
    state(m, { 2: [5, 5, 5, 0, 0, 0, 1] }, 1, 99);
    expect(controller.applyState()).toBe(false);
  });

  it("tolerates frames of a new scene before its scene_end and applies them once it is shown", async () => {
    const a = sceneManifest(7);
    await show(a);
    const b = sceneManifest(8);
    const msgs = transfer(b);
    controller.handle(msgs[0] as ToBrowserMessage);
    // from scene_begin on, frames of the old scene are ignored
    state(a, { 2: [7, 7, 7, 0, 0, 0, 1] }, 1);
    expect(controller.applyState()).toBe(false);
    state(b, { 2: [8, 8, 8, 0, 0, 0, 1] }, 2);
    expect(controller.applyState()).toBe(false);
    expect(controller.scene?.bodies[2]?.position.x).toBe(1);
    for (const msg of msgs.slice(1)) controller.handle(msg);
    await controller.settled();
    expect(controller.scene?.manifest.scene_id).toBe(8);
    expect(controller.applyState()).toBe(true);
    expect(controller.scene?.bodies[2]?.position.x).toBe(8);
  });

  it("goes back to the shown scene's frames after a failed transfer", async () => {
    const a = sceneManifest(7);
    await show(a);
    controller.handle({ type: "scene_begin", manifest: { ...sceneManifest(8), assets: ["e".repeat(64)] } });
    controller.handle({ type: "scene_end", scene_id: 8 });
    state(a, { 2: [7, 7, 7, 0, 0, 0, 1] }, 1);
    expect(controller.applyState()).toBe(true);
  });

  it("reports the state rate and forgets it when the connection is lost or the scene cleared", async () => {
    const m = sceneManifest(7);
    await show(m);
    for (let i = 0; i <= 30; i++) {
      clock = (i * 1000) / 30;
      state(m, {}, i);
    }
    expect(controller.status.stateRate).toBeCloseTo(30, 6);
    expect(sceneStatusText(controller.status)).toMatch(/; state 30 Hz$/);
    controller.connectionLost();
    expect(controller.status.stateRate).toBeNull();
    state(m, { 2: [1, 1, 1, 0, 0, 0, 1] }, 99);
    expect(controller.applyState()).toBe(true);
    controller.handle({ type: "scene_clear", scene_id: 7 });
    expect(controller.state.latest).toBeNull();
    expect(controller.applyState()).toBe(false);
  });
});
