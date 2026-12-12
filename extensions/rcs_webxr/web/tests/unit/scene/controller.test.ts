import * as THREE from "three";
import { beforeEach, describe, expect, it } from "vitest";

import type { SceneManifest, TextureAsset, ToBrowserMessage } from "../../../src/protocol/codec";
import { AssetCache } from "../../../src/scene/asset-cache";
import { EMPTY_STATUS, SceneController, sceneStatusText, statsText } from "../../../src/scene/controller";
import type { SceneStatus } from "../../../src/scene/controller";
import type { TransferError } from "../../../src/scene/transfer";
import { ALPHA_TEXTURE_ID, BARE_MESH_ID, FakeImage, MESH_ID, TEXTURE_ID, meshAsset, sceneManifest, textureAsset } from "./scene-fixtures";

/** Texture decoding that the test resolves by hand. */
class Decoder {
  readonly pending: { asset: TextureAsset; resolve: (i: FakeImage) => void; reject: (e: Error) => void }[] = [];
  readonly images: FakeImage[] = [];
  auto = true;

  readonly decode = (asset: TextureAsset): Promise<FakeImage> =>
    new Promise((resolve, reject) => {
      if (this.auto) {
        const image = new FakeImage(asset.format === "png");
        this.images.push(image);
        resolve(image);
        return;
      }
      this.pending.push({
        asset,
        resolve: (i) => {
          this.images.push(i);
          resolve(i);
        },
        reject,
      });
    });

  resolveAll(): void {
    for (const p of this.pending.splice(0)) p.resolve(new FakeImage(p.asset.format === "png"));
  }
}

function transferMessages(manifest: SceneManifest, end = true): ToBrowserMessage[] {
  const assets = [meshAsset(MESH_ID), meshAsset(BARE_MESH_ID, false), textureAsset(TEXTURE_ID), textureAsset(ALPHA_TEXTURE_ID, "png")];
  return [
    { type: "scene_begin", manifest },
    ...assets.map((asset): ToBrowserMessage => ({ type: "asset", asset })),
    ...(end ? [{ type: "scene_end", scene_id: manifest.scene_id } as const] : []),
  ];
}

let parent: THREE.Group;
let decoder: Decoder;
let controller: SceneController;
let statuses: SceneStatus[];
let transferErrors: TransferError[];
let clock: number;

function send(msgs: ToBrowserMessage[]): void {
  for (const m of msgs) controller.handle(m);
}

beforeEach(() => {
  parent = new THREE.Group();
  decoder = new Decoder();
  clock = 1000;
  controller = new SceneController({
    parent,
    cache: new AssetCache(),
    decodeTexture: decoder.decode,
    now: () => clock,
  });
  statuses = [];
  transferErrors = [];
  controller.events.on("change", (s) => statuses.push(s));
  controller.events.on("transferError", (e) => transferErrors.push(e));
});

describe("SceneController", () => {
  it("shows the scene only after scene_end and the build", async () => {
    send(transferMessages(sceneManifest(7), false));
    expect(parent.children).toHaveLength(0);
    expect(controller.status.receiving).toEqual({ sceneId: 7, held: 4, total: 4 });
    controller.handle({ type: "scene_end", scene_id: 7 });
    expect(controller.status.building).toBe(true);
    expect(parent.children).toHaveLength(0);
    clock = 1250;
    await controller.settled();
    expect(parent.children).toHaveLength(1);
    expect(controller.scene?.manifest.scene_id).toBe(7);
    expect(controller.status).toEqual({
      shown: { sceneId: 7, name: "test", bodies: 3, geoms: 10, triangles: controller.scene?.triangles, buildMs: 250 },
      receiving: null,
      building: false,
      error: null,
      stateRate: null,
    });
  });

  it("ignores messages that are not about the scene", () => {
    expect(controller.handle({ type: "ping", seq: 1, time: 0 })).toBe(false);
    expect(controller.handle({ type: "scene_clear", scene_id: 1 })).toBe(true);
  });

  it("replaces a scene atomically and disposes the old one", async () => {
    send(transferMessages(sceneManifest(7)));
    await controller.settled();
    const first = controller.scene;
    let disposed = 0;
    first?.geoms[2]?.geometry.addEventListener("dispose", () => (disposed += 1));
    decoder.auto = false;
    // the assets are cached: the second scene needs no asset frames
    send([{ type: "scene_begin", manifest: sceneManifest(8) }, { type: "scene_end", scene_id: 8 }]);
    expect(controller.scene).toBe(first);
    expect(parent.children).toEqual([first?.root]);
    decoder.resolveAll();
    await controller.settled();
    expect(disposed).toBe(1);
    expect(parent.children).toHaveLength(1);
    expect(controller.scene?.manifest.scene_id).toBe(8);
    expect(decoder.images.slice(0, 2).every((i) => i.closed === 1)).toBe(true);
  });

  it("keeps the old scene and reports missing assets", async () => {
    send(transferMessages(sceneManifest(7)));
    await controller.settled();
    const shown = controller.scene;
    const m = { ...sceneManifest(8), assets: [...sceneManifest(8).assets, "e".repeat(64)] };
    send([{ type: "scene_begin", manifest: m }, { type: "scene_end", scene_id: 8 }]);
    await controller.settled();
    expect(controller.scene).toBe(shown);
    expect(transferErrors).toHaveLength(1);
    expect(controller.status.error).toMatch(/^scene 8 ended with 1 of 5 assets missing/);
    expect(controller.status.receiving).toBeNull();
    // the next good scene clears the error
    send([{ type: "scene_begin", manifest: sceneManifest(9) }, { type: "scene_end", scene_id: 9 }]);
    await controller.settled();
    expect(controller.status.error).toBeNull();
  });

  it("scene_clear removes the shown scene and ignores other ids", async () => {
    send(transferMessages(sceneManifest(7)));
    await controller.settled();
    const cleared: number[] = [];
    controller.events.on("cleared", (id) => cleared.push(id));
    controller.handle({ type: "scene_clear", scene_id: 6 });
    expect(controller.scene).not.toBeNull();
    controller.handle({ type: "scene_clear", scene_id: 7 });
    expect(controller.scene).toBeNull();
    expect(parent.children).toHaveLength(0);
    expect(controller.status.shown).toBeNull();
    expect(cleared).toEqual([7]);
  });

  it("scene_clear during the build of that scene prevents it from appearing", async () => {
    decoder.auto = false;
    send(transferMessages(sceneManifest(7)));
    controller.handle({ type: "scene_clear", scene_id: 7 });
    expect(controller.status.building).toBe(false);
    decoder.resolveAll();
    await controller.settled();
    expect(controller.scene).toBeNull();
    expect(parent.children).toHaveLength(0);
    expect(decoder.images.every((i) => i.closed === 1)).toBe(true);
  });

  it("a newer complete scene wins over an older build still decoding", async () => {
    decoder.auto = false;
    send(transferMessages(sceneManifest(7)));
    const firstPending = decoder.pending.splice(0);
    send([{ type: "scene_begin", manifest: sceneManifest(8) }, { type: "scene_end", scene_id: 8 }]);
    decoder.resolveAll();
    for (const p of firstPending) p.resolve(new FakeImage());
    await controller.settled();
    expect(controller.scene?.manifest.scene_id).toBe(8);
    expect(parent.children).toHaveLength(1);
  });

  it("reports texture decoding failures and keeps the scene on screen", async () => {
    send(transferMessages(sceneManifest(7)));
    await controller.settled();
    const shown = controller.scene;
    const errors: Error[] = [];
    controller.events.on("buildError", (e) => errors.push(e));
    decoder.auto = false;
    send([{ type: "scene_begin", manifest: sceneManifest(8) }, { type: "scene_end", scene_id: 8 }]);
    const [first, second] = decoder.pending.splice(0);
    first?.resolve(new FakeImage());
    second?.reject(new Error("broken"));
    await controller.settled();
    expect(controller.scene).toBe(shown);
    expect(errors[0]?.message).toMatch(/could not be decoded: Error: broken/);
    expect(controller.status.error).toMatch(/^building the scene failed: texture/);
    expect(decoder.images[decoder.images.length - 1]?.closed).toBe(1);
  });

  it("reports scenes that cannot be built", async () => {
    const errors: Error[] = [];
    controller.events.on("buildError", (e) => errors.push(e));
    const m = sceneManifest(7);
    const bad = { ...m, geoms: [{ ...m.geoms[2], body: 9 }] } as SceneManifest;
    send(transferMessages(bad));
    await controller.settled();
    expect(controller.scene).toBeNull();
    expect(errors[0]?.message).toMatch(/body index 9/);
    expect(decoder.images.every((i) => i.closed === 1)).toBe(true);
  });

  it("abandons a transfer when the connection is lost", () => {
    send(transferMessages(sceneManifest(7), false));
    controller.connectionLost();
    expect(controller.status.receiving).toBeNull();
    expect(controller.transfer.pending).toBeNull();
    const n = statuses.length;
    controller.connectionLost();
    expect(statuses).toHaveLength(n);
  });

  it("applies the XR mode to the floor, also to scenes shown later", async () => {
    controller.setXrMode(true);
    send(transferMessages(sceneManifest(7)));
    await controller.settled();
    expect(controller.scene?.floors.every((f) => !f.visible)).toBe(true);
    controller.setXrMode(false);
    expect(controller.scene?.floors.every((f) => f.visible)).toBe(true);
  });

  it("shows the floor in XR when configured", async () => {
    const c = new SceneController({ parent, cache: new AssetCache(), decodeTexture: decoder.decode, showFloorInXr: true });
    for (const m of transferMessages(sceneManifest(7))) c.handle(m);
    await c.settled();
    c.setXrMode(true);
    expect(c.scene?.floors.every((f) => f.visible)).toBe(true);
  });
});

describe("sceneStatusText", () => {
  it("describes the shown scene, a transfer and a build", () => {
    expect(sceneStatusText(EMPTY_STATUS)).toBe("no scene");
    const shown = { sceneId: 3, name: "fr3", bodies: 20, geoms: 40, triangles: 1234, buildMs: 5 };
    expect(sceneStatusText({ ...EMPTY_STATUS, shown })).toBe("fr3 (3): 20 bodies, 40 geoms, 1234 triangles");
    expect(sceneStatusText({ ...EMPTY_STATUS, shown: { ...shown, name: "" }, building: true })).toBe(
      "scene (3): 20 bodies, 40 geoms, 1234 triangles; building",
    );
    expect(sceneStatusText({ ...EMPTY_STATUS, receiving: { sceneId: 4, held: 2, total: 5 } })).toBe("receiving scene 4: 2/5 assets");
  });
});

describe("statsText", () => {
  it("shows bodies, triangles and state rate", () => {
    expect(statsText(EMPTY_STATUS)).toBe("no scene");
    const shown = { sceneId: 3, name: "fr3", bodies: 20, geoms: 40, triangles: 1234, buildMs: 5 };
    expect(statsText({ ...EMPTY_STATUS, shown })).toBe("20 bodies · 1234 triangles · state -");
    expect(statsText({ ...EMPTY_STATUS, shown, stateRate: 59.6 })).toBe("20 bodies · 1234 triangles · state 60 Hz");
  });
});
