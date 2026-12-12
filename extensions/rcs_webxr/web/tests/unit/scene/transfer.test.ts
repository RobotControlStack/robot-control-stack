import { beforeEach, describe, expect, it } from "vitest";

import { AssetCache } from "../../../src/scene/asset-cache";
import { SceneTransfer } from "../../../src/scene/transfer";
import type { CompleteScene, TransferError, TransferProgress } from "../../../src/scene/transfer";
import {
  ALPHA_TEXTURE_ID,
  BARE_MESH_ID,
  MESH_ID,
  TEXTURE_ID,
  meshAsset,
  sceneManifest,
  textureAsset,
} from "./scene-fixtures";

function allAssets(): ReturnType<typeof meshAsset | typeof textureAsset>[] {
  return [meshAsset(MESH_ID), meshAsset(BARE_MESH_ID, false), textureAsset(TEXTURE_ID), textureAsset(ALPHA_TEXTURE_ID, "png")];
}

let cache: AssetCache;
let transfer: SceneTransfer;
let complete: CompleteScene[];
let errors: TransferError[];
let progress: TransferProgress[];
let clears: number[];

beforeEach(() => {
  cache = new AssetCache({ maxEntries: 4 });
  transfer = new SceneTransfer(cache);
  complete = [];
  errors = [];
  progress = [];
  clears = [];
  transfer.events.on("complete", (c) => complete.push(c));
  transfer.events.on("error", (e) => errors.push(e));
  transfer.events.on("progress", (p) => progress.push(p));
  transfer.events.on("clear", (id) => clears.push(id));
});

describe("SceneTransfer", () => {
  it("completes at scene_end with all assets, split into meshes and textures", () => {
    const manifest = sceneManifest(7);
    transfer.begin(manifest);
    expect(transfer.pending).toBe(manifest);
    for (const a of allAssets()) transfer.asset(a);
    expect(complete).toHaveLength(0);
    transfer.end(7);
    expect(complete).toHaveLength(1);
    const scene = complete[0];
    expect(scene?.manifest).toBe(manifest);
    expect([...(scene?.meshes.keys() ?? [])]).toEqual([MESH_ID, BARE_MESH_ID]);
    expect([...(scene?.textures.keys() ?? [])]).toEqual([TEXTURE_ID, ALPHA_TEXTURE_ID]);
    expect(transfer.pending).toBeNull();
    expect(progress.map((p) => p.held)).toEqual([0, 1, 2, 3, 4]);
    expect(progress.every((p) => p.total === 4 && p.sceneId === 7)).toBe(true);
  });

  it("uses cached assets without a transfer, e.g. after a reconnect", () => {
    for (const a of allAssets()) cache.put(a);
    transfer.begin(sceneManifest(8));
    expect(progress.at(-1)).toEqual({ sceneId: 8, held: 4, total: 4 });
    transfer.end(8);
    expect(complete).toHaveLength(1);
  });

  it("does not count an asset twice", () => {
    transfer.begin(sceneManifest(7));
    transfer.asset(meshAsset(MESH_ID));
    transfer.asset(meshAsset(MESH_ID));
    expect(progress.at(-1)?.held).toBe(1);
  });

  it("reports missing assets at scene_end and abandons the transfer", () => {
    transfer.begin(sceneManifest(7));
    transfer.asset(meshAsset(MESH_ID));
    transfer.end(7);
    expect(complete).toHaveLength(0);
    expect(errors).toHaveLength(1);
    expect(errors[0]?.sceneId).toBe(7);
    expect(errors[0]?.missing).toEqual([BARE_MESH_ID, TEXTURE_ID, ALPHA_TEXTURE_ID]);
    expect(errors[0]?.message).toBe("scene 7 ended with 3 of 4 assets missing (000000000000, 000000000000, 000000000000)");
    expect(transfer.pending).toBeNull();
  });

  it("abbreviates long lists of missing assets", () => {
    transfer.begin({ ...sceneManifest(7), assets: ["a", "b", "c", "d"].map((c) => c.repeat(64)) });
    transfer.end(7);
    expect(errors[0]?.message).toContain(", ...)");
  });

  it("rejects scene_end without scene_begin or for another scene", () => {
    transfer.end(3);
    expect(errors[0]?.message).toBe("scene_end for scene 3, but no scene_begin");
    transfer.begin(sceneManifest(7));
    transfer.end(3);
    expect(errors[1]?.message).toBe("scene_end for scene 3, but the pending scene is 7");
    expect(transfer.pending).toBeNull();
  });

  it("restarts on a new scene_begin during a transfer", () => {
    transfer.begin(sceneManifest(7));
    transfer.asset(meshAsset(MESH_ID));
    transfer.begin(sceneManifest(8));
    expect(progress.at(-1)).toEqual({ sceneId: 8, held: 1, total: 4 });
    for (const a of allAssets()) transfer.asset(a);
    transfer.end(7);
    expect(errors).toHaveLength(1);
    transfer.begin(sceneManifest(8));
    transfer.end(8);
    expect(complete.map((c) => c.manifest.scene_id)).toEqual([8]);
  });

  it("caches assets that arrive outside a transfer", () => {
    transfer.asset(meshAsset(MESH_ID));
    expect(cache.has(MESH_ID)).toBe(true);
    expect(progress).toHaveLength(0);
  });

  it("clear abandons a transfer of that scene only and is always reported", () => {
    transfer.begin(sceneManifest(7));
    transfer.clear(5);
    expect(transfer.pending?.scene_id).toBe(7);
    transfer.clear(7);
    expect(transfer.pending).toBeNull();
    expect(clears).toEqual([5, 7]);
  });

  it("abort drops a transfer in progress", () => {
    transfer.abort();
    transfer.begin(sceneManifest(7));
    transfer.abort();
    expect(transfer.pending).toBeNull();
    transfer.end(7);
    expect(errors).toHaveLength(1);
  });

  it("pins the pending and the shown scene's assets in the cache", () => {
    const small = new AssetCache({ maxEntries: 1 });
    const t = new SceneTransfer(small);
    t.begin(sceneManifest(7));
    for (const a of allAssets()) t.asset(a);
    expect(small.size).toBe(4);
    t.end(7);
    // pinned until the completed scene is on screen, then as the shown scene
    expect(small.size).toBe(4);
    t.setShown(sceneManifest(7));
    expect(small.size).toBe(4);
    t.setShown(null);
    expect(small.size).toBe(1);
  });
});
