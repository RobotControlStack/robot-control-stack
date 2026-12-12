import { describe, expect, it } from "vitest";

import { AssetCache, DEFAULT_CACHE_BYTES, MAX_ANNOUNCED_ASSETS, assetBytes } from "../../../src/scene/asset-cache";
import { fakeId, meshAsset, textureAsset } from "./scene-fixtures";

/** A texture asset of `bytes` bytes. */
function blob(n: number, bytes = 100): ReturnType<typeof textureAsset> {
  return { ...textureAsset(fakeId(n)), data: new Uint8Array(bytes) };
}

describe("assetBytes", () => {
  it("counts the buffers behind a mesh's arrays once each", () => {
    const mesh = meshAsset();
    expect(assetBytes(mesh)).toBe(48 + 48 + 48 + 32);
    const buffer = new ArrayBuffer(400);
    const shared = { ...mesh, vertices: new Float32Array(buffer, 0, 12), faces: new Uint32Array(buffer, 48, 12), normals: null, uvs: null };
    expect(assetBytes(shared)).toBe(400);
    expect(assetBytes(blob(1, 10))).toBe(10);
  });
});

describe("AssetCache", () => {
  it("stores, finds and counts assets", () => {
    const cache = new AssetCache();
    expect(cache.size).toBe(0);
    cache.put(blob(1));
    cache.put(blob(2));
    expect(cache.has(fakeId(1))).toBe(true);
    expect(cache.get(fakeId(2))?.id).toBe(fakeId(2));
    expect(cache.get(fakeId(3))).toBeUndefined();
    expect(cache.bytes).toBe(200);
    cache.put(blob(1, 50));
    expect(cache.size).toBe(2);
    expect(cache.bytes).toBe(150);
    cache.clear();
    expect([cache.size, cache.bytes]).toEqual([0, 0]);
  });

  it("lists ids most recently used first, limited for hello", () => {
    const cache = new AssetCache();
    for (let i = 1; i <= 4; i++) cache.put(blob(i));
    cache.get(fakeId(2));
    expect(cache.ids()).toEqual([fakeId(2), fakeId(4), fakeId(3), fakeId(1)]);
    expect(cache.ids(2)).toEqual([fakeId(2), fakeId(4)]);
    expect(cache.ids(-1)).toEqual([]);
  });

  it("defaults to the protocol's 512 ids", () => {
    expect(MAX_ANNOUNCED_ASSETS).toBe(512);
    const cache = new AssetCache({ maxBytes: DEFAULT_CACHE_BYTES });
    for (let i = 1; i <= 520; i++) cache.put(blob(i, 1));
    expect(cache.size).toBe(512);
    expect(cache.ids()).toHaveLength(512);
    expect(cache.has(fakeId(8))).toBe(false);
    expect(cache.has(fakeId(9))).toBe(true);
    expect(cache.evicted).toBe(8);
  });

  it("evicts the least recently used assets beyond the entry count", () => {
    const cache = new AssetCache({ maxEntries: 3 });
    for (let i = 1; i <= 3; i++) cache.put(blob(i));
    cache.get(fakeId(1));
    cache.put(blob(4));
    expect(cache.ids()).toEqual([fakeId(4), fakeId(1), fakeId(3)]);
  });

  it("evicts beyond the byte budget", () => {
    const cache = new AssetCache({ maxBytes: 250 });
    cache.put(blob(1));
    cache.put(blob(2));
    cache.put(blob(3));
    expect(cache.ids()).toEqual([fakeId(3), fakeId(2)]);
    expect(cache.bytes).toBe(200);
  });

  it("never evicts pinned assets, and evicts them once unpinned", () => {
    const cache = new AssetCache({ maxEntries: 2 });
    cache.put(blob(1));
    cache.put(blob(2));
    cache.setPinned([fakeId(1), fakeId(2), fakeId(3)]);
    cache.put(blob(3));
    expect(cache.size).toBe(3);
    cache.put(blob(4));
    expect(cache.has(fakeId(4))).toBe(false);
    cache.setPinned([fakeId(3)]);
    expect(cache.ids()).toEqual([fakeId(3), fakeId(2)]);
  });
});
