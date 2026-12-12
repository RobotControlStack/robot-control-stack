// In-memory cache of received mesh and texture assets, keyed by asset id (protocol/README.md sections 4.1
// and 6). It lives as long as the page, so a reconnect or a new scene of the same model does not transfer
// the assets again: `ids()` is what the page announces in `hello.cached_assets`.
//
// Least recently used assets are evicted beyond a count and a byte budget, except pinned ones (the assets
// of the scene on screen and of a transfer in progress), which a scene needs at `scene_end` and when it is
// rebuilt.

import type { MeshAsset, TextureAsset } from "../protocol/codec";

export type SceneAsset = MeshAsset | TextureAsset;

/** At most this many ids may be announced in `hello.cached_assets` (protocol limit). */
export const MAX_ANNOUNCED_ASSETS = 512;
/** Default byte budget of the cache: generous for a two-arm robot scene, small for the Quest's memory. */
export const DEFAULT_CACHE_BYTES = 256 * 1024 * 1024;

export interface AssetCacheOptions {
  /** most entries kept (unpinned entries beyond are evicted); default MAX_ANNOUNCED_ASSETS */
  readonly maxEntries?: number;
  /** most bytes kept (unpinned entries beyond are evicted); default DEFAULT_CACHE_BYTES */
  readonly maxBytes?: number;
}

/** Memory an asset holds: the buffers its arrays are views on (each counted once). */
export function assetBytes(asset: SceneAsset): number {
  const buffers = new Set<ArrayBufferLike>();
  const views = asset.kind === "mesh" ? [asset.vertices, asset.faces, asset.normals, asset.uvs] : [asset.data];
  for (const v of views) if (v !== null) buffers.add(v.buffer);
  let total = 0;
  for (const b of buffers) total += b.byteLength;
  return total;
}

export class AssetCache {
  /** insertion order is recency order: the first entry is the least recently used */
  readonly #entries = new Map<string, { asset: SceneAsset; bytes: number }>();
  readonly #maxEntries: number;
  readonly #maxBytes: number;
  #pinned: ReadonlySet<string> = new Set();
  #bytes = 0;
  #evicted = 0;

  constructor(options: AssetCacheOptions = {}) {
    this.#maxEntries = options.maxEntries ?? MAX_ANNOUNCED_ASSETS;
    this.#maxBytes = options.maxBytes ?? DEFAULT_CACHE_BYTES;
  }

  get size(): number {
    return this.#entries.size;
  }

  /** Bytes held by all entries. */
  get bytes(): number {
    return this.#bytes;
  }

  /** Number of entries evicted so far. */
  get evicted(): number {
    return this.#evicted;
  }

  has(id: string): boolean {
    return this.#entries.has(id);
  }

  /** The asset with `id` (marks it as recently used), or undefined. */
  get(id: string): SceneAsset | undefined {
    const entry = this.#entries.get(id);
    if (entry === undefined) return undefined;
    this.#entries.delete(id);
    this.#entries.set(id, entry);
    return entry.asset;
  }

  /** Adds (or refreshes) an asset, then evicts least recently used unpinned assets beyond the budgets. */
  put(asset: SceneAsset): void {
    const old = this.#entries.get(asset.id);
    if (old !== undefined) {
      this.#entries.delete(asset.id);
      this.#bytes -= old.bytes;
    }
    const bytes = assetBytes(asset);
    this.#entries.set(asset.id, { asset, bytes });
    this.#bytes += bytes;
    this.#evict();
  }

  /** Replaces the set of ids that must not be evicted; evicts what the budgets no longer allow. */
  setPinned(ids: Iterable<string>): void {
    this.#pinned = new Set(ids);
    this.#evict();
  }

  /** Ids of the cached assets, most recently used first, at most `limit` (MAX_ANNOUNCED_ASSETS). */
  ids(limit = MAX_ANNOUNCED_ASSETS): string[] {
    const all = [...this.#entries.keys()].reverse();
    return all.slice(0, Math.max(0, limit));
  }

  clear(): void {
    this.#entries.clear();
    this.#bytes = 0;
  }

  #evict(): void {
    if (this.#entries.size <= this.#maxEntries && this.#bytes <= this.#maxBytes) return;
    for (const [id, entry] of this.#entries) {
      if (this.#entries.size <= this.#maxEntries && this.#bytes <= this.#maxBytes) return;
      if (this.#pinned.has(id)) continue;
      this.#entries.delete(id);
      this.#bytes -= entry.bytes;
      this.#evicted += 1;
    }
  }
}
