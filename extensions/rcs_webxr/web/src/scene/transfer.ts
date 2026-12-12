// The scene transfer of protocol/README.md section 6 as a state machine: `scene_begin` starts a transfer,
// `asset` frames fill the cache, `scene_end` completes it if every asset of the manifest is held, and
// `scene_clear` removes a scene. The transfer never touches what is on screen; it reports a complete scene
// (manifest plus all its assets) and the caller swaps it in as one piece.

import type { MeshAsset, SceneManifest, TextureAsset } from "../protocol/codec";
import { Emitter } from "../util/emitter";
import type { AssetCache, SceneAsset } from "./asset-cache";

/** A scene whose assets are all present: ready to build. */
export interface CompleteScene {
  readonly manifest: SceneManifest;
  readonly meshes: ReadonlyMap<string, MeshAsset>;
  readonly textures: ReadonlyMap<string, TextureAsset>;
}

export interface TransferProgress {
  readonly sceneId: number;
  /** assets of the manifest the cache holds */
  readonly held: number;
  readonly total: number;
}

/** A transfer that cannot complete: a server bug (protocol/README.md section 6, step 3). */
export interface TransferError {
  readonly sceneId: number | null;
  readonly message: string;
  /** asset ids of the manifest that never arrived */
  readonly missing: readonly string[];
}

export type TransferEvents = {
  /** a transfer started (also when it replaced an unfinished one) */
  begin: SceneManifest;
  /** an asset of the pending manifest arrived */
  progress: TransferProgress;
  /** `scene_end` with every asset held */
  complete: CompleteScene;
  /** `scene_clear`: remove the scene with this id */
  clear: number;
  error: TransferError;
};

export class SceneTransfer {
  readonly events = new Emitter<TransferEvents>();
  readonly #cache: AssetCache;
  #pending: SceneManifest | null = null;
  #pendingIds: ReadonlySet<string> = new Set();
  #shownIds: readonly string[] = [];
  /** assets of a completed scene that is not on screen yet (being built) */
  #completingIds: readonly string[] = [];
  #held = 0;

  constructor(cache: AssetCache) {
    this.#cache = cache;
  }

  /** The manifest of the transfer in progress, or null. */
  get pending(): SceneManifest | null {
    return this.#pending;
  }

  /**
   * Tells the transfer which scene is on screen, so that its assets stay cached (pinned). Call it after
   * every `complete`, also when building failed (with the scene still on screen), to release the pins of
   * the completed scene.
   */
  setShown(manifest: SceneManifest | null): void {
    this.#shownIds = manifest === null ? [] : manifest.assets;
    this.#completingIds = [];
    this.#pin();
  }

  /** `scene_begin`: starts a transfer; one already in progress is abandoned. */
  begin(manifest: SceneManifest): void {
    this.#pending = manifest;
    this.#pendingIds = new Set(manifest.assets);
    this.#held = manifest.assets.filter((id) => this.#cache.has(id)).length;
    this.#pin();
    this.events.emit("begin", manifest);
    this.#progress();
  }

  /**
   * An `asset` frame. Its id was verified against its content by the decoder. It is cached whatever the
   * state: the server only sends assets the page lacks, and they may serve a later scene.
   */
  asset(asset: SceneAsset): void {
    const known = this.#cache.has(asset.id);
    this.#cache.put(asset);
    if (this.#pending !== null && this.#pendingIds.has(asset.id) && !known) {
      this.#held += 1;
      this.#progress();
    }
  }

  /**
   * `scene_end`: completes the pending transfer if its id matches and every asset is held. Otherwise reports
   * an error and abandons the transfer; the scene on screen stays.
   */
  end(sceneId: number): void {
    const manifest = this.#pending;
    if (manifest === null || manifest.scene_id !== sceneId) {
      const expected = manifest === null ? "no scene_begin" : `the pending scene is ${String(manifest.scene_id)}`;
      this.#fail({ sceneId, message: `scene_end for scene ${String(sceneId)}, but ${expected}`, missing: [] });
      return;
    }
    const meshes = new Map<string, MeshAsset>();
    const textures = new Map<string, TextureAsset>();
    const missing: string[] = [];
    for (const id of manifest.assets) {
      const asset = this.#cache.get(id);
      if (asset === undefined) missing.push(id);
      else if (asset.kind === "mesh") meshes.set(id, asset);
      else textures.set(id, asset);
    }
    if (missing.length > 0) {
      const sample = missing.slice(0, 3).map((id) => id.slice(0, 12));
      this.#fail({
        sceneId,
        message: `scene ${String(sceneId)} ended with ${String(missing.length)} of ${String(manifest.assets.length)} assets missing (${sample.join(", ")}${missing.length > 3 ? ", ..." : ""})`,
        missing,
      });
      return;
    }
    this.#completingIds = manifest.assets;
    this.#reset();
    this.events.emit("complete", { manifest, meshes, textures });
  }

  /** `scene_clear`: abandons a transfer of that scene and asks the caller to remove it. */
  clear(sceneId: number): void {
    if (this.#pending?.scene_id === sceneId) this.#reset();
    this.events.emit("clear", sceneId);
  }

  /** The connection closed: an unfinished transfer cannot complete (a new connection starts over). */
  abort(): void {
    if (this.#pending !== null) this.#reset();
  }

  #fail(error: TransferError): void {
    this.#reset();
    this.events.emit("error", error);
  }

  #reset(): void {
    this.#pending = null;
    this.#pendingIds = new Set();
    this.#held = 0;
    this.#pin();
  }

  #pin(): void {
    this.#cache.setPinned([...this.#shownIds, ...this.#completingIds, ...this.#pendingIds]);
  }

  #progress(): void {
    const m = this.#pending;
    if (m !== null) this.events.emit("progress", { sceneId: m.scene_id, held: this.#held, total: m.assets.length });
  }
}
