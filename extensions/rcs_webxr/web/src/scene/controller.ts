// The MuJoCo scene of the page: feeds scene messages into the transfer, builds a complete scene (decoding
// its textures first) and swaps it in under the robot-frame node as one piece, disposing the old one.
// Rendering itself is the caller's: it adds nothing but the scene root to `parent`.

import type * as THREE from "three";

import type { StateFrame, ToBrowserMessage, TextureAsset } from "../protocol/codec";
import { Emitter } from "../util/emitter";
import type { AssetCache } from "./asset-cache";
import { buildScene } from "./builder";
import type { BuildOptions, BuiltScene, DecodedImage } from "./builder";
import { StateBuffer } from "./state";
import { SceneTransfer } from "./transfer";
import type { CompleteScene, TransferError, TransferProgress } from "./transfer";

/** What the page shows about the scene. */
export interface SceneStatus {
  /** the scene on screen, or null */
  readonly shown: {
    readonly sceneId: number;
    readonly name: string;
    readonly bodies: number;
    readonly geoms: number;
    readonly triangles: number;
    /** ms from `scene_end` until the scene was on screen (texture decoding and building) */
    readonly buildMs: number;
  } | null;
  /** a transfer in progress, or null */
  readonly receiving: TransferProgress | null;
  /** a complete scene is being built */
  readonly building: boolean;
  /** the last error (transfer or build), cleared when a scene is shown */
  readonly error: string | null;
  /** `state` frames per second accepted, or null */
  readonly stateRate: number | null;
}

export const EMPTY_STATUS: SceneStatus = { shown: null, receiving: null, building: false, error: null, stateRate: null };

export interface SceneControllerOptions {
  /** the node the scene root is added to: the robot-frame node */
  readonly parent: THREE.Object3D;
  readonly cache: AssetCache;
  readonly decodeTexture: (asset: TextureAsset) => Promise<DecodedImage>;
  readonly buildOptions?: BuildOptions;
  /** draw floor geoms in AR as well (default: hidden in AR, shown on the desktop) */
  readonly showFloorInXr?: boolean;
  /** ms clock (performance.now) */
  readonly now?: () => number;
  /** called for every accepted `state` frame (e.g. to request a render); keep it cheap */
  readonly onState?: () => void;
}

export type SceneControllerEvents = {
  change: SceneStatus;
  /** a new scene is on screen (after the old one was disposed) */
  shown: BuiltScene;
  /** the scene on screen was removed (`scene_clear`) */
  cleared: number;
  /** a transfer failed: a server bug; the page logs it and closes the connection with 4000 */
  transferError: TransferError;
  /** building a complete scene failed (e.g. an undecodable texture) */
  buildError: Error;
};

/** Text for the scene line of the status panel. */
export function sceneStatusText(status: SceneStatus): string {
  const parts: string[] = [];
  const s = status.shown;
  if (s !== null) {
    parts.push(
      `${s.name === "" ? "scene" : s.name} (${String(s.sceneId)}): ${String(s.bodies)} bodies, ${String(s.geoms)} geoms, ${String(s.triangles)} triangles`,
    );
  }
  if (status.receiving !== null) {
    const r = status.receiving;
    parts.push(`receiving scene ${String(r.sceneId)}: ${String(r.held)}/${String(r.total)} assets`);
  }
  if (status.building) parts.push("building");
  if (status.stateRate !== null) parts.push(`state ${status.stateRate.toFixed(0)} Hz`);
  return parts.length === 0 ? "no scene" : parts.join("; ");
}

/** The short stats line of the desktop viewer: bodies, triangles and state rate of the shown scene. */
export function statsText(status: SceneStatus): string {
  const s = status.shown;
  if (s === null) return "no scene";
  const rate = status.stateRate === null ? "-" : `${status.stateRate.toFixed(0)} Hz`;
  return `${String(s.bodies)} bodies · ${String(s.triangles)} triangles · state ${rate}`;
}

async function decodeAll(
  textures: ReadonlyMap<string, TextureAsset>,
  decode: (asset: TextureAsset) => Promise<DecodedImage>,
): Promise<Map<string, DecodedImage>> {
  const entries = [...textures];
  const results = await Promise.allSettled(entries.map(([, asset]) => decode(asset)));
  const images = new Map<string, DecodedImage>();
  const failures: string[] = [];
  results.forEach((r, i) => {
    const id = entries[i]?.[0] ?? "";
    if (r.status === "fulfilled") images.set(id, r.value);
    else failures.push(`texture ${id.slice(0, 12)} could not be decoded: ${String(r.reason)}`);
  });
  if (failures.length > 0) {
    for (const image of images.values()) image.close?.();
    throw new Error(failures.join("; "));
  }
  return images;
}

export class SceneController {
  readonly events = new Emitter<SceneControllerEvents>();
  readonly cache: AssetCache;
  readonly transfer: SceneTransfer;
  readonly state = new StateBuffer();
  readonly #options: SceneControllerOptions;
  readonly #now: () => number;
  #scene: BuiltScene | null = null;
  #status: SceneStatus = EMPTY_STATUS;
  /** bumped by every build and every clear; a build whose generation is outdated is discarded */
  #generation = 0;
  #building: Promise<void> | null = null;
  /** scene id of the build in progress (the newest), or null */
  #buildingId: number | null = null;
  #inXr = false;

  constructor(options: SceneControllerOptions) {
    this.#options = options;
    this.cache = options.cache;
    this.#now = options.now ?? (() => performance.now());
    this.transfer = new SceneTransfer(this.cache);
    this.transfer.events.on("begin", (manifest) => {
      // from scene_begin on, frames of the old scene are ignored (protocol/README.md section 6)
      this.state.accept(manifest.scene_id);
      this.#update({ receiving: { sceneId: this.transfer.pending?.scene_id ?? 0, held: 0, total: 0 } });
    });
    this.transfer.events.on("progress", (progress) => {
      this.#update({ receiving: progress });
    });
    this.transfer.events.on("complete", (scene) => {
      this.#update({ receiving: null });
      this.#building = this.#build(scene);
    });
    this.transfer.events.on("clear", (sceneId) => {
      this.#clear(sceneId);
    });
    this.transfer.events.on("error", (error) => {
      this.state.accept(this.#scene?.manifest.scene_id ?? null);
      this.#update({ receiving: null, error: error.message });
      this.events.emit("transferError", error);
    });
  }

  /** The scene on screen, or null. */
  get scene(): BuiltScene | null {
    return this.#scene;
  }

  get status(): SceneStatus {
    return this.#status;
  }

  /** Resolves when the current build (if any) has finished; for tests and diagnostics. */
  async settled(): Promise<void> {
    while (this.#building !== null) {
      const building = this.#building;
      await building;
      if (this.#building === building) this.#building = null;
    }
  }

  /** Handles a scene message; returns false for messages that are not about the scene. */
  handle(msg: ToBrowserMessage): boolean {
    switch (msg.type) {
      case "scene_begin":
        this.transfer.begin(msg.manifest);
        return true;
      case "asset":
        this.transfer.asset(msg.asset);
        return true;
      case "scene_end":
        this.transfer.end(msg.scene_id);
        return true;
      case "scene_clear":
        this.transfer.clear(msg.scene_id);
        return true;
      case "state":
        this.#onState(msg.frame);
        return true;
      default:
        return false;
    }
  }

  /** The connection closed: an unfinished transfer is abandoned; the scene on screen stays. */
  connectionLost(): void {
    this.transfer.abort();
    this.state.reset();
    this.state.accept(this.#scene?.manifest.scene_id ?? null);
    if (this.#status.receiving !== null || this.#status.stateRate !== null) this.#update({ receiving: null, stateRate: null });
  }

  /**
   * Writes the newest state frame into the shown scene's bodies; call right before each render. Returns
   * whether a pose changed. Frames of another scene, or with another body count, are ignored.
   */
  applyState(): boolean {
    const scene = this.#scene;
    return scene !== null && this.state.apply(scene.manifest.scene_id, scene.bodies);
  }

  #onState(frame: StateFrame): void {
    if (this.state.push(frame, this.#now())) this.#update({ stateRate: this.state.rate });
    this.#options.onState?.();
  }

  /** Whether an immersive session runs: floor geoms are hidden then (unless `showFloorInXr`). */
  setXrMode(inXr: boolean): void {
    this.#inXr = inXr;
    this.#scene?.setXrMode(inXr, this.#options.showFloorInXr ?? false);
  }

  async #build(complete: CompleteScene): Promise<void> {
    const generation = ++this.#generation;
    const started = this.#now();
    this.#buildingId = complete.manifest.scene_id;
    this.#update({ building: true });
    let images: Map<string, DecodedImage>;
    let built: BuiltScene;
    try {
      images = await decodeAll(complete.textures, this.#options.decodeTexture);
    } catch (err) {
      this.#buildFailed(generation, err);
      return;
    }
    if (generation !== this.#generation) {
      for (const image of images.values()) image.close?.();
      return;
    }
    try {
      built = buildScene(complete.manifest, complete.meshes, images, this.#options.buildOptions);
    } catch (err) {
      for (const image of images.values()) image.close?.();
      this.#buildFailed(generation, err);
      return;
    }
    // the swap: nothing of the new scene was visible before, the old one goes in the same step
    this.#buildingId = null;
    this.#scene?.dispose();
    this.#scene = built;
    built.setXrMode(this.#inXr, this.#options.showFloorInXr ?? false);
    this.#options.parent.add(built.root);
    this.transfer.setShown(complete.manifest);
    if (this.transfer.pending === null) this.state.accept(complete.manifest.scene_id);
    // a frame of this scene may have arrived before it was shown
    this.state.sceneChanged();
    const m = complete.manifest;
    this.#update({
      building: false,
      error: null,
      shown: {
        sceneId: m.scene_id,
        name: m.name,
        bodies: m.bodies.length,
        geoms: m.geoms.length,
        triangles: built.triangles,
        buildMs: this.#now() - started,
      },
    });
    this.events.emit("shown", built);
  }

  #buildFailed(generation: number, err: unknown): void {
    if (generation !== this.#generation) return;
    this.#buildingId = null;
    this.transfer.setShown(this.#scene?.manifest ?? null);
    const error = err instanceof Error ? err : new Error(String(err));
    this.#update({ building: false, error: `building the scene failed: ${error.message}` });
    this.events.emit("buildError", error);
  }

  #clear(sceneId: number): void {
    if (this.#buildingId === sceneId) {
      // the scene being built must not appear afterwards
      this.#generation += 1;
      this.#buildingId = null;
      this.#update({ building: false });
    }
    if (this.#scene?.manifest.scene_id !== sceneId) return;
    this.#scene.dispose();
    this.#scene = null;
    this.transfer.setShown(null);
    this.state.reset();
    this.#update({ shown: null, stateRate: null });
    this.events.emit("cleared", sceneId);
  }

  #update(patch: Partial<SceneStatus>): void {
    this.#status = { ...this.#status, ...patch };
    this.events.emit("change", this.#status);
  }
}
