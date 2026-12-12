// Body poses from `state` frames (protocol/README.md sections 5.1, 6 and 7): only the newest frame is kept,
// and it is written into the body groups right before a render. The hot path allocates nothing: it writes
// position and quaternion components straight from the frame's Float32Array view.

import type { Object3D } from "three";

import type { StateFrame } from "../protocol/codec";

/** Writes row i of `poses` ([x, y, z, qx, qy, qz, qw], world frame) into `bodies[i]`. */
export function applyPoses(poses: Float32Array, bodies: readonly Object3D[]): void {
  const n = Math.min(bodies.length, Math.floor(poses.length / 7));
  for (let i = 0; i < n; i++) {
    const body = bodies[i] as Object3D;
    body.position.fromArray(poses, 7 * i);
    body.quaternion.fromArray(poses, 7 * i + 3);
  }
}

/** Length of the window over which the state rate is measured, ms. */
export const RATE_WINDOW_MS = 1000;

/**
 * Keeps the newest state frame and measures the arrival rate. Frames of other scenes than `acceptId` (the
 * scene shown or, from its `scene_begin` on, the scene being transferred) are ignored.
 */
export class StateBuffer {
  #latest: StateFrame | null = null;
  #applied: StateFrame | null = null;
  #acceptId: number | null = null;
  #received = 0;
  #ignored = 0;
  #windowStart: number | null = null;
  #windowCount = 0;
  #rate: number | null = null;

  /** The newest accepted frame, or null. */
  get latest(): StateFrame | null {
    return this.#latest;
  }

  /** `seq` of the frame last written into the bodies, or null. */
  get appliedSeq(): number | null {
    return this.#applied?.seq ?? null;
  }

  /** Frames accepted / ignored so far. */
  get received(): number {
    return this.#received;
  }

  get ignored(): number {
    return this.#ignored;
  }

  /** Frames per second over the last full window; null before the first window or after `reset`. */
  get rate(): number | null {
    return this.#rate;
  }

  /** The scene id whose frames are accepted (null: any). Drops a kept frame of another scene. */
  accept(sceneId: number | null): void {
    this.#acceptId = sceneId;
    if (sceneId !== null && this.#latest !== null && this.#latest.scene_id !== sceneId) this.#latest = null;
  }

  /**
   * Keeps `frame` if it belongs to the accepted scene. Returns true if the rate changed (once per window),
   * so the caller can update the page without doing so per frame.
   */
  push(frame: StateFrame, now: number): boolean {
    if (this.#acceptId !== null && frame.scene_id !== this.#acceptId) {
      this.#ignored += 1;
      return false;
    }
    this.#latest = frame;
    this.#received += 1;
    if (this.#windowStart === null) {
      this.#windowStart = now;
      this.#windowCount = 0;
      return false;
    }
    this.#windowCount += 1;
    const elapsed = now - this.#windowStart;
    if (elapsed < RATE_WINDOW_MS) return false;
    this.#rate = (this.#windowCount * 1000) / elapsed;
    this.#windowStart = now;
    this.#windowCount = 0;
    return true;
  }

  /**
   * Writes the newest frame into `bodies` if it belongs to scene `sceneId`, has one row per body and was not
   * applied yet. Returns whether anything changed.
   */
  apply(sceneId: number, bodies: readonly Object3D[]): boolean {
    const frame = this.#latest;
    if (frame === null || frame === this.#applied) return false;
    if (frame.scene_id !== sceneId || frame.poses.length !== 7 * bodies.length) return false;
    if (this.#acceptId !== null && this.#acceptId !== sceneId) return false;
    applyPoses(frame.poses, bodies);
    this.#applied = frame;
    return true;
  }

  /** A new scene is on screen: the kept frame (possibly for it, received before it was shown) applies again. */
  sceneChanged(): void {
    this.#applied = null;
  }

  /** Forgets the frames and the rate (connection lost, scene cleared). */
  reset(): void {
    this.#latest = null;
    this.#applied = null;
    this.#windowStart = null;
    this.#rate = null;
  }
}
