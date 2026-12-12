// When a camera window's video has a new frame, so its texture is uploaded only then. Pure.
//
// Sources, per poll (once per rendered frame):
// - callbacks: how often `requestVideoFrameCallback` fired (the browser presented a new frame); null where
//   the browser lacks it;
// - decoded: `getVideoPlaybackQuality().totalVideoFrames`, a fallback for browsers (or immersive sessions)
//   in which video frame callbacks do not fire; null where unavailable.
// A new frame is one that either counter reports; with neither counter, every poll with a picture counts.
// Reading the decoded counter allocates, so it is read only while frame callbacks are missing or have not
// advanced for `CALLBACK_STALL` s (`callbacksStalled`).

/** Frame callbacks count as stalled after this long without one, s. */
export const CALLBACK_STALL = 0.25;

export class FrameWatch {
  #callbacks = 0;
  #decoded = 0;
  #frames = 0;
  #lastFrameAt: number | null = null;
  #lastCallbackAt: number | null = null;
  #width = 0;
  #height = 0;

  /** New frames seen so far. */
  get frames(): number {
    return this.#frames;
  }

  /** Time of the last new frame (the clock of `update`), or null before the first. */
  get lastFrameAt(): number | null {
    return this.#lastFrameAt;
  }

  /** The video size of the last frame. */
  get size(): { readonly width: number; readonly height: number } {
    return { width: this.#width, height: this.#height };
  }

  /**
   * One poll at `now` with the counters (null: not available or not read this time) and the video size (0
   * before the first frame); returns whether a new frame is there. Plain arguments, so polling every frame
   * allocates nothing.
   */
  update(now: number, callbacks: number | null, decoded: number | null, width: number, height: number): boolean {
    if (width <= 0 || height <= 0) return false;
    let fresh = false;
    if (callbacks !== null && callbacks > this.#callbacks) {
      fresh = true;
      this.#lastCallbackAt = now;
    }
    if (decoded !== null && decoded > this.#decoded) fresh = true;
    if (callbacks === null && decoded === null) fresh = true;
    if (callbacks !== null) this.#callbacks = callbacks;
    if (decoded !== null) this.#decoded = decoded;
    if (!fresh) return false;
    this.#frames += 1;
    this.#lastFrameAt = now;
    this.#width = width;
    this.#height = height;
    return true;
  }

  /** Whether frame callbacks have not reported a frame for `CALLBACK_STALL` s (or never did). */
  callbacksStalled(now: number): boolean {
    return this.#lastCallbackAt === null || now - this.#lastCallbackAt > CALLBACK_STALL;
  }

  /** The track changed: start over. */
  reset(): void {
    this.#callbacks = 0;
    this.#decoded = 0;
    this.#frames = 0;
    this.#lastFrameAt = null;
    this.#lastCallbackAt = null;
    this.#width = 0;
    this.#height = 0;
  }
}
