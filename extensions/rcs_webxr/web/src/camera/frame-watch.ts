// When a camera window's video has a new frame, so its texture is uploaded only then. Pure.
//
// Sources, per poll (once per rendered frame):
// - `callbacks`: how often `requestVideoFrameCallback` fired (the browser presented a new frame); null where
//   the browser lacks it;
// - `decoded`: `getVideoPlaybackQuality().totalVideoFrames`, a fallback for browsers (or immersive sessions)
//   in which video frame callbacks do not fire; null where unavailable.
// A new frame is one that either counter reports; with neither counter, every poll with a picture counts.

export interface FrameReading {
  readonly callbacks: number | null;
  readonly decoded: number | null;
  /** video size, px; 0 before the first frame */
  readonly width: number;
  readonly height: number;
}

export class FrameWatch {
  #callbacks = 0;
  #decoded = 0;
  #frames = 0;
  #lastFrameAt: number | null = null;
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

  /** One poll at `now`; returns whether a new frame is there. */
  update(now: number, reading: FrameReading): boolean {
    if (reading.width <= 0 || reading.height <= 0) return false;
    let fresh = false;
    if (reading.callbacks !== null && reading.callbacks > this.#callbacks) fresh = true;
    if (reading.decoded !== null && reading.decoded > this.#decoded) fresh = true;
    if (reading.callbacks === null && reading.decoded === null) fresh = true;
    if (reading.callbacks !== null) this.#callbacks = reading.callbacks;
    if (reading.decoded !== null) this.#decoded = reading.decoded;
    if (!fresh) return false;
    this.#frames += 1;
    this.#lastFrameAt = now;
    this.#width = reading.width;
    this.#height = reading.height;
    return true;
  }

  /** The track changed: start over. */
  reset(): void {
    this.#callbacks = 0;
    this.#decoded = 0;
    this.#frames = 0;
    this.#lastFrameAt = null;
    this.#width = 0;
    this.#height = 0;
  }
}
