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

/** A window's video: `ok` (frames arrive), `waiting` (no track yet, or the first frame is due), `lost`. */
export type SignalState = "ok" | "waiting" | "lost";

/** No frame for this long means no signal, s. */
export const NO_SIGNAL_AFTER = 1;

/**
 * The signal of a window at `now`: `attachedAt` is when its track arrived (null: no track), `lastFrameAt` the
 * time of its last frame (null: none yet). A track that delivers no frame within NO_SIGNAL_AFTER s, or stops
 * delivering frames for that long, has no signal.
 */
export function signalState(attachedAt: number | null, lastFrameAt: number | null, now: number, timeout = NO_SIGNAL_AFTER): SignalState {
  if (attachedAt === null) return "waiting";
  const since = lastFrameAt ?? attachedAt;
  if (now - since > timeout) return "lost";
  return lastFrameAt === null ? "waiting" : "ok";
}

/** The note a window shows about its signal, or null when frames arrive. */
export function signalNote(state: SignalState): string | null {
  switch (state) {
    case "ok":
      return null;
    case "waiting":
      return "waiting for video";
    case "lost":
      return "no signal";
  }
}
