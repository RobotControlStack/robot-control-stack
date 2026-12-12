// Rate limit of `alignment` messages (protocol/README.md section 8.4): while an offset stepper is held, at
// most 10 messages per second carry the frame; the release always sends one final message with the end
// value. Every other alignment (manual, restored) goes out at once. Pure; time in seconds.

import type { AlignmentEvent } from "../xr/aligned-frame";

/** Minimum time between two rate-limited messages, s (10 per second). */
export const MIN_INTERVAL = 0.1;
/** slack for clock rounding, s */
const EPSILON = 1e-6;

export class AlignmentThrottle {
  readonly #interval: number;
  #lastSent = Number.NEGATIVE_INFINITY;
  #pending: AlignmentEvent | null = null;

  constructor(interval = MIN_INTERVAL) {
    this.#interval = interval;
  }

  /** An alignment happened at `now`: returns the event to send now, or null if it waits for `poll`. */
  offer(event: AlignmentEvent, now: number): AlignmentEvent | null {
    if (event.final || this.#due(now)) return this.#sent(event, now);
    this.#pending = event;
    return null;
  }

  /** Called every frame: returns a waiting event once its time has come. */
  poll(now: number): AlignmentEvent | null {
    if (this.#pending === null || !this.#due(now)) return null;
    return this.#sent(this.#pending, now);
  }

  /** Drops a waiting event (the session ended). */
  reset(): void {
    this.#pending = null;
    this.#lastSent = Number.NEGATIVE_INFINITY;
  }

  #due(now: number): boolean {
    return now - this.#lastSent >= this.#interval - EPSILON;
  }

  #sent(event: AlignmentEvent, now: number): AlignmentEvent {
    this.#pending = null;
    this.#lastSent = now;
    return event;
  }
}
