// Pointer logic of the panel toolkit: turns "which item does the controller ray hit" and the index trigger
// value of one controller into press, repeat, release and click events. Pure; time in seconds.
//
// - An ordinary button or toggle acts on release ("click"), and only if the ray still hits it, so a
//   trigger pull that slides off a button does nothing.
// - A repeating button (stepper) acts on press, then repeats after REPEAT_DELAY every REPEAT_INTERVAL while
//   the trigger is held and the ray stays on it, and reports "release" when the trigger lets go (or the ray
//   leaves the button), so a rate-limited consumer can send its final value.
// - The trigger has hysteresis (PRESS_THRESHOLD / RELEASE_THRESHOLD) so a half-pulled trigger does not chatter.

import type { PanelItem } from "./layout";

export const PRESS_THRESHOLD = 0.6;
export const RELEASE_THRESHOLD = 0.4;
export const REPEAT_DELAY = 0.4;
export const REPEAT_INTERVAL = 0.1;

export type PointerEventType = "press" | "repeat" | "release" | "click";

export interface PointerEvent {
  readonly type: PointerEventType;
  readonly id: string;
}

export type TriggerEdge = "down" | "up" | null;

/** Trigger with hysteresis. */
export class Trigger {
  #held = false;

  get held(): boolean {
    return this.#held;
  }

  /** Feeds the trigger value of one frame; returns the edge, if any. */
  update(value: number): TriggerEdge {
    if (!this.#held && value >= PRESS_THRESHOLD) {
      this.#held = true;
      return "down";
    }
    if (this.#held && value <= RELEASE_THRESHOLD) {
      this.#held = false;
      return "up";
    }
    return null;
  }

  reset(): void {
    this.#held = false;
  }
}

/** One controller pointing at panels. */
export class PointerTracker {
  readonly trigger = new Trigger();
  #hover: string | null = null;
  #pressed: PanelItem | null = null;
  #nextRepeat = 0;
  /** the trigger went down while the ray hit no item; the press belongs to someone else (e.g. a grab) */
  #pressedOutside = false;

  /** id of the item under the ray */
  get hover(): string | null {
    return this.#hover;
  }

  /** id of the item the trigger was pulled on, while it is held */
  get pressed(): string | null {
    return this.#pressed?.id ?? null;
  }

  /** whether the current trigger pull started away from any item */
  get pressedOutside(): boolean {
    return this.#pressedOutside;
  }

  /**
   * One frame: `hit` is the interactive item under the ray (null: none), `trigger` the raw index trigger
   * value, `now` the time in s. Returns the events of this frame.
   */
  update(hit: PanelItem | null, trigger: number, now: number): { events: PointerEvent[]; edge: TriggerEdge } {
    const events: PointerEvent[] = [];
    this.#hover = hit?.id ?? null;
    const edge = this.trigger.update(trigger);
    const pressed = this.#pressed;
    if (edge === "down") {
      if (hit === null) {
        this.#pressedOutside = true;
      } else {
        this.#pressed = hit;
        if (hit.repeat === true) {
          events.push({ type: "press", id: hit.id });
          this.#nextRepeat = now + REPEAT_DELAY;
        }
      }
    } else if (edge === "up") {
      this.#pressedOutside = false;
      this.#pressed = null;
      if (pressed !== null) {
        if (pressed.repeat === true) events.push({ type: "release", id: pressed.id });
        else if (hit?.id === pressed.id) events.push({ type: "click", id: pressed.id });
      }
    } else if (pressed?.repeat === true) {
      if (hit?.id !== pressed.id) {
        // slid off a repeating button: stop repeating, as if released
        this.#pressed = null;
        events.push({ type: "release", id: pressed.id });
      } else if (now >= this.#nextRepeat) {
        events.push({ type: "repeat", id: pressed.id });
        this.#nextRepeat += REPEAT_INTERVAL;
        // after a long frame gap: one repeat, then the normal spacing again (no burst)
        if (this.#nextRepeat <= now) this.#nextRepeat = now + REPEAT_INTERVAL;
      }
    }
    return { events, edge };
  }

  /**
   * Forgets hover and press state (the panel was hidden). A held repeating button reports its release. The
   * trigger stays held until it is really released, so a pull cannot carry over into a new press.
   */
  cancel(): PointerEvent[] {
    const pressed = this.#pressed;
    this.#pressed = null;
    this.#hover = null;
    if (this.trigger.held) this.#pressedOutside = true;
    return pressed?.repeat === true ? [{ type: "release", id: pressed.id }] : [];
  }
}
