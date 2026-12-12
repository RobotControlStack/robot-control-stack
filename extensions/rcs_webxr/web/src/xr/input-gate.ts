// What teleop input the browser lets through while the robot must hold (protocol/README.md section 8.3,
// browser side): while the menu is open or a tracking reset is pending,
//
// - both index triggers are sent as 0 (the README's defence in depth), and
// - the face buttons A, B, X, Y are sent as released, so pointing and clicking in the menu can never start,
//   end or discard a recording.
//
// When the hold ends, teleop resumes with the triggers released: the first `input` sent afterwards still has
// both index triggers at 0, whatever the operator holds, before the real values follow. A face button that
// is still held when the hold ends stays released until the operator lets go of it, so the end of a hold
// never looks like a fresh press to the server's edge detection. Grip triggers and thumbsticks pass through.

import type { Buttons } from "../protocol/codec";
import type { ControlsState, HandControls } from "./gamepad";

const BUTTON_NAMES = ["A", "B", "X", "Y"] as const;
type ButtonName = (typeof BUTTON_NAMES)[number];

const RELEASED: Buttons = { A: false, B: false, X: false, Y: false };

function noIndexTrigger(hand: HandControls): HandControls {
  return hand.index_trigger === 0 ? hand : { ...hand, index_trigger: 0 };
}

/** What the last `apply` produced: held input, the first input after a hold, or the controls as read. */
type Gated = "hold" | "release" | "pass";

export class InputGate {
  /** a hold ended and no input with released triggers was sent since */
  #releasePending = false;
  #last: Gated = "pass";
  #masked: Record<ButtonName, boolean> = { A: false, B: false, X: false, Y: false };

  /** Whether the next input sent outside a hold will still have its index triggers released. */
  get releasePending(): boolean {
    return this.#releasePending;
  }

  /** The controls to send for one frame; `hold` is true while the menu is open or a reset is pending. */
  apply(controls: ControlsState, hold: boolean): ControlsState {
    if (hold) {
      for (const name of BUTTON_NAMES) if (controls.buttons[name]) this.#masked[name] = true;
      this.#releasePending = true;
      this.#last = "hold";
      return { left: noIndexTrigger(controls.left), right: noIndexTrigger(controls.right), buttons: RELEASED };
    }
    const buttons = { ...controls.buttons };
    for (const name of BUTTON_NAMES) {
      if (!this.#masked[name]) continue;
      if (controls.buttons[name]) buttons[name] = false;
      else this.#masked[name] = false;
    }
    if (this.#releasePending) {
      this.#last = "release";
      return { left: noIndexTrigger(controls.left), right: noIndexTrigger(controls.right), buttons };
    }
    this.#last = "pass";
    return { left: controls.left, right: controls.right, buttons };
  }

  /** The input built from the last `apply` was sent. */
  commit(): void {
    if (this.#last === "release") this.#releasePending = false;
  }

  /** Forgets everything (the session ended). */
  reset(): void {
    this.#releasePending = false;
    this.#last = "pass";
    this.#masked = { A: false, B: false, X: false, Y: false };
  }
}
