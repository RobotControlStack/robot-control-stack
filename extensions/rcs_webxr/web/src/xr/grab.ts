// Grabbing the frame marker ("Align by hand"): a controller grabs the marker when its index trigger is pulled
// while it points at the marker or its grip is within reach of it, and not at a panel. While held, the frame
// is rigidly attached to that controller's grip (the offset at the moment of grabbing is kept); releasing
// the trigger places it. "Keep level" keeps the frame's z axis up, so only position and heading change.
// Pure; poses in the reference space, RCS axes unless named WebXR.

import { positionRcsToWebxr } from "../protocol/conventions";
import type { Pose7 } from "../protocol/conventions";
import type { PoseLike } from "./frame-maths";
import type { HandName } from "./gamepad";
import { grabOffset, heldFramePose, xrPoseRcs } from "./alignment";
import { distance, raySphereHit } from "./placement";
import type { HandPointing } from "./xr-ui";

/** The grip is "at" the marker within this distance of the frame origin, m. */
export const REACH_RADIUS = 0.1;
/** A ray points at the marker if it passes within this distance of the frame origin, m. */
export const PICK_RADIUS = 0.1;

export type MarkerState = "idle" | "hover" | "held";

export interface GrabHandInput {
  /** grip pose, WebXR axes */
  readonly grip: PoseLike | null;
  readonly pointing: HandPointing;
}

export interface GrabInput {
  /** alignment by hand is active */
  readonly active: boolean;
  readonly keepLevel: boolean;
  /** the robot frame as it is now */
  readonly frame: Pose7;
  readonly left: GrabHandInput;
  readonly right: GrabHandInput;
}

export interface GrabResult {
  readonly marker: MarkerState;
  /** the hand that could grab or holds the marker */
  readonly hand: HandName | null;
  /** the frame while held: move it here */
  readonly move: Pose7 | null;
  /** the marker was released: place the frame here */
  readonly place: Pose7 | null;
}

const IDLE: GrabResult = { marker: "idle", hand: null, move: null, place: null };
const HANDS: readonly HandName[] = ["left", "right"];

/** Whether a hand points at or reaches the marker at `frame` (and not at a panel). */
export function canGrab(input: GrabHandInput, frame: Pose7): boolean {
  if (input.pointing.onPanel) return false;
  const marker = positionRcsToWebxr(frame.slice(0, 3));
  const grip = input.grip?.transform.position;
  if (grip !== undefined && distance([grip.x, grip.y, grip.z], marker) <= REACH_RADIUS) return true;
  const ray = input.pointing.ray;
  return ray !== null && raySphereHit(ray, marker, PICK_RADIUS) !== null;
}

export class FrameGrabber {
  #hand: HandName | null = null;
  #offset: Pose7 | null = null;
  #last: Pose7 | null = null;
  #hover: HandName | null = null;

  /** The hand holding the marker, or null. */
  get holding(): HandName | null {
    return this.#hand;
  }

  update(input: GrabInput): GrabResult {
    const held = this.#hand;
    if (held !== null) {
      const hand = input[held];
      if (!input.active || !hand.pointing.held) return this.#release();
      const grip = xrPoseRcs(hand.grip);
      // a controller that lost tracking leaves the frame where it was
      if (grip !== null && this.#offset !== null) this.#last = heldFramePose(grip, this.#offset, input.keepLevel);
      return { marker: "held", hand: held, move: this.#last, place: null };
    }
    if (!input.active) {
      this.#hover = null;
      return IDLE;
    }
    // keep the hand that already hovers, so the highlight does not flicker between hands
    const order = this.#hover === "right" ? (["right", "left"] as const) : HANDS;
    const hover = order.find((h) => canGrab(input[h], input.frame)) ?? null;
    this.#hover = hover;
    if (hover === null) return IDLE;
    const hand = input[hover];
    const grip = xrPoseRcs(hand.grip);
    if (hand.pointing.edge === "down" && hand.pointing.pressedOutside && grip !== null) {
      this.#hand = hover;
      this.#offset = grabOffset(grip, input.frame);
      this.#last = heldFramePose(grip, this.#offset, input.keepLevel);
      return { marker: "held", hand: hover, move: this.#last, place: null };
    }
    return { marker: "hover", hand: hover, move: null, place: null };
  }

  /** Drops a held marker without placing it (the session ended). */
  reset(): void {
    this.#hand = null;
    this.#offset = null;
    this.#last = null;
    this.#hover = null;
  }

  #release(): GrabResult {
    const place = this.#last;
    const hand = this.#hand;
    this.reset();
    return { marker: "idle", hand, move: null, place };
  }
}
