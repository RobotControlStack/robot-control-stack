// "Arrange windows" (SPEC "Layout"): while the mode is on (only with the menu open, so the robot holds), a
// camera window can be grabbed with a controller ray and the index trigger, moved rigidly with the
// controller, and scaled with that controller's thumbstick (up: larger) while held. With "Face me" on, a
// moved window stays upright and turns about the vertical to face the operator's head. Releasing the trigger
// places the window; the caller stores the layout then. Pure: poses in the XR reference space (WebXR axes)
// in, robot-frame window poses out.

import { quatConjugate, quatMultiply, quatNormalize, quatRotate } from "../protocol/conventions";
import type { Pose7, Quat, Vec3 } from "../protocol/conventions";
import { webxrPose7 } from "../xr/frame-maths";
import type { PoseLike } from "../xr/frame-maths";
import type { HandName } from "../xr/gamepad";
import { panelPoint, rayFromPose, rayPanelHit, yawQuat } from "../xr/placement";
import type { Placement } from "../xr/placement";
import type { HandPointing } from "../xr/xr-ui";
import { windowBounds, windowFromWorld, windowWorld } from "./geometry";
import { SCALE_LIMITS } from "./layout-store";
import type { WindowPose } from "./geometry";

/** Scale change per second at full thumbstick deflection (factor 2). */
export const SCALE_RATE = Math.LN2;
/** Thumbstick values below this are ignored. */
export const STICK_DEADZONE = 0.15;

export interface ArrangeWindow {
  readonly name: string;
  readonly pose: WindowPose;
  /** picture width, m */
  readonly width: number;
  readonly scale: number;
  readonly aspect: number;
  readonly visible: boolean;
}

export interface ArrangeHand {
  /** target-ray pose (WebXR axes) */
  readonly ray: PoseLike | null;
  readonly pointing: HandPointing;
  /** thumbstick y as WebXR reports it (up is negative) */
  readonly stickY: number;
}

export interface ArrangeInput {
  /** arrange mode is on and the menu is open */
  readonly active: boolean;
  /** keep moved windows upright and facing the head */
  readonly faceViewer: boolean;
  /** the robot frame */
  readonly frame: Pose7;
  readonly viewer: PoseLike | null;
  readonly windows: readonly ArrangeWindow[];
  readonly left: ArrangeHand;
  readonly right: ArrangeHand;
  /** s since the previous update */
  readonly dt: number;
}

export interface ArrangeResult {
  /** the window a ray points at (can be grabbed), or the held one */
  readonly hover: string | null;
  readonly held: string | null;
  /** while held: where the window is now (not stored yet) */
  readonly move: { readonly name: string; readonly pose: WindowPose; readonly scale: number } | null;
  /** released: store this */
  readonly place: { readonly name: string; readonly pose: WindowPose; readonly scale: number } | null;
}

const IDLE: ArrangeResult = { hover: null, held: null, move: null, place: null };
const HANDS: readonly HandName[] = ["left", "right"];

/** The outline of a window in the reference space: centre, orientation and size, m. */
export function windowOutline(frame: Pose7, w: ArrangeWindow): { placement: Placement; width: number; height: number } {
  const world = windowWorld(frame, w.pose);
  const b = windowBounds(w.aspect);
  const centreY = ((b.top + b.bottom) / 2) * w.width;
  return {
    placement: { position: panelPoint(world, 0, centreY), quaternion: world.quaternion },
    width: (b.right - b.left) * w.width,
    height: (b.top - b.bottom) * w.width,
  };
}

/** The nearest visible window a ray hits, with the distance; null if none. */
export function pickWindow(frame: Pose7, ray: PoseLike | null, windows: readonly ArrangeWindow[]): { name: string; distance: number } | null {
  const r = ray === null ? null : rayFromPose(ray);
  if (r === null) return null;
  let best: { name: string; distance: number } | null = null;
  for (const w of windows) {
    if (!w.visible) continue;
    const o = windowOutline(frame, w);
    const hit = rayPanelHit(r, o.placement, o.width, o.height);
    if (hit !== null && (best === null || hit.distance < best.distance)) best = { name: w.name, distance: hit.distance };
  }
  return best;
}

function poseParts(p: PoseLike): { position: Vec3; quaternion: Quat } | null {
  const p7 = webxrPose7(p);
  if (p7 === null) return null;
  return { position: [p7[0], p7[1], p7[2]], quaternion: quatNormalize(p7.slice(3)) };
}

/** `b` relative to `a`: a^-1 * b. */
function relative(a: Placement, b: Placement): Placement {
  const inv = quatConjugate(a.quaternion);
  const d: Vec3 = [b.position[0] - a.position[0], b.position[1] - a.position[1], b.position[2] - a.position[2]];
  return { position: quatRotate(inv, d), quaternion: quatNormalize(quatMultiply(inv, b.quaternion)) };
}

function compose(a: Placement, b: Placement): Placement {
  const p = quatRotate(a.quaternion, b.position);
  return {
    position: [a.position[0] + p[0], a.position[1] + p[1], a.position[2] + p[2]],
    quaternion: quatNormalize(quatMultiply(a.quaternion, b.quaternion)),
  };
}

/** An orientation at `position` that is upright and whose front (+z) faces `head` horizontally. */
export function facingHead(position: Vec3, head: Vec3, fallback: Quat): Quat {
  const dx = head[0] - position[0];
  const dz = head[2] - position[2];
  if (Math.hypot(dx, dz) < 1e-6) return fallback;
  return yawQuat(Math.atan2(dx, dz));
}

/** The scale after `dt` s with the thumbstick at `stickY` (up, i.e. negative, enlarges), within SCALE_LIMITS. */
export function stickScale(scale: number, stickY: number, dt: number): number {
  if (Math.abs(stickY) < STICK_DEADZONE || !(dt > 0)) return scale;
  const next = scale * Math.exp(-stickY * SCALE_RATE * Math.min(dt, 0.1));
  return Math.max(SCALE_LIMITS.min, Math.min(SCALE_LIMITS.max, next));
}

export class WindowArranger {
  #hand: HandName | null = null;
  #name: string | null = null;
  /** the window relative to the ray pose at the moment of grabbing */
  #offset: Placement | null = null;
  #last: { name: string; pose: WindowPose; scale: number } | null = null;

  get holding(): string | null {
    return this.#name;
  }

  update(input: ArrangeInput): ArrangeResult {
    if (this.#hand !== null && this.#name !== null) return this.#updateHeld(input, this.#hand, this.#name);
    if (!input.active) return IDLE;
    let hover: { hand: HandName; name: string; distance: number } | null = null;
    for (const hand of HANDS) {
      const h = input[hand];
      if (h.pointing.onPanel) continue;
      const pick = pickWindow(input.frame, h.ray, input.windows);
      if (pick !== null && (hover === null || pick.distance < hover.distance)) hover = { hand, ...pick };
    }
    if (hover === null) return IDLE;
    const h = input[hover.hand];
    const win = input.windows.find((w) => w.name === hover.name);
    const ray = h.ray === null ? null : poseParts(h.ray);
    if (h.pointing.edge === "down" && h.pointing.pressedOutside && win !== undefined && ray !== null) {
      this.#hand = hover.hand;
      this.#name = win.name;
      this.#offset = relative(ray, windowWorld(input.frame, win.pose));
      this.#last = { name: win.name, pose: win.pose, scale: win.scale };
      return { hover: win.name, held: win.name, move: this.#last, place: null };
    }
    return { hover: hover.name, held: null, move: null, place: null };
  }

  /** Drops a held window without placing it (the session ended). */
  reset(): void {
    this.#hand = null;
    this.#name = null;
    this.#offset = null;
    this.#last = null;
  }

  #updateHeld(input: ArrangeInput, hand: HandName, name: string): ArrangeResult {
    const h = input[hand];
    const win = input.windows.find((w) => w.name === name);
    if (!input.active || !h.pointing.held || win === undefined) {
      const place = win === undefined ? null : this.#last;
      this.reset();
      return { hover: null, held: null, move: null, place };
    }
    const ray = h.ray === null ? null : poseParts(h.ray);
    const last = this.#last ?? { name, pose: win.pose, scale: win.scale };
    let pose = last.pose;
    // a controller that lost tracking leaves the window where it was
    if (ray !== null && this.#offset !== null) {
      const world = compose(ray, this.#offset);
      const head = input.viewer === null ? null : poseParts(input.viewer);
      const quaternion = input.faceViewer && head !== null ? facingHead(world.position, head.position, world.quaternion) : world.quaternion;
      pose = windowFromWorld(input.frame, { position: world.position, quaternion });
    }
    const scale = stickScale(last.scale, h.stickY, input.dt);
    this.#last = { name, pose, scale };
    return { hover: name, held: name, move: this.#last, place: null };
  }
}
