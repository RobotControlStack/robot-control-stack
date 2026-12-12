// Plain-data stand-ins for XRInputSource and its xr-standard gamepad.

import type { PoseLike } from "../../../src/xr/frame-maths";
import type { GamepadLike, InputSourceLike } from "../../../src/xr/gamepad";
import type { FrameSample, HandSample } from "../../../src/xr/sample";

export interface PadState {
  trigger?: number;
  squeeze?: number;
  thumbstick?: [number, number];
  thumbstickClick?: boolean;
  primary?: boolean;
  secondary?: boolean;
  thumbrest?: boolean;
  menu?: boolean;
}

function b(pressed: boolean, value = pressed ? 1 : 0): { pressed: boolean; touched: boolean; value: number } {
  return { pressed, touched: pressed, value };
}

/** An xr-standard gamepad as the Quest Touch controllers report it (8 buttons, 4 axes). */
export function gamepad(state: PadState = {}): GamepadLike {
  const trigger = state.trigger ?? 0;
  const squeeze = state.squeeze ?? 0;
  return {
    buttons: [
      b(trigger > 0.5, trigger),
      b(squeeze > 0.5, squeeze),
      null,
      b(state.thumbstickClick ?? false),
      b(state.primary ?? false),
      b(state.secondary ?? false),
      b(state.thumbrest ?? false),
      b(state.menu ?? false),
    ],
    axes: [0, 0, state.thumbstick?.[0] ?? 0, state.thumbstick?.[1] ?? 0],
  };
}

export function controller(handedness: XRHandedness, state: PadState | null = {}): InputSourceLike {
  return { handedness, gamepad: state === null ? null : gamepad(state), hand: null };
}

export interface XrPoseInit {
  position: [number, number, number];
  orientation?: [number, number, number, number];
  emulatedPosition?: boolean;
  linearVelocity?: [number, number, number];
  angularVelocity?: [number, number, number];
}

function point(v: readonly number[], w: number): { x: number; y: number; z: number; w: number } {
  return { x: v[0] ?? 0, y: v[1] ?? 0, z: v[2] ?? 0, w: v[3] ?? w };
}

/** An XRPose-like object (WebXR axes). */
export function xrPose(init: XrPoseInit): PoseLike {
  return {
    transform: { position: point(init.position, 1), orientation: point(init.orientation ?? [0, 0, 0, 1], 1) },
    emulatedPosition: init.emulatedPosition ?? false,
    linearVelocity: init.linearVelocity === undefined ? undefined : point(init.linearVelocity, 0),
    angularVelocity: init.angularVelocity === undefined ? undefined : point(init.angularVelocity, 0),
  };
}

export interface HandInit {
  pad?: PadState | null;
  grip?: XrPoseInit | null;
  ray?: XrPoseInit | null;
}

/** A frame sample with the given controllers (omitted hands have no input source). */
export function frameSample(init: { time?: number; left?: HandInit; right?: HandInit; viewer?: XrPoseInit | null }): FrameSample {
  const hand = (name: "left" | "right", h: HandInit | undefined): HandSample => {
    if (h === undefined) return { source: null, grip: null, ray: null };
    const source = controller(name, h.pad === undefined ? {} : h.pad);
    return {
      source,
      grip: h.grip === undefined || h.grip === null ? null : xrPose(h.grip),
      ray: h.ray === undefined || h.ray === null ? null : xrPose(h.ray),
    };
  };
  const left = hand("left", init.left);
  const right = hand("right", init.right);
  return {
    time: init.time ?? 0,
    sources: [left.source, right.source].filter((s): s is NonNullable<typeof s> => s !== null),
    left,
    right,
    viewer: init.viewer === undefined || init.viewer === null ? null : xrPose(init.viewer),
  };
}

/** A target-ray pose at `from` whose -z axis points at `target` (WebXR axes); `target` must not be straight behind. */
export function aimRay(from: readonly [number, number, number], target: readonly number[]): XrPoseInit {
  const d = [(target[0] ?? 0) - from[0], (target[1] ?? 0) - from[1], (target[2] ?? 0) - from[2]];
  const n = Math.hypot(d[0] ?? 0, d[1] ?? 0, d[2] ?? 0);
  const [dx, dy, dz] = d.map((v) => v / n) as [number, number, number];
  // the shortest rotation from (0, 0, -1) to (dx, dy, dz): axis (0, 0, -1) x d = (dy, -dx, 0), w = 1 + (0, 0, -1).d
  const w = 1 - dz;
  const qn = Math.hypot(dy, dx, w);
  return { position: [...from], orientation: [dy / qn, -dx / qn, 0, w / qn] };
}
