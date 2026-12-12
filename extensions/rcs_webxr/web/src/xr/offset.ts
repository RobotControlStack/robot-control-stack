// The fine-tuning offset of the robot frame (SPEC "Frame alignment": the six offset sliders IRIS has). Six
// integers, zero by default: x, y, z in millimetres and rotations about x, y, z in degrees. Integer steps
// keep "+1 mm" exact however often it is pressed. Pure.
//
// Composition (documented contract): the offset is expressed in the placed frame. The final robot frame is
//
//   frame = placed * T(x, y, z) * Rx(rx) * Ry(ry) * Rz(rz)
//
// i.e. first a translation along the placed frame's own axes (RCS: x forward, y left, z up of the robot),
// then a rotation about the translated origin as intrinsic X-Y'-Z'' angles (about x, then the new y, then
// the new z). With rx = ry = 0, rz turns the frame about its (vertical) z axis in place.

import { poseCompose } from "../protocol/conventions";
import type { Pose7 } from "../protocol/conventions";

export const OFFSET_AXES = ["x", "y", "z", "rx", "ry", "rz"] as const;
export type OffsetAxis = (typeof OFFSET_AXES)[number];

/** mm for x, y, z; degrees for rx, ry, rz; integers */
export type FrameOffset = Readonly<Record<OffsetAxis, number>>;

export const ZERO_OFFSET: FrameOffset = { x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0 };

/** Translations are limited to +-1 m. */
export const MAX_OFFSET_MM = 1000;

export function isRotation(axis: OffsetAxis): boolean {
  return axis.startsWith("r");
}

/** An angle in whole degrees wrapped to (-180, 180]. */
export function wrapDegrees(deg: number): number {
  const w = ((((deg + 180) % 360) + 360) % 360) - 180;
  return w === -180 ? 180 : w;
}

/** The offset with `axis` changed by `delta` steps (rounded to whole steps; clamped or wrapped). */
export function stepOffset(offset: FrameOffset, axis: OffsetAxis, delta: number): FrameOffset {
  const value = Math.round(offset[axis] + delta);
  const next = isRotation(axis) ? wrapDegrees(value) : Math.max(-MAX_OFFSET_MM, Math.min(MAX_OFFSET_MM, value));
  return { ...offset, [axis]: next + 0 };
}

export function isZeroOffset(offset: FrameOffset): boolean {
  return OFFSET_AXES.every((a) => offset[a] === 0);
}

export function sameOffset(a: FrameOffset, b: FrameOffset): boolean {
  return OFFSET_AXES.every((axis) => a[axis] === b[axis]);
}

function axisQuat(axis: 0 | 1 | 2, deg: number): [number, number, number, number] {
  const half = (deg * Math.PI) / 360;
  const q: [number, number, number, number] = [0, 0, 0, Math.cos(half)];
  q[axis] = Math.sin(half);
  return q;
}

/** The offset as a pose relative to the placed frame: T(x, y, z) * Rx * Ry * Rz. */
export function offsetPose(offset: FrameOffset): Pose7 {
  const rot = poseCompose(
    poseCompose([0, 0, 0, ...axisQuat(0, offset.rx)], [0, 0, 0, ...axisQuat(1, offset.ry)]),
    [0, 0, 0, ...axisQuat(2, offset.rz)],
  );
  return [offset.x / 1000, offset.y / 1000, offset.z / 1000, rot[3], rot[4], rot[5], rot[6]];
}

/** The robot frame for a placed frame and an offset. */
export function applyOffset(placed: Pose7, offset: FrameOffset): Pose7 {
  return isZeroOffset(offset) ? placed : poseCompose(placed, offsetPose(offset));
}

/** Readout of one offset value, e.g. "+12 mm", "-3°", "0 mm". */
export function offsetText(axis: OffsetAxis, value: number): string {
  const sign = value > 0 ? "+" : "";
  return `${sign}${String(value)}${isRotation(axis) ? "°" : " mm"}`;
}

/** An offset read back from storage, or null if it is not one (wrong keys, non-integers, out of range). */
export function parseOffset(value: unknown): FrameOffset | null {
  if (typeof value !== "object" || value === null) return null;
  const record = value as Record<string, unknown>;
  const out: Record<string, number> = {};
  for (const axis of OFFSET_AXES) {
    const v = record[axis];
    if (typeof v !== "number" || !Number.isInteger(v)) return null;
    if (isRotation(axis) ? wrapDegrees(v) !== v : Math.abs(v) > MAX_OFFSET_MM) return null;
    out[axis] = v;
  }
  return out as FrameOffset;
}
