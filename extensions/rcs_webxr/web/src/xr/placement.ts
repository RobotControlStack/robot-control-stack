// Geometry of the in-headset UI, in the XR reference space with WebXR axes (x right, y up, z back): placing a
// panel in front of the operator, controller rays, and where a ray hits a panel or the frame marker. Pure.

import { quatConjugate, quatNormalize, quatRotate } from "../protocol/conventions";
import type { Quat, Vec3 } from "../protocol/conventions";
import { webxrPose7 } from "./frame-maths";
import type { PoseLike } from "./frame-maths";

/** Pose of a panel: its centre, and an orientation whose +z is the panel's front normal (towards the viewer). */
export interface Placement {
  readonly position: Vec3;
  readonly quaternion: Quat;
}

export interface Ray {
  readonly origin: Vec3;
  /** unit vector */
  readonly direction: Vec3;
}

/** A ray's hit on a panel: distance along the ray and the point in the panel's plane, m from its centre. */
export interface PanelHit {
  readonly distance: number;
  /** right of the centre */
  readonly x: number;
  /** above the centre */
  readonly y: number;
}

function add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function scale(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/** Rotation by `angle` (rad) about the vertical (+y) axis. */
export function yawQuat(angle: number): Quat {
  return [0, Math.sin(angle / 2), 0, Math.cos(angle / 2)];
}

/**
 * The horizontal forward direction (unit, y = 0) of a viewer orientation; looking straight up or down, it is
 * derived from the direction the top of the head points instead.
 */
export function horizontalForward(q: Quat): Vec3 {
  const f = quatRotate(q, [0, 0, -1]);
  let h: Vec3 = [f[0], 0, f[2]];
  if (Math.hypot(h[0], h[2]) < 1e-6) {
    const up = quatRotate(q, [0, 1, 0]);
    // looking down, the top of the head points forward; looking up, backward
    h = [-up[0] * Math.sign(f[1]), 0, -up[2] * Math.sign(f[1])];
  }
  const n = Math.hypot(h[0], h[2]);
  return n < 1e-6 ? [0, 0, -1] : [h[0] / n, 0, h[2] / n];
}

/**
 * A panel `distance` m in front of the viewer (horizontally), `drop` m below eye height, upright and turned to
 * face the viewer. Null if the viewer pose is unusable.
 */
export function placeInFront(viewer: PoseLike, distance: number, drop = 0): Placement | null {
  const p7 = webxrPose7(viewer);
  if (p7 === null) return null;
  const head: Vec3 = [p7[0], p7[1], p7[2]];
  const fwd = horizontalForward(quatNormalize(p7.slice(3)));
  // the panel's +z points back at the viewer: R_y(a) * (0, 0, 1) = (sin a, 0, cos a) = -fwd
  const angle = Math.atan2(-fwd[0], -fwd[2]);
  return { position: add(add(head, scale(fwd, distance)), [0, -drop, 0]), quaternion: yawQuat(angle) };
}

/** The pointing ray of a target-ray pose: from its origin along its -z axis. Null if the pose is unusable. */
export function rayFromPose(pose: PoseLike): Ray | null {
  const p7 = webxrPose7(pose);
  if (p7 === null) return null;
  const direction = quatRotate(quatNormalize(p7.slice(3)), [0, 0, -1]);
  return { origin: [p7[0], p7[1], p7[2]], direction };
}

/** The point at `distance` along the ray. */
export function rayPoint(ray: Ray, distance: number): Vec3 {
  return add(ray.origin, scale(ray.direction, distance));
}

/**
 * Where `ray` hits a panel of `width` x `height` m placed at `placement` (either side), or null if it misses
 * or the panel is behind the ray's origin.
 */
export function rayPanelHit(ray: Ray, placement: Placement, width: number, height: number): PanelHit | null {
  const normal = quatRotate(placement.quaternion, [0, 0, 1]);
  const denom = dot(ray.direction, normal);
  if (Math.abs(denom) < 1e-9) return null;
  const distance = dot(sub(placement.position, ray.origin), normal) / denom;
  if (!(distance > 0)) return null;
  const local = quatRotate(quatConjugate(placement.quaternion), sub(rayPoint(ray, distance), placement.position));
  const x = local[0];
  const y = local[1];
  if (Math.abs(x) > width / 2 || Math.abs(y) > height / 2) return null;
  return { distance, x, y };
}

/** The world point of a point on a panel, `x` m right and `y` m above its centre. */
export function panelPoint(placement: Placement, x: number, y: number): Vec3 {
  return add(placement.position, quatRotate(placement.quaternion, [x, y, 0]));
}

/** Panel-local metres (from the centre, y up) to canvas pixels (from the top left, y down). */
export function localToPixel(x: number, y: number, widthPx: number, heightPx: number, metersPerPixel: number): [number, number] {
  return [widthPx / 2 + x / metersPerPixel, heightPx / 2 - y / metersPerPixel];
}

/** Canvas pixels to panel-local metres; the inverse of `localToPixel`. */
export function pixelToLocal(px: number, py: number, widthPx: number, heightPx: number, metersPerPixel: number): [number, number] {
  return [(px - widthPx / 2) * metersPerPixel, (heightPx / 2 - py) * metersPerPixel];
}

/** Distance along `ray` to the first hit of a sphere, or null if it misses or lies behind. */
export function raySphereHit(ray: Ray, center: Vec3, radius: number): number | null {
  const oc = sub(ray.origin, center);
  const b = dot(oc, ray.direction);
  const c = dot(oc, oc) - radius * radius;
  const disc = b * b - c;
  if (disc < 0) return null;
  const s = Math.sqrt(disc);
  const near = -b - s;
  if (near > 0) return near;
  const far = -b + s;
  // origin inside the sphere: the hit is the origin itself
  return far > 0 ? 0 : null;
}

export function distance(a: Vec3, b: Vec3): number {
  const d = sub(a, b);
  return Math.hypot(d[0], d[1], d[2]);
}

/**
 * A small panel attached above a controller: `height` m above its grip position, upright and turned to
 * face the viewer. Null if a pose is unusable.
 */
export function attachAbove(grip: PoseLike, viewer: PoseLike, height: number): Placement | null {
  const g = webxrPose7(grip);
  const v = webxrPose7(viewer);
  if (g === null || v === null) return null;
  const position: Vec3 = [g[0], g[1] + height, g[2]];
  const dx = v[0] - position[0];
  const dz = v[2] - position[2];
  // the panel's +z points at the viewer (horizontally)
  const angle = Math.hypot(dx, dz) < 1e-6 ? 0 : Math.atan2(dx, dz);
  return { position, quaternion: yawQuat(angle) };
}

/** A point fixed in the viewer's view: `offset` in the viewer's axes (x right, y up, -z ahead). */
export function headLocked(viewer: PoseLike, offset: Vec3): Placement | null {
  const v = webxrPose7(viewer);
  if (v === null) return null;
  const q = quatNormalize(v.slice(3));
  return { position: add([v[0], v[1], v[2]], quatRotate(q, offset)), quaternion: q };
}
