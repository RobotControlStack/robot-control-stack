// Frame conventions: conversions between the WebXR frame and the RCS frame, and pose maths.
//
// WebXR: right-handed, metres, x right, y up, z back. RCS (and MuJoCo): right-handed, metres, x forward,
// y left, z up. Quaternions are [x, y, z, w] in both. The basis change is a proper rotation:
//   x_rcs = -z_webxr, y_rcs = -x_webxr, z_rcs = y_webxr
// A pose is converted on both sides (C * T * C^-1): positions and vectors are rotated, a quaternion keeps
// its w and has its vector part rotated. Poses are 7-tuples [x, y, z, qx, qy, qz, qw].
//
// This is the same maths as rcs_webxr/conventions.py and is tested against protocol/fixtures/conventions.json.
// The browser uses webxrPoseInFrame and webxrVectorInFrame to express controller poses in the aligned robot
// frame (see protocol/README.md, section 2.1).

export type Vec3 = readonly [number, number, number];
export type Quat = readonly [number, number, number, number];
export type Pose7 = readonly [number, number, number, number, number, number, number];
export type Mat3 = readonly [Vec3, Vec3, Vec3];

/** p_rcs = WEBXR_TO_RCS * p_webxr (rows). */
export const WEBXR_TO_RCS: Mat3 = [
  [0, 0, -1],
  [-1, 0, 0],
  [0, 1, 0],
];

function at(values: ArrayLike<number>, i: number): number {
  return values[i] as number;
}

function checkLength(values: ArrayLike<number>, length: number, name: string): void {
  if (values.length !== length) {
    throw new RangeError(`${name} must have ${String(length)} elements, got ${String(values.length)}`);
  }
}

function vec(values: ArrayLike<number>, name: string): Vec3 {
  checkLength(values, 3, name);
  return [at(values, 0), at(values, 1), at(values, 2)];
}

function quat(values: ArrayLike<number>, name: string): Quat {
  checkLength(values, 4, name);
  return [at(values, 0), at(values, 1), at(values, 2), at(values, 3)];
}

function pose(values: ArrayLike<number>, name: string): Pose7 {
  checkLength(values, 7, name);
  return [at(values, 0), at(values, 1), at(values, 2), at(values, 3), at(values, 4), at(values, 5), at(values, 6)];
}

function join(p: Vec3, q: Quat): Pose7 {
  return [p[0], p[1], p[2], q[0], q[1], q[2], q[3]];
}

function split(values: ArrayLike<number>, name: string): [Vec3, Quat] {
  const p = pose(values, name);
  return [
    [p[0], p[1], p[2]],
    [p[3], p[4], p[5], p[6]],
  ];
}

// ---------------------------------------------------------------------------------------------------------
// basis change
// ---------------------------------------------------------------------------------------------------------

/** Converts a position from WebXR to RCS axes. */
export function positionWebxrToRcs(p: ArrayLike<number>): Vec3 {
  const [x, y, z] = vec(p, "position");
  return [-z, -x, y];
}

/** Converts a position from RCS to WebXR axes. */
export function positionRcsToWebxr(p: ArrayLike<number>): Vec3 {
  const [x, y, z] = vec(p, "position");
  return [-y, z, -x];
}

/** Converts a free vector (velocity, angular velocity, direction) from WebXR to RCS axes. */
export function vectorWebxrToRcs(v: ArrayLike<number>): Vec3 {
  return positionWebxrToRcs(v);
}

/** Converts a free vector from RCS to WebXR axes. */
export function vectorRcsToWebxr(v: ArrayLike<number>): Vec3 {
  return positionRcsToWebxr(v);
}

/** Converts an xyzw quaternion from WebXR to RCS axes (w kept, sign preserved). */
export function quatWebxrToRcs(q: ArrayLike<number>): Quat {
  const [x, y, z, w] = quat(q, "quaternion");
  return [-z, -x, y, w];
}

/** Converts an xyzw quaternion from RCS to WebXR axes. */
export function quatRcsToWebxr(q: ArrayLike<number>): Quat {
  const [x, y, z, w] = quat(q, "quaternion");
  return [-y, z, -x, w];
}

/** Converts a pose 7-tuple from WebXR to RCS axes. */
export function poseWebxrToRcs(p: ArrayLike<number>): Pose7 {
  const [pos, rot] = split(p, "pose");
  return join(positionWebxrToRcs(pos), quatWebxrToRcs(rot));
}

/** Converts a pose 7-tuple from RCS to WebXR axes. */
export function poseRcsToWebxr(p: ArrayLike<number>): Pose7 {
  const [pos, rot] = split(p, "pose");
  return join(positionRcsToWebxr(pos), quatRcsToWebxr(rot));
}

// ---------------------------------------------------------------------------------------------------------
// quaternion maths (xyzw, Hamilton product, active rotations)
// ---------------------------------------------------------------------------------------------------------

/** Hamilton product a * b; rotating by the result applies b first. */
export function quatMultiply(a: ArrayLike<number>, b: ArrayLike<number>): Quat {
  const [ax, ay, az, aw] = quat(a, "a");
  const [bx, by, bz, bw] = quat(b, "b");
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
}

/** Conjugate [-x, -y, -z, w], the inverse of a unit quaternion. */
export function quatConjugate(q: ArrayLike<number>): Quat {
  const [x, y, z, w] = quat(q, "quaternion");
  return [-x, -y, -z, w];
}

/** q scaled to unit length; throws for a zero or non-finite quaternion. */
export function quatNormalize(q: ArrayLike<number>): Quat {
  const [x, y, z, w] = quat(q, "quaternion");
  const norm = Math.hypot(x, y, z, w);
  if (!Number.isFinite(norm) || norm === 0) {
    throw new RangeError(`cannot normalize quaternion [${[x, y, z, w].join(", ")}]`);
  }
  return [x / norm, y / norm, z / norm, w / norm];
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** Rotates the vector v by the unit quaternion q. */
export function quatRotate(q: ArrayLike<number>, v: ArrayLike<number>): Vec3 {
  const [x, y, z, w] = quat(q, "quaternion");
  const vv = vec(v, "vector");
  const u: Vec3 = [x, y, z];
  const c = cross(u, vv);
  const t: Vec3 = [2 * c[0], 2 * c[1], 2 * c[2]];
  const ut = cross(u, t);
  return [vv[0] + w * t[0] + ut[0], vv[1] + w * t[1] + ut[1], vv[2] + w * t[2] + ut[2]];
}

/** 3x3 rotation matrix (rows) of the unit quaternion q. */
export function quatToMatrix(q: ArrayLike<number>): Mat3 {
  const [x, y, z, w] = quat(q, "quaternion");
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

/** Unit xyzw quaternion of a rotation matrix (rows), with w >= 0. */
export function quatFromMatrix(m: Mat3): Quat {
  const [[m00, m01, m02], [m10, m11, m12], [m20, m21, m22]] = m;
  const trace = m00 + m11 + m22;
  let q: Quat;
  if (trace > 0) {
    const s = 2 * Math.sqrt(trace + 1);
    q = [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s];
  } else if (m00 > m11 && m00 > m22) {
    const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
    q = [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s];
  } else if (m11 > m22) {
    const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
    q = [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s];
  } else {
    const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
    q = [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s];
  }
  const n = quatNormalize(q);
  return n[3] < 0 ? [-n[0], -n[1], -n[2], -n[3]] : n;
}

// ---------------------------------------------------------------------------------------------------------
// poses
// ---------------------------------------------------------------------------------------------------------

/** Composition a * b: the pose b given relative to frame a, expressed in a's parent. */
export function poseCompose(a: ArrayLike<number>, b: ArrayLike<number>): Pose7 {
  const [pa, qa] = split(a, "a");
  const [pb, qb] = split(b, "b");
  const r = quatRotate(qa, pb);
  return join([pa[0] + r[0], pa[1] + r[1], pa[2] + r[2]], quatMultiply(qa, qb));
}

/** Inverse pose (unit quaternion expected). */
export function poseInverse(a: ArrayLike<number>): Pose7 {
  const [p, q] = split(a, "pose");
  const qi = quatConjugate(q);
  const r = quatRotate(qi, p);
  return join([-r[0], -r[1], -r[2]], qi);
}

/** Expresses `pose` (in the same parent as `frame`) relative to `frame`: frame^-1 * pose. */
export function poseRelative(frame: ArrayLike<number>, p: ArrayLike<number>): Pose7 {
  return poseCompose(poseInverse(frame), p);
}

/** Expresses the free vector v (given in frame's parent) in the axes of frame. */
export function vectorInFrame(frame: ArrayLike<number>, v: ArrayLike<number>): Vec3 {
  const [, q] = split(frame, "frame");
  return quatRotate(quatConjugate(q), v);
}

/**
 * Expresses a WebXR pose (relative to the XR reference space) in the aligned robot frame, in RCS axes.
 * `frameRcs` is the pose of the robot frame relative to the reference space, in RCS axes.
 */
export function webxrPoseInFrame(frameRcs: ArrayLike<number>, poseWebxr: ArrayLike<number>): Pose7 {
  return poseRelative(frameRcs, poseWebxrToRcs(poseWebxr));
}

/** Expresses a WebXR free vector (e.g. a controller velocity) in the axes of the aligned robot frame. */
export function webxrVectorInFrame(frameRcs: ArrayLike<number>, vWebxr: ArrayLike<number>): Vec3 {
  return vectorInFrame(frameRcs, vectorWebxrToRcs(vWebxr));
}
