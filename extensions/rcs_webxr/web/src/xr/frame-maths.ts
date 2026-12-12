// Frame maths between WebXR / three.js and the robot frame, on top of protocol/conventions.ts.

import {
  WEBXR_TO_RCS,
  positionRcsToWebxr,
  positionWebxrToRcs,
  quatConjugate,
  quatFromMatrix,
  quatMultiply,
  quatNormalize,
  webxrPoseInFrame,
  webxrVectorInFrame,
} from "../protocol/conventions";
import type { Mat3, Pose7, Quat, Vec3 } from "../protocol/conventions";

function transpose(m: Mat3): Mat3 {
  return [
    [m[0][0], m[1][0], m[2][0]],
    [m[0][1], m[1][1], m[2][1]],
    [m[0][2], m[1][2], m[2][2]],
  ];
}

/** Rotation that maps RCS axes onto WebXR axes: RCS x (forward) to -z, y (left) to -x, z (up) to +y. */
export const RCS_TO_WEBXR_QUAT: Quat = quatFromMatrix(transpose(WEBXR_TO_RCS));

export interface ThreeTransform {
  /** position in the XR reference space, WebXR axes */
  readonly position: Vec3;
  /** orientation in the XR reference space, WebXR axes, xyzw */
  readonly quaternion: Quat;
}

/**
 * The three.js transform of the robot-frame node. Children of that node are given in RCS axes relative to the
 * robot frame (e.g. the axis marker, later the MuJoCo scene), so no per-vertex conversion is needed:
 * world_webxr(p) = C^-1 (R_frame p + t_frame), with C the WebXR-to-RCS basis change.
 */
export function robotFrameTransform(frameRcs: Pose7): ThreeTransform {
  return {
    position: positionRcsToWebxr(frameRcs.slice(0, 3)),
    quaternion: quatMultiply(RCS_TO_WEBXR_QUAT, frameRcs.slice(3)),
  };
}

/** The robot frame (reference space, RCS axes) whose node has the three.js transform `t`; inverse of `robotFrameTransform`. */
export function frameFromTransform(t: ThreeTransform): Pose7 {
  const p = positionWebxrToRcs(t.position);
  const q = quatNormalize(quatMultiply(quatConjugate(RCS_TO_WEBXR_QUAT), t.quaternion));
  return [p[0], p[1], p[2], q[0], q[1], q[2], q[3]];
}

// ---------------------------------------------------------------------------------------------------------
// XR poses in the robot frame
// ---------------------------------------------------------------------------------------------------------

export interface PointLike {
  readonly x: number;
  readonly y: number;
  readonly z: number;
  readonly w: number;
}

/** The parts of XRPose the app reads. */
export interface PoseLike {
  readonly transform: { readonly position: PointLike; readonly orientation: PointLike };
  readonly emulatedPosition: boolean;
  readonly linearVelocity?: PointLike | null | undefined;
  readonly angularVelocity?: PointLike | null | undefined;
}

export const ZERO_VEC: Vec3 = [0, 0, 0];
export const IDENTITY_POSE_DATA: PoseData = { pos: [0, 0, 0], rot: [0, 0, 0, 1] };

/** A position and orientation as `input` carries them. */
export interface PoseData {
  readonly pos: Vec3;
  readonly rot: Quat;
}

/** Pose of a hand in the robot frame for one XR frame. */
export interface HandPose {
  readonly pose: PoseData;
  readonly vel: Vec3;
  readonly angVel: Vec3;
  readonly tracked: boolean;
}

function allFinite(values: readonly number[]): boolean {
  return values.every(Number.isFinite);
}

/** The XR pose as a WebXR 7-tuple, or null if any value is not finite or the quaternion is zero. */
export function webxrPose7(pose: PoseLike): Pose7 | null {
  const { position: p, orientation: q } = pose.transform;
  const values: Pose7 = [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
  if (!allFinite(values) || Math.hypot(q.x, q.y, q.z, q.w) === 0) return null;
  return values;
}

/**
 * An XR pose (relative to the reference space, WebXR axes) expressed in the robot frame in RCS axes, with a
 * normalized quaternion; null if the pose is not usable (non-finite values).
 */
export function poseInRobotFrame(frameRcs: Pose7, pose: PoseLike): PoseData | null {
  const p7 = webxrPose7(pose);
  if (p7 === null) return null;
  const r = webxrPoseInFrame(frameRcs, p7);
  const rot = quatNormalize(r.slice(3));
  const out: PoseData = { pos: [r[0], r[1], r[2]], rot };
  return allFinite([...out.pos, ...out.rot]) ? out : null;
}

/** An XR velocity (WebXR axes) in the axes of the robot frame; zero when absent or not finite. */
export function velocityInRobotFrame(frameRcs: Pose7, v: PointLike | null | undefined): Vec3 {
  if (v === null || v === undefined || !allFinite([v.x, v.y, v.z])) return ZERO_VEC;
  const out = webxrVectorInFrame(frameRcs, [v.x, v.y, v.z]);
  return allFinite([...out]) ? out : ZERO_VEC;
}

/**
 * The grip pose of one controller in the robot frame (protocol/README.md section 8.1). Not tracked when the
 * pose is missing, unusable or `emulatedPosition`; then `last` is reported with zero velocities.
 */
export function handPose(frameRcs: Pose7, grip: PoseLike | null, last: PoseData): HandPose {
  const pose = grip === null || grip.emulatedPosition ? null : poseInRobotFrame(frameRcs, grip);
  if (grip === null || pose === null) return { pose: last, vel: ZERO_VEC, angVel: ZERO_VEC, tracked: false };
  return {
    pose,
    vel: velocityInRobotFrame(frameRcs, grip.linearVelocity),
    angVel: velocityInRobotFrame(frameRcs, grip.angularVelocity),
    tracked: true,
  };
}

/** The viewer (head) pose in the robot frame; `last` when the viewer pose is missing or unusable. */
export function headPose(frameRcs: Pose7, viewer: PoseLike | null, last: PoseData): PoseData {
  return viewer === null ? last : (poseInRobotFrame(frameRcs, viewer) ?? last);
}
