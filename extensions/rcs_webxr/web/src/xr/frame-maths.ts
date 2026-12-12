// Frame maths between WebXR / three.js and the robot frame, on top of protocol/conventions.ts.

import {
  WEBXR_TO_RCS,
  positionRcsToWebxr,
  quatFromMatrix,
  quatMultiply,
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
