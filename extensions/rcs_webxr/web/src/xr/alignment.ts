// Maths of aligning the robot frame by hand (SPEC "Frame alignment"). All poses are 7-tuples
// [x, y, z, qx, qy, qz, qw] of something in the XR reference space, in RCS axes (x forward, y left, z up;
// see protocol/conventions.ts), like the robot frame itself (`frame_rcs`). Pure.

import { poseCompose, poseRelative, poseWebxrToRcs, quatRotate } from "../protocol/conventions";
import type { Pose7 } from "../protocol/conventions";
import { webxrPose7 } from "./frame-maths";
import type { PoseLike } from "./frame-maths";

/** An XR pose (reference space, WebXR axes) in RCS axes; null if unusable. */
export function xrPoseRcs(pose: PoseLike | null): Pose7 | null {
  if (pose === null) return null;
  const p7 = webxrPose7(pose);
  return p7 === null ? null : poseWebxrToRcs(p7);
}

/** The frame relative to the grip at the moment of grabbing: kept constant while the marker is held. */
export function grabOffset(gripRcs: Pose7, frameRcs: Pose7): Pose7 {
  return poseRelative(gripRcs, frameRcs);
}

/** Rotation by `yaw` (rad) about RCS z (up). */
export function yawPose(x: number, y: number, z: number, yaw: number): Pose7 {
  return [x, y, z, 0, 0, Math.sin(yaw / 2), Math.cos(yaw / 2)];
}

/** Heading of a pose: the angle of its x axis about z (up), from its y axis if x points straight up or down. */
export function heading(pose: Pose7): number {
  const q = pose.slice(3);
  const x = quatRotate(q, [1, 0, 0]);
  if (Math.hypot(x[0], x[1]) > 1e-6) return Math.atan2(x[1], x[0]);
  const y = quatRotate(q, [0, 1, 0]);
  // y axis of a pure yaw rotation by h: (-sin h, cos h)
  return Math.atan2(-y[0], y[1]);
}

/**
 * The pose with its z axis turned to gravity up (the reference space's up, RCS +z), keeping position and
 * heading: "keep level".
 */
export function levelPose(pose: Pose7): Pose7 {
  return yawPose(pose[0], pose[1], pose[2], heading(pose));
}

/** Where the frame is while held: grip times the grab offset, levelled if `keepLevel`. */
export function heldFramePose(gripRcs: Pose7, offset: Pose7, keepLevel: boolean): Pose7 {
  const pose = poseCompose(gripRcs, offset);
  return keepLevel ? levelPose(pose) : pose;
}
