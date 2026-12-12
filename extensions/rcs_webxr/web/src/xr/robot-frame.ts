// The aligned robot frame (protocol/README.md section 8.4): the pose of the robot frame in the XR reference
// space, in RCS axes (`frame_rcs` of conventions.ts). Everything that expresses poses in the robot frame or
// draws relative to it reads `pose` from one RobotFrame.
//
// For now the frame is a settable pose (identity by default). Alignment adds an implementation backed by a
// WebXR anchor: it re-derives `pose` from the anchor's space in `update()`, which the XR layer calls once
// per frame before anything reads the pose.

import { quatNormalize } from "../protocol/conventions";
import type { Pose7 } from "../protocol/conventions";
import { Emitter } from "../util/emitter";

export const IDENTITY_POSE: Pose7 = [0, 0, 0, 0, 0, 0, 1];

export interface RobotFrame {
  /** pose of the robot frame relative to the XR reference space, RCS axes: [x, y, z, qx, qy, qz, qw] */
  readonly pose: Pose7;
  /** Called once per XR frame, before `pose` is read for that frame. */
  update(frame: XRFrame, referenceSpace: XRReferenceSpace): void;
  /** Registers a listener for changes of `pose`; returns a function that removes it. */
  onChange(listener: (pose: Pose7) => void): () => void;
}

/** Normalizes the quaternion of `pose`; throws RangeError for non-finite values or a zero quaternion. */
export function checkedPose(pose: ArrayLike<number>): Pose7 {
  if (pose.length !== 7) throw new RangeError(`pose must have 7 elements, got ${String(pose.length)}`);
  const values = Array.from(pose);
  if (!values.every(Number.isFinite)) throw new RangeError(`pose must be finite, got [${values.join(", ")}]`);
  const q = quatNormalize(values.slice(3));
  return [values[0] as number, values[1] as number, values[2] as number, q[0], q[1], q[2], q[3]];
}

/** A robot frame that stays where it is set. */
export class StaticRobotFrame implements RobotFrame {
  readonly #events = new Emitter<{ change: Pose7 }>();
  #pose: Pose7;

  constructor(pose: ArrayLike<number> = IDENTITY_POSE) {
    this.#pose = checkedPose(pose);
  }

  get pose(): Pose7 {
    return this.#pose;
  }

  setPose(pose: ArrayLike<number>): void {
    this.#pose = checkedPose(pose);
    this.#events.emit("change", this.#pose);
  }

  update(): void {
    // a static frame does not depend on the XR frame
  }

  onChange(listener: (pose: Pose7) => void): () => void {
    return this.#events.on("change", listener);
  }
}
