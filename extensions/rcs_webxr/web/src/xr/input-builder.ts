// Builds the `input` message of one XR frame (protocol/README.md section 8.1) from a frame sample, the
// mapped gamepads and the robot frame. Pure; the controller decides when to send.

import type { HandState, Input } from "../protocol/codec";
import type { Pose7 } from "../protocol/conventions";
import { IDENTITY_POSE_DATA, handPose, headPose } from "./frame-maths";
import type { PoseData } from "./frame-maths";
import type { ControlsState, HandControls } from "./gamepad";
import type { FrameSample } from "./sample";

export interface BuildOptions {
  /** pose of the robot frame in the reference space, RCS axes */
  readonly frameRcs: Pose7;
  /** force both index triggers to 0 (menu open or tracking reset pending) */
  readonly holdTriggers: boolean;
  /** headset clock, s */
  readonly timestamp: number;
}

export class InputBuilder {
  #seq = 0;
  #last: { left: PoseData; right: PoseData; head: PoseData } = {
    left: IDENTITY_POSE_DATA,
    right: IDENTITY_POSE_DATA,
    head: IDENTITY_POSE_DATA,
  };

  /** `seq` of the next message. */
  get seq(): number {
    return this.#seq;
  }

  /** Starts counting at 0 again (a new connection). */
  resetSeq(): void {
    this.#seq = 0;
  }

  /** Marks the message built last as sent: the next one gets the next `seq`. */
  advance(): void {
    this.#seq += 1;
  }

  build(sample: FrameSample, controls: ControlsState, options: BuildOptions): Input {
    const hand = (name: "left" | "right", c: HandControls): HandState => {
      const p = handPose(options.frameRcs, sample[name].grip, this.#last[name]);
      this.#last[name] = p.pose;
      return {
        pos: p.pose.pos,
        rot: p.pose.rot,
        vel: p.vel,
        ang_vel: p.angVel,
        index_trigger: options.holdTriggers ? 0 : c.index_trigger,
        hand_trigger: c.hand_trigger,
        tracked: p.tracked,
        thumbstick: c.thumbstick,
      };
    };
    const left = hand("left", controls.left);
    const right = hand("right", controls.right);
    this.#last.head = headPose(options.frameRcs, sample.viewer, this.#last.head);
    return {
      type: "input",
      left,
      right,
      buttons: controls.buttons,
      head: this.#last.head,
      timestamp: options.timestamp,
      seq: this.#seq,
    };
  }
}
