import { describe, expect, it } from "vitest";

import { quatRotate } from "../../../src/protocol/conventions";
import type { Pose7, Vec3 } from "../../../src/protocol/conventions";
import { RCS_TO_WEBXR_QUAT, robotFrameTransform } from "../../../src/xr/frame-maths";

function close(actual: readonly number[], expected: readonly number[]): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, 9);
  });
}

/** World point (WebXR axes) of the point p given in RCS axes relative to the robot-frame node. */
function world(frame: Pose7, p: Vec3): Vec3 {
  const t = robotFrameTransform(frame);
  const r = quatRotate(t.quaternion, p);
  return [r[0] + t.position[0], r[1] + t.position[1], r[2] + t.position[2]];
}

describe("robot frame node transform", () => {
  it("maps RCS axes to WebXR axes: x forward to -z, y left to -x, z up to +y", () => {
    close(quatRotate(RCS_TO_WEBXR_QUAT, [1, 0, 0]), [0, 0, -1]);
    close(quatRotate(RCS_TO_WEBXR_QUAT, [0, 1, 0]), [-1, 0, 0]);
    close(quatRotate(RCS_TO_WEBXR_QUAT, [0, 0, 1]), [0, 1, 0]);
  });

  it("places the identity frame at the reference-space origin", () => {
    const identity: Pose7 = [0, 0, 0, 0, 0, 0, 1];
    close(world(identity, [0, 0, 0]), [0, 0, 0]);
    close(world(identity, [0.15, 0, 0]), [0, 0, -0.15]);
  });

  it("applies a translated and rotated frame", () => {
    // frame 1 m forward, 0.5 m left, 0.8 m up (RCS), turned 90 degrees about z (x now points left)
    const s = Math.SQRT1_2;
    const frame: Pose7 = [1, 0.5, 0.8, 0, 0, s, s];
    // origin: RCS (1, 0.5, 0.8) is WebXR (-0.5, 0.8, -1)
    close(world(frame, [0, 0, 0]), [-0.5, 0.8, -1]);
    // the frame's x axis points along RCS +y, i.e. WebXR -x
    close(world(frame, [1, 0, 0]), [-1.5, 0.8, -1]);
    // its z axis is still up
    close(world(frame, [0, 0, 1]), [-0.5, 1.8, -1]);
  });
});
