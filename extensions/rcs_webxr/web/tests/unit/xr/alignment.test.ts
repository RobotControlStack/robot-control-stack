import { describe, expect, it } from "vitest";

import { poseCompose, quatRotate } from "../../../src/protocol/conventions";
import type { Pose7 } from "../../../src/protocol/conventions";
import { grabOffset, heading, heldFramePose, levelPose, xrPoseRcs, yawPose } from "../../../src/xr/alignment";
import { xrPose } from "./sources";

const S = Math.SQRT1_2;

function close(actual: readonly number[], expected: readonly number[], digits = 9): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, digits);
  });
}

/** Quaternions q and -q are the same rotation. */
function closeQuat(actual: readonly number[], expected: readonly number[]): void {
  const dot = actual.reduce((s, v, i) => s + v * (expected[i] as number), 0);
  close(actual, dot < 0 ? expected.map((v) => -v) : expected);
}

describe("alignment maths", () => {
  it("converts XR poses to RCS axes and rejects unusable ones", () => {
    close(xrPoseRcs(xrPose({ position: [1, 2, 3] })) ?? [], [-3, -1, 2, 0, 0, 0, 1]);
    // a turn about WebXR +y is a turn about RCS +z
    close(xrPoseRcs(xrPose({ position: [0, 0, 0], orientation: [0, S, 0, S] })) ?? [], [0, 0, 0, 0, 0, S, S]);
    expect(xrPoseRcs(null)).toBeNull();
    expect(xrPoseRcs(xrPose({ position: [Number.NaN, 0, 0] }))).toBeNull();
  });

  it("keeps the frame where it was relative to the grip", () => {
    const grip: Pose7 = [0.3, -0.2, 1.1, 0.1, 0.2, 0.3, Math.sqrt(1 - 0.14)];
    const frame: Pose7 = [1, 0.5, 0, 0, 0, Math.sin(0.4), Math.cos(0.4)];
    const offset = grabOffset(grip, frame);
    // without moving the grip the frame stays put
    const held = heldFramePose(grip, offset, false);
    close(held.slice(0, 3), frame.slice(0, 3));
    closeQuat(held.slice(3), frame.slice(3));
    // moving the grip by a rigid motion moves the frame by the same motion
    const motion: Pose7 = [0.1, 0.2, -0.05, 0, 0, Math.sin(0.25), Math.cos(0.25)];
    const moved = heldFramePose(poseCompose(motion, grip), offset, false);
    const expected = poseCompose(motion, frame);
    close(moved.slice(0, 3), expected.slice(0, 3));
    closeQuat(moved.slice(3), expected.slice(3));
  });

  it("levels a pose: z up, same position and heading", () => {
    // heading 30 degrees, then tilted 20 degrees about its own x axis
    const yaw = yawPose(1, 2, 3, Math.PI / 6);
    const tilted = poseCompose(yaw, [0, 0, 0, Math.sin(0.175), 0, 0, Math.cos(0.175)]);
    expect(heading(tilted)).toBeCloseTo(Math.PI / 6, 9);
    const level = levelPose(tilted);
    close(level, yaw);
    close(quatRotate(level.slice(3), [0, 0, 1]), [0, 0, 1]);
    // keep level while held
    const held = heldFramePose(tilted, [0, 0, 0, 0, 0, 0, 1], true);
    close(held, yaw);
  });

  it("takes the heading from the y axis when x points straight up", () => {
    // pitched -90 degrees about y: x points up; then the heading comes from y
    const up: Pose7 = [0, 0, 0, 0, -S, 0, S];
    expect(quatRotate(up.slice(3), [1, 0, 0])[2]).toBeCloseTo(1, 9);
    expect(heading(up)).toBeCloseTo(0, 9);
    const turned = poseCompose(yawPose(0, 0, 0, 1), up);
    expect(heading(turned)).toBeCloseTo(1, 9);
  });
});
