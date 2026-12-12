import { describe, expect, it, vi } from "vitest";

import { IDENTITY_POSE, StaticRobotFrame, checkedPose } from "../../../src/xr/robot-frame";

describe("StaticRobotFrame", () => {
  it("is the identity by default", () => {
    expect(new StaticRobotFrame().pose).toEqual(IDENTITY_POSE);
  });

  it("can be set, normalizes the quaternion and notifies listeners", () => {
    const frame = new StaticRobotFrame();
    const listener = vi.fn();
    const off = frame.onChange(listener);
    frame.setPose([1, 2, 3, 0, 0, 2, 0]);
    expect(frame.pose).toEqual([1, 2, 3, 0, 0, 1, 0]);
    expect(listener).toHaveBeenCalledWith([1, 2, 3, 0, 0, 1, 0]);
    off();
    frame.setPose(IDENTITY_POSE);
    expect(listener).toHaveBeenCalledTimes(1);
    frame.update();
    expect(frame.pose).toEqual(IDENTITY_POSE);
  });

  it("rejects invalid poses", () => {
    expect(() => checkedPose([0, 0, 0, 0, 0, 0])).toThrow(RangeError);
    expect(() => checkedPose([0, NaN, 0, 0, 0, 0, 1])).toThrow(RangeError);
    expect(() => checkedPose([0, 0, 0, 0, 0, 0, 0])).toThrow(RangeError);
    expect(() => new StaticRobotFrame([0, 0, 0, 0, 0, 0, Infinity])).toThrow(RangeError);
  });
});
