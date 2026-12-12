import { describe, expect, it } from "vitest";

import { AlignedRobotFrame } from "../../../src/xr/aligned-frame";
import type { AlignmentEvent, FrameStatus } from "../../../src/xr/aligned-frame";
import { IDENTITY_POSE } from "../../../src/xr/robot-frame";

function recorder(frame: AlignedRobotFrame) {
  const poses: number[][] = [];
  const aligned: AlignmentEvent[] = [];
  const statuses: FrameStatus[] = [];
  frame.onChange((p) => poses.push([...p]));
  frame.onAligned((e) => aligned.push(e));
  frame.onStatus((s) => statuses.push(s));
  return { poses, aligned, statuses };
}

describe("AlignedRobotFrame", () => {
  it("starts at the default frame", () => {
    const frame = new AlignedRobotFrame();
    expect(frame.pose).toEqual(IDENTITY_POSE);
    expect(frame.status).toEqual({ source: "default", persistent: false, warning: null });
    frame.update();
    expect(frame.pose).toEqual(IDENTITY_POSE);
  });

  it("moves while held without alignment events, and reports the placement", () => {
    const frame = new AlignedRobotFrame();
    const r = recorder(frame);
    frame.moveTo([1, 0, 0, 0, 0, 0, 1]);
    frame.moveTo([1, 0, 0, 0, 0, 0, 1]);
    frame.moveTo([2, 0, 0, 0, 0, 0, 2]);
    expect(r.poses).toEqual([
      [1, 0, 0, 0, 0, 0, 1],
      [2, 0, 0, 0, 0, 0, 1],
    ]);
    expect(r.aligned).toEqual([]);
    frame.place([2, 1, 0, 0, 0, 0, 1]);
    expect(r.aligned).toEqual([{ method: "manual", pose: [2, 1, 0, 0, 0, 0, 1], persistent: false }]);
    expect(frame.status.source).toBe("manual");
    expect(r.statuses).toHaveLength(1);
    expect(() => {
      frame.place([Number.NaN, 0, 0, 0, 0, 0, 1]);
    }).toThrow(RangeError);
  });

  it("returns to the default frame when the session ends", () => {
    const frame = new AlignedRobotFrame();
    frame.place([2, 1, 0, 0, 0, 0, 1]);
    const r = recorder(frame);
    frame.sessionEnded();
    expect(frame.pose).toEqual(IDENTITY_POSE);
    expect(frame.status.source).toBe("default");
    expect(r.poses).toEqual([[...IDENTITY_POSE]]);
  });
});
