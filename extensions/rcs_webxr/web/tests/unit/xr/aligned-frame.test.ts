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
    expect(r.aligned).toEqual([{ method: "manual", pose: [2, 1, 0, 0, 0, 0, 1], persistent: false, final: true }]);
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

  it("applies the offset on top of the placed frame and reports offset alignments", () => {
    const frame = new AlignedRobotFrame();
    frame.place([1, 0, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2]);
    const r = recorder(frame);
    const offsets: unknown[] = [];
    frame.onOffset((o) => offsets.push(o));
    frame.stepOffset("x", 1);
    frame.stepOffset("x", 1);
    // 2 mm along the placed frame's x axis, which is the reference space's y axis
    expect(frame.pose[0]).toBeCloseTo(1, 12);
    expect(frame.pose[1]).toBeCloseTo(0.002, 12);
    frame.placed.forEach((v, i) => {
      expect(v).toBeCloseTo([1, 0, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2][i] as number, 12);
    });
    expect(frame.offset.x).toBe(2);
    frame.offsetDone();
    expect(r.aligned.map((e) => [e.method, e.final])).toEqual([
      ["offset", false],
      ["offset", false],
      ["offset", true],
    ]);
    expect(offsets).toHaveLength(2);
    // a step that changes nothing (clamped) reports nothing
    frame.stepOffset("x", 0);
    expect(r.aligned).toHaveLength(3);
    frame.resetOffset();
    expect(frame.pose).toEqual(frame.placed);
    expect(r.aligned.at(-1)).toMatchObject({ method: "offset", final: true });
    frame.resetOffset();
    expect(r.aligned).toHaveLength(4);
  });

  it("folds the offset into a grabbed frame so it does not jump", () => {
    const frame = new AlignedRobotFrame();
    frame.stepOffset("z", 100);
    const shown = frame.pose;
    frame.moveTo(shown);
    expect(frame.pose).toEqual(shown);
    expect(frame.offset.z).toBe(0);
    frame.sessionEnded();
    expect(frame.offset.z).toBe(0);
  });
});
