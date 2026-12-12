import { describe, expect, it } from "vitest";

import { poseCompose, quatRotate } from "../../../src/protocol/conventions";
import type { Pose7 } from "../../../src/protocol/conventions";
import {
  MAX_OFFSET_MM,
  ZERO_OFFSET,
  applyOffset,
  isZeroOffset,
  offsetPose,
  offsetText,
  parseOffset,
  sameOffset,
  stepOffset,
  wrapDegrees,
} from "../../../src/xr/offset";

function close(actual: readonly number[], expected: readonly number[], digits = 12): void {
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, digits);
  });
}

describe("frame offset", () => {
  it("steps in whole millimetres and degrees, clamps translations and wraps rotations", () => {
    let o = stepOffset(ZERO_OFFSET, "x", 1);
    o = stepOffset(o, "x", 10);
    o = stepOffset(o, "rz", -1);
    expect(o).toEqual({ x: 11, y: 0, z: 0, rx: 0, ry: 0, rz: -1 });
    expect(stepOffset(ZERO_OFFSET, "y", 0.6).y).toBe(1);
    expect(stepOffset({ ...ZERO_OFFSET, z: MAX_OFFSET_MM - 5 }, "z", 10).z).toBe(MAX_OFFSET_MM);
    expect(stepOffset({ ...ZERO_OFFSET, z: -MAX_OFFSET_MM }, "z", -1).z).toBe(-MAX_OFFSET_MM);
    expect(stepOffset({ ...ZERO_OFFSET, rx: 175 }, "rx", 10).rx).toBe(-175);
    expect(stepOffset({ ...ZERO_OFFSET, rx: 179 }, "rx", 1).rx).toBe(180);
    expect(stepOffset({ ...ZERO_OFFSET, rx: -179 }, "rx", -1).rx).toBe(180);
    expect(Object.is(stepOffset({ ...ZERO_OFFSET, x: 1 }, "x", -1).x, 0)).toBe(true);
    expect(wrapDegrees(540)).toBe(180);
    expect(wrapDegrees(-190)).toBe(170);
  });

  it("compares and checks for zero", () => {
    expect(isZeroOffset(ZERO_OFFSET)).toBe(true);
    expect(isZeroOffset({ ...ZERO_OFFSET, ry: 1 })).toBe(false);
    expect(sameOffset(ZERO_OFFSET, { ...ZERO_OFFSET })).toBe(true);
    expect(sameOffset(ZERO_OFFSET, { ...ZERO_OFFSET, z: 1 })).toBe(false);
  });

  it("translates along the placed frame's axes, in metres", () => {
    // placed frame turned 90 degrees about z: its x axis is the reference space's y axis
    const placed: Pose7 = [1, 2, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2];
    const frame = applyOffset(placed, { ...ZERO_OFFSET, x: 1 });
    close(frame, [1, 2.001, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2]);
    expect(applyOffset(placed, ZERO_OFFSET)).toBe(placed);
  });

  it("rotates about the translated origin as intrinsic x, then y, then z", () => {
    const o = { x: 0, y: 0, z: 10, rx: 90, ry: 90, rz: 0 };
    const p = offsetPose(o);
    close(p.slice(0, 3), [0, 0, 0.01]);
    // intrinsic X then Y': Rx(90) * Ry(90); the offset frame's x axis = Rx(90) Ry(90) e_x
    const x = quatRotate(p.slice(3), [1, 0, 0]);
    // Ry(90) e_x = -e_z; Rx(90) (-e_z) = e_y
    close(x, [0, 1, 0]);
    // compare with composing the single-axis rotations by hand
    const s = Math.SQRT1_2;
    const expected = poseCompose([0, 0, 0.01, s, 0, 0, s], [0, 0, 0, 0, s, 0, s]);
    close(p, expected);
    const oneDeg = offsetPose({ ...ZERO_OFFSET, rz: 1 });
    expect((2 * Math.atan2(oneDeg[5], oneDeg[6]) * 180) / Math.PI).toBeCloseTo(1, 12);
  });

  it("formats readouts", () => {
    expect(offsetText("x", 12)).toBe("+12 mm");
    expect(offsetText("y", -3)).toBe("-3 mm");
    expect(offsetText("z", 0)).toBe("0 mm");
    expect(offsetText("rx", 5)).toBe("+5°");
  });

  it("parses stored offsets strictly", () => {
    expect(parseOffset({ x: 1, y: -2, z: 3, rx: 180, ry: -179, rz: 0 })).toEqual({ x: 1, y: -2, z: 3, rx: 180, ry: -179, rz: 0 });
    expect(parseOffset(null)).toBeNull();
    expect(parseOffset("x")).toBeNull();
    expect(parseOffset({ x: 1, y: 2, z: 3, rx: 0, ry: 0 })).toBeNull();
    expect(parseOffset({ x: 1.5, y: 2, z: 3, rx: 0, ry: 0, rz: 0 })).toBeNull();
    expect(parseOffset({ x: MAX_OFFSET_MM + 1, y: 2, z: 3, rx: 0, ry: 0, rz: 0 })).toBeNull();
    expect(parseOffset({ x: 0, y: 0, z: 0, rx: 181, ry: 0, rz: 0 })).toBeNull();
    expect(parseOffset({ x: 0, y: 0, z: 0, rx: -180, ry: 0, rz: 0 })).toBeNull();
  });
});
