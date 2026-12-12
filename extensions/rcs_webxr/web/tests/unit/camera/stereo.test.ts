import { describe, expect, it } from "vitest";

import { CONVERGENCE, EYE_LAYER, clampConvergence, convergenceText, eyeCrop, pictureUv, writePlaneUvs } from "../../../src/camera/stereo";

describe("stereo pictures", () => {
  it("maps each eye to its half of the side-by-side picture", () => {
    expect(pictureUv("mono")).toEqual({ u0: 0, u1: 1, v0: 0, v1: 1 });
    expect(pictureUv("left")).toEqual({ u0: 0, u1: 0.5, v0: 0, v1: 1 });
    expect(pictureUv("right")).toEqual({ u0: 0.5, u1: 1, v0: 0, v1: 1 });
  });

  it("uses the layers three.js enables for the left and right eye", () => {
    expect(EYE_LAYER).toEqual({ left: 1, right: 2 });
  });

  it("writes plane texture coordinates top left, top right, bottom left, bottom right", () => {
    const uv = new Float32Array([0, 1, 1, 1, 0, 0, 1, 0]);
    expect(writePlaneUvs(uv, pictureUv("mono"))).toBe(false);
    expect(writePlaneUvs(uv, pictureUv("right"))).toBe(true);
    expect([...uv]).toEqual([0.5, 1, 1, 1, 0.5, 0, 1, 0]);
    expect(() => writePlaneUvs(new Float32Array(6), pictureUv("left"))).toThrow(RangeError);
  });

  it("clamps convergence to whole steps within +-10 %", () => {
    expect(clampConvergence(12.4)).toBe(12);
    expect(clampConvergence(-500)).toBe(-CONVERGENCE.max);
    expect(clampConvergence(500)).toBe(CONVERGENCE.max);
    expect(clampConvergence(Number.NaN)).toBe(0);
    expect(Object.is(clampConvergence(-0.2), 0)).toBe(true);
    expect([0, 15, -3, 100].map(convergenceText)).toEqual(["0 %", "+1.5 %", "-0.3 %", "+10.0 %"]);
  });

  it("shifts the eyes' images apart by cropping, without stretching", () => {
    // +5 %: the left eye shows [0.05, 1] of its image, the right eye [0, 0.95], both the middle 95 % in height
    const left = eyeCrop("left", 50);
    const right = eyeCrop("right", 50);
    expect(left.u0).toBeCloseTo(0.05);
    expect(left.u1).toBeCloseTo(1);
    expect(right.u0).toBeCloseTo(0);
    expect(right.u1).toBeCloseTo(0.95);
    for (const c of [left, right]) {
      expect(c.v0).toBeCloseTo(0.025);
      expect(c.v1).toBeCloseTo(0.975);
      // the crop keeps the aspect ratio: as much narrower as it is lower
      expect(c.u1 - c.u0).toBeCloseTo(c.v1 - c.v0);
    }
    // negative values the other way round
    expect(eyeCrop("left", -50).u0).toBeCloseTo(0);
    expect(eyeCrop("right", -50).u0).toBeCloseTo(0.05);
    expect(eyeCrop("left", 0)).toEqual({ u0: 0, u1: 1, v0: 0, v1: 1 });
  });

  it("moves a feature by half the disparity in each eye", () => {
    // where image column u appears in the window (0 left edge, 1 right edge) for one eye
    const shown = (eye: "left" | "right", c: number, u: number): number => {
      const crop = eyeCrop(eye, c);
      return (u - crop.u0) / (crop.u1 - crop.u0);
    };
    const c = 40;
    const d = c / 1000;
    // the left image's content moves left, the right image's right: the disparity grows by d of the shown width
    expect(shown("right", c, 0.5) - shown("left", c, 0.5)).toBeCloseTo(d / (1 - d));
    expect(shown("left", 0, 0.5)).toBeCloseTo(0.5);
  });

  it("maps the crops into the eye's half of the texture", () => {
    const left = pictureUv("left", 100);
    expect(left.u0).toBeCloseTo(0.05);
    expect(left.u1).toBeCloseTo(0.5);
    const right = pictureUv("right", 100);
    expect(right.u0).toBeCloseTo(0.5);
    expect(right.u1).toBeCloseTo(0.95);
    expect(pictureUv("mono", 100)).toEqual({ u0: 0, u1: 1, v0: 0, v1: 1 });
  });
});
