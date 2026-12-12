import { describe, expect, it } from "vitest";

import { DISTANCE_PER_EXTENT, forwardVector, frameScene } from "../../../src/scene/framing";

describe("frameScene", () => {
  it("places the camera like MuJoCo's default free camera", () => {
    const f = frameScene([1, 2, 0.5], 2);
    expect(f.target).toEqual([1, 2, 0.5]);
    const d = DISTANCE_PER_EXTENT * 2;
    // azimuth 90, elevation -45: looking along +y and down, from -y and above
    expect(f.eye[0]).toBeCloseTo(1, 9);
    expect(f.eye[1]).toBeCloseTo(2 - d * Math.SQRT1_2, 9);
    expect(f.eye[2]).toBeCloseTo(0.5 + d * Math.SQRT1_2, 9);
    expect(Math.hypot(f.eye[0] - 1, f.eye[1] - 2, f.eye[2] - 0.5)).toBeCloseTo(d, 9);
    expect(f.near).toBeCloseTo(0.002, 9);
    expect(f.far).toBe(100);
  });

  it("scales clip planes with large models and survives a bad extent", () => {
    expect(frameScene([0, 0, 0], 10).far).toBe(500);
    expect(frameScene([0, 0, 0], 0.0001).near).toBe(0.001);
    expect(frameScene([0, 0, 0], Number.NaN).eye[2]).toBeCloseTo(DISTANCE_PER_EXTENT * Math.SQRT1_2, 9);
  });

  it("computes MuJoCo's forward vectors", () => {
    const f = forwardVector(0, 0);
    expect(f[0]).toBeCloseTo(1, 9);
    expect(f[2]).toBeCloseTo(0, 9);
    expect(forwardVector(0, -90)[2]).toBeCloseTo(-1, 9);
  });
});
