import { describe, expect, it } from "vitest";

import { EYE_LAYER, pictureUv, writePlaneUvs } from "../../../src/camera/stereo";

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
});
