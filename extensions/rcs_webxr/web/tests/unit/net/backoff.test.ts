import { describe, expect, it } from "vitest";

import { backoffDelay } from "../../../src/net/backoff";
import { headsetSeconds } from "../../../src/net/clock";

describe("backoffDelay", () => {
  it("starts at 1 s, doubles and stops at 10 s", () => {
    expect([0, 1, 2, 3, 4, 5, 100, 5000].map((a) => backoffDelay(a))).toEqual([1, 2, 4, 8, 10, 10, 10, 10]);
  });

  it("accepts other bounds", () => {
    expect(backoffDelay(2, { initial: 0.5, max: 1.5 })).toBe(1.5);
    expect(backoffDelay(1, { initial: 0.5, max: 1.5 })).toBe(1);
  });

  it("rejects invalid attempts", () => {
    expect(() => backoffDelay(-1)).toThrow(RangeError);
    expect(() => backoffDelay(0.5)).toThrow(RangeError);
  });
});

describe("headsetSeconds", () => {
  it("adds the time origin and converts to seconds", () => {
    expect(headsetSeconds(1_765_540_800_000, 12.5)).toBeCloseTo(1_765_540_800.0125, 6);
  });
});
