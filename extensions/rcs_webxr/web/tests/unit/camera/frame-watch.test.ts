import { describe, expect, it } from "vitest";

import { FrameWatch } from "../../../src/camera/frame-watch";

describe("FrameWatch", () => {
  it("reports a new frame when the frame callback fired", () => {
    const w = new FrameWatch();
    expect(w.update(0, { callbacks: 0, decoded: null, width: 0, height: 0 })).toBe(false);
    expect(w.update(0.1, { callbacks: 1, decoded: null, width: 640, height: 480 })).toBe(true);
    expect(w.update(0.11, { callbacks: 1, decoded: null, width: 640, height: 480 })).toBe(false);
    expect(w.update(0.2, { callbacks: 3, decoded: null, width: 640, height: 480 })).toBe(true);
    expect(w.frames).toBe(2);
    expect(w.lastFrameAt).toBe(0.2);
    expect(w.size).toEqual({ width: 640, height: 480 });
  });

  it("falls back to the decoded-frame counter", () => {
    const w = new FrameWatch();
    expect(w.update(0, { callbacks: 0, decoded: 5, width: 2, height: 2 })).toBe(true);
    expect(w.update(1, { callbacks: 0, decoded: 5, width: 2, height: 2 })).toBe(false);
    // the counter is not read every poll: a missing reading is no frame
    expect(w.update(1.5, { callbacks: 0, decoded: null, width: 2, height: 2 })).toBe(false);
    expect(w.update(2, { callbacks: 0, decoded: 6, width: 2, height: 2 })).toBe(true);
  });

  it("counts every poll with a picture when there is no counter at all", () => {
    const w = new FrameWatch();
    expect(w.update(0, { callbacks: null, decoded: null, width: 2, height: 2 })).toBe(true);
    expect(w.update(1, { callbacks: null, decoded: null, width: 2, height: 2 })).toBe(true);
    w.reset();
    expect(w.frames).toBe(0);
    expect(w.lastFrameAt).toBeNull();
    expect(w.size).toEqual({ width: 0, height: 0 });
  });
});
