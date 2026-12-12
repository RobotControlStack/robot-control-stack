import { describe, expect, it } from "vitest";

import { FrameWatch } from "../../../src/camera/frame-watch";

describe("FrameWatch", () => {
  it("reports a new frame when the frame callback fired", () => {
    const w = new FrameWatch();
    expect(w.update(0, 0, null, 0, 0)).toBe(false);
    expect(w.update(0.1, 1, null, 640, 480)).toBe(true);
    expect(w.update(0.11, 1, null, 640, 480)).toBe(false);
    expect(w.update(0.2, 3, null, 640, 480)).toBe(true);
    expect(w.frames).toBe(2);
    expect(w.lastFrameAt).toBe(0.2);
    expect(w.size).toEqual({ width: 640, height: 480 });
  });

  it("tells when frame callbacks stall", () => {
    const w = new FrameWatch();
    expect(w.callbacksStalled(0)).toBe(true);
    w.update(1, 1, null, 2, 2);
    expect(w.callbacksStalled(1.2)).toBe(false);
    expect(w.callbacksStalled(1.3)).toBe(true);
    // frames from the decoded counter do not count as callbacks
    w.update(2, 1, 4, 2, 2);
    expect(w.callbacksStalled(2)).toBe(true);
  });

  it("falls back to the decoded-frame counter", () => {
    const w = new FrameWatch();
    expect(w.update(0, 0, 5, 2, 2)).toBe(true);
    expect(w.update(1, 0, 5, 2, 2)).toBe(false);
    // the counter is not read every poll: a missing reading is no frame
    expect(w.update(1.5, 0, null, 2, 2)).toBe(false);
    expect(w.update(2, 0, 6, 2, 2)).toBe(true);
  });

  it("counts every poll with a picture when there is no counter at all", () => {
    const w = new FrameWatch();
    expect(w.update(0, null, null, 2, 2)).toBe(true);
    expect(w.update(1, null, null, 2, 2)).toBe(true);
    w.reset();
    expect(w.frames).toBe(0);
    expect(w.lastFrameAt).toBeNull();
    expect(w.size).toEqual({ width: 0, height: 0 });
  });
});
