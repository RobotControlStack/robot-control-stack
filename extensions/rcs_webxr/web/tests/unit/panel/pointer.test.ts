import { describe, expect, it } from "vitest";

import { button } from "../../../src/panel/layout";
import type { PanelItem } from "../../../src/panel/layout";
import { PointerTracker, REPEAT_DELAY, REPEAT_INTERVAL, Trigger } from "../../../src/panel/pointer";

const A = button("a", "A");
const B = button("b", "B");
const STEP: PanelItem = { id: "s", kind: "button", text: "+1", repeat: true };

describe("Trigger", () => {
  it("has hysteresis between press and release", () => {
    const t = new Trigger();
    expect(t.update(0.5)).toBeNull();
    expect(t.update(0.6)).toBe("down");
    expect(t.held).toBe(true);
    expect(t.update(0.45)).toBeNull();
    expect(t.update(1)).toBeNull();
    expect(t.update(0.4)).toBe("up");
    expect(t.held).toBe(false);
    t.update(1);
    t.reset();
    expect(t.held).toBe(false);
  });
});

describe("PointerTracker", () => {
  it("clicks an ordinary button on release over the same button", () => {
    const p = new PointerTracker();
    expect(p.update(A, 0, 0).events).toEqual([]);
    expect(p.hover).toBe("a");
    const down = p.update(A, 1, 0.1);
    expect(down).toEqual({ events: [], edge: "down" });
    expect(p.pressed).toBe("a");
    expect(p.update(A, 1, 0.2).events).toEqual([]);
    expect(p.update(A, 0, 0.3)).toEqual({ events: [{ type: "click", id: "a" }], edge: "up" });
    expect(p.pressed).toBeNull();
  });

  it("does not click when the ray slid to another item or off the panel", () => {
    const p = new PointerTracker();
    p.update(A, 1, 0);
    expect(p.update(B, 0, 0.1).events).toEqual([]);
    p.update(A, 1, 0.2);
    expect(p.update(null, 0, 0.3).events).toEqual([]);
  });

  it("marks a pull that started away from every item", () => {
    const p = new PointerTracker();
    p.update(null, 1, 0);
    expect(p.pressedOutside).toBe(true);
    // moving onto a button while held does not press it
    expect(p.update(A, 1, 0.1).events).toEqual([]);
    expect(p.update(A, 0, 0.2).events).toEqual([]);
    expect(p.pressedOutside).toBe(false);
  });

  it("presses a repeating button at once, repeats after the delay and reports the release", () => {
    const p = new PointerTracker();
    expect(p.update(STEP, 1, 10).events).toEqual([{ type: "press", id: "s" }]);
    expect(p.update(STEP, 1, 10 + REPEAT_DELAY - 0.01).events).toEqual([]);
    expect(p.update(STEP, 1, 10 + REPEAT_DELAY).events).toEqual([{ type: "repeat", id: "s" }]);
    expect(p.update(STEP, 1, 10 + REPEAT_DELAY + REPEAT_INTERVAL / 2).events).toEqual([]);
    expect(p.update(STEP, 1, 10 + REPEAT_DELAY + REPEAT_INTERVAL).events).toEqual([{ type: "repeat", id: "s" }]);
    // a long frame gap yields one repeat, not a burst
    expect(p.update(STEP, 1, 20).events).toEqual([{ type: "repeat", id: "s" }]);
    expect(p.update(STEP, 1, 20.01).events).toEqual([]);
    expect(p.update(STEP, 0, 20.02).events).toEqual([{ type: "release", id: "s" }]);
  });

  it("releases a repeating button when the ray leaves it", () => {
    const p = new PointerTracker();
    p.update(STEP, 1, 0);
    expect(p.update(A, 1, 0.1).events).toEqual([{ type: "release", id: "s" }]);
    expect(p.pressed).toBeNull();
    expect(p.update(A, 0, 0.2).events).toEqual([]);
  });

  it("cancels: forgets hover and press, reports a held repeating button and keeps the pull consumed", () => {
    const p = new PointerTracker();
    p.update(STEP, 1, 0);
    expect(p.cancel()).toEqual([{ type: "release", id: "s" }]);
    expect(p.hover).toBeNull();
    expect(p.pressed).toBeNull();
    expect(p.pressedOutside).toBe(true);
    expect(p.update(A, 1, 0.1).events).toEqual([]);
    expect(p.update(A, 0, 0.2).events).toEqual([]);

    const q = new PointerTracker();
    q.update(A, 1, 0);
    expect(q.cancel()).toEqual([]);
    expect(new PointerTracker().cancel()).toEqual([]);
  });
});
