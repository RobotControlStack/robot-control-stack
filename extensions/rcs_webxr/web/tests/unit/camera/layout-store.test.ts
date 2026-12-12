import { describe, expect, it } from "vitest";

import { DEFAULT_LAYOUT, LayoutStore, MAX_STORED, layoutKey, parseLayout, parsePose } from "../../../src/camera/layout-store";
import { MemoryStore } from "../xr/anchors-fake";

const POSE = { pos: [0.5, 0.1, 0.9] as const, rot: [0, 0, 0, 1] as const };

describe("LayoutStore", () => {
  it("stores layouts per server and window name and restores them", () => {
    const storage = new MemoryStore();
    const a = new LayoutStore(storage, "pc:8443");
    expect(a.get("wrist")).toEqual(DEFAULT_LAYOUT);
    a.update("wrist", { pose: POSE, scale: 1.5 });
    a.update("head", { convergence: 12, visible: false });
    const again = new LayoutStore(storage, "pc:8443");
    expect(again.get("wrist")).toEqual({ ...DEFAULT_LAYOUT, pose: POSE, scale: 1.5 });
    expect(again.get("head")).toEqual({ ...DEFAULT_LAYOUT, convergence: 12, visible: false });
    expect(new LayoutStore(storage, "other:8443").get("wrist")).toEqual(DEFAULT_LAYOUT);
    expect(storage.getItem(layoutKey("pc:8443"))).toContain('"version":1');
  });

  it("forgets layouts that are back at the defaults", () => {
    const storage = new MemoryStore();
    const s = new LayoutStore(storage, "pc");
    s.update("head", { convergence: 5 });
    s.update("head", { convergence: 0 });
    expect(s.names()).toEqual([]);
  });

  it("resets poses and scales but keeps visibility and convergence", () => {
    const s = new LayoutStore(new MemoryStore(), "pc");
    s.update("wrist", { pose: POSE, scale: 2 });
    s.update("head", { pose: POSE, convergence: 7, visible: false });
    s.resetPlacements();
    expect(s.names()).toEqual(["head"]);
    expect(s.get("head")).toEqual({ ...DEFAULT_LAYOUT, convergence: 7, visible: false });
  });

  it("keeps at most MAX_STORED windows, dropping the oldest", () => {
    const s = new LayoutStore(new MemoryStore(), "pc");
    for (let i = 0; i <= MAX_STORED; i++) s.update(`w${String(i)}`, { visible: false });
    expect(s.names()).toHaveLength(MAX_STORED);
    expect(s.get("w0")).toEqual(DEFAULT_LAYOUT);
  });

  it("survives broken, foreign and failing storage", () => {
    const storage = new MemoryStore();
    storage.setItem(layoutKey("pc"), "{not json");
    expect(new LayoutStore(storage, "pc").names()).toEqual([]);
    for (const text of ["null", '{"version":2,"windows":{}}', '{"version":1,"windows":null}']) {
      storage.setItem(layoutKey("pc"), text);
      expect(new LayoutStore(storage, "pc").names()).toEqual([]);
    }
    storage.setItem(layoutKey("pc"), JSON.stringify({ version: 1, windows: { __proto__: { visible: false }, ok: { scale: 2 }, bad: 7 } }));
    const s = new LayoutStore(storage, "pc");
    expect(s.get("ok").scale).toBe(2);
    expect(s.get("bad")).toEqual(DEFAULT_LAYOUT);
    const failing = {
      getItem: () => {
        throw new Error("denied");
      },
      setItem: () => {
        throw new Error("full");
      },
      removeItem: () => undefined,
    };
    const f = new LayoutStore(failing, "pc");
    expect(f.get("x")).toEqual(DEFAULT_LAYOUT);
    expect(() => f.update("x", { visible: false })).not.toThrow();
    // the page keeps its copy
    expect(f.get("x").visible).toBe(false);
    const none = new LayoutStore(null, "pc");
    none.update("x", { scale: 2 });
    expect(none.get("x").scale).toBe(2);
  });

  it("round-trips any window name", () => {
    const storage = new MemoryStore();
    new LayoutStore(storage, "pc").update("__proto__", { visible: false });
    expect(new LayoutStore(storage, "pc").get("__proto__").visible).toBe(false);
  });
});

describe("layout parsing", () => {
  it("accepts poses with a unit quaternion and normalizes it", () => {
    expect(parsePose({ pos: [1, 2, 3], rot: [0, 0, 0, 1.0005] })?.rot[3]).toBeCloseTo(1, 9);
    expect(parsePose({ pos: [1, 2], rot: [0, 0, 0, 1] })).toBeNull();
    expect(parsePose({ pos: [1, 2, 3], rot: [0, 0, 0, 2] })).toBeNull();
    expect(parsePose({ pos: [1, 2, "3"], rot: [0, 0, 0, 1] })).toBeNull();
    expect(parsePose({ pos: [1, 2, Number.NaN], rot: [0, 0, 0, 1] })).toBeNull();
    expect(parsePose(null)).toBeNull();
    expect(parsePose("pose")).toBeNull();
  });

  it("falls back to the default for each invalid field", () => {
    expect(parseLayout(null)).toEqual(DEFAULT_LAYOUT);
    expect(parseLayout({ scale: 10, visible: "no", convergence: 1.5 })).toEqual(DEFAULT_LAYOUT);
    expect(parseLayout({ convergence: 500 })).toEqual(DEFAULT_LAYOUT);
    expect(parseLayout({ scale: 0.5, visible: false, convergence: -20, pose: POSE })).toEqual({ scale: 0.5, visible: false, convergence: -20, pose: POSE });
  });
});
