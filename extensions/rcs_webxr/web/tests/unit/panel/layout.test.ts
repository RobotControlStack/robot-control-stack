import { describe, expect, it } from "vitest";

import {
  DEFAULT_HEIGHT,
  GAP,
  PADDING,
  button,
  findBox,
  heading,
  hitTest,
  isInteractive,
  labelRow,
  layoutPanel,
  parseStep,
  stepSuffix,
  stepperRow,
  textRow,
  toggle,
} from "../../../src/panel/layout";
import type { PanelSpec } from "../../../src/panel/layout";

describe("layoutPanel", () => {
  it("stacks rows with padding and gaps and splits a row by weight", () => {
    const spec: PanelSpec = {
      width: 400,
      rows: [heading("h", "Title"), { items: [button("a", "A"), button("b", "B", { weight: 3 })] }, textRow("t", "x")],
    };
    const layout = layoutPanel(spec);
    const inner = 400 - 2 * PADDING;
    const h = findBox(layout, "h");
    const a = findBox(layout, "a");
    const b = findBox(layout, "b");
    const t = findBox(layout, "t");
    expect(h).toMatchObject({ x: PADDING, y: PADDING, w: inner, h: DEFAULT_HEIGHT.heading });
    const free = inner - GAP;
    expect(a).toMatchObject({ x: PADDING, y: PADDING + DEFAULT_HEIGHT.heading + GAP, w: free / 4, h: DEFAULT_HEIGHT.button });
    expect(b?.x).toBeCloseTo(PADDING + free / 4 + GAP, 9);
    expect(b?.w).toBeCloseTo((3 * free) / 4, 9);
    expect(t?.y).toBe(PADDING + DEFAULT_HEIGHT.heading + GAP + DEFAULT_HEIGHT.button + GAP);
    expect(layout.height).toBe((t?.y ?? 0) + DEFAULT_HEIGHT.text + PADDING);
    expect(layout.width).toBe(400);
    expect(findBox(layout, "nope")).toBeNull();
  });

  it("honours an explicit row height and handles an empty panel", () => {
    const layout = layoutPanel({ width: 100, rows: [{ items: [button("a", "A")], height: 90 }] });
    expect(findBox(layout, "a")?.h).toBe(90);
    expect(layoutPanel({ width: 100, rows: [] }).height).toBe(2 * PADDING);
  });

  it("rejects duplicate ids, bad weights and a too narrow panel", () => {
    expect(() => layoutPanel({ width: 300, rows: [{ items: [button("a", "A"), button("a", "B")] }] })).toThrow(/duplicate/);
    expect(() => layoutPanel({ width: 300, rows: [{ items: [button("a", "A", { weight: 0 })] }] })).toThrow(/weight/);
    expect(() => layoutPanel({ width: 2 * PADDING, rows: [] })).toThrow(RangeError);
  });
});

describe("hitTest", () => {
  const layout = layoutPanel({
    width: 400,
    rows: [
      heading("h", "Title"),
      { items: [button("a", "A"), button("off", "Off", { enabled: false }), toggle("t", "T", true)] },
    ],
  });

  it("finds enabled buttons and toggles, not text or disabled items", () => {
    const a = findBox(layout, "a");
    const t = findBox(layout, "t");
    const off = findBox(layout, "off");
    const h = findBox(layout, "h");
    if (a === null || t === null || off === null || h === null) throw new Error("missing box");
    expect(hitTest(layout, a.x + 1, a.y + 1)?.item.id).toBe("a");
    expect(hitTest(layout, a.x + a.w, a.y + a.h)?.item.id).toBe("a");
    expect(hitTest(layout, t.x + t.w / 2, t.y + t.h / 2)?.item.id).toBe("t");
    expect(hitTest(layout, off.x + 2, off.y + 2)).toBeNull();
    expect(hitTest(layout, h.x + 2, h.y + 2)).toBeNull();
    expect(hitTest(layout, 1, 1)).toBeNull();
    expect(hitTest(layout, a.x + a.w + GAP / 2, a.y + 2)).toBeNull();
  });

  it("classifies interactive items", () => {
    expect(isInteractive(button("a", "A"))).toBe(true);
    expect(isInteractive(toggle("t", "T", false))).toBe(true);
    expect(isInteractive(button("a", "A", { enabled: false }))).toBe(false);
    expect(isInteractive({ id: "v", kind: "value", text: "1" })).toBe(false);
  });
});

describe("row builders", () => {
  it("builds label rows as muted label and value", () => {
    const row = labelRow("rtt", "Round trip", "12 ms", "warning");
    expect(row.items.map((i) => [i.id, i.text, i.tone])).toEqual([
      ["rtt-label", "Round trip", "muted"],
      ["rtt", "12 ms", "warning"],
    ]);
  });

  it("builds steppers with repeating step buttons around the readout", () => {
    const row = stepperRow("offset-x", "x", "+3 mm");
    expect(row.items.map((i) => i.id)).toEqual([
      "offset-x-label",
      "offset-x-m10",
      "offset-x-m1",
      "offset-x-value",
      "offset-x-p1",
      "offset-x-p10",
    ]);
    expect(row.items.filter((i) => i.kind === "button").every((i) => i.repeat === true)).toBe(true);
    expect(row.items.map((i) => i.text)).toEqual(["x", "-10", "-1", "+3 mm", "+1", "+10"]);
  });

  it("encodes and parses step ids", () => {
    expect(stepSuffix(-10)).toBe("m10");
    expect(stepSuffix(1)).toBe("p1");
    expect(parseStep("offset-x-m10", "offset-x")).toBe(-10);
    expect(parseStep("offset-x-p1", "offset-x")).toBe(1);
    expect(parseStep("offset-x-value", "offset-x")).toBeNull();
    expect(parseStep("offset-y-p1", "offset-x")).toBeNull();
  });
});
