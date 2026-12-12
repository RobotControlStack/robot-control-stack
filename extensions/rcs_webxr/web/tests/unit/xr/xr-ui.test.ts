import { describe, expect, it } from "vitest";

import { button, findBox, layoutPanel } from "../../../src/panel/layout";
import type { PanelItem, PanelSpec } from "../../../src/panel/layout";
import type { PointerEvent } from "../../../src/panel/pointer";
import type { PoseLike } from "../../../src/xr/frame-maths";
import { panelPoint, pixelToLocal } from "../../../src/xr/placement";
import { DEFAULT_RAY_LENGTH, XrUi } from "../../../src/xr/xr-ui";
import type { UiFrameInput, UiPanel } from "../../../src/xr/xr-ui";
import { aimRay, xrPose } from "./sources";

class TestPanel implements UiPanel {
  readonly metersPerPixel = 0.001;
  readonly distance: number;
  readonly drop = 0;
  events: PointerEvent[] = [];
  #spec: PanelSpec;

  constructor(
    readonly id: string,
    items: PanelItem[],
    distance = 1,
  ) {
    this.distance = distance;
    this.#spec = { width: 400, rows: [{ items }] };
  }

  spec(): PanelSpec {
    return this.#spec;
  }

  setSpec(spec: PanelSpec): void {
    this.#spec = spec;
  }

  handle(event: PointerEvent): void {
    this.events.push(event);
  }
}

const HEAD = xrPose({ position: [0, 1.5, 0] });

/** A ray from `from` aimed at the world point `target`. */
function rayAt(target: readonly number[], from: readonly [number, number, number] = [0.2, 1.2, 0]): PoseLike {
  return xrPose(aimRay(from, target));
}

function itemPoint(ui: XrUi, panelId: string, itemId: string): [number, number, number] {
  const p = ui.panel(panelId);
  const box = findBox(p.layout, itemId);
  if (box === null || p.placement === null) throw new Error("item not shown");
  const [x, y] = pixelToLocal(box.x + box.w / 2, box.y + box.h / 2, p.layout.width, p.layout.height, p.width / p.layout.width);
  return [...panelPoint(p.placement, x, y)];
}

function frame(init: Partial<UiFrameInput> & { visible: UiFrameInput["visible"] }): UiFrameInput {
  return {
    now: 0,
    viewer: HEAD,
    left: { ray: null, trigger: 0 },
    right: { ray: null, trigger: 0 },
    ...init,
  };
}

describe("XrUi", () => {
  it("places a panel in front of the viewer when it is shown and keeps it fixed", () => {
    const panel = new TestPanel("menu", [button("a", "A")]);
    const ui = new XrUi([panel]);
    expect(ui.panel("menu").visible).toBe(false);
    ui.update(frame({ visible: { menu: true } }));
    const view = ui.panel("menu");
    expect(view.visible).toBe(true);
    expect(view.placement?.position[2]).toBeCloseTo(-1, 9);
    expect(view.width).toBeCloseTo(0.4, 9);
    expect(view.height).toBeCloseTo(layoutPanel(panel.spec()).height * 0.001, 9);
    expect(ui.anyVisible).toBe(true);
    // the viewer turns: the panel stays where it is
    ui.update(frame({ visible: { menu: true }, viewer: xrPose({ position: [3, 1.5, 0] }) }));
    expect(ui.panel("menu").placement?.position[0]).toBeCloseTo(0, 9);
    // hidden and shown again: placed anew
    ui.update(frame({ visible: { menu: false }, viewer: xrPose({ position: [3, 1.5, 0] }) }));
    expect(ui.panel("menu").visible).toBe(false);
    ui.update(frame({ visible: { menu: true }, viewer: xrPose({ position: [3, 1.5, 0] }) }));
    expect(ui.panel("menu").placement?.position[0]).toBeCloseTo(3, 9);
  });

  it("waits for a viewer pose before placing", () => {
    const ui = new XrUi([new TestPanel("menu", [button("a", "A")])]);
    ui.update(frame({ visible: { menu: true }, viewer: null }));
    expect(ui.panel("menu").visible).toBe(false);
    expect(ui.anyVisible).toBe(false);
    ui.update(frame({ visible: { menu: true } }));
    expect(ui.panel("menu").visible).toBe(true);
  });

  it("clicks the button a ray points at with the trigger, and draws the ray to it", () => {
    const panel = new TestPanel("menu", [button("a", "A"), button("b", "B")]);
    const ui = new XrUi([panel]);
    ui.update(frame({ visible: { menu: true } }));
    const ray = rayAt(itemPoint(ui, "menu", "b"));
    ui.update(frame({ visible: { menu: true }, right: { ray, trigger: 0 } }));
    expect(ui.panel("menu").hover).toEqual(new Set(["b"]));
    const r = ui.ray("right");
    expect(r).toMatchObject({ visible: true, panel: "menu" });
    expect(r.length).toBeGreaterThan(0.9);
    expect(r.length).toBeLessThan(1.2);
    expect(ui.cursor("right")?.[2]).toBeCloseTo(-1, 6);
    expect(ui.ray("left").visible).toBe(false);
    expect(ui.cursor("left")).toBeNull();

    ui.update(frame({ visible: { menu: true }, now: 0.1, right: { ray, trigger: 1 } }));
    expect(ui.panel("menu").pressed).toEqual(new Set(["b"]));
    expect(ui.pointing("right")).toMatchObject({ onPanel: true, edge: "down", held: true, pressedOutside: false });
    ui.update(frame({ visible: { menu: true }, now: 0.2, right: { ray, trigger: 0 } }));
    expect(panel.events).toEqual([{ type: "click", id: "b" }]);
    expect(ui.pointing("right").edge).toBe("up");
  });

  it("draws a ray that misses at the default length, and only while a panel is shown or pointing is asked for", () => {
    const panel = new TestPanel("menu", [button("a", "A")]);
    const ui = new XrUi([panel]);
    const away = xrPose({ position: [0, 1, 0], orientation: [0, 1, 0, 0] });
    ui.update(frame({ visible: {}, left: { ray: away, trigger: 0 } }));
    expect(ui.ray("left").visible).toBe(false);
    ui.update(frame({ visible: {}, pointing: true, left: { ray: away, trigger: 0 } }));
    expect(ui.ray("left")).toMatchObject({ visible: true, length: DEFAULT_RAY_LENGTH, panel: null });
    expect(ui.cursor("left")).toBeNull();
    ui.update(frame({ visible: { menu: true }, left: { ray: away, trigger: 1 } }));
    expect(ui.pointing("left")).toMatchObject({ onPanel: false, pressedOutside: true });
  });

  it("routes events to the panel the trigger was pulled on, the nearest panel first", () => {
    const near = new TestPanel("near", [button("n", "N")], 0.8);
    const far = new TestPanel("far", [button("f", "F")], 1.5);
    const ui = new XrUi([far, near]);
    ui.update(frame({ visible: { near: true, far: true } }));
    // straight ahead: both panels are on the ray; the near one wins
    const ray = rayAt(itemPoint(ui, "near", "n"), [0, 1.5 - 0, 0]);
    ui.update(frame({ visible: { near: true, far: true }, right: { ray, trigger: 1 } }));
    ui.update(frame({ visible: { near: true, far: true }, right: { ray, trigger: 0 } }));
    expect(near.events).toEqual([{ type: "click", id: "n" }]);
    expect(far.events).toEqual([]);
  });

  it("releases a held repeating button when its panel is hidden, and ignores the rest of that pull", () => {
    const panel = new TestPanel("menu", [{ id: "s", kind: "button", text: "+1", repeat: true }]);
    const ui = new XrUi([panel]);
    ui.update(frame({ visible: { menu: true } }));
    const ray = rayAt(itemPoint(ui, "menu", "s"));
    ui.update(frame({ visible: { menu: true }, right: { ray, trigger: 1 } }));
    expect(panel.events).toEqual([{ type: "press", id: "s" }]);
    ui.update(frame({ visible: { menu: false }, right: { ray, trigger: 1 } }));
    expect(panel.events).toEqual([
      { type: "press", id: "s" },
      { type: "release", id: "s" },
    ]);
    ui.update(frame({ visible: { menu: true }, right: { ray, trigger: 1 } }));
    ui.update(frame({ visible: { menu: true }, right: { ray, trigger: 0 } }));
    expect(panel.events).toHaveLength(2);
  });

  it("follows spec changes and resets everything at the end of a session", () => {
    const panel = new TestPanel("menu", [button("a", "A")]);
    const ui = new XrUi([panel]);
    ui.update(frame({ visible: { menu: true } }));
    const ray = rayAt(itemPoint(ui, "menu", "a"));
    ui.update(frame({ visible: { menu: true }, left: { ray, trigger: 1 } }));
    panel.setSpec({ width: 400, rows: [{ items: [button("a", "A")] }, { items: [button("c", "C")] }] });
    expect(ui.panel("menu").layout.boxes.map((b) => b.item.id)).toEqual(["a", "c"]);
    ui.reset();
    expect(ui.panel("menu")).toMatchObject({ visible: false, placement: null });
    expect(ui.ray("left").visible).toBe(false);
    expect(ui.pointing("left").held).toBe(false);
    expect(ui.panelIds).toEqual(["menu"]);
  });

  it("rejects duplicate panel ids and unknown panels", () => {
    expect(() => new XrUi([new TestPanel("a", []), new TestPanel("a", [])])).toThrow(/duplicate/);
    expect(() => new XrUi([]).panel("x")).toThrow(RangeError);
  });
});
