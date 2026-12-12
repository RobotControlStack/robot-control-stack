import { describe, expect, it, vi } from "vitest";

import { MENU_IDS, MENU_WIDTH_PX, Menu, frameStatusText, parseOffsetStep, persistenceNote } from "../../../src/menu/menu";
import type { FrameStatus } from "../../../src/xr/aligned-frame";
import type { MenuSection } from "../../../src/menu/menu";
import { button, layoutPanel, textRow } from "../../../src/panel/layout";
import type { PanelRow } from "../../../src/panel/layout";
import type { PointerEvent } from "../../../src/panel/pointer";
import { Emitter } from "../../../src/util/emitter";

function ids(menu: Menu): string[] {
  return menu.spec().rows.flatMap((r) => r.items.map((i) => i.id));
}

function item(menu: Menu, id: string) {
  return menu.spec().rows.flatMap((r) => r.items).find((i) => i.id === id);
}

function setup() {
  const hooks = { close: vi.fn(), exitXr: vi.fn(), stepOffset: vi.fn(), offsetDone: vi.fn(), resetOffset: vi.fn() };
  const menu = new Menu(hooks);
  const changes: number[] = [];
  menu.events.on("change", () => changes.push(changes.length));
  return { menu, hooks, changes };
}

class FakeSection implements MenuSection {
  readonly events = new Emitter<{ change: null }>();
  rowsValue: PanelRow[] = [];
  handled: PointerEvent[] = [];

  rows(): readonly PanelRow[] {
    return this.rowsValue;
  }

  handle(event: PointerEvent): boolean {
    if (!event.id.startsWith("camera-")) return false;
    this.handled.push(event);
    return true;
  }

  onChange(listener: () => void): () => void {
    return this.events.on("change", listener);
  }
}

describe("Menu", () => {
  it("has the alignment, camera-window and status sections, Close and Exit AR", () => {
    const { menu } = setup();
    menu.setStatus([
      { id: "connection", label: "Connection", value: "connected" },
      { id: "rtt", label: "Round trip", value: "-", warning: true },
    ]);
    expect(ids(menu)).toEqual([
      "menu-alignment",
      MENU_IDS.alignByHand,
      MENU_IDS.keepLevel,
      ...["x", "y", "z", "rx", "ry", "rz"].flatMap((a) =>
        ["label", "m10", "m1", "value", "p1", "p10"].map((suffix) => `offset-${a}-${suffix}`),
      ),
      MENU_IDS.resetOffset,
      MENU_IDS.frameStatus,
      "menu-cameras",
      "camera-none",
      "menu-status",
      "status-connection-label",
      "status-connection",
      "status-rtt-label",
      "status-rtt",
      MENU_IDS.close,
      MENU_IDS.exitXr,
    ]);
    expect(item(menu, "status-rtt")).toMatchObject({ text: "-", tone: "warning" });
    expect(menu.spec().width).toBe(MENU_WIDTH_PX);
    // lays out without errors (unique ids)
    expect(layoutPanel(menu.spec()).boxes.length).toBe(ids(menu).length);
  });

  it("keeps the same spec object until something changes", () => {
    const { menu, changes } = setup();
    const a = menu.spec();
    expect(menu.spec()).toBe(a);
    menu.setStatus([]);
    expect(changes).toEqual([]);
    menu.setStatus([{ id: "mode", label: "Mode", value: "simulation" }]);
    menu.setStatus([{ id: "mode", label: "Mode", value: "simulation" }]);
    expect(changes).toHaveLength(1);
    expect(menu.spec()).not.toBe(a);
  });

  it("toggles Align by hand on click and ends it when the menu closes", () => {
    const { menu, changes } = setup();
    expect(item(menu, MENU_IDS.alignByHand)).toMatchObject({ kind: "toggle", on: false });
    menu.handle({ type: "press", id: MENU_IDS.alignByHand });
    expect(menu.alignByHand).toBe(false);
    menu.handle({ type: "click", id: MENU_IDS.alignByHand });
    expect(menu.alignByHand).toBe(true);
    expect(item(menu, MENU_IDS.alignByHand)).toMatchObject({ on: true });
    menu.setAlignByHand(true);
    expect(changes).toHaveLength(1);
    menu.closed();
    expect(menu.alignByHand).toBe(false);
  });

  it("toggles Keep level (on by default) and shows a hint while aligning by hand", () => {
    const { menu } = setup();
    expect(menu.keepLevel).toBe(true);
    expect(item(menu, MENU_IDS.keepLevel)).toMatchObject({ kind: "toggle", on: true });
    menu.handle({ type: "click", id: MENU_IDS.keepLevel });
    expect(menu.keepLevel).toBe(false);
    menu.setKeepLevel(false);
    expect(ids(menu)).not.toContain("align-hint");
    menu.setAlignByHand(true);
    expect(ids(menu)).toContain("align-hint");
  });

  it("shows what the robot frame is, whether it persists and its warning", () => {
    const { menu, changes } = setup();
    const base: FrameStatus = { source: "default", persistent: false, saving: false, persistence: "unknown", warning: null };
    expect(item(menu, MENU_IDS.frameStatus)?.text).toBe(frameStatusText(base));
    menu.setFrameStatus({ ...base });
    expect(changes).toHaveLength(0);
    expect(ids(menu)).not.toContain(MENU_IDS.framePersistence);
    menu.setFrameStatus({ ...base, source: "manual", persistence: "available", warning: "anchor lost" });
    expect(item(menu, MENU_IDS.frameStatus)?.text).toBe("Robot frame: placed by hand");
    expect(item(menu, MENU_IDS.frameWarning)).toMatchObject({ text: "anchor lost", tone: "warning" });
    expect(item(menu, MENU_IDS.framePersistence)).toMatchObject({ text: "Alignment will not persist", tone: "warning" });
    menu.setFrameStatus({ ...base, source: "manual", saving: true, persistence: "available" });
    expect(item(menu, MENU_IDS.frameStatus)?.text).toBe("Robot frame: placed by hand (saving)");
    expect(ids(menu)).not.toContain(MENU_IDS.framePersistence);
    expect(frameStatusText({ ...base, source: "restored", persistent: true })).toMatch(/restored/);
    expect(frameStatusText(base)).toMatch(/not aligned/);
    expect(persistenceNote({ ...base, persistence: "unavailable" })).toMatch(/no persistent anchors/);
    expect(persistenceNote({ ...base, source: "restored", persistent: true })).toBeNull();
  });

  it("shows the offset and maps stepper presses, repeats and releases to the hooks", () => {
    const { menu, hooks } = setup();
    expect(item(menu, "offset-x-value")?.text).toBe("0 mm");
    expect(item(menu, "offset-rz-label")?.text).toBe("rot z");
    expect(item(menu, MENU_IDS.resetOffset)?.enabled).toBe(false);
    menu.setOffset({ x: 12, y: 0, z: -3, rx: 0, ry: 0, rz: -45 });
    expect(item(menu, "offset-x-value")?.text).toBe("+12 mm");
    expect(item(menu, "offset-z-value")?.text).toBe("-3 mm");
    expect(item(menu, "offset-rz-value")?.text).toBe("-45°");
    expect(item(menu, MENU_IDS.resetOffset)?.enabled).toBe(true);
    menu.handle({ type: "press", id: "offset-x-p1" });
    menu.handle({ type: "repeat", id: "offset-ry-m10" });
    menu.handle({ type: "release", id: "offset-ry-m10" });
    menu.handle({ type: "click", id: MENU_IDS.resetOffset });
    expect(hooks.stepOffset.mock.calls).toEqual([
      ["x", 1],
      ["ry", -10],
    ]);
    expect(hooks.offsetDone).toHaveBeenCalledTimes(1);
    expect(hooks.resetOffset).toHaveBeenCalledTimes(1);
    expect(parseOffsetStep("offset-z-m1")).toEqual({ axis: "z", step: -1 });
    expect(parseOffsetStep("offset-z-value")).toBeNull();
    expect(parseOffsetStep("close")).toBeNull();
  });

  it("calls the hooks for Close and Exit AR and ignores unknown ids", () => {
    const { menu, hooks } = setup();
    menu.handle({ type: "click", id: MENU_IDS.close });
    menu.handle({ type: "click", id: MENU_IDS.exitXr });
    menu.handle({ type: "click", id: "nothing" });
    expect(hooks.close).toHaveBeenCalledTimes(1);
    expect(hooks.exitXr).toHaveBeenCalledTimes(1);
  });

  it("activates items like a single click, as the desktop page does", () => {
    const { menu, hooks } = setup();
    menu.activate(MENU_IDS.close, false);
    expect(hooks.close).toHaveBeenCalledTimes(1);
    const section = new FakeSection();
    menu.setCameraWindows(section);
    menu.activate("camera-step-p1", true);
    expect(section.handled).toEqual([
      { type: "press", id: "camera-step-p1" },
      { type: "release", id: "camera-step-p1" },
    ]);
  });

  it("hosts a registered camera-window section and follows its changes", () => {
    const { menu, changes } = setup();
    const section = new FakeSection();
    menu.setCameraWindows(section);
    expect(changes).toHaveLength(1);
    expect(ids(menu)).toContain("camera-none");
    section.rowsValue = [{ items: [button("camera-show-head", "Head")] }, textRow("camera-note", "1 window")];
    section.events.emit("change", null);
    expect(changes).toHaveLength(2);
    expect(ids(menu)).toContain("camera-show-head");
    expect(ids(menu)).not.toContain("camera-none");
    menu.handle({ type: "click", id: "camera-show-head" });
    expect(section.handled).toEqual([{ type: "click", id: "camera-show-head" }]);

    menu.setCameraWindows(null);
    section.events.emit("change", null);
    expect(changes).toHaveLength(3);
    expect(ids(menu)).toContain("camera-none");
  });
});
