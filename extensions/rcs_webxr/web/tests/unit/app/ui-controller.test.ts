import { describe, expect, it, vi } from "vitest";

import { MENU_PANEL, UiController } from "../../../src/app/ui-controller";
import { recordingText, statusEntries } from "../../../src/app/status";
import { MENU_IDS } from "../../../src/menu/menu";
import { findBox } from "../../../src/panel/layout";
import { panelPoint, pixelToLocal } from "../../../src/xr/placement";
import type { HandInit } from "../xr/sources";
import { aimRay, frameSample } from "../xr/sources";
import { setup } from "./setup";

const HEAD = { position: [0, 1.6, 0] as [number, number, number] };

function menuItemPoint(ui: UiController, id: string): [number, number, number] {
  const p = ui.ui.panel(MENU_PANEL.id);
  const box = findBox(p.layout, id);
  if (box === null || p.placement === null) throw new Error(`${id} not shown`);
  const [x, y] = pixelToLocal(box.x + box.w / 2, box.y + box.h / 2, p.layout.width, p.layout.height, MENU_PANEL.metersPerPixel);
  return [...panelPoint(p.placement, x, y)];
}

function build() {
  const s = setup();
  const exitXr = vi.fn();
  const ui = new UiController(s.app, { exitXr });
  const socket = s.connect();
  s.app.state.xrEntered();
  let t = 0;
  const step = (hands: { left?: HandInit; right?: HandInit } = {}) => {
    t += 1 / 72;
    const sample = frameSample({ time: t * 1000, viewer: HEAD, left: hands.left ?? { pad: {} }, right: hands.right ?? { pad: {} } });
    s.app.onXrFrame(sample);
    ui.onXrFrame(sample, t);
  };
  return { ...s, ui, exitXr, socket, step };
}

describe("status entries", () => {
  it("lists connection, round trip, input rate, recording and mode", () => {
    const entries = statusEntries({
      connection: "connected",
      rtt: { rtt: 0.0123, offset: 0 },
      inputRate: 72.2,
      status: { recording: true, last_command: "start", text: "" },
      mode: "simulation",
    });
    expect(entries.map((e) => [e.id, e.value, e.warning ?? false])).toEqual([
      ["connection", "connected", false],
      ["rtt", "12 ms", false],
      ["input-rate", "72 Hz", false],
      ["recording", "on", false],
      ["mode", "simulation", false],
    ]);
    const idle = statusEntries({ connection: "waiting", rtt: null, inputRate: null, status: null, mode: null });
    expect(idle[0]?.warning).toBe(true);
    expect(idle.map((e) => e.value).slice(1)).toEqual(["-", "-", "-", "-"]);
    expect(recordingText({ status: { recording: false, last_command: null, text: "" } })).toBe("off");
  });
});

describe("UiController", () => {
  it("shows the menu panel while the menu is open in XR and keeps its status section current", () => {
    const { ui, app, step, socket } = build();
    step();
    expect(ui.ui.panel(MENU_PANEL.id).visible).toBe(false);
    step({ left: { pad: { menu: true } } });
    expect(app.state.menuOpen).toBe(true);
    step({ left: { pad: { menu: false } } });
    const panel = ui.ui.panel(MENU_PANEL.id);
    expect(panel.visible).toBe(true);
    expect(panel.placement?.position[2]).toBeCloseTo(-MENU_PANEL.distance, 9);
    expect(panel.placement?.position[1]).toBeCloseTo(1.6 - MENU_PANEL.drop, 9);
    const status = ui.menu.spec().rows.flatMap((r) => r.items).find((i) => i.id === "status-recording");
    expect(status?.text).toBe("-");
    socket.receive({ type: "status", status: { recording: true, last_command: "start", text: "" } });
    expect(ui.menu.spec().rows.flatMap((r) => r.items).find((i) => i.id === "status-recording")?.text).toBe("on");
    expect(ui.metersPerPixel(MENU_PANEL.id)).toBe(MENU_PANEL.metersPerPixel);
    expect(ui.metersPerPixel("unknown")).toBe(MENU_PANEL.metersPerPixel);
  });

  it("closes the menu with the Close button pointed at with the right controller", () => {
    const { ui, app, step, socket } = build();
    step({ left: { pad: { menu: true } } });
    step();
    const ray = aimRay([0.2, 1.3, -0.2], menuItemPoint(ui, MENU_IDS.close));
    step({ right: { pad: {}, ray } });
    expect(ui.ui.panel(MENU_PANEL.id).hover).toEqual(new Set([MENU_IDS.close]));
    step({ right: { pad: { trigger: 1 }, ray } });
    // the click happens on release
    expect(app.state.menuOpen).toBe(true);
    step({ right: { pad: { trigger: 0 }, ray } });
    expect(app.state.menuOpen).toBe(false);
    step();
    expect(ui.ui.panel(MENU_PANEL.id).visible).toBe(false);
    expect(socket.messagesOf("session").map((m) => m.event)).toEqual(["xr_entered", "menu_opened", "menu_closed"]);
  });

  it("turns Align by hand on from the panel and off when the menu closes; Exit AR calls the hook", () => {
    const { ui, app, step, exitXr } = build();
    step({ left: { pad: { menu: true } } });
    step();
    const toggleRay = aimRay([0.2, 1.3, -0.2], menuItemPoint(ui, MENU_IDS.alignByHand));
    step({ right: { pad: { trigger: 1 }, ray: toggleRay } });
    step({ right: { pad: { trigger: 0 }, ray: toggleRay } });
    expect(ui.menu.alignByHand).toBe(true);
    const exitRay = aimRay([-0.2, 1.3, -0.2], menuItemPoint(ui, MENU_IDS.exitXr));
    step({ left: { pad: { trigger: 1 }, ray: exitRay } });
    step({ left: { pad: { trigger: 0 }, ray: exitRay } });
    expect(exitXr).toHaveBeenCalledTimes(1);
    app.state.closeMenu();
    expect(ui.menu.alignByHand).toBe(false);
  });

  it("forgets the panels when the session ends and registers a camera-window section", () => {
    const { ui, app, step } = build();
    step({ left: { pad: { menu: true } } });
    step();
    expect(ui.ui.anyVisible).toBe(true);
    app.state.xrExited();
    expect(ui.ui.anyVisible).toBe(false);
    const section = { rows: () => [], handle: () => false, onChange: () => () => undefined };
    ui.setCameraWindows(section);
    ui.setCameraWindows(null);
  });
});
