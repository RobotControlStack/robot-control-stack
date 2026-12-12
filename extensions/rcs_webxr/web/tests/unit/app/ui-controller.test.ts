import { describe, expect, it, vi } from "vitest";

import { MENU_PANEL, RESET_PANEL, UiController } from "../../../src/app/ui-controller";
import { RESET_IDS } from "../../../src/menu/reset-popup";
import { recordingText, statusEntries } from "../../../src/app/status";
import { MENU_IDS } from "../../../src/menu/menu";
import { AlignedRobotFrame } from "../../../src/xr/aligned-frame";
import { AlignmentStore } from "../../../src/xr/alignment-store";
import { MemoryStore } from "../xr/anchors-fake";
import { findBox } from "../../../src/panel/layout";
import { panelPoint, pixelToLocal } from "../../../src/xr/placement";
import type { HandInit } from "../xr/sources";
import { aimRay, frameSample } from "../xr/sources";
import { setup } from "./setup";
import { CameraMenuSection } from "../../../src/camera/menu-section";
import { CameraWindows } from "../../../src/camera/windows";
import { videoWindow } from "../camera/fixtures";

const HEAD = { position: [0, 1.6, 0] as [number, number, number] };

function menuItemPoint(ui: UiController, id: string, panel: string = MENU_PANEL.id): [number, number, number] {
  const p = ui.ui.panel(panel);
  const box = findBox(p.layout, id);
  if (box === null || p.placement === null) throw new Error(`${id} not shown`);
  const [x, y] = pixelToLocal(box.x + box.w / 2, box.y + box.h / 2, p.layout.width, p.layout.height, ui.metersPerPixel(panel));
  return [...panelPoint(p.placement, x, y)];
}

function build() {
  const frame = new AlignedRobotFrame();
  const s = setup("operator", frame);
  const exitXr = vi.fn();
  const ui = new UiController(s.app, frame, { exitXr });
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
      video: "connected",
    });
    expect(entries.map((e) => [e.id, e.value, e.warning ?? false])).toEqual([
      ["connection", "connected", false],
      ["rtt", "12 ms", false],
      ["input-rate", "72 Hz", false],
      ["recording", "on", false],
      ["mode", "simulation", false],
      ["video", "ok", false],
    ]);
    const idle = statusEntries({ connection: "waiting", rtt: null, inputRate: null, status: null, mode: null, video: "off" });
    expect(idle[0]?.warning).toBe(true);
    expect(idle.map((e) => e.value).slice(1)).toEqual(["-", "-", "-", "-", "-"]);
    const failed = statusEntries({ connection: "connected", rtt: null, inputRate: null, status: null, mode: null, video: "failed" });
    expect(failed.at(-1)).toMatchObject({ id: "video", value: "failed", warning: true });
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

  it("moves the frame with the marker grabbed by reach while aligning by hand and sends a manual alignment", () => {
    const { ui, app, step, socket } = build();
    step({ left: { pad: { menu: true } } });
    ui.menu.setAlignByHand(true);
    const grip = (position: [number, number, number], trigger = 0): HandInit => ({ pad: { trigger }, grip: { position } });
    step({ right: grip([0, 0.05, 0]) });
    expect(ui.marker).toBe("hover");
    step({ right: grip([0, 0.05, 0], 1) });
    expect(ui.marker).toBe("held");
    step({ right: grip([0.1, 0.05, -0.2], 1) });
    // WebXR (+0.1 x, -0.2 z) is RCS (+0.2 x, -0.1 y)
    expect(ui.frame.pose.slice(0, 3).map((v) => Number(v.toFixed(9)))).toEqual([0.2, -0.1, 0]);
    expect(socket.messagesOf("alignment")).toEqual([]);
    step({ right: grip([0.1, 0.05, -0.2], 0) });
    expect(ui.marker).toBe("idle");
    const sent = socket.messagesOf("alignment");
    expect(sent).toHaveLength(1);
    expect(sent[0]?.alignment).toMatchObject({ method: "manual", persistent: false });
    expect(sent[0]?.alignment.robot_pose.pos.map((v) => Number(v.toFixed(9)))).toEqual([0.2, -0.1, 0]);
    expect(ui.menu.spec().rows.flatMap((r) => r.items).find((i) => i.id === MENU_IDS.frameStatus)?.text).toMatch(/by hand/);
    // input poses are now in the new frame: the grip at the frame origin (5 cm above) reads ~(0, 0, 0.05)
    const before = socket.messagesOf("input").length;
    app.state.closeMenu();
    step({ right: grip([0.1, 0.05, -0.2], 0) });
    const msg = socket.messagesOf("input")[before];
    expect(msg?.right.pos.map((v) => Number(v.toFixed(9)))).toEqual([0, 0, 0.05]);
    // a new session starts at the default frame again
    app.state.xrExited();
    expect(ui.frame.pose).toEqual([0, 0, 0, 0, 0, 0, 1]);
    expect(ui.marker).toBe("idle");
  });

  it("does not grab without Align by hand or while a reset is pending", () => {
    const { ui, app, step } = build();
    step({ left: { pad: { menu: true } } });
    const at = { pad: { trigger: 1 }, grip: { position: [0, 0, 0] as [number, number, number] } };
    step({ right: at });
    expect(ui.marker).toBe("idle");
    ui.menu.setAlignByHand(true);
    app.state.trackingReset();
    step({ right: { pad: { trigger: 0 }, grip: at.grip } });
    step({ right: at });
    expect(ui.marker).toBe("idle");
  });

  it("remembers Keep level in the alignment store", () => {
    const store = new AlignmentStore(new MemoryStore(), "pc:1");
    store.update({ keepLevel: false });
    const frame = new AlignedRobotFrame(store);
    const s = setup("operator", frame);
    const ui = new UiController(s.app, frame, { exitXr: vi.fn(), store });
    expect(ui.menu.keepLevel).toBe(false);
    ui.menu.handle({ type: "click", id: MENU_IDS.keepLevel });
    expect(store.load().keepLevel).toBe(true);
    ui.menu.setAlignByHand(true);
    expect(store.load().keepLevel).toBe(true);
  });

  it("shows the reset pop-up alone and answers it with the ray: Frame is still correct", () => {
    const { ui, app, step, socket } = build();
    step({ left: { pad: { menu: true } } });
    step();
    app.state.trackingReset();
    step();
    expect(ui.ui.panel(RESET_PANEL.id).visible).toBe(true);
    expect(ui.ui.panel(MENU_PANEL.id).visible).toBe(false);
    const ray = aimRay([0.2, 1.3, -0.1], menuItemPoint(ui, RESET_IDS.frameOk, RESET_PANEL.id));
    step({ right: { pad: { trigger: 1 }, ray } });
    step({ right: { pad: { trigger: 0 }, ray } });
    expect(app.state.resetPending).toBe(false);
    step();
    expect(ui.ui.panel(RESET_PANEL.id).visible).toBe(false);
    // the menu was open before and is shown again
    expect(ui.ui.panel(MENU_PANEL.id).visible).toBe(true);
    expect(socket.messagesOf("session").map((m) => [m.event, m.reset_answer])).toEqual([
      ["xr_entered", null],
      ["menu_opened", null],
      ["tracking_reset", null],
      ["reset_acknowledged", "frame_ok"],
    ]);
  });

  it("Realign now opens the menu with Align by hand active", () => {
    const { ui, app, step } = build();
    app.state.trackingReset();
    step();
    expect(ui.acknowledgeReset("realign")).toBe(true);
    expect(app.state.menuOpen).toBe(true);
    expect(ui.menu.alignByHand).toBe(true);
    expect(ui.acknowledgeReset("realign")).toBe(false);
    step();
    expect(ui.ui.panel(MENU_PANEL.id).visible).toBe(true);
    expect(ui.metersPerPixel(RESET_PANEL.id)).toBe(RESET_PANEL.metersPerPixel);
  });
});

describe("UiController camera windows", () => {
  function withCameras() {
    const b = build();
    const windows = new CameraWindows<string>();
    const section = new CameraMenuSection(windows);
    b.ui.attachCameras(section, windows);
    // ahead and to the left of the head, beside where the menu opens (WebXR (-1, 1.6, -1.5))
    windows.tracks.setWindows([videoWindow("wrist", "0", { placement: { pos: [1.5, 1, 1.6], rot: [0, 0, 0, 1], width: 0.4 } })]);
    return { ...b, windows, section };
  }
  const openMenu = (step: (h?: { left?: HandInit; right?: HandInit }) => void) => {
    step({ left: { pad: { menu: true } } });
    step({ left: { pad: { menu: false } } });
  };
  const at = (trigger: number): HandInit => ({ pad: { trigger }, ray: aimRay([-0.3, 1.0, -0.1], [-1, 1.6, -1.5]) });

  it("lists the windows in the menu and grabs and moves one while arranging", () => {
    const { ui, step, windows, section } = withCameras();
    expect(ui.menu.spec().rows.flatMap((r) => r.items.map((i) => i.id))).toContain("camera-show-wrist");
    openMenu(step);
    section.setArranging(true);
    step({ right: at(0) });
    expect(ui.arrange.hover).toBe("wrist");
    step({ right: at(1) });
    expect(ui.arrange.held).toBe("wrist");
    // move the controller up 0.1 m: the window follows (RCS +z), not stored until released
    step({ right: { pad: { trigger: 1 }, ray: aimRay([-0.3, 1.1, -0.1], [-1, 1.7, -1.5]) } });
    expect(windows.get("wrist")?.pose.pos[2]).toBeCloseTo(1.7);
    expect(windows.layouts.get("wrist").pose).toBeNull();
    step({ right: { pad: { trigger: 0 }, ray: aimRay([-0.3, 1.1, -0.1], [-1, 1.7, -1.5]) } });
    expect(ui.arrange.held).toBeNull();
    expect(windows.layouts.get("wrist").pose?.pos[2]).toBeCloseTo(1.7);
  });

  it("does not arrange with the menu closed, and arranging and aligning by hand exclude each other", () => {
    const { ui, step, section, app } = withCameras();
    section.setArranging(true);
    step({ right: at(0) });
    expect(ui.arrange.hover).toBeNull();
    openMenu(step);
    section.setArranging(true);
    ui.menu.setAlignByHand(true);
    expect(section.arranging).toBe(false);
    section.setArranging(true);
    expect(ui.menu.alignByHand).toBe(false);
    app.state.closeMenu();
    expect(section.arranging).toBe(false);
    openMenu(step);
    section.setArranging(true);
    step({ right: at(1) });
    app.state.xrExited();
    expect(ui.arrange.held).toBeNull();
  });
});

