import { beforeEach, describe, expect, it } from "vitest";

import { AppState } from "../../../src/app/app-state";
import type { AppStateSnapshot, SessionChange } from "../../../src/app/app-state";

let state: AppState;
let events: string[];
let snapshots: AppStateSnapshot[];

function names(changes: SessionChange[]): string[] {
  return changes.map((c) => (c.resetAnswer === null ? c.event : `${c.event}:${c.resetAnswer}`));
}

beforeEach(() => {
  state = new AppState();
  events = [];
  snapshots = [];
  state.events.on("session", (c) => events.push(...names([c])));
  state.events.on("change", (s) => snapshots.push(s));
});

describe("AppState", () => {
  it("starts outside XR, menu closed, no reset pending", () => {
    expect(state.snapshot).toEqual({ xr: "none", menuOpen: false, resetPending: false });
    expect(state.inXr).toBe(false);
    expect(state.holdTriggers).toBe(false);
  });

  it("reports entering and leaving a session once each", () => {
    state.xrEntered();
    state.xrEntered();
    expect(state.xr).toBe("visible");
    state.xrExited();
    state.xrExited();
    expect(events).toEqual(["xr_entered", "xr_exited"]);
    expect(snapshots.map((s) => s.xr)).toEqual(["visible", "none"]);
  });

  it("maps visibility changes, with visible-blurred as hidden, and reports only changes", () => {
    state.setVisibility("hidden");
    expect(events).toEqual([]);
    state.xrEntered();
    state.setVisibility("visible");
    state.setVisibility("visible-blurred");
    state.setVisibility("hidden");
    state.setVisibility("visible");
    expect(events).toEqual(["xr_entered", "hidden", "visible"]);
  });

  it("opens and closes the menu only in a session, and holds the triggers while open", () => {
    state.openMenu();
    state.toggleMenu();
    expect(state.menuOpen).toBe(false);
    state.xrEntered();
    state.toggleMenu();
    expect(state.menuOpen).toBe(true);
    expect(state.holdTriggers).toBe(true);
    state.openMenu();
    state.toggleMenu();
    state.closeMenu();
    expect(state.holdTriggers).toBe(false);
    expect(events).toEqual(["xr_entered", "menu_opened", "menu_closed"]);
  });

  it("holds after a tracking reset until acknowledged", () => {
    state.trackingReset();
    expect(state.resetPending).toBe(false);
    expect(state.acknowledgeReset("frame_ok")).toBe(false);
    state.xrEntered();
    state.trackingReset();
    expect(state.holdTriggers).toBe(true);
    state.trackingReset();
    expect(state.acknowledgeReset("frame_ok")).toBe(true);
    expect(state.holdTriggers).toBe(false);
    expect(state.acknowledgeReset("frame_ok")).toBe(false);
    expect(events).toEqual(["xr_entered", "tracking_reset", "tracking_reset", "reset_acknowledged:frame_ok"]);
  });

  it("opens the menu after the answer realign", () => {
    state.xrEntered();
    state.trackingReset();
    state.acknowledgeReset("realign");
    expect(state.snapshot).toEqual({ xr: "visible", menuOpen: true, resetPending: false });
    expect(state.holdTriggers).toBe(true);
    expect(events).toEqual(["xr_entered", "tracking_reset", "reset_acknowledged:realign", "menu_opened"]);
  });

  it("ends menu and pending reset with the session, and starts the next session clean", () => {
    state.xrEntered();
    state.openMenu();
    state.trackingReset();
    state.setVisibility("hidden");
    state.xrExited();
    expect(state.snapshot).toEqual({ xr: "none", menuOpen: false, resetPending: false });
    state.xrEntered();
    expect(state.snapshot).toEqual({ xr: "visible", menuOpen: false, resetPending: false });
  });

  it("replays the current state for a new connection", () => {
    expect(names(state.replay())).toEqual([]);
    state.xrEntered();
    expect(names(state.replay())).toEqual(["xr_entered"]);
    state.setVisibility("hidden");
    state.openMenu();
    state.trackingReset();
    expect(names(state.replay())).toEqual(["xr_entered", "hidden", "menu_opened", "tracking_reset"]);
  });
});
