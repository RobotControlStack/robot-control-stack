import { describe, expect, it } from "vitest";

import { FakeSocket, WELCOME } from "../fakes";
import { controller } from "../xr/sources";
import { setup } from "./setup";

describe("AppController shell model", () => {
  it("starts idle with the page parameters", () => {
    const { app } = setup("viewer");
    expect(app.model).toMatchObject({
      deviceName: "Quest",
      requestedRole: "viewer",
      xrSupported: true,
      connection: "idle",
      role: null,
      xr: "none",
      menuOpen: false,
      resetPending: false,
    });
  });

  it("follows the connection through welcome, pong and close", () => {
    const { app, sockets, timers } = setup("viewer");
    app.start();
    const s = sockets[0] as FakeSocket;
    s.open();
    expect(app.model.connection).toBe("handshake");
    s.receive({ ...WELCOME, role: "viewer", mode: "hardware", client_id: 9 });
    expect(app.model).toMatchObject({
      connection: "connected",
      role: "viewer",
      mode: "hardware",
      clientId: 9,
      serverVersion: "0.7.4",
    });
    timers.advance(1000);
    s.receive({ type: "pong", seq: 0, ping_time: 1_765_540_800, time: 5 });
    expect(app.model.rtt?.rtt).toBe(0);
    s.serverClose(4002, "replaced");
    expect(app.model).toMatchObject({ connection: "replaced", role: null, mode: null, rtt: null, lastClose: "4002 replaced" });
  });
});

describe("AppController session events", () => {
  it("sends session events with the headset clock while operator", () => {
    const { app, connect, clock } = setup();
    const s = connect();
    clock.t = 1000.5;
    app.state.xrEntered();
    app.state.trackingReset();
    expect(app.model).toMatchObject({ xr: "visible", resetPending: true });
    expect(app.acknowledgeReset("frame_ok")).toBe(true);
    expect(app.acknowledgeReset("frame_ok")).toBe(false);
    app.state.xrExited();
    expect(s.messagesOf("session")).toEqual([
      { type: "session", event: "xr_entered", reset_answer: null, timestamp: 1000.5 },
      { type: "session", event: "tracking_reset", reset_answer: null, timestamp: 1000.5 },
      { type: "session", event: "reset_acknowledged", reset_answer: "frame_ok", timestamp: 1000.5 },
      { type: "session", event: "xr_exited", reset_answer: null, timestamp: 1000.5 },
    ]);
  });

  it("sends nothing as viewer or while disconnected", () => {
    const viewer = setup();
    const s = viewer.connect("viewer");
    expect(viewer.app.isOperator).toBe(false);
    viewer.app.state.xrEntered();
    expect(s.messagesOf("session")).toEqual([]);

    const offline = setup();
    offline.app.state.xrEntered();
    expect(offline.app.model.xr).toBe("visible");
    expect(offline.sockets).toEqual([]);
  });

  it("replays the running session to a new connection", () => {
    const { app, connect, timers } = setup();
    let s = connect();
    app.state.xrEntered();
    app.state.openMenu();
    s.serverClose(1006);
    app.state.trackingReset();
    timers.advance(1000);
    s = connect();
    expect(s.messagesOf("session").map((m) => m.event)).toEqual(["xr_entered", "menu_opened", "tracking_reset"]);
  });

  it("reports an invalid message instead of throwing", () => {
    const { app, connect, clock, errors } = setup();
    connect();
    clock.t = Number.NaN;
    expect(() => {
      app.state.xrEntered();
    }).not.toThrow();
    expect(errors).toHaveLength(1);
    expect(errors[0]?.message).toMatch(/timestamp/);
  });

  it("wraps non-Error throws", () => {
    const { app, connect, errors } = setup();
    connect();
    app.connection.send = () => {
      throw "boom" as unknown as Error;
    };
    app.state.xrEntered();
    expect(errors[0]?.message).toBe("boom");
  });
});

describe("AppController controls", () => {
  it("toggles the menu with the left menu button and counts presses", () => {
    const { app, connect } = setup();
    const s = connect();
    app.state.xrEntered();
    app.updateControls([controller("left", { menu: true })]);
    expect(app.model).toMatchObject({ menuOpen: true, menuPresses: 1 });
    app.updateControls([controller("left", { menu: true })]);
    app.updateControls([controller("left", { menu: false })]);
    app.updateControls([controller("left", { menu: true })]);
    expect(app.model).toMatchObject({ menuOpen: false, menuPresses: 2 });
    expect(s.messagesOf("session").map((m) => m.event)).toEqual(["xr_entered", "menu_opened", "menu_closed"]);
  });

  it("forgets the menu button state when the session ends", () => {
    const { app } = setup();
    app.state.xrEntered();
    app.updateControls([controller("left", { menu: true })]);
    app.state.xrExited();
    app.state.xrEntered();
    app.updateControls([controller("left", { menu: true })]);
    expect(app.model.menuPresses).toBe(2);
  });
});
