import { describe, expect, it } from "vitest";

import { FakeSocket, WELCOME } from "../fakes";
import { MAX_BUFFERED_BYTES } from "../../../src/app/controller";
import { frameSample } from "../xr/sources";
import { TIME_ORIGIN, setup } from "./setup";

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

  it("shows the video link state and reports only changes", () => {
    const { app, changes } = setup("viewer");
    expect(app.model.video).toBe("off");
    app.setVideoState("connecting");
    app.setVideoState("connecting");
    app.setVideoState("connected");
    expect(changes.map((m) => m.video)).toEqual(["connecting", "connected"]);
  });

  it("shows the camera windows' summary and reports only changes", () => {
    const { app, changes } = setup("viewer");
    app.setCameraSummary({ windows: 2, noSignal: 0 });
    app.setCameraSummary({ windows: 2, noSignal: 0 });
    app.setCameraSummary({ windows: 2, noSignal: 1 });
    expect(changes.map((m) => m.cameras)).toEqual([
      { windows: 2, noSignal: 0 },
      { windows: 2, noSignal: 1 },
    ]);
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
    const frame = (menu: boolean): void => {
      app.onXrFrame(frameSample({ left: { pad: { menu } } }));
    };
    frame(true);
    expect(app.model).toMatchObject({ menuOpen: true, menuPresses: 1 });
    frame(true);
    frame(false);
    frame(true);
    expect(app.model).toMatchObject({ menuOpen: false, menuPresses: 2 });
    expect(s.messagesOf("session").map((m) => m.event)).toEqual(["xr_entered", "menu_opened", "menu_closed"]);
    // the menu button is not part of the input
    expect(JSON.stringify(s.messagesOf("input"))).not.toMatch(/menu/);
  });

  it("forgets the menu button state when the session ends", () => {
    const { app } = setup();
    app.state.xrEntered();
    app.onXrFrame(frameSample({ left: { pad: { menu: true } } }));
    app.state.xrExited();
    app.state.xrEntered();
    app.onXrFrame(frameSample({ left: { pad: { menu: true } } }));
    expect(app.model.menuPresses).toBe(2);
  });
});

describe("AppController input", () => {
  const RIGHT = { pad: { trigger: 0.75, squeeze: 0.5, primary: true }, grip: { position: [0.1, 1, -0.4] as [number, number, number] } };

  it("sends one input per XR frame as operator in a session, with seq and the frame time", () => {
    const { app, connect } = setup();
    const s = connect();
    expect(app.onXrFrame(frameSample({ time: 5, right: RIGHT }))).toBeNull();
    app.state.xrEntered();
    app.onXrFrame(frameSample({ time: 12.5, right: RIGHT }));
    app.onXrFrame(frameSample({ time: 23.5, right: RIGHT }));
    const inputs = s.messagesOf("input");
    expect(inputs.map((m) => m.seq)).toEqual([0, 1]);
    expect(inputs[0]?.timestamp).toBeCloseTo((TIME_ORIGIN + 12.5) / 1000, 6);
    expect(inputs[0]?.right).toMatchObject({ index_trigger: 0.75, hand_trigger: 0.5, tracked: true });
    expect(inputs[0]?.right.pos[0]).toBeCloseTo(0.4, 9);
    expect(inputs[0]?.buttons).toEqual({ A: true, B: false, X: false, Y: false });
    expect(app.inputsSent).toBe(2);
  });

  it("sends no input as viewer or while disconnected, and none after leaving the session", () => {
    const viewer = setup();
    const vs = viewer.connect("viewer");
    viewer.app.state.xrEntered();
    expect(viewer.app.onXrFrame(frameSample({ right: RIGHT }))).toBeNull();
    expect(vs.messagesOf("input")).toEqual([]);

    const { app, connect } = setup();
    app.state.xrEntered();
    expect(app.onXrFrame(frameSample({ right: RIGHT }))).toBeNull();
    const s = connect();
    app.onXrFrame(frameSample({ right: RIGHT }));
    app.state.xrExited();
    app.onXrFrame(frameSample({ right: RIGHT }));
    expect(s.messagesOf("input")).toHaveLength(1);
  });

  it("forces the index triggers to 0 while the menu is open or a reset is pending", () => {
    const { app, connect } = setup();
    const s = connect();
    app.state.xrEntered();
    const trigger = (): number | undefined => app.onXrFrame(frameSample({ right: RIGHT }))?.right.index_trigger;
    expect(trigger()).toBe(0.75);
    app.state.openMenu();
    expect(trigger()).toBe(0);
    app.state.closeMenu();
    app.state.trackingReset();
    expect(trigger()).toBe(0);
    app.acknowledgeReset("frame_ok");
    // teleop resumes with the triggers released: one input with 0 first, then the real value
    expect(trigger()).toBe(0);
    expect(trigger()).toBe(0.75);
    app.state.trackingReset();
    app.acknowledgeReset("realign");
    expect(trigger()).toBe(0);
    expect(s.messagesOf("input").map((m) => m.right.index_trigger)).toEqual([0.75, 0, 0, 0, 0.75, 0]);
  });

  it("sends the face buttons as released while the menu is open and a held button stays released after", () => {
    const { app, connect } = setup();
    connect();
    app.state.xrEntered();
    const send = (right: { primary?: boolean; secondary?: boolean }, left: { primary?: boolean } = {}) =>
      app.onXrFrame(frameSample({ right: { pad: { trigger: 0.75, ...right } }, left: { pad: left } }));
    expect(send({ primary: true })?.buttons).toEqual({ A: true, B: false, X: false, Y: false });
    app.state.openMenu();
    expect(send({ primary: true, secondary: true }, { primary: true })?.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    // X released inside the menu: free again after it
    expect(send({ primary: true, secondary: true })?.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    app.state.closeMenu();
    const first = send({ primary: true, secondary: false });
    expect(first?.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    expect(first?.right.index_trigger).toBe(0);
    expect(send({ primary: true }, { primary: true })?.buttons).toEqual({ A: false, B: false, X: true, Y: false });
    // A is let go and pressed again: now it is a real press
    expect(send({})?.buttons.A).toBe(false);
    expect(send({ primary: true })?.buttons.A).toBe(true);
  });

  it("keeps the trigger release pending until an input was actually sent", () => {
    const { app, connect } = setup();
    const s = connect();
    app.state.xrEntered();
    app.state.openMenu();
    app.onXrFrame(frameSample({ right: RIGHT }));
    app.state.closeMenu();
    s.bufferedAmount = MAX_BUFFERED_BYTES + 1;
    expect(app.onXrFrame(frameSample({ right: RIGHT }))).toBeNull();
    s.bufferedAmount = 0;
    expect(app.onXrFrame(frameSample({ right: RIGHT }))?.right.index_trigger).toBe(0);
    expect(app.onXrFrame(frameSample({ right: RIGHT }))?.right.index_trigger).toBe(0.75);
  });

  it("restarts seq at 0 on a new connection and replays the session first", () => {
    const { app, connect, timers } = setup();
    let s = connect();
    app.state.xrEntered();
    app.onXrFrame(frameSample({}));
    app.onXrFrame(frameSample({}));
    s.serverClose(1006);
    expect(app.onXrFrame(frameSample({}))).toBeNull();
    timers.advance(1000);
    s = connect();
    app.onXrFrame(frameSample({}));
    expect(s.messagesOf("input").map((m) => m.seq)).toEqual([0]);
    expect(s.messages.map((m) => m.type)).toEqual(["hello", "session", "input"]);
  });

  it("skips frames while the socket is backed up, without using up a seq", () => {
    const { app, connect } = setup();
    const s = connect();
    app.state.xrEntered();
    s.bufferedAmount = MAX_BUFFERED_BYTES + 1;
    expect(app.onXrFrame(frameSample({}))).toBeNull();
    expect(app.inputsSkipped).toBe(1);
    s.bufferedAmount = 0;
    expect(app.onXrFrame(frameSample({}))?.seq).toBe(0);
  });

  it("reports the input rate once per second of frame time", () => {
    const { app, connect } = setup();
    connect();
    app.state.xrEntered();
    for (let i = 0; i <= 90; i++) app.onXrFrame(frameSample({ time: 1000 + (i * 1000) / 90 }));
    expect(app.model.inputRate).toBeCloseTo(90, 6);
    app.state.xrExited();
    expect(app.model.inputRate).toBeNull();
  });

  it("does not advance seq when a send fails", () => {
    const { app, connect, clock, errors } = setup();
    connect();
    app.state.xrEntered();
    expect(app.onXrFrame(frameSample({ time: Number.NaN }))).toBeNull();
    expect(errors[0]?.message).toMatch(/timestamp/);
    clock.t = 1;
    expect(app.onXrFrame(frameSample({ time: 1 }))?.seq).toBe(0);
  });
});

describe("AppController alignment", () => {
  const EVENT = { method: "manual" as const, pose: [1, 2, 3, 0, 0, 0, 1] as const, persistent: true, final: true };

  it("sends alignment only in a session as operator and replays the last one to a new connection", () => {
    const { app, connect, clock, timers } = setup();
    let s = connect();
    expect(app.sendAlignment(EVENT)).toBe(false);
    app.state.xrEntered();
    clock.t = 77;
    expect(app.sendAlignment(EVENT)).toBe(true);
    expect(s.messagesOf("alignment")).toEqual([
      {
        type: "alignment",
        alignment: { robot_pose: { pos: [1, 2, 3], rot: [0, 0, 0, 1] }, method: "manual", persistent: true, timestamp: 77 },
      },
    ]);
    s.serverClose(1006);
    expect(app.sendAlignment(EVENT)).toBe(false);
    timers.advance(1000);
    s = connect();
    expect(s.messages.map((m) => m.type)).toEqual(["hello", "session", "alignment"]);
    app.state.xrExited();
    timers.advance(1);
    s.serverClose(1006);
    timers.advance(1000);
    s = connect();
    expect(s.messages.map((m) => m.type)).toEqual(["hello"]);
  });

  it("does not send alignment as a viewer", () => {
    const { app, connect } = setup("viewer");
    const s = connect();
    app.state.xrEntered();
    expect(app.sendAlignment(EVENT)).toBe(false);
    expect(s.messagesOf("alignment")).toEqual([]);
  });

  it("rate-limits offset alignments to 10 per second and always sends the final one", () => {
    const { app, connect, clock } = setup();
    const s = connect();
    app.state.xrEntered();
    const offset = (x: number, final = false) => ({ method: "offset" as const, pose: [x, 0, 0, 0, 0, 0, 1] as const, persistent: false, final });
    clock.t = 100;
    expect(app.sendAlignment(offset(1))).toBe(true);
    clock.t = 100.03;
    expect(app.sendAlignment(offset(2))).toBe(false);
    clock.t = 100.06;
    expect(app.sendAlignment(offset(3))).toBe(false);
    app.onXrFrame(frameSample({}));
    expect(s.messagesOf("alignment")).toHaveLength(1);
    clock.t = 100.1;
    app.onXrFrame(frameSample({}));
    expect(s.messagesOf("alignment").map((m) => m.alignment.robot_pose.pos[0])).toEqual([1, 3]);
    clock.t = 100.12;
    expect(app.sendAlignment(offset(4, true))).toBe(true);
    expect(s.messagesOf("alignment").map((m) => m.alignment.robot_pose.pos[0])).toEqual([1, 3, 4]);
    clock.t = 101;
    app.onXrFrame(frameSample({}));
    expect(s.messagesOf("alignment")).toHaveLength(3);
  });
});

describe("AppController feedback messages", () => {
  it("keeps the last status, clears it on close, and forwards haptic commands", () => {
    const { app, connect } = setup();
    const s = connect();
    const haptics: unknown[] = [];
    app.events.on("haptic", (h) => haptics.push(h));
    s.receive({ type: "status", status: { recording: true, last_command: "start", text: "ep 1" } });
    expect(app.model.status).toEqual({ recording: true, last_command: "start", text: "ep 1" });
    const cmd = { hand: "both" as const, strength: 1, duration: 0.1, pulses: 2, gap: 0.05 };
    s.receive({ type: "haptic", haptic: cmd });
    expect(haptics).toEqual([cmd]);
    s.serverClose(1006);
    expect(app.model.status).toBeNull();
  });
});
