// Builds an AppController on fake socket, timers and clock.

import { AppController } from "../../../src/app/controller";
import type { ShellModel } from "../../../src/app/model";
import type { Role } from "../../../src/app/params";
import { Connection } from "../../../src/net/connection";
import { StaticRobotFrame } from "../../../src/xr/robot-frame";
import type { RobotFrame } from "../../../src/xr/robot-frame";
import { FakeClock, FakeSocket, FakeTimers, WELCOME } from "../fakes";

/** `performance.timeOrigin` of the fake page, ms (2025-12-12T12:00:00Z). */
export const TIME_ORIGIN = 1_765_540_800_000;

export interface Setup {
  app: AppController;
  sockets: FakeSocket[];
  timers: FakeTimers;
  clock: FakeClock;
  changes: ShellModel[];
  errors: Error[];
  /** opens the next socket and completes the handshake with the given granted role */
  connect: (role?: Role) => FakeSocket;
}

export function setup(requested: Role = "operator", robotFrame: RobotFrame = new StaticRobotFrame()): Setup {
  const sockets: FakeSocket[] = [];
  const timers = new FakeTimers();
  const clock = new FakeClock();
  const connection = new Connection({
    url: "ws://test/ws",
    hello: () => ({ device_name: "Quest", role: requested, xr_available: true, cached_assets: [] }),
    createSocket: (url) => {
      const s = new FakeSocket(url);
      sockets.push(s);
      return s;
    },
    timers,
    now: clock.now,
  });
  const app = new AppController({
    params: { deviceName: "Quest", role: requested, wsUrl: "ws://test/ws", wsWarning: null, showFloorInXr: false, debug: false },
    xrSupported: true,
    connection,
    robotFrame,
    now: clock.now,
    timeOrigin: TIME_ORIGIN,
  });
  const changes: ShellModel[] = [];
  const errors: Error[] = [];
  app.events.on("change", (m) => changes.push(m));
  app.events.on("sendError", (e) => errors.push(e));
  const connect = (role: Role = requested): FakeSocket => {
    if (connection.state === "idle") app.start();
    const s = sockets.at(-1) as FakeSocket;
    s.open();
    s.receive({ ...WELCOME, role });
    return s;
  };
  return { app, sockets, timers, clock, changes, errors, connect };
}
