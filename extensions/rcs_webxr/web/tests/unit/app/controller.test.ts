import { describe, expect, it } from "vitest";

import { AppController } from "../../../src/app/controller";
import type { ShellModel } from "../../../src/app/model";
import { Connection } from "../../../src/net/connection";
import { FakeClock, FakeSocket, FakeTimers, WELCOME } from "../fakes";

function setup(): { app: AppController; sockets: FakeSocket[]; timers: FakeTimers; changes: ShellModel[] } {
  const sockets: FakeSocket[] = [];
  const timers = new FakeTimers();
  const connection = new Connection({
    url: "ws://test/ws",
    hello: () => ({ device_name: "Quest", role: "viewer", xr_available: false, cached_assets: [] }),
    createSocket: (url) => {
      const s = new FakeSocket(url);
      sockets.push(s);
      return s;
    },
    timers,
    now: new FakeClock().now,
  });
  const app = new AppController({
    params: { deviceName: "Quest", role: "viewer", wsUrl: "ws://test/ws" },
    xrSupported: false,
    connection,
  });
  const changes: ShellModel[] = [];
  app.events.on("change", (m) => changes.push(m));
  return { app, sockets, timers, changes };
}

describe("AppController shell model", () => {
  it("starts idle with the page parameters", () => {
    const { app } = setup();
    expect(app.model).toMatchObject({
      deviceName: "Quest",
      requestedRole: "viewer",
      xrSupported: false,
      connection: "idle",
      role: null,
    });
  });

  it("follows the connection through welcome, pong and close", () => {
    const { app, sockets, timers } = setup();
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
