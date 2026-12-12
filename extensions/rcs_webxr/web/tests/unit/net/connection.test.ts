import { beforeEach, describe, expect, it } from "vitest";

import { Connection } from "../../../src/net/connection";
import type { CloseInfo, ConnectionState } from "../../../src/net/connection";
import { CLOSE_PROTOCOL_ERROR, CLOSE_REPLACED, CLOSE_VERSION_MISMATCH } from "../../../src/protocol/codec";
import type { ToBrowserMessage } from "../../../src/protocol/codec";
import { FakeClock, FakeSocket, FakeTimers, WELCOME } from "../fakes";

class Harness {
  readonly timers = new FakeTimers();
  readonly clock = new FakeClock();
  readonly sockets: FakeSocket[] = [];
  readonly states: ConnectionState[] = [];
  readonly closes: CloseInfo[] = [];
  readonly messages: ToBrowserMessage[] = [];
  readonly errors: string[] = [];
  xrAvailable = false;
  failCreate = false;
  readonly conn: Connection;

  constructor(handshakeTimeout?: number) {
    this.conn = new Connection({
      url: "ws://test/ws",
      hello: () => ({ device_name: "RCSNode", role: "operator", xr_available: this.xrAvailable, cached_assets: [] }),
      createSocket: (url) => {
        if (this.failCreate) throw new SyntaxError("bad url");
        const s = new FakeSocket(url);
        this.sockets.push(s);
        return s;
      },
      timers: this.timers,
      now: this.clock.now,
      ...(handshakeTimeout === undefined ? {} : { handshakeTimeout }),
    });
    this.conn.events.on("state", (s) => this.states.push(s));
    this.conn.events.on("closed", (c) => this.closes.push(c));
    this.conn.events.on("message", (m) => this.messages.push(m));
    this.conn.events.on("protocolError", (e) => this.errors.push(e.code));
  }

  get socket(): FakeSocket {
    const s = this.sockets.at(-1);
    if (s === undefined) throw new Error("no socket");
    return s;
  }

  connect(): FakeSocket {
    this.conn.start();
    this.socket.open();
    this.socket.receive(WELCOME);
    return this.socket;
  }
}

let h: Harness;

beforeEach(() => {
  h = new Harness();
});

describe("handshake", () => {
  it("opens the URL with arraybuffer binary type and sends hello first", () => {
    h.xrAvailable = true;
    h.conn.start();
    expect(h.conn.state).toBe("connecting");
    expect(h.socket.url).toBe("ws://test/ws");
    expect(h.socket.binaryType).toBe("arraybuffer");
    h.socket.open();
    expect(h.conn.state).toBe("handshake");
    expect(h.socket.messages).toEqual([
      { type: "hello", protocol_version: 1, device_name: "RCSNode", role: "operator", xr_available: true, cached_assets: [] },
    ]);
  });

  it("becomes connected on welcome and exposes it", () => {
    const welcomes: unknown[] = [];
    h.conn.events.on("welcome", (w) => welcomes.push(w));
    h.connect();
    expect(h.conn.state).toBe("connected");
    expect(h.conn.welcome).toEqual(WELCOME);
    expect(welcomes).toEqual([WELCOME]);
    expect(h.states).toEqual(["connecting", "handshake", "connected"]);
  });

  it("start is a no-op unless idle", () => {
    h.connect();
    h.conn.start();
    expect(h.sockets).toHaveLength(1);
  });

  it("does not send before welcome", () => {
    h.conn.start();
    expect(h.conn.send({ type: "ping", seq: 0, time: 1 })).toBe(false);
    h.socket.open();
    expect(h.conn.send({ type: "ping", seq: 0, time: 1 })).toBe(false);
    expect(h.socket.sent).toHaveLength(1);
  });

  it("closes with 4000 on a message before welcome and reconnects", () => {
    h.conn.start();
    h.socket.open();
    h.socket.receive({ type: "status", status: { recording: false, last_command: null, text: "" } });
    expect(h.socket.closedWith?.code).toBe(CLOSE_PROTOCOL_ERROR);
    expect(h.socket.closedWith?.reason).toMatch(/^invalid_value: expected welcome, got status/);
    expect(h.conn.state).toBe("waiting");
    expect(h.closes.at(-1)).toMatchObject({ code: 4000, local: true, reconnectIn: 1 });
    expect(h.errors).toEqual(["invalid_value"]);
  });

  it("closes with 4001 and does not reconnect when welcome has another version", () => {
    h.conn.start();
    h.socket.open();
    h.socket.receiveRaw(JSON.stringify({ ...WELCOME, protocol_version: 2 }));
    expect(h.socket.closedWith).toEqual({ code: CLOSE_VERSION_MISMATCH, reason: "protocol version mismatch: server 2, client 1" });
    expect(h.conn.state).toBe("version_mismatch");
    expect(h.closes.at(-1)?.reconnectIn).toBeNull();
    h.timers.advance(60_000);
    expect(h.sockets).toHaveLength(1);
    expect(h.errors).toEqual(["version_mismatch"]);
  });

  it("does not reconnect when the server closes with 4001", () => {
    h.conn.start();
    h.socket.open();
    h.socket.serverClose(CLOSE_VERSION_MISMATCH, "protocol version mismatch: server 2, client 1");
    expect(h.conn.state).toBe("version_mismatch");
    expect(h.conn.lastClose).toEqual({
      code: 4001,
      reason: "protocol version mismatch: server 2, client 1",
      local: false,
      reconnectIn: null,
    });
    h.timers.advance(60_000);
    expect(h.sockets).toHaveLength(1);
  });

  it("gives up waiting for welcome after the handshake timeout", () => {
    h = new Harness(2);
    h.conn.start();
    h.socket.open();
    h.timers.advance(1999);
    expect(h.conn.state).toBe("handshake");
    h.timers.advance(1);
    expect(h.socket.closedWith?.code).toBe(1000);
    expect(h.conn.state).toBe("waiting");
  });

  it("rejects a second welcome", () => {
    const s = h.connect();
    s.receive(WELCOME);
    expect(s.closedWith?.code).toBe(CLOSE_PROTOCOL_ERROR);
    expect(h.conn.state).toBe("waiting");
  });
});

describe("messages", () => {
  it("forwards decoded messages after welcome", () => {
    const s = h.connect();
    const status = { type: "status", status: { recording: true, last_command: "start", text: "rec" } } as const;
    s.receive(status);
    expect(h.messages).toEqual([status]);
  });

  it("closes with 4000 on a frame that does not decode, with a truncated reason", () => {
    const s = h.connect();
    s.receiveRaw(`{"type":"status","status":{"recording":true,"last_command":null,"text":"${"x".repeat(300)}"}}`);
    expect(s.closedWith?.code).toBe(CLOSE_PROTOCOL_ERROR);
    expect(new TextEncoder().encode(s.closedWith?.reason).length).toBeLessThanOrEqual(123);
    expect(s.closedWith?.reason).toMatch(/^invalid_value: status\.status\.text/);
    expect(h.conn.state).toBe("waiting");
  });

  it("closes with 4000 on a message for the server and on a non-text, non-binary payload", () => {
    let s = h.connect();
    s.receiveRaw(JSON.stringify({ type: "session", event: "visible", reset_answer: null, timestamp: 1 }));
    expect(s.closedWith?.reason).toMatch(/^wrong_direction/);
    h.timers.advance(1000);
    s = h.socket;
    s.open();
    s.receive(WELCOME);
    s.receiveRaw({ not: "a frame" });
    expect(s.closedWith?.reason).toMatch(/^malformed/);
  });

  it("decodes binary frames", () => {
    const s = h.connect();
    const poses = new Float32Array([1, 2, 3, 0, 0, 0, 1]);
    s.receive({ type: "state", frame: { scene_id: 5, seq: 1, sim_time: 0.5, poses } });
    expect(h.messages[0]?.type).toBe("state");
  });

  it("send encodes valid messages and throws for invalid ones", () => {
    const s = h.connect();
    expect(h.conn.send({ type: "session", event: "xr_entered", reset_answer: null, timestamp: 2 })).toBe(true);
    expect(s.sent.at(-1)).toBe('{"type":"session","event":"xr_entered","reset_answer":null,"timestamp":2}');
    expect(() => h.conn.send({ type: "session", event: "xr_entered", reset_answer: "realign", timestamp: 2 })).toThrow(
      /reset_answer/,
    );
    expect(() =>
      h.conn.send({ type: "hello", protocol_version: 1, device_name: "x", role: "viewer", xr_available: false, cached_assets: [] }),
    ).toThrow(/hello/);
  });

  it("failProtocol closes with 4000, reports the error and reconnects", () => {
    const socket = h.connect();
    h.conn.failProtocol("scene 3 ended with 1 of 2 assets missing");
    expect(socket.closedWith).toEqual({ code: CLOSE_PROTOCOL_ERROR, reason: "invalid_value: scene 3 ended with 1 of 2 assets missing" });
    expect(h.errors).toEqual(["invalid_value"]);
    expect(h.conn.state).toBe("waiting");
    h.conn.failProtocol("again");
    expect(h.errors).toHaveLength(1);
  });

  it("reports the socket's buffered amount", () => {
    expect(h.conn.bufferedAmount).toBe(0);
    const s = h.connect();
    s.bufferedAmount = 1234;
    expect(h.conn.bufferedAmount).toBe(1234);
  });
});

describe("ping and pong", () => {
  it("answers a server ping at once", () => {
    const s = h.connect();
    h.clock.t = 1000.25;
    s.receive({ type: "ping", seq: 7, time: 55.5 });
    expect(s.messages.at(-1)).toEqual({ type: "pong", seq: 7, ping_time: 55.5, time: 1000.25 });
    expect(h.messages).toEqual([]);
  });

  it("pings every ping_interval and computes rtt and offset from pongs", () => {
    const s = h.connect();
    const rtts: unknown[] = [];
    h.conn.events.on("rtt", (r) => rtts.push(r));
    h.clock.t = 100;
    h.timers.advance(999);
    expect(s.messagesOf("ping")).toEqual([]);
    h.timers.advance(1);
    expect(s.messagesOf("ping")).toEqual([{ type: "ping", seq: 0, time: 100 }]);
    h.timers.advance(1000);
    expect(s.messagesOf("ping").map((p) => p.seq)).toEqual([0, 1]);
    // server clock is 50 s ahead; one-way delay 10 ms
    h.clock.t = 100.02;
    s.receive({ type: "pong", seq: 0, ping_time: 100, time: 150.01 });
    expect(rtts).toHaveLength(1);
    expect(h.conn.lastRtt?.rtt).toBeCloseTo(0.02, 9);
    expect(h.conn.lastRtt?.offset).toBeCloseTo(50, 9);
  });

  it("uses the server's ping interval", () => {
    const s = h.connect();
    s.receive({ type: "status", status: { recording: false, last_command: null, text: "" } });
    h.conn.stop();
    h.conn.start();
    h.socket.open();
    h.socket.receive({ ...WELCOME, settings: { ...WELCOME.settings, ping_interval: 0.25 } });
    h.timers.advance(1000);
    expect(h.socket.messagesOf("ping")).toHaveLength(4);
  });
});

describe("close and reconnect", () => {
  it("reconnects with a back-off of 1, 2, 4, 8, 10, 10 s and resets it after welcome", () => {
    h.conn.start();
    const delays: (number | null)[] = [];
    for (let i = 0; i < 6; i++) {
      h.socket.serverClose(1006);
      delays.push(h.conn.lastClose?.reconnectIn ?? null);
      expect(h.conn.state).toBe("waiting");
      const before = h.sockets.length;
      h.timers.advance((delays.at(-1) ?? 0) * 1000 - 1);
      expect(h.sockets).toHaveLength(before);
      h.timers.advance(1);
      expect(h.sockets).toHaveLength(before + 1);
    }
    expect(delays).toEqual([1, 2, 4, 8, 10, 10]);
    h.socket.open();
    h.socket.receive(WELCOME);
    h.socket.serverClose(1001, "server shuts down");
    expect(h.conn.lastClose).toEqual({ code: 1001, reason: "server shuts down", local: false, reconnectIn: 1 });
  });

  it("stops pinging after a close", () => {
    const s = h.connect();
    s.serverClose(1006);
    h.timers.advance(900);
    expect(s.messagesOf("ping")).toEqual([]);
  });

  it("does not reconnect after 4002 until reconnect() is called", () => {
    const s = h.connect();
    s.serverClose(CLOSE_REPLACED, "replaced by a new connection");
    expect(h.conn.state).toBe("replaced");
    expect(h.conn.welcome).toBeNull();
    h.timers.advance(60_000);
    expect(h.sockets).toHaveLength(1);
    h.conn.reconnect();
    expect(h.sockets).toHaveLength(2);
    expect(h.conn.state).toBe("connecting");
  });

  it("reconnect() closes an open socket and connects at once", () => {
    const s = h.connect();
    h.conn.reconnect();
    expect(s.closedWith).toEqual({ code: 1000, reason: "reconnect" });
    expect(h.sockets).toHaveLength(2);
    // events of the old socket are ignored
    s.serverClose(1000);
    expect(h.conn.state).toBe("connecting");
  });

  it("stop() closes, cancels timers and stays idle", () => {
    const s = h.connect();
    h.conn.stop();
    expect(s.closedWith).toEqual({ code: 1000, reason: "stopped" });
    expect(h.conn.state).toBe("idle");
    expect(h.timers.pending).toBe(0);
    h.timers.advance(60_000);
    expect(h.sockets).toHaveLength(1);
    h.conn.stop();
    expect(h.conn.state).toBe("idle");
  });

  it("treats an error followed by close like any other close", () => {
    h.conn.start();
    h.socket.error();
    h.socket.serverClose(1006);
    expect(h.conn.state).toBe("waiting");
  });

  it("retries when the socket cannot be created", () => {
    h.failCreate = true;
    h.conn.start();
    expect(h.conn.state).toBe("waiting");
    expect(h.conn.lastClose).toMatchObject({ code: 1006, reason: "bad url", local: true });
    h.failCreate = false;
    h.timers.advance(1000);
    expect(h.sockets).toHaveLength(1);
  });

  it("survives a socket whose close() throws", () => {
    const s = h.connect();
    s.close = () => {
      throw new Error("already closing");
    };
    h.conn.stop();
    expect(h.conn.state).toBe("idle");
  });
});
