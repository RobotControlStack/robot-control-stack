// A small WebSocket server that plays the rcs_webxr server for end-to-end tests: it does the handshake with
// the same codec as the app, answers pings and records every message the browser sends.
//
// Tests that need the real Python server instead pass its URL to the page with `?ws=` (see tests/README.md).

import type { AddressInfo } from "node:net";

import { WebSocketServer } from "ws";
import type { RawData, WebSocket } from "ws";

import { PROTOCOL_VERSION, decode, encode } from "../../../src/protocol/codec";
import type { Hello, Input, Message, Session, ToServerMessage, Welcome } from "../../../src/protocol/codec";

export interface MockServerOptions {
  /** fields of `welcome` to override; `role` defaults to the requested role */
  readonly welcome?: Partial<Omit<Welcome, "type">>;
  /**
   * Called with each `hello`. Return false to skip the default welcome (e.g. to close with 4001 or to send
   * something else first).
   */
  readonly onHello?: (conn: MockConnection, hello: Hello) => boolean | undefined;
  /** answer the browser's pings (default true) */
  readonly answerPings?: boolean;
}

export interface CloseRecord {
  readonly code: number;
  readonly reason: string;
}

const DEFAULT_SETTINGS: Welcome["settings"] = {
  host: "127.0.0.1",
  port: 8443,
  tls: false,
  stale_input_timeout: 0.2,
  state_rate: 60,
  ping_interval: 1,
};

function text(data: RawData): string {
  if (Array.isArray(data)) return Buffer.concat(data).toString("utf-8");
  if (data instanceof ArrayBuffer) return Buffer.from(data).toString("utf-8");
  return data.toString("utf-8");
}

/** Resolves when `predicate` returns a value other than undefined, polling every 10 ms. */
export async function waitUntil<T>(predicate: () => T | undefined, timeoutMs = 5000, what = "condition"): Promise<T> {
  const end = Date.now() + timeoutMs;
  for (;;) {
    const value = predicate();
    if (value !== undefined) return value;
    if (Date.now() > end) throw new Error(`timed out after ${String(timeoutMs)} ms waiting for ${what}`);
    await new Promise((resolve) => setTimeout(resolve, 10));
  }
}

/** One browser connection as the mock server sees it. */
export class MockConnection {
  readonly socket: WebSocket;
  /** 0 for the first connection of the server, then 1, 2, ... */
  readonly index: number;
  /** builds the default `welcome` for a `hello` on this connection */
  readonly welcome: (hello: Hello) => Welcome;
  hello: Hello | null = null;
  /** every decoded message from the browser, `hello` included, in order */
  readonly received: ToServerMessage[] = [];
  /** frames that failed to decode (should stay empty) */
  readonly invalid: string[] = [];
  close: CloseRecord | null = null;
  readonly #listeners = new Set<(msg: ToServerMessage) => void>();

  constructor(socket: WebSocket, index: number, welcome: (hello: Hello, conn: MockConnection) => Welcome) {
    this.socket = socket;
    this.index = index;
    this.welcome = (hello) => welcome(hello, this);
  }

  send(msg: Message): void {
    this.socket.send(encode(msg));
  }

  sendRaw(data: string): void {
    this.socket.send(data);
  }

  /** Sends one binary frame as it is (e.g. a pre-encoded `asset` or `state` frame from a fixture). */
  sendBinary(data: Uint8Array): void {
    this.socket.send(data, { binary: true });
  }

  /** Closes the connection from the server side. */
  closeWith(code: number, reason = ""): void {
    this.socket.close(code, reason);
  }

  /** Calls `listener` with every message decoded after this call; returns a function that removes it. */
  onMessage(listener: (msg: ToServerMessage) => void): () => void {
    this.#listeners.add(listener);
    return () => {
      this.#listeners.delete(listener);
    };
  }

  /** Delivers a decoded message to the listeners (called by the server). */
  notify(msg: ToServerMessage): void {
    for (const listener of [...this.#listeners]) listener(msg);
  }

  get inputs(): Input[] {
    return this.received.filter((m): m is Input => m.type === "input");
  }

  get sessions(): Session[] {
    return this.received.filter((m): m is Session => m.type === "session");
  }

  get sessionEvents(): Session["event"][] {
    return this.sessions.map((s) => s.event);
  }

  of<T extends ToServerMessage["type"]>(type: T): Extract<ToServerMessage, { type: T }>[] {
    return this.received.filter((m): m is Extract<ToServerMessage, { type: T }> => m.type === type);
  }

  /** Waits for a message (received after `from`, an index into `received`) that matches `predicate`. */
  async waitFor<T extends ToServerMessage>(
    predicate: (m: ToServerMessage) => m is T,
    options?: { from?: number; timeoutMs?: number },
  ): Promise<T>;
  async waitFor(predicate: (m: ToServerMessage) => boolean, options?: { from?: number; timeoutMs?: number }): Promise<ToServerMessage>;
  async waitFor(
    predicate: (m: ToServerMessage) => boolean,
    options: { from?: number; timeoutMs?: number } = {},
  ): Promise<ToServerMessage> {
    const from = options.from ?? 0;
    return waitUntil(() => this.received.slice(from).find(predicate), options.timeoutMs, "a matching message");
  }

  /** Waits for the next `input` after the ones received so far (optionally matching `predicate`). */
  async nextInput(predicate: (m: Input) => boolean = () => true, timeoutMs = 5000): Promise<Input> {
    const from = this.received.length;
    return this.waitFor((m): m is Input => m.type === "input" && predicate(m), { from, timeoutMs });
  }

  /** Waits for a `session` with `event` among all messages received (also earlier ones). */
  async waitForSession(event: Session["event"], timeoutMs = 5000): Promise<Session> {
    return this.waitFor((m): m is Session => m.type === "session" && m.event === event, { timeoutMs });
  }

  /** Waits for a `session` with `event` received after this call. */
  async nextSession(event: Session["event"], timeoutMs = 5000): Promise<Session> {
    const from = this.received.length;
    return this.waitFor((m): m is Session => m.type === "session" && m.event === event, { from, timeoutMs });
  }

  async waitForClose(timeoutMs = 5000): Promise<CloseRecord> {
    return waitUntil(() => this.close ?? undefined, timeoutMs, "the connection to close");
  }
}

export class MockServer {
  readonly connections: MockConnection[] = [];
  readonly #wss: WebSocketServer;
  readonly #options: MockServerOptions;

  private constructor(wss: WebSocketServer, options: MockServerOptions) {
    this.#wss = wss;
    this.#options = options;
    wss.on("connection", (socket) => {
      this.#accept(socket);
    });
  }

  /** Starts a server on a free port of 127.0.0.1, endpoint `/ws`. */
  static async start(options: MockServerOptions = {}): Promise<MockServer> {
    const wss = new WebSocketServer({ host: "127.0.0.1", port: 0, path: "/ws" });
    await new Promise<void>((resolve, reject) => {
      wss.once("listening", resolve);
      wss.once("error", reject);
    });
    return new MockServer(wss, options);
  }

  get url(): string {
    const { port } = this.#wss.address() as AddressInfo;
    return `ws://127.0.0.1:${String(port)}/ws`;
  }

  /** The newest connection. */
  get last(): MockConnection {
    const conn = this.connections.at(-1);
    if (conn === undefined) throw new Error("no connection yet");
    return conn;
  }

  /** Waits until connection number `index` (0-based) has sent its `hello`. */
  async connection(index = 0, timeoutMs = 5000): Promise<MockConnection> {
    return waitUntil(
      () => {
        const conn = this.connections[index];
        return conn?.hello != null ? conn : undefined;
      },
      timeoutMs,
      `connection ${String(index)}`,
    );
  }

  /** The `welcome` the server answers `hello` with on `conn`. */
  welcomeFor(hello: Hello, conn: MockConnection): Welcome {
    return {
      type: "welcome",
      protocol_version: PROTOCOL_VERSION,
      role: hello.role,
      mode: "simulation",
      client_id: conn.index,
      server_version: "0.0.0-mock",
      settings: DEFAULT_SETTINGS,
      ...this.#options.welcome,
    };
  }

  #accept(socket: WebSocket): void {
    const conn = new MockConnection(socket, this.connections.length, (hello, c) => this.welcomeFor(hello, c));
    this.connections.push(conn);
    socket.on("close", (code, reason) => {
      conn.close = { code, reason: reason.toString("utf-8") };
    });
    socket.on("message", (data, isBinary) => {
      const frame = text(data);
      let msg: ToServerMessage;
      try {
        if (isBinary) throw new Error("binary frame from the browser");
        msg = decode(frame, { direction: "to_server" }) as ToServerMessage;
      } catch (err) {
        conn.invalid.push(`${frame}: ${String(err)}`);
        return;
      }
      conn.received.push(msg);
      conn.notify(msg);
      if (msg.type === "hello") {
        conn.hello = msg;
        if (this.#options.onHello?.(conn, msg) === false) return;
        conn.send(this.welcomeFor(msg, conn));
        conn.send({ type: "status", status: { recording: false, last_command: null, text: "mock server" } });
      } else if (msg.type === "ping" && this.#options.answerPings !== false) {
        conn.send({ type: "pong", seq: msg.seq, ping_time: msg.time, time: Date.now() / 1000 });
      }
    });
  }

  async close(): Promise<void> {
    for (const client of this.#wss.clients) client.terminate();
    await new Promise<void>((resolve) => {
      this.#wss.close(() => {
        resolve();
      });
    });
  }
}
