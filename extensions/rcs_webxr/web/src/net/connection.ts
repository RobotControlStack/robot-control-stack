// WebSocket client of the browser app: handshake, version check, ping/pong, reconnect and close codes
// (protocol/README.md sections 3, 4 and 9). Pure logic: the socket, the timers and the clock are injected,
// so the state machine runs in Node tests with fakes.

import {
  CLOSE_PROTOCOL_ERROR,
  CLOSE_REPLACED,
  CLOSE_VERSION_MISMATCH,
  PROTOCOL_VERSION,
  ProtocolError,
  ProtocolVersionError,
  decode,
  encode,
  versionMismatchReason,
} from "../protocol/codec";
import type { Hello, ToBrowserMessage, ToServerMessage, Welcome } from "../protocol/codec";
import { Emitter } from "../util/emitter";
import { truncateUtf8 } from "../util/text";
import { DEFAULT_BACKOFF, backoffDelay } from "./backoff";
import type { BackoffOptions } from "./backoff";
import type { Clock } from "./clock";

/** Encodes a browser-to-server message, all of which are JSON text frames. */
function encodeText(msg: ToServerMessage): string {
  const out = encode(msg);
  /* c8 ignore next: every to-server message is JSON */
  if (typeof out !== "string") throw new ProtocolError("wrong_direction", `${msg.type} is not a text message`);
  return out;
}

/** WebSocket readyState OPEN. */
const OPEN = 1;
/** Close reasons are limited to 123 UTF-8 bytes by the WebSocket API. */
const MAX_CLOSE_REASON_BYTES = 123;

export type ConnectionState =
  /** not started, or stopped by `stop()` */
  | "idle"
  /** the socket is opening */
  | "connecting"
  /** `hello` sent, waiting for `welcome` */
  | "handshake"
  /** `welcome` received; messages flow */
  | "connected"
  /** closed; a reconnect is scheduled */
  | "waiting"
  /** closed with 4001; the page must be reloaded, no automatic reconnect */
  | "version_mismatch"
  /** closed with 4002: another page took over the operator role; no automatic reconnect */
  | "replaced";

/** The subset of the browser WebSocket the connection uses. */
export interface SocketLike {
  binaryType: BinaryType;
  readonly readyState: number;
  readonly bufferedAmount: number;
  onopen: ((ev: Event) => unknown) | null;
  onmessage: ((ev: MessageEvent) => unknown) | null;
  onclose: ((ev: CloseEvent) => unknown) | null;
  onerror: ((ev: Event) => unknown) | null;
  /** the browser only sends JSON text frames */
  send(data: string): void;
  close(code?: number, reason?: string): void;
}

export type SocketFactory = (url: string) => SocketLike;

export interface Timers {
  setTimeout(fn: () => void, ms: number): unknown;
  clearTimeout(id: unknown): void;
  setInterval(fn: () => void, ms: number): unknown;
  clearInterval(id: unknown): void;
}

/** The `hello` fields that the page decides. */
export type HelloInfo = Omit<Hello, "type" | "protocol_version">;

export interface ConnectionOptions {
  readonly url: string;
  /** called before each `hello`, so `xr_available` and `cached_assets` can change between connections */
  readonly hello: () => HelloInfo;
  readonly createSocket: SocketFactory;
  readonly timers: Timers;
  /** headset clock, s */
  readonly now: Clock;
  readonly backoff?: BackoffOptions;
  /** s to wait for `welcome` after the socket opened before giving up and reconnecting; default 5 */
  readonly handshakeTimeout?: number;
}

export interface CloseInfo {
  readonly code: number;
  readonly reason: string;
  /** whether the browser closed the socket (true) or the server / the network did (false) */
  readonly local: boolean;
  /** delay of the scheduled reconnect, s; null when no reconnect follows */
  readonly reconnectIn: number | null;
}

export interface RttInfo {
  /** round-trip time, s */
  readonly rtt: number;
  /** estimated server clock minus headset clock, s */
  readonly offset: number;
}

// a type alias (not an interface) so that it satisfies Emitter's index signature
export type ConnectionEvents = {
  state: ConnectionState;
  welcome: Welcome;
  /** every decoded message after `welcome` except `ping` and `pong`, which the connection handles itself */
  message: ToBrowserMessage;
  rtt: RttInfo;
  closed: CloseInfo;
  /** a frame from the server failed to decode (the connection closes with 4000) */
  protocolError: ProtocolError;
};

/** Browser side of one logical connection to the server, across reconnects. */
export class Connection {
  readonly events = new Emitter<ConnectionEvents>();
  readonly #options: ConnectionOptions;
  #state: ConnectionState = "idle";
  #socket: SocketLike | null = null;
  #welcome: Welcome | null = null;
  #attempt = 0;
  #reconnectTimer: unknown = null;
  #handshakeTimer: unknown = null;
  #pingTimer: unknown = null;
  #pingSeq = 0;
  #lastRtt: RttInfo | null = null;
  #lastClose: CloseInfo | null = null;

  constructor(options: ConnectionOptions) {
    this.#options = options;
  }

  get state(): ConnectionState {
    return this.#state;
  }

  /** The `welcome` of the current connection; null unless connected. */
  get welcome(): Welcome | null {
    return this.#welcome;
  }

  get lastRtt(): RttInfo | null {
    return this.#lastRtt;
  }

  get lastClose(): CloseInfo | null {
    return this.#lastClose;
  }

  /** Bytes queued on the socket but not yet sent (0 without a socket). */
  get bufferedAmount(): number {
    return this.#socket?.bufferedAmount ?? 0;
  }

  /** Connects; a no-op unless idle. */
  start(): void {
    if (this.#state !== "idle") return;
    this.#attempt = 0;
    this.#open();
  }

  /** Connects again at once: after "replaced" or "version_mismatch", or to skip a back-off wait. */
  reconnect(): void {
    this.#teardown(1000, "reconnect");
    this.#attempt = 0;
    this.#open();
  }

  /** Closes the socket (1000) and stops reconnecting. */
  stop(): void {
    this.#teardown(1000, "stopped");
    this.#setState("idle");
  }

  /**
   * Sends a message if connected; returns false (and sends nothing) otherwise. Throws ProtocolError if the
   * message is invalid, so an invalid message never reaches the server.
   */
  send(msg: ToServerMessage): boolean {
    const socket = this.#socket;
    if (this.#state !== "connected" || socket === null || socket.readyState !== OPEN) return false;
    if (msg.type === "hello") throw new ProtocolError("wrong_direction", "hello is sent by the connection itself");
    socket.send(encodeText(msg));
    return true;
  }

  /**
   * Closes with 4000 because the server sent something the page cannot use although it decoded, e.g. a scene
   * transfer that ended with assets missing (protocol/README.md section 6); reconnects as after any protocol
   * error. A no-op without a socket.
   */
  failProtocol(detail: string): void {
    if (this.#socket === null) return;
    this.#protocolError(new ProtocolError("invalid_value", detail));
  }

  // -------------------------------------------------------------------------------------------------------

  #setState(state: ConnectionState): void {
    if (state === this.#state) return;
    this.#state = state;
    this.events.emit("state", state);
  }

  #open(): void {
    this.#setState("connecting");
    let socket: SocketLike;
    try {
      socket = this.#options.createSocket(this.#options.url);
    } catch (err) {
      // e.g. a malformed URL: report it like a failed connection and retry later
      this.#closed({ code: 1006, reason: err instanceof Error ? err.message : String(err), local: true });
      return;
    }
    socket.binaryType = "arraybuffer";
    this.#socket = socket;
    socket.onopen = () => {
      this.#onOpen();
    };
    socket.onmessage = (ev) => {
      this.#onMessage(ev.data);
    };
    socket.onclose = (ev) => {
      this.#detach();
      this.#closed({ code: ev.code, reason: ev.reason, local: false });
    };
    socket.onerror = () => {
      // a close event always follows an error event; it does the bookkeeping
    };
  }

  #onOpen(): void {
    const socket = this.#socket;
    /* c8 ignore next */
    if (socket === null) return;
    this.#setState("handshake");
    const hello: Hello = { type: "hello", protocol_version: PROTOCOL_VERSION, ...this.#options.hello() };
    socket.send(encodeText(hello));
    const timeout = this.#options.handshakeTimeout ?? 5;
    this.#handshakeTimer = this.#options.timers.setTimeout(() => {
      this.#handshakeTimer = null;
      this.#closeLocal(1000, `no welcome within ${String(timeout)} s`);
    }, timeout * 1000);
  }

  #onMessage(data: unknown): void {
    let msg: ToBrowserMessage;
    try {
      if (typeof data !== "string" && !(data instanceof ArrayBuffer)) {
        throw new ProtocolError("malformed", "frame payload must be text or an ArrayBuffer");
      }
      msg = decode(data, { direction: "to_browser" }) as ToBrowserMessage;
    } catch (err) {
      this.#onDecodeError(err);
      return;
    }
    if (this.#state === "handshake") {
      if (msg.type !== "welcome") {
        this.#protocolError(new ProtocolError("invalid_value", `expected welcome, got ${msg.type}`));
        return;
      }
      this.#onWelcome(msg);
      return;
    }
    switch (msg.type) {
      case "welcome":
        this.#protocolError(new ProtocolError("invalid_value", "second welcome on one connection"));
        return;
      case "ping":
        this.#socket?.send(encodeText({ type: "pong", seq: msg.seq, ping_time: msg.time, time: this.#options.now() }));
        return;
      case "pong": {
        const now = this.#options.now();
        this.#lastRtt = { rtt: now - msg.ping_time, offset: msg.time - (msg.ping_time + now) / 2 };
        this.events.emit("rtt", this.#lastRtt);
        return;
      }
      default:
        this.events.emit("message", msg);
    }
  }

  #onDecodeError(err: unknown): void {
    /* c8 ignore next 3: decode only throws ProtocolError */
    if (!(err instanceof ProtocolError)) {
      throw err;
    }
    if (err instanceof ProtocolVersionError) {
      this.events.emit("protocolError", err);
      this.#closeLocal(CLOSE_VERSION_MISMATCH, versionMismatchReason(err.remoteVersion, PROTOCOL_VERSION));
      return;
    }
    this.#protocolError(err);
  }

  #protocolError(err: ProtocolError): void {
    this.events.emit("protocolError", err);
    this.#closeLocal(CLOSE_PROTOCOL_ERROR, `${err.code}: ${err.detail}`);
  }

  #onWelcome(welcome: Welcome): void {
    this.#clearHandshakeTimer();
    this.#welcome = welcome;
    this.#attempt = 0;
    this.#pingSeq = 0;
    this.#setState("connected");
    this.events.emit("welcome", welcome);
    this.#pingTimer = this.#options.timers.setInterval(() => {
      this.#sendPing();
    }, welcome.settings.ping_interval * 1000);
  }

  #sendPing(): void {
    if (this.#state !== "connected") return;
    const seq = this.#pingSeq;
    this.#pingSeq = (this.#pingSeq + 1) % 2 ** 32;
    this.send({ type: "ping", seq, time: this.#options.now() });
  }

  /** Closes the socket from this side and handles the outcome at once (no wait for the close event). */
  #closeLocal(code: number, reason: string): void {
    const text = truncateUtf8(reason, MAX_CLOSE_REASON_BYTES);
    this.#teardown(code, text);
    this.#closed({ code, reason: text, local: true });
  }

  #closed(info: Omit<CloseInfo, "reconnectIn">): void {
    this.#clearTimers();
    this.#socket = null;
    this.#welcome = null;
    let reconnectIn: number | null = null;
    if (info.code === CLOSE_VERSION_MISMATCH) {
      this.#setState("version_mismatch");
    } else if (info.code === CLOSE_REPLACED) {
      this.#setState("replaced");
    } else {
      reconnectIn = backoffDelay(this.#attempt, this.#options.backoff ?? DEFAULT_BACKOFF);
      this.#attempt += 1;
      this.#setState("waiting");
      this.#reconnectTimer = this.#options.timers.setTimeout(() => {
        this.#reconnectTimer = null;
        this.#open();
      }, reconnectIn * 1000);
    }
    this.#lastClose = { ...info, reconnectIn };
    this.events.emit("closed", this.#lastClose);
  }

  /** Detaches and closes the current socket (if any) and cancels all timers, without a state change. */
  #teardown(code: number, reason: string): void {
    this.#clearTimers();
    const socket = this.#socket;
    this.#socket = null;
    this.#welcome = null;
    if (socket === null) return;
    this.#detachSocket(socket);
    try {
      socket.close(code, reason);
    } catch {
      // closing an already closing socket may throw in some implementations; nothing to do
    }
  }

  #detach(): void {
    if (this.#socket !== null) this.#detachSocket(this.#socket);
  }

  #detachSocket(socket: SocketLike): void {
    socket.onopen = null;
    socket.onmessage = null;
    socket.onclose = null;
    socket.onerror = null;
  }

  #clearHandshakeTimer(): void {
    if (this.#handshakeTimer !== null) {
      this.#options.timers.clearTimeout(this.#handshakeTimer);
      this.#handshakeTimer = null;
    }
  }

  #clearTimers(): void {
    this.#clearHandshakeTimer();
    if (this.#reconnectTimer !== null) {
      this.#options.timers.clearTimeout(this.#reconnectTimer);
      this.#reconnectTimer = null;
    }
    if (this.#pingTimer !== null) {
      this.#options.timers.clearInterval(this.#pingTimer);
      this.#pingTimer = null;
    }
  }
}
