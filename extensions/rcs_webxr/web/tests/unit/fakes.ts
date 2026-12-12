// Fakes for the injected browser APIs of the pure modules: timers, clock and WebSocket.

import { decode, encode } from "../../src/protocol/codec";
import type { Message, ToBrowserMessage, ToServerMessage, Welcome } from "../../src/protocol/codec";
import type { SocketLike, Timers } from "../../src/net/connection";

interface Timer {
  id: number;
  at: number;
  fn: () => void;
  interval: number | null;
}

/** Manually advanced timers; time in milliseconds. */
export class FakeTimers implements Timers {
  now = 0;
  #next = 1;
  #timers = new Map<number, Timer>();

  setTimeout(fn: () => void, ms: number): number {
    const id = this.#next++;
    this.#timers.set(id, { id, at: this.now + ms, fn, interval: null });
    return id;
  }

  clearTimeout(id: unknown): void {
    this.#timers.delete(id as number);
  }

  setInterval(fn: () => void, ms: number): number {
    const id = this.#next++;
    this.#timers.set(id, { id, at: this.now + ms, fn, interval: ms });
    return id;
  }

  clearInterval(id: unknown): void {
    this.#timers.delete(id as number);
  }

  get pending(): number {
    return this.#timers.size;
  }

  /** Runs every timer due within the next `ms` milliseconds, in order. */
  advance(ms: number): void {
    const end = this.now + ms;
    for (;;) {
      let due: Timer | null = null;
      for (const t of this.#timers.values()) {
        if (t.at <= end && (due === null || t.at < due.at)) due = t;
      }
      if (due === null) break;
      this.now = due.at;
      if (due.interval === null) this.#timers.delete(due.id);
      else due.at += due.interval;
      due.fn();
    }
    this.now = end;
  }
}

/** A WebSocket stand-in: records what the client sends and lets the test play the server. */
export class FakeSocket implements SocketLike {
  binaryType: BinaryType = "blob";
  readyState = 0;
  bufferedAmount = 0;
  onopen: ((ev: Event) => unknown) | null = null;
  onmessage: ((ev: MessageEvent) => unknown) | null = null;
  onclose: ((ev: CloseEvent) => unknown) | null = null;
  onerror: ((ev: Event) => unknown) | null = null;
  readonly sent: string[] = [];
  closedWith: { code: number | undefined; reason: string | undefined } | null = null;

  constructor(readonly url: string) {}

  send(data: string): void {
    if (this.readyState !== 1) throw new Error("send on a socket that is not open");
    this.sent.push(data);
  }

  close(code?: number, reason?: string): void {
    this.closedWith = { code, reason };
    this.readyState = 3;
  }

  /** Decoded messages sent by the client. */
  get messages(): ToServerMessage[] {
    return this.sent.map((s) => decode(s, { direction: "to_server" }) as ToServerMessage);
  }

  messagesOf<T extends ToServerMessage["type"]>(type: T): Extract<ToServerMessage, { type: T }>[] {
    return this.messages.filter((m): m is Extract<ToServerMessage, { type: T }> => m.type === type);
  }

  // --- server side ---

  open(): void {
    this.readyState = 1;
    this.onopen?.({} as Event);
  }

  receive(msg: ToBrowserMessage | Message): void {
    this.receiveRaw(encode(msg));
  }

  receiveRaw(data: unknown): void {
    if (data instanceof Uint8Array) {
      const copy = new ArrayBuffer(data.byteLength);
      new Uint8Array(copy).set(data);
      data = copy;
    }
    this.onmessage?.({ data } as MessageEvent);
  }

  error(): void {
    this.onerror?.({} as Event);
  }

  serverClose(code: number, reason = ""): void {
    this.readyState = 3;
    this.onclose?.({ code, reason } as CloseEvent);
  }
}

export const WELCOME: Welcome = {
  type: "welcome",
  protocol_version: 1,
  role: "operator",
  mode: "simulation",
  client_id: 3,
  server_version: "0.7.4",
  settings: { host: "0.0.0.0", port: 8443, tls: true, stale_input_timeout: 0.2, state_rate: 60, ping_interval: 1 },
};

/** A clock that tests set by hand, in seconds. */
export class FakeClock {
  t = 1_765_540_800;
  readonly now = (): number => this.t;
}
