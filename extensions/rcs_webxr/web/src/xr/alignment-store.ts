// What the page remembers about the alignment between sessions, in `localStorage` per server (host and
// port of the WebSocket): the persistent anchor handle of the placed frame, the offset on top of it, and the
// "Keep level" option. Storage errors (private mode, quota, disabled storage) are swallowed: alignment then
// simply does not persist.

import { ZERO_OFFSET, parseOffset } from "./offset";
import type { FrameOffset } from "./offset";

/** The parts of `Storage` used here. */
export interface KeyValueStore {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
  removeItem(key: string): void;
}

export interface StoredAlignment {
  /** persistent anchor handle (UUID) of the placed frame; null: none */
  readonly handle: string | null;
  readonly offset: FrameOffset;
  readonly keepLevel: boolean;
}

export const DEFAULT_STORED: StoredAlignment = { handle: null, offset: ZERO_OFFSET, keepLevel: true };

const VERSION = 1;

export function storageKey(server: string): string {
  return `rcs_webxr.alignment.${server}`;
}

/** The server part of the key: host and port of the WebSocket URL (the URL itself if it does not parse). */
export function serverKey(wsUrl: string): string {
  try {
    return new URL(wsUrl).host;
  } catch {
    return wsUrl;
  }
}

/** A stored record, or null if it is missing or not one of ours. */
export function parseStored(text: string | null): StoredAlignment | null {
  if (text === null) return null;
  let value: unknown;
  try {
    value = JSON.parse(text);
  } catch {
    return null;
  }
  if (typeof value !== "object" || value === null) return null;
  const r = value as Record<string, unknown>;
  if (r.version !== VERSION) return null;
  const offset = parseOffset(r.offset);
  const handle = r.handle;
  if (offset === null || (handle !== null && (typeof handle !== "string" || handle === "")) || typeof r.keepLevel !== "boolean") return null;
  return { handle, offset, keepLevel: r.keepLevel };
}

export class AlignmentStore {
  readonly #store: KeyValueStore | null;
  readonly #key: string;

  /** `store` null: nothing persists (e.g. no localStorage). */
  constructor(store: KeyValueStore | null, server: string) {
    this.#store = store;
    this.#key = storageKey(server);
  }

  load(): StoredAlignment {
    try {
      return parseStored(this.#store?.getItem(this.#key) ?? null) ?? DEFAULT_STORED;
    } catch {
      return DEFAULT_STORED;
    }
  }

  /** Changes some fields of the stored record. */
  update(patch: Partial<StoredAlignment>): void {
    const next = { ...this.load(), ...patch };
    try {
      this.#store?.setItem(this.#key, JSON.stringify({ version: VERSION, ...next }));
    } catch {
      // storage full or disabled: alignment does not persist
    }
  }

  clear(): void {
    try {
      this.#store?.removeItem(this.#key);
    } catch {
      // as above
    }
  }
}
