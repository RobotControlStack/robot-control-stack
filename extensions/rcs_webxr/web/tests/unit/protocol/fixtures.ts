import { readFileSync } from "node:fs";

/** Directory of the golden fixtures shared with the Python tests. */
export const FIXTURES = new URL("../../../../protocol/fixtures/", import.meta.url);

export function readText(name: string): string {
  return readFileSync(new URL(name, FIXTURES), "utf-8");
}

/** Reads a binary fixture into a fresh ArrayBuffer (offset 0, as a browser WebSocket delivers it). */
export function readBinary(name: string): ArrayBuffer {
  const buf = readFileSync(new URL(name, FIXTURES));
  const out = new ArrayBuffer(buf.byteLength);
  new Uint8Array(out).set(buf);
  return out;
}

export function readJson(name: string): unknown {
  return JSON.parse(readText(name));
}

export function fromBase64(text: string): ArrayBuffer {
  const buf = Buffer.from(text, "base64");
  const out = new ArrayBuffer(buf.byteLength);
  new Uint8Array(out).set(buf);
  return out;
}

export interface IndexEntry {
  readonly name: string;
  readonly type: string;
  readonly file: string;
  readonly expected?: string;
}

export interface InvalidCase {
  readonly name: string;
  readonly code: string;
  readonly direction: "to_server" | "to_browser" | null;
  readonly text?: string;
  readonly binary_base64?: string;
}

export const INDEX = (readJson("index.json") as { messages: IndexEntry[] }).messages;
export const INVALID = (readJson("invalid.json") as { cases: InvalidCase[] }).cases;
