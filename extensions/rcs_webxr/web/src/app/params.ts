// Page parameters from the URL: device name, requested role and (for tests) the WebSocket URL.

export type Role = "operator" | "viewer";

export const DEFAULT_DEVICE_NAME = "RCSNode";
/** Path of the WebSocket endpoint on the page origin (protocol/README.md section 1). */
export const WS_PATH = "/ws";
const MAX_DEVICE_NAME = 64;

export interface PageParams {
  /** `?device=`, "RCSNode" by default */
  readonly deviceName: string;
  /** `?role=viewer` requests the viewer role; anything else requests operator */
  readonly role: Role;
  /** `?ws=` overrides the WebSocket URL (tests, or a server on another port); default `/ws` on the origin */
  readonly wsUrl: string;
}

export interface LocationLike {
  readonly protocol: string;
  readonly host: string;
  readonly search: string;
}

/** The WebSocket URL of the `/ws` endpoint on the origin the page was loaded from. */
export function originWsUrl(location: Pick<LocationLike, "protocol" | "host">): string {
  const scheme = location.protocol === "https:" ? "wss:" : "ws:";
  return `${scheme}//${location.host}${WS_PATH}`;
}

function deviceName(raw: string | null): string {
  if (raw === null) return DEFAULT_DEVICE_NAME;
  const trimmed = raw.trim();
  if (trimmed === "") return DEFAULT_DEVICE_NAME;
  // the protocol allows 1..64 code points
  return Array.from(trimmed).slice(0, MAX_DEVICE_NAME).join("");
}

function wsUrl(raw: string | null, location: LocationLike): string {
  if (raw === null || raw.trim() === "") return originWsUrl(location);
  const url = new URL(raw.trim(), `${location.protocol}//${location.host}`);
  if (url.protocol === "http:") url.protocol = "ws:";
  if (url.protocol === "https:") url.protocol = "wss:";
  if (url.protocol !== "ws:" && url.protocol !== "wss:") {
    throw new RangeError(`ws parameter must be a ws:// or wss:// URL, got ${raw}`);
  }
  return url.toString();
}

/** Reads the page parameters from `location`. Throws RangeError for an unusable `?ws=` value. */
export function parseParams(location: LocationLike): PageParams {
  const query = new URLSearchParams(location.search);
  return {
    deviceName: deviceName(query.get("device")),
    role: query.get("role") === "viewer" ? "viewer" : "operator",
    wsUrl: wsUrl(query.get("ws"), location),
  };
}
