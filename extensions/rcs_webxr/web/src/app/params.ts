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
  /**
   * `?ws=` overrides the WebSocket URL (tests, or a server on another port); default `/ws` on the origin. The
   * override is only honoured for the page's own host, or when the page itself is served from the local
   * machine (see `wsOverrideAllowed`).
   */
  readonly wsUrl: string;
  /** why a `?ws=` override was ignored; null when there was none or it was honoured */
  readonly wsWarning: string | null;
  /**
   * `?ar_floor=1` draws the scene's floor geoms in AR too. By default they are hidden in AR, where the real
   * floor shows through passthrough and a drawn one would cover it, and drawn in the desktop viewer.
   */
  readonly showFloorInXr: boolean;
  /** `?debug=1` exposes scene internals on `window.rcsWebxr.scene` for the end-to-end tests */
  readonly debug: boolean;
}

const TRUE_VALUES: ReadonlySet<string> = new Set(["1", "true", "yes", "on", "show"]);

function flag(raw: string | null): boolean {
  return raw !== null && TRUE_VALUES.has(raw.trim().toLowerCase());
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

/** Host names under which a page counts as served from the local machine. */
const LOCAL_HOSTNAMES: ReadonlySet<string> = new Set(["localhost", "127.0.0.1", "[::1]"]);

/**
 * Whether a `?ws=` override pointing at `target` may be used by a page served from `location`: only if the
 * target's host name equals the page's, or if the page is served from localhost / 127.0.0.1 (development and
 * the end-to-end tests). A page on the network (e.g. opened on the headset) can therefore not be turned into
 * a client of some other machine by a crafted link, which would send it controller input meant for the
 * robot.
 */
export function wsOverrideAllowed(target: URL, location: Pick<LocationLike, "protocol" | "host">): boolean {
  const page = new URL(`${location.protocol}//${location.host}`);
  return target.hostname === page.hostname || LOCAL_HOSTNAMES.has(page.hostname);
}

function wsUrl(raw: string | null, location: LocationLike): { url: string; warning: string | null } {
  if (raw === null || raw.trim() === "") return { url: originWsUrl(location), warning: null };
  const url = new URL(raw.trim(), `${location.protocol}//${location.host}`);
  if (url.protocol === "http:") url.protocol = "ws:";
  if (url.protocol === "https:") url.protocol = "wss:";
  if (url.protocol !== "ws:" && url.protocol !== "wss:") {
    throw new RangeError(`ws parameter must be a ws:// or wss:// URL, got ${raw}`);
  }
  if (!wsOverrideAllowed(url, location)) {
    return {
      url: originWsUrl(location),
      warning: `Ignored the ws parameter: ${url.host} is not the host of this page; connecting to ${location.host} instead.`,
    };
  }
  return { url: url.toString(), warning: null };
}

/** Reads the page parameters from `location`. Throws RangeError for an unusable `?ws=` value. */
export function parseParams(location: LocationLike): PageParams {
  const query = new URLSearchParams(location.search);
  const ws = wsUrl(query.get("ws"), location);
  return {
    deviceName: deviceName(query.get("device")),
    role: query.get("role") === "viewer" ? "viewer" : "operator",
    wsUrl: ws.url,
    wsWarning: ws.warning,
    showFloorInXr: flag(query.get("ar_floor")),
    debug: flag(query.get("debug")),
  };
}
