// What the page shows: a plain snapshot of the app, derived from the connection (and later the XR session),
// and pure functions that turn it into text and button states. The DOM layer only renders this.

import type { ConnectionState, RttInfo } from "../net/connection";
import type { StatusInfo } from "../protocol/codec";
import type { VideoLinkState } from "../camera/signalling";
import type { CameraSummary } from "../camera/windows";
import type { XrPhase } from "./app-state";
import type { Role } from "./params";

export type Mode = "simulation" | "hardware";

export interface ShellModel {
  readonly deviceName: string;
  readonly requestedRole: Role;
  /** whether navigator.xr supports immersive-ar */
  readonly xrSupported: boolean;
  readonly connection: ConnectionState;
  /** the role the server granted; null unless connected */
  readonly role: Role | null;
  readonly mode: Mode | null;
  readonly serverVersion: string | null;
  readonly clientId: number | null;
  readonly rtt: RttInfo | null;
  /** text describing the last close (code and reason); null before the first close */
  readonly lastClose: string | null;
  /** the immersive session */
  readonly xr: XrPhase;
  readonly menuOpen: boolean;
  /** a tracking reset waits for acknowledgement */
  readonly resetPending: boolean;
  /** presses of the menu button (local; the button is not sent to the server) */
  readonly menuPresses: number;
  /** `input` messages per second while sending; null otherwise */
  readonly inputRate: number | null;
  /** the server's last `status` (recording, last command, text); null before the first */
  readonly status: StatusInfo | null;
  /** the WebRTC link of the camera windows */
  readonly video: VideoLinkState;
  /** camera windows, and how many show no picture */
  readonly cameras: CameraSummary;
}

const CONNECTION_TEXT: Readonly<Record<ConnectionState, string>> = {
  idle: "not connected",
  connecting: "connecting",
  handshake: "connecting (handshake)",
  connected: "connected",
  waiting: "disconnected, reconnecting",
  version_mismatch: "version mismatch: reload the page",
  replaced: "replaced by another page with the same device name",
};

/** One-line connection status. */
export function connectionText(model: Pick<ShellModel, "connection">): string {
  return CONNECTION_TEXT[model.connection];
}

/** The granted role, or "-" while not connected; says so when it differs from the requested role. */
export function roleText(model: Pick<ShellModel, "role" | "requestedRole">): string {
  if (model.role === null) return "-";
  if (model.role !== model.requestedRole) return `${model.role} (requested ${model.requestedRole})`;
  return model.role;
}

/**
 * The server's package version and this page's client id, e.g. "0.7.4 (client 3)"; after a disconnect only the
 * version of the last server (there is no client id then), "-" before the first connection.
 */
export function serverText(model: Pick<ShellModel, "serverVersion" | "clientId">): string {
  if (model.serverVersion === null) return "-";
  if (model.clientId === null) return model.serverVersion;
  return `${model.serverVersion} (client ${String(model.clientId)})`;
}

/** Input rate in Hz, or "-". */
export function inputRateText(model: Pick<ShellModel, "inputRate">): string {
  return model.inputRate === null ? "-" : `${model.inputRate.toFixed(0)} Hz`;
}

/** Round-trip time in milliseconds, or "-". */
export function rttText(model: Pick<ShellModel, "rtt">): string {
  if (model.rtt === null) return "-";
  return `${(model.rtt.rtt * 1000).toFixed(0)} ms`;
}

/**
 * Whether "Enter AR" is possible: immersive-ar supported, connected, granted the operator role and not in a
 * session already.
 */
export function canEnterXr(model: Pick<ShellModel, "xrSupported" | "connection" | "role" | "xr">): boolean {
  return model.xrSupported && model.connection === "connected" && model.role === "operator" && model.xr === "none";
}

/** XR session state in words. */
export function xrText(model: Pick<ShellModel, "xr" | "menuOpen" | "resetPending">): string {
  if (model.xr === "none") return "not in AR";
  const parts: string[] = [model.xr === "visible" ? "in AR" : "in AR, hidden"];
  if (model.menuOpen) parts.push("menu open");
  if (model.resetPending) parts.push("tracking reset pending");
  return parts.join(", ");
}

const VIDEO_TEXT: Readonly<Record<VideoLinkState, string>> = {
  off: "-",
  connecting: "connecting",
  connected: "ok",
  interrupted: "interrupted",
  failed: "failed",
};

/** The video link in one word: "-" (no video), "connecting", "ok", "interrupted" or "failed". */
export function videoText(model: Pick<ShellModel, "video">): string {
  return VIDEO_TEXT[model.video];
}

/**
 * The video part of the status line: the link and the windows without a picture, e.g. "Video: ok · 2
 * windows", "Video: ok · 1 of 2 without signal", "Video: failed"; null when there is no video at all.
 */
export function videoLine(model: Pick<ShellModel, "video" | "cameras">): string | null {
  const { windows, noSignal } = model.cameras;
  if (model.video === "off") return windows === 0 ? null : "Video: not connected";
  if (model.video !== "connected") return `Video: ${videoText(model)}`;
  if (windows === 0) return "Video: ok";
  if (noSignal === 0) return `Video: ok · ${String(windows)} window${windows === 1 ? "" : "s"}`;
  return `Video: ok · ${String(noSignal)} of ${String(windows)} without signal`;
}

/** Whether a manual "Reconnect" makes sense (no automatic reconnect follows). */
export function canReconnect(model: Pick<ShellModel, "connection">): boolean {
  return model.connection === "replaced" || model.connection === "version_mismatch";
}

/** Text for a close event, e.g. "4002 replaced by a new connection". */
export function closeText(code: number, reason: string): string {
  return reason === "" ? String(code) : `${String(code)} ${reason}`;
}
