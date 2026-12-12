// What the operator is told about the system (SPEC "Feedback", protocol/README.md section 9): the status
// section of the menu, and the status line on the left controller with the recording state. Pure functions
// of the shell model.

import { textRow } from "../panel/layout";
import type { PanelRow, PanelSpec } from "../panel/layout";
import { connectionText, inputRateText, rttText, videoLine, videoText } from "./model";
import type { ShellModel } from "./model";

export interface StatusEntry {
  /** stable id (menu item and DOM test id suffix) */
  readonly id: string;
  readonly label: string;
  readonly value: string;
  /** shown as a warning */
  readonly warning?: boolean;
}

/** "on" / "off" from the server's `status`, "-" before the first. */
export function recordingText(model: Pick<ShellModel, "status">): string {
  if (model.status === null) return "-";
  return model.status.recording ? "on" : "off";
}

/** The status section of the menu: connection, round-trip time, input rate, recording state, mode, video. */
export function statusEntries(
  model: Pick<ShellModel, "connection" | "rtt" | "inputRate" | "status" | "mode" | "video">,
): StatusEntry[] {
  return [
    { id: "connection", label: "Connection", value: connectionText(model), warning: model.connection !== "connected" },
    { id: "rtt", label: "Round trip", value: rttText(model) },
    { id: "input-rate", label: "Input rate", value: inputRateText(model) },
    { id: "recording", label: "Recording", value: recordingText(model) },
    { id: "mode", label: "Mode", value: model.mode ?? "-" },
    { id: "video", label: "Video", value: videoText(model), warning: model.video === "failed" || model.video === "interrupted" },
  ];
}

/** The status line on the left controller (and on the desktop page). */
export interface StatusLine {
  /** connection and recording */
  readonly main: string;
  /** last command and the server's text */
  readonly detail: string;
  /** round-trip time and input rate */
  readonly timing: string;
  /** the camera windows' video link and windows without signal; null without video */
  readonly video: string | null;
  /** the most important problem, or null */
  readonly warning: string | null;
  /** drives the red recording dot */
  readonly recording: boolean;
}

export interface StatusLineInput extends Pick<ShellModel, "connection" | "rtt" | "inputRate" | "status" | "resetPending" | "video" | "cameras"> {
  /** a warning about the robot frame (anchor tracking lost, restore failed), or null */
  readonly frameWarning: string | null;
}

const COMMAND_TEXT = { start: "started", success: "saved (success)", failure: "saved (failure)" } as const;

export function statusLine(input: StatusLineInput): StatusLine {
  const connected = input.connection === "connected";
  const recording = connected && input.status?.recording === true;
  const main = connected ? `Connected · ${recording ? "REC" : "not recording"}` : "Disconnected";
  const command = input.status?.last_command ?? null;
  const parts = [`Last: ${command === null ? "-" : COMMAND_TEXT[command]}`];
  const text = input.status?.text ?? "";
  if (connected && text !== "") parts.push(text);
  const timing = `RTT ${rttText(input)} · ${inputRateText(input)}`;
  let warning: string | null = null;
  if (!connected) warning = `${connectionText(input)}: the robot holds`;
  else if (input.resetPending) warning = "Tracking reset: answer the pop-up";
  else if (input.frameWarning !== null) warning = input.frameWarning;
  return { main, detail: parts.join(" · "), timing, video: connected ? videoLine(input) : null, warning, recording };
}

export function sameStatusLine(a: StatusLine, b: StatusLine): boolean {
  return (
    a.main === b.main &&
    a.detail === b.detail &&
    a.timing === b.timing &&
    a.video === b.video &&
    a.warning === b.warning &&
    a.recording === b.recording
  );
}

/** Width of the status-line panel in canvas pixels. */
export const STATUS_LINE_WIDTH_PX = 520;

/** The status line as a panel. */
export function statusLineSpec(line: StatusLine): PanelSpec {
  const rows: PanelRow[] = [
    textRow("status-main", line.main, line.recording ? "accent" : "normal"),
    textRow("status-detail", line.detail, "muted"),
    textRow("status-timing", line.timing, "muted"),
  ];
  if (line.video !== null) rows.push(textRow("status-video", line.video, line.video.includes("without signal") || !line.video.startsWith("Video: ok") ? "warning" : "muted"));
  if (line.warning !== null) rows.push(textRow("status-warning", line.warning, "warning"));
  return { width: STATUS_LINE_WIDTH_PX, rows };
}
