// What the operator is told about the system (SPEC "Feedback", protocol/README.md section 9): the status
// section of the menu. Pure functions of the shell model.

import { connectionText, inputRateText, rttText } from "./model";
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

/** The status section of the menu: connection, round-trip time, input rate, recording state, mode. */
export function statusEntries(
  model: Pick<ShellModel, "connection" | "rtt" | "inputRate" | "status" | "mode">,
): StatusEntry[] {
  return [
    { id: "connection", label: "Connection", value: connectionText(model), warning: model.connection !== "connected" },
    { id: "rtt", label: "Round trip", value: rttText(model) },
    { id: "input-rate", label: "Input rate", value: inputRateText(model) },
    { id: "recording", label: "Recording", value: recordingText(model) },
    { id: "mode", label: "Mode", value: model.mode ?? "-" },
  ];
}
