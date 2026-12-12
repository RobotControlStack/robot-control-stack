// The pop-up after a tracking reset (SPEC "Frame alignment", protocol/README.md section 8.2): it says that
// tracking was reset and the robot frame may have moved, and has exactly two answers, "Realign now" and
// "Frame is still correct". Until one is chosen the robot holds. Pure.

import { button, heading, textRow } from "../panel/layout";
import type { PanelSpec } from "../panel/layout";
import type { PointerEvent } from "../panel/pointer";
import type { ResetAnswer } from "../app/app-state";

export const RESET_IDS = {
  realign: "reset-realign",
  frameOk: "reset-frame-ok",
} as const;

export const RESET_WIDTH_PX = 800;

export const RESET_SPEC: PanelSpec = {
  width: RESET_WIDTH_PX,
  rows: [
    heading("reset-title", "Tracking was reset"),
    textRow("reset-text", "The robot frame may have moved."),
    textRow("reset-hold", "The robot holds until you answer.", "muted"),
    { items: [button(RESET_IDS.realign, "Realign now"), button(RESET_IDS.frameOk, "Frame is still correct")] },
  ],
};

/** The answer a pointer event on the pop-up gives, or null. */
export function resetAnswer(event: PointerEvent): ResetAnswer | null {
  if (event.type !== "click") return null;
  if (event.id === RESET_IDS.realign) return "realign";
  if (event.id === RESET_IDS.frameOk) return "frame_ok";
  return null;
}
