// Diagnostics of the in-headset UI for the end-to-end tests, installed only with `?debug=1` as
// `window.rcsWebxr.ui`: where panels and their items are in the reference space (so a test can aim an
// emulated controller ray at a button), what the rays hit, and the robot frame.

import type { Feedback } from "../app/feedback";
import type { UiController } from "../app/ui-controller";
import { findBox } from "../panel/layout";
import type { HandName } from "../xr/gamepad";
import { panelPoint, pixelToLocal } from "../xr/placement";
import type { XrUiView } from "./xr-ui-view";

export function createUiDebug(controller: UiController, view: XrUiView, feedback: Feedback) {
  const ui = controller.ui;
  return {
    /** A panel: whether it is shown, its pose (WebXR axes, reference space) and size, m. */
    panel(id: string) {
      const p = ui.panel(id);
      return {
        visible: p.visible,
        position: p.placement?.position ?? null,
        quaternion: p.placement?.quaternion ?? null,
        width: p.width,
        height: p.height,
        items: p.layout.boxes.map((b) => b.item.id),
        buttons: p.layout.boxes.filter((b) => b.item.kind === "button" || b.item.kind === "toggle").map((b) => b.item.id),
        hover: [...p.hover],
        pressed: [...p.pressed],
        draws: view.draws(id),
      };
    },
    /** World point (WebXR axes, reference space) of the centre of an item, or null if not shown. */
    itemCenter(panelId: string, itemId: string): [number, number, number] | null {
      const p = ui.panel(panelId);
      const box = findBox(p.layout, itemId);
      if (!p.visible || p.placement === null || box === null) return null;
      const mpp = p.width / p.layout.width;
      const [x, y] = pixelToLocal(box.x + box.w / 2, box.y + box.h / 2, p.layout.width, p.layout.height, mpp);
      return [...panelPoint(p.placement, x, y)];
    },
    /** Text of an item, or null. */
    itemText(panelId: string, itemId: string): string | null {
      return findBox(ui.panel(panelId).layout, itemId)?.item.text ?? null;
    },
    ray(hand: HandName) {
      const r = ui.ray(hand);
      return { visible: r.visible, panel: r.panel, length: r.length };
    },
    menu() {
      return { alignByHand: controller.menu.alignByHand, keepLevel: controller.menu.keepLevel };
    },
    /** The status line above the left controller: whether shown, where, and its text. */
    statusLine() {
      const p = feedback.statusPlacement;
      return { visible: p !== null, position: p?.position ?? null, line: feedback.line };
    },
    /** The recording dot: whether shown and where (reference space, WebXR axes). */
    recordingDot() {
      const p = feedback.dotPlacement;
      return { visible: p !== null, position: p?.position ?? null };
    },
    /** The robot frame (reference space, RCS axes), its status and the marker state. */
    frame() {
      return { pose: [...controller.frame.pose], status: controller.frame.status, marker: controller.marker };
    },
  };
}

export type UiDebug = ReturnType<typeof createUiDebug>;
