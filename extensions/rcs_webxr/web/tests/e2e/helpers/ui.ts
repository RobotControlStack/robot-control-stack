// The in-headset UI as the end-to-end tests see it: the `?debug=1` hook `window.rcsWebxr.ui`
// (src/render/ui-debug.ts), and pointing an emulated controller ray at a panel item and clicking it.

import type { Page } from "@playwright/test";

import type { UiDebug } from "../../../src/render/ui-debug";
import { settledInput } from "./fixtures";
import type { MockConnection } from "./mock-server";
import type { Hand, Quest, V3 } from "./quest";

export type PanelInfo = ReturnType<UiDebug["panel"]>;

interface DebugWindow {
  rcsWebxr: { ui: UiDebug };
}

export async function panelInfo(page: Page, id: string): Promise<PanelInfo> {
  return page.evaluate((panelId) => (window as unknown as DebugWindow).rcsWebxr.ui.panel(panelId), id);
}

/** World point (WebXR axes, reference space) of an item's centre; throws if the item is not shown. */
export async function itemCenter(page: Page, panel: string, item: string): Promise<V3> {
  const p = await page.evaluate(
    ([panelId, itemId]) => (window as unknown as DebugWindow).rcsWebxr.ui.itemCenter(panelId, itemId),
    [panel, item] as const,
  );
  if (p === null) throw new Error(`item ${item} of panel ${panel} is not shown`);
  return p;
}

export async function itemText(page: Page, panel: string, item: string): Promise<string | null> {
  return page.evaluate(
    ([panelId, itemId]) => (window as unknown as DebugWindow).rcsWebxr.ui.itemText(panelId, itemId),
    [panel, item] as const,
  );
}

/** Default controller positions for pointing, a little in front of and below the head. */
export const POINT_FROM: Record<Hand, V3> = { left: [-0.15, 1.3, -0.15], right: [0.15, 1.3, -0.15] };

/** Aims a controller's ray at a panel item and waits until the frame that applied it was sent. */
export async function pointAt(quest: Quest, conn: MockConnection, panel: string, item: string, hand: Hand = "right"): Promise<void> {
  const target = await itemCenter(quest.page, panel, item);
  await quest.aimAt(hand, POINT_FROM[hand], target);
  await settledInput(conn);
}

/** Points at a panel item, pulls and releases the index trigger. */
export async function clickItem(quest: Quest, conn: MockConnection, panel: string, item: string, hand: Hand = "right"): Promise<void> {
  await pointAt(quest, conn, panel, item, hand);
  await quest.setButton(hand, 0, 1);
  await settledInput(conn);
  await quest.setButton(hand, 0, 0);
  await settledInput(conn);
}
