// Core of the in-headset panel toolkit: a panel is a list of rows of items (headings, text lines, buttons,
// toggles, value readouts). This module lays a panel out in canvas pixels and hit-tests points on it. Pure:
// the canvas drawing and the three.js mesh live in src/render/, the pointer logic in ./pointer.ts.
//
// Coordinates: pixels of the panel canvas, origin top left, y down. The panel's world size is its pixel size
// times `metersPerPixel` of whoever shows it.

export type ItemKind = "heading" | "text" | "button" | "toggle" | "value";
export type ItemTone = "normal" | "muted" | "warning" | "accent";

export interface PanelItem {
  /** unique within the panel; also the action id of buttons and toggles */
  readonly id: string;
  readonly kind: ItemKind;
  readonly text: string;
  /** relative width within its row (default 1) */
  readonly weight?: number;
  /** state of a toggle */
  readonly on?: boolean;
  /** buttons and toggles: whether they react (default true) */
  readonly enabled?: boolean;
  /** buttons: act on press and repeat while held (steppers) instead of on release */
  readonly repeat?: boolean;
  readonly tone?: ItemTone;
}

export interface PanelRow {
  readonly items: readonly PanelItem[];
  /** height in pixels; default: the tallest default height of its items */
  readonly height?: number;
}

export interface PanelSpec {
  /** width in pixels */
  readonly width: number;
  readonly rows: readonly PanelRow[];
}

export interface ItemBox {
  readonly item: PanelItem;
  readonly x: number;
  readonly y: number;
  readonly w: number;
  readonly h: number;
}

export interface PanelLayout {
  readonly width: number;
  readonly height: number;
  readonly boxes: readonly ItemBox[];
}

/** Outer padding and the gap between items and rows, px. */
export const PADDING = 16;
export const GAP = 8;

export const DEFAULT_HEIGHT: Readonly<Record<ItemKind, number>> = {
  heading: 48,
  text: 36,
  button: 56,
  toggle: 56,
  value: 56,
};

/** Whether the item reacts to the pointer (an enabled button or toggle). */
export function isInteractive(item: PanelItem): boolean {
  return (item.kind === "button" || item.kind === "toggle") && item.enabled !== false;
}

function rowHeight(row: PanelRow): number {
  if (row.height !== undefined) return row.height;
  return row.items.reduce((h, item) => Math.max(h, DEFAULT_HEIGHT[item.kind]), 0);
}

/** Lays out `spec`; throws for duplicate ids or a non-positive width or weight. */
export function layoutPanel(spec: PanelSpec): PanelLayout {
  if (!(spec.width > 2 * PADDING)) throw new RangeError(`panel width must exceed ${String(2 * PADDING)} px`);
  const inner = spec.width - 2 * PADDING;
  const ids = new Set<string>();
  const boxes: ItemBox[] = [];
  let y = PADDING;
  spec.rows.forEach((row, index) => {
    if (index > 0) y += GAP;
    const h = rowHeight(row);
    const total = row.items.reduce((sum, item) => {
      const weight = item.weight ?? 1;
      if (!(weight > 0)) throw new RangeError(`item ${item.id}: weight must be positive`);
      return sum + weight;
    }, 0);
    const free = inner - GAP * Math.max(0, row.items.length - 1);
    let x = PADDING;
    for (const item of row.items) {
      if (ids.has(item.id)) throw new Error(`duplicate panel item id ${item.id}`);
      ids.add(item.id);
      const w = (free * (item.weight ?? 1)) / total;
      boxes.push({ item, x, y, w, h });
      x += w + GAP;
    }
    y += h;
  });
  return { width: spec.width, height: y + PADDING, boxes };
}

/** The interactive item at pixel (x, y), or null. */
export function hitTest(layout: PanelLayout, x: number, y: number): ItemBox | null {
  for (const box of layout.boxes) {
    if (!isInteractive(box.item)) continue;
    if (x >= box.x && x <= box.x + box.w && y >= box.y && y <= box.y + box.h) return box;
  }
  return null;
}

/** The box of item `id`, or null. */
export function findBox(layout: PanelLayout, id: string): ItemBox | null {
  return layout.boxes.find((b) => b.item.id === id) ?? null;
}

// ---------------------------------------------------------------------------------------------------------
// row builders
// ---------------------------------------------------------------------------------------------------------

export function heading(id: string, text: string): PanelRow {
  return { items: [{ id, kind: "heading", text }] };
}

export function textRow(id: string, text: string, tone: ItemTone = "normal"): PanelRow {
  return { items: [{ id, kind: "text", text, tone }] };
}

/** A "label: value" line as two text items. */
export function labelRow(id: string, label: string, value: string, tone: ItemTone = "normal"): PanelRow {
  return {
    items: [
      { id: `${id}-label`, kind: "text", text: label, tone: "muted", weight: 2 },
      { id, kind: "text", text: value, tone, weight: 3 },
    ],
  };
}

export function button(id: string, text: string, options: { enabled?: boolean; weight?: number } = {}): PanelItem {
  return { id, kind: "button", text, ...options };
}

export function toggle(id: string, text: string, on: boolean, options: { enabled?: boolean; weight?: number } = {}): PanelItem {
  return { id, kind: "toggle", text, on, ...options };
}

/** Id suffix of a stepper button for `step`: -10 -> "m10", 1 -> "p1". */
export function stepSuffix(step: number): string {
  return `${step < 0 ? "m" : "p"}${String(Math.abs(step))}`;
}

/** The step of a stepper button id made by `stepperRow`, or null. */
export function parseStep(id: string, prefix: string): number | null {
  if (!id.startsWith(`${prefix}-`)) return null;
  const m = /^([mp])(\d+)$/.exec(id.slice(prefix.length + 1));
  if (m === null) return null;
  const n = Number(m[2]);
  return m[1] === "m" ? -n : n;
}

/**
 * A stepper: label, buttons for the negative steps, the value readout, buttons for the positive steps. Button
 * ids are `${id}-m10`, `${id}-m1`, `${id}-p1`, `${id}-p10`; the readout is `${id}-value`. Stepper buttons
 * repeat while held.
 */
export function stepperRow(id: string, label: string, value: string, steps: readonly number[] = [-10, -1, 1, 10]): PanelRow {
  const stepButton = (s: number): PanelItem => ({
    id: `${id}-${stepSuffix(s)}`,
    kind: "button",
    text: s > 0 ? `+${String(s)}` : String(s),
    repeat: true,
  });
  return {
    items: [
      { id: `${id}-label`, kind: "text", text: label, tone: "muted", weight: 1.4 },
      ...steps.filter((s) => s < 0).map(stepButton),
      { id: `${id}-value`, kind: "value", text: value, weight: 1.6 },
      ...steps.filter((s) => s > 0).map(stepButton),
    ],
  };
}
