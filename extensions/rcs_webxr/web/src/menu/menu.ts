// The menu window (SPEC "Menu"): its state and its content as a panel. Pure; the XR layer shows the panel
// in front of the operator while the menu is open, and the desktop page renders the same panel as HTML, so
// both drive this one state machine.
//
// Sections:
// - Alignment: "Align by hand" (grab the frame marker; only while the menu is open)
// - Camera windows: rows supplied by a registered `MenuSection` (show/hide per window, "Arrange windows",
//   convergence); a placeholder line until one is registered
// - Status: connection, round-trip time, input rate, recording state, mode
// - "Close" and "Exit AR"

import type { StatusEntry } from "../app/status";
import { button, heading, labelRow, textRow, toggle } from "../panel/layout";
import type { PanelRow, PanelSpec } from "../panel/layout";
import type { PointerEvent } from "../panel/pointer";
import { Emitter } from "../util/emitter";

/** Width of the menu panel in canvas pixels. */
export const MENU_WIDTH_PX = 1000;

export const MENU_IDS = {
  alignByHand: "align-by-hand",
  close: "close",
  exitXr: "exit-ar",
} as const;

/**
 * A section of the menu supplied by another part of the app (camera windows). Its item ids must not collide
 * with the menu's own; prefix them (e.g. `camera-...`).
 */
export interface MenuSection {
  /** the rows below the section heading */
  rows(): readonly PanelRow[];
  /** a pointer event on one of the menu's items; returns true if the item is one of the section's own */
  handle(event: PointerEvent): boolean;
  /** registers a listener for changes of `rows()`; returns a function that removes it */
  onChange(listener: () => void): () => void;
}

export interface MenuHooks {
  /** "Close" was clicked */
  readonly close: () => void;
  /** "Exit AR" was clicked */
  readonly exitXr: () => void;
}

export type MenuEvents = {
  /** the panel content changed */
  change: null;
};

export class Menu {
  readonly events = new Emitter<MenuEvents>();
  readonly #hooks: MenuHooks;
  #alignByHand = false;
  #status: readonly StatusEntry[] = [];
  #cameraWindows: MenuSection | null = null;
  #unsubscribeCamera: (() => void) | null = null;
  #spec: PanelSpec | null = null;

  constructor(hooks: MenuHooks) {
    this.#hooks = hooks;
  }

  /** "Align by hand" is active: the frame marker can be grabbed. */
  get alignByHand(): boolean {
    return this.#alignByHand;
  }

  setAlignByHand(on: boolean): void {
    if (on === this.#alignByHand) return;
    this.#alignByHand = on;
    this.#changed();
  }

  /** The values of the status section. */
  setStatus(entries: readonly StatusEntry[]): void {
    if (sameEntries(entries, this.#status)) return;
    this.#status = entries;
    this.#changed();
  }

  /** Registers the camera-window section (null removes it). */
  setCameraWindows(section: MenuSection | null): void {
    this.#unsubscribeCamera?.();
    this.#unsubscribeCamera = null;
    this.#cameraWindows = section;
    if (section !== null) {
      this.#unsubscribeCamera = section.onChange(() => {
        this.#changed();
      });
    }
    this.#changed();
  }

  /** The menu window closed: alignment by hand ends with it (the robot only holds while the menu is open). */
  closed(): void {
    this.setAlignByHand(false);
  }

  /** The panel content; the same object until something changes. */
  spec(): PanelSpec {
    this.#spec ??= { width: MENU_WIDTH_PX, rows: this.#rows() };
    return this.#spec;
  }

  /** A pointer event on one of the panel's items. */
  handle(event: PointerEvent): void {
    if (this.#cameraWindows?.handle(event) === true) return;
    if (event.type !== "click") return;
    switch (event.id) {
      case MENU_IDS.alignByHand:
        this.setAlignByHand(!this.#alignByHand);
        break;
      case MENU_IDS.close:
        this.#hooks.close();
        break;
      case MENU_IDS.exitXr:
        this.#hooks.exitXr();
        break;
      default:
        break;
    }
  }

  /**
   * Activates an item the way a single click does (the desktop page): ordinary items get a click, repeating
   * ones a press and a release.
   */
  activate(id: string, repeat: boolean): void {
    if (repeat) {
      this.handle({ type: "press", id });
      this.handle({ type: "release", id });
    } else {
      this.handle({ type: "click", id });
    }
  }

  #rows(): PanelRow[] {
    const rows: PanelRow[] = [heading("menu-alignment", "Alignment")];
    rows.push({ items: [toggle(MENU_IDS.alignByHand, "Align by hand", this.#alignByHand)] });
    rows.push(heading("menu-cameras", "Camera windows"));
    const cameraRows = this.#cameraWindows?.rows() ?? [];
    if (cameraRows.length === 0) rows.push(textRow("camera-none", "No camera windows", "muted"));
    else rows.push(...cameraRows);
    rows.push(heading("menu-status", "Status"));
    for (const e of this.#status) rows.push(labelRow(`status-${e.id}`, e.label, e.value, e.warning === true ? "warning" : "normal"));
    rows.push({ items: [button(MENU_IDS.close, "Close"), button(MENU_IDS.exitXr, "Exit AR")] });
    return rows;
  }

  #changed(): void {
    this.#spec = null;
    this.events.emit("change", null);
  }
}

function sameEntries(a: readonly StatusEntry[], b: readonly StatusEntry[]): boolean {
  return (
    a.length === b.length &&
    a.every((e, i) => {
      const o = b[i];
      return o !== undefined && e.id === o.id && e.label === o.label && e.value === o.value && e.warning === o.warning;
    })
  );
}
