// The menu window (SPEC "Menu"): its state and its content as a panel. Pure; the XR layer shows the panel
// in front of the operator while the menu is open, and the desktop page renders the same panel as HTML, so
// both drive this one state machine.
//
// Sections:
// - Alignment: "Align by hand" (grab the frame marker; only while the menu is open), "Keep level" (the
//   frame's z axis stays up), six offset steppers (x, y, z in mm; rot x, y, z in degrees; -10, -1, +1, +10,
//   repeating while held) and "Reset offset", what the frame is and any warning about it
// - Camera windows: rows supplied by a registered `MenuSection` (show/hide per window, "Arrange windows",
//   convergence); a placeholder line until one is registered
// - Status: connection, round-trip time, input rate, recording state, mode
// - "Close" and "Exit AR"

import type { StatusEntry } from "../app/status";
import type { FrameStatus } from "../xr/aligned-frame";
import { OFFSET_AXES, ZERO_OFFSET, isZeroOffset, offsetText, sameOffset } from "../xr/offset";
import type { FrameOffset, OffsetAxis } from "../xr/offset";
import { button, heading, labelRow, parseStep, stepperRow, textRow, toggle } from "../panel/layout";
import type { PanelRow, PanelSpec } from "../panel/layout";
import type { PointerEvent } from "../panel/pointer";
import { Emitter } from "../util/emitter";

/** Width of the menu panel in canvas pixels. */
export const MENU_WIDTH_PX = 1000;

export const MENU_IDS = {
  alignByHand: "align-by-hand",
  keepLevel: "keep-level",
  frameStatus: "frame-status",
  frameWarning: "frame-warning",
  framePersistence: "frame-persistence",
  resetOffset: "offset-reset",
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
  /** an offset stepper was pressed or repeats: `delta` mm or degrees on `axis` */
  readonly stepOffset: (axis: OffsetAxis, delta: number) => void;
  /** an offset stepper was released */
  readonly offsetDone: () => void;
  /** "Reset offset" was clicked */
  readonly resetOffset: () => void;
}

const OFFSET_LABELS: Readonly<Record<OffsetAxis, string>> = {
  x: "x",
  y: "y",
  z: "z",
  rx: "rot x",
  ry: "rot y",
  rz: "rot z",
};

/** Item id prefix of the stepper of `axis`. */
export function offsetStepperId(axis: OffsetAxis): string {
  return `offset-${axis}`;
}

/** The axis and step of an offset stepper button id, or null. */
export function parseOffsetStep(id: string): { axis: OffsetAxis; step: number } | null {
  for (const axis of OFFSET_AXES) {
    const step = parseStep(id, offsetStepperId(axis));
    if (step !== null) return { axis, step };
  }
  return null;
}

/** One line about the robot frame for the menu. */
export function frameStatusText(status: FrameStatus): string {
  switch (status.source) {
    case "default":
      return "Robot frame: not aligned (reference space origin)";
    case "manual":
      return status.saving ? "Robot frame: placed by hand (saving)" : "Robot frame: placed by hand";
    case "restored":
      return "Robot frame: restored from the last session";
  }
}

/** The note that the alignment will not survive the session, or null. */
export function persistenceNote(status: FrameStatus): string | null {
  if (status.source === "default") {
    return status.persistence === "unavailable" ? "Alignment will not persist (no persistent anchors)" : null;
  }
  return !status.persistent && !status.saving ? "Alignment will not persist" : null;
}

export type MenuEvents = {
  /** the panel content changed */
  change: null;
};

export class Menu {
  readonly events = new Emitter<MenuEvents>();
  readonly #hooks: MenuHooks;
  #alignByHand = false;
  #keepLevel = true;
  #frame: FrameStatus = { source: "default", persistent: false, saving: false, persistence: "unknown", warning: null };
  #offset: FrameOffset = ZERO_OFFSET;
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

  /** "Keep level": the frame's z axis stays up while it is moved by hand (on by default). */
  get keepLevel(): boolean {
    return this.#keepLevel;
  }

  setKeepLevel(on: boolean): void {
    if (on === this.#keepLevel) return;
    this.#keepLevel = on;
    this.#changed();
  }

  /** What the robot frame is (alignment section). */
  setFrameStatus(status: FrameStatus): void {
    const f = this.#frame;
    if (
      f.source === status.source &&
      f.persistent === status.persistent &&
      f.saving === status.saving &&
      f.persistence === status.persistence &&
      f.warning === status.warning
    ) {
      return;
    }
    this.#frame = status;
    this.#changed();
  }

  /** The offset shown by the steppers. */
  setOffset(offset: FrameOffset): void {
    if (sameOffset(offset, this.#offset)) return;
    this.#offset = offset;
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
    const step = parseOffsetStep(event.id);
    if (step !== null) {
      if (event.type === "press" || event.type === "repeat") this.#hooks.stepOffset(step.axis, step.step);
      else this.#hooks.offsetDone();
      return;
    }
    if (event.type !== "click") return;
    switch (event.id) {
      case MENU_IDS.alignByHand:
        this.setAlignByHand(!this.#alignByHand);
        break;
      case MENU_IDS.keepLevel:
        this.setKeepLevel(!this.#keepLevel);
        break;
      case MENU_IDS.resetOffset:
        this.#hooks.resetOffset();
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
    rows.push({
      items: [toggle(MENU_IDS.alignByHand, "Align by hand", this.#alignByHand), toggle(MENU_IDS.keepLevel, "Keep level", this.#keepLevel)],
    });
    if (this.#alignByHand) {
      rows.push(textRow("align-hint", "Point at or reach the axis marker, hold the trigger, move, release", "accent"));
    }
    for (const axis of OFFSET_AXES) {
      rows.push(stepperRow(offsetStepperId(axis), OFFSET_LABELS[axis], offsetText(axis, this.#offset[axis])));
    }
    rows.push({ items: [button(MENU_IDS.resetOffset, "Reset offset", { enabled: !isZeroOffset(this.#offset) })] });
    rows.push(textRow(MENU_IDS.frameStatus, frameStatusText(this.#frame), "muted"));
    const note = persistenceNote(this.#frame);
    if (note !== null) rows.push(textRow(MENU_IDS.framePersistence, note, "warning"));
    if (this.#frame.warning !== null) rows.push(textRow(MENU_IDS.frameWarning, this.#frame.warning, "warning"));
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
