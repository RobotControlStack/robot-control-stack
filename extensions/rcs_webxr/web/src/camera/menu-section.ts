// The camera-window section of the menu (SPEC "Menu": "Camera windows"), registered through the menu's
// `MenuSection` extension point (src/menu/menu.ts). Pure. Rows:
//
// - per window a show/hide toggle; per stereo window also a convergence stepper (-10, -1, +1, +10 tenths of
//   a percent, repeating while held)
// - "Arrange windows" (grab a window with the controller ray and the index trigger, move it, scale it with
//   the thumbstick; only while the menu is open), "Face me" (moved windows stay upright and face the head)
//   and "Reset layout" (every window back to the server's placement and size)

import { button, parseStep, stepperRow, textRow, toggle } from "../panel/layout";
import type { PanelRow } from "../panel/layout";
import type { PointerEvent } from "../panel/pointer";
import type { MenuSection } from "../menu/menu";
import { Emitter } from "../util/emitter";
import { CONVERGENCE, convergenceText } from "./stereo";
import type { CameraWindows } from "./windows";

export const CAMERA_IDS = {
  arrange: "camera-arrange",
  faceViewer: "camera-face",
  resetLayout: "camera-reset-layout",
  hint: "camera-arrange-hint",
} as const;

/** Item id prefix of a window's convergence stepper. */
export function convergenceId(name: string): string {
  return `camera-convergence-${name}`;
}

/** Item id of a window's show/hide toggle. */
export function showId(name: string): string {
  return `camera-show-${name}`;
}

export type CameraSectionEvents = {
  /** the rows changed */
  change: null;
  /** "Arrange windows" was switched on or off */
  arrange: boolean;
};

export class CameraMenuSection<T> implements MenuSection {
  readonly events = new Emitter<CameraSectionEvents>();
  readonly #windows: CameraWindows<T>;
  #rows: readonly PanelRow[] | null = null;
  #arranging = false;
  #faceViewer = true;

  constructor(windows: CameraWindows<T>) {
    this.#windows = windows;
    windows.events.on("change", () => {
      this.#changed();
    });
  }

  /** "Arrange windows" is on. */
  get arranging(): boolean {
    return this.#arranging;
  }

  setArranging(on: boolean): void {
    if (on === this.#arranging) return;
    this.#arranging = on;
    this.#changed();
    this.events.emit("arrange", on);
  }

  /** "Face me": moved windows stay upright and turn to face the head (on by default). */
  get faceViewer(): boolean {
    return this.#faceViewer;
  }

  setFaceViewer(on: boolean): void {
    if (on === this.#faceViewer) return;
    this.#faceViewer = on;
    this.#changed();
  }

  rows(): readonly PanelRow[] {
    this.#rows ??= this.#build();
    return this.#rows;
  }

  handle(event: PointerEvent): boolean {
    for (const w of this.#windows.list) {
      if (event.id === showId(w.name)) {
        if (event.type === "click") this.#windows.setVisible(w.name, !w.visible);
        return true;
      }
      if (!w.stereo) continue;
      const step = parseStep(event.id, convergenceId(w.name));
      if (step === null) continue;
      if (event.type === "press" || event.type === "repeat") this.#windows.stepConvergence(w.name, step);
      return true;
    }
    switch (event.id) {
      case CAMERA_IDS.arrange:
        if (event.type === "click") this.setArranging(!this.#arranging);
        return true;
      case CAMERA_IDS.faceViewer:
        if (event.type === "click") this.setFaceViewer(!this.#faceViewer);
        return true;
      case CAMERA_IDS.resetLayout:
        if (event.type === "click") this.#windows.resetLayout();
        return true;
      default:
        return false;
    }
  }

  onChange(listener: () => void): () => void {
    return this.events.on("change", listener);
  }

  #build(): PanelRow[] {
    const windows = this.#windows.list;
    if (windows.length === 0) return [];
    const rows: PanelRow[] = [];
    for (const w of windows) {
      rows.push({ items: [toggle(showId(w.name), `Show ${w.name}`, w.visible)] });
      if (w.stereo) rows.push(stepperRow(convergenceId(w.name), `${w.name} convergence`, convergenceText(w.convergence), CONVERGENCE.steps));
    }
    const changed = windows.some((w) => w.moved || w.scale !== 1);
    rows.push({
      items: [
        toggle(CAMERA_IDS.arrange, "Arrange windows", this.#arranging, { weight: 1.3 }),
        toggle(CAMERA_IDS.faceViewer, "Face me", this.#faceViewer, { weight: 0.9 }),
        button(CAMERA_IDS.resetLayout, "Reset layout", { enabled: changed }),
      ],
    });
    if (this.#arranging) {
      rows.push(textRow(CAMERA_IDS.hint, "Point at a window, hold the trigger to move it, thumbstick to scale", "accent"));
    }
    return rows;
  }

  #changed(): void {
    const before = this.#rows;
    this.#rows = null;
    // only tell the menu when the rows really changed (the model also changes for track arrivals and drags)
    if (before === null || JSON.stringify(before) !== JSON.stringify(this.rows())) this.events.emit("change", null);
  }
}
