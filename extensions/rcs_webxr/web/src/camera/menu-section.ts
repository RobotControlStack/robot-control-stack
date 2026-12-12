// The camera-window section of the menu (SPEC "Menu": "Camera windows"), registered through the menu's
// `MenuSection` extension point (src/menu/menu.ts). Pure. Rows:
//
// - per stereo window a convergence stepper (-10, -1, +1, +10 tenths of a percent, repeating while held)

import { parseStep, stepperRow } from "../panel/layout";
import type { PanelRow } from "../panel/layout";
import type { PointerEvent } from "../panel/pointer";
import type { MenuSection } from "../menu/menu";
import { Emitter } from "../util/emitter";
import { CONVERGENCE, convergenceText } from "./stereo";
import type { CameraWindows } from "./windows";

/** Item id prefix of a window's convergence stepper. */
export function convergenceId(name: string): string {
  return `camera-convergence-${name}`;
}

export class CameraMenuSection<T> implements MenuSection {
  readonly #windows: CameraWindows<T>;
  readonly #events = new Emitter<{ change: null }>();
  #rows: readonly PanelRow[] | null = null;

  constructor(windows: CameraWindows<T>) {
    this.#windows = windows;
    windows.events.on("change", () => {
      this.#changed();
    });
  }

  rows(): readonly PanelRow[] {
    this.#rows ??= this.#build();
    return this.#rows;
  }

  handle(event: PointerEvent): boolean {
    for (const w of this.#windows.list) {
      if (!w.stereo) continue;
      const step = parseStep(event.id, convergenceId(w.name));
      if (step === null) continue;
      if (event.type === "press" || event.type === "repeat") this.#windows.stepConvergence(w.name, step);
      return true;
    }
    return false;
  }

  onChange(listener: () => void): () => void {
    return this.#events.on("change", listener);
  }

  #build(): PanelRow[] {
    const rows: PanelRow[] = [];
    for (const w of this.#windows.list) {
      if (w.stereo) rows.push(stepperRow(convergenceId(w.name), `${w.name} convergence`, convergenceText(w.convergence), CONVERGENCE.steps));
    }
    return rows;
  }

  #changed(): void {
    const before = this.#rows;
    this.#rows = null;
    // only tell the menu when the rows really changed (the model also changes for track arrivals)
    if (before === null || JSON.stringify(before) !== JSON.stringify(this.rows())) this.#events.emit("change", null);
  }
}
