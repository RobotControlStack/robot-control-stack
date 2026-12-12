// Connects the app state to the in-headset UI: the menu window follows `AppState.menuOpen`, its status
// section follows the shell model, and every XR frame feeds the controllers' rays and raw triggers to the
// panels. Pure; main.ts adds the three.js view (src/render/xr-ui-view.ts) and the HTML copy of the menu.

import { Menu } from "../menu/menu";
import type { MenuSection } from "../menu/menu";
import type { FrameSample } from "../xr/sample";
import { XrUi } from "../xr/xr-ui";
import type { UiPanel } from "../xr/xr-ui";
import type { AppController } from "./controller";
import { statusEntries } from "./status";

export const MENU_PANEL = {
  id: "menu",
  /** 1000 px wide: 0.5 m */
  metersPerPixel: 0.0005,
  distance: 0.6,
  drop: 0.15,
} as const;

export interface UiHooks {
  /** "Exit AR" in the menu */
  readonly exitXr: () => void;
}

export class UiController {
  readonly menu: Menu;
  readonly ui: XrUi;
  readonly #app: AppController;
  readonly #panels: readonly UiPanel[];

  constructor(app: AppController, hooks: UiHooks) {
    this.#app = app;
    this.menu = new Menu({
      close: () => {
        app.state.closeMenu();
      },
      exitXr: hooks.exitXr,
    });
    const menu = this.menu;
    const menuPanel: UiPanel = {
      ...MENU_PANEL,
      spec: () => menu.spec(),
      handle: (ev) => {
        menu.handle(ev);
      },
    };
    this.#panels = [menuPanel];
    this.ui = new XrUi(this.#panels);
    this.menu.setStatus(statusEntries(app.model));
    app.events.on("change", (model) => {
      this.menu.setStatus(statusEntries(model));
    });
    app.state.events.on("change", (snapshot) => {
      if (!snapshot.menuOpen) this.menu.closed();
      if (snapshot.xr === "none") this.ui.reset();
    });
  }

  /** World size of one canvas pixel of panel `id`, m. */
  metersPerPixel(id: string): number {
    return this.#panels.find((p) => p.id === id)?.metersPerPixel ?? MENU_PANEL.metersPerPixel;
  }

  /** Registers the camera-window section of the menu (null removes it). */
  setCameraWindows(section: MenuSection | null): void {
    this.menu.setCameraWindows(section);
  }

  /** One XR frame, after `AppController.onXrFrame` read the gamepads. `now` in s. */
  onXrFrame(sample: FrameSample, now: number): void {
    const state = this.#app.state;
    const controls = this.#app.gamepads.state;
    this.ui.update({
      now,
      viewer: sample.viewer,
      left: { ray: sample.left.ray, trigger: controls.left.index_trigger },
      right: { ray: sample.right.ray, trigger: controls.right.index_trigger },
      visible: { [MENU_PANEL.id]: state.inXr && state.menuOpen },
    });
  }
}
