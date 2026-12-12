// Connects the app state to the in-headset UI: the menu window follows `AppState.menuOpen`, its status
// section follows the shell model, and every XR frame feeds the controllers' rays and raw triggers to the
// panels and, with "Align by hand" active, to the frame marker. Pure; main.ts adds the three.js view
// (src/render/xr-ui-view.ts) and the HTML copy of the menu.

import { Menu } from "../menu/menu";
import { RESET_SPEC, resetAnswer } from "../menu/reset-popup";
import type { ResetAnswer } from "./app-state";
import type { MenuSection } from "../menu/menu";
import type { AlignedRobotFrame } from "../xr/aligned-frame";
import type { AlignmentStore } from "../xr/alignment-store";
import { FrameGrabber } from "../xr/grab";
import type { MarkerState } from "../xr/grab";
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

export const RESET_PANEL = {
  id: "reset",
  /** 800 px wide: 0.4 m */
  metersPerPixel: 0.0005,
  distance: 0.5,
  drop: 0.1,
} as const;

export interface UiHooks {
  /** "Exit AR" in the menu */
  readonly exitXr: () => void;
  /** where "Keep level" is remembered between sessions */
  readonly store?: AlignmentStore | null;
}

export class UiController {
  readonly menu: Menu;
  readonly ui: XrUi;
  readonly frame: AlignedRobotFrame;
  readonly #app: AppController;
  readonly #panels: readonly UiPanel[];
  readonly #grabber = new FrameGrabber();
  #marker: MarkerState = "idle";

  constructor(app: AppController, frame: AlignedRobotFrame, hooks: UiHooks) {
    this.#app = app;
    this.frame = frame;
    this.menu = new Menu({
      close: () => {
        app.state.closeMenu();
      },
      exitXr: hooks.exitXr,
      stepOffset: (axis, delta) => {
        frame.stepOffset(axis, delta);
      },
      offsetDone: () => {
        frame.offsetDone();
      },
      resetOffset: () => {
        frame.resetOffset();
      },
    });
    const menu = this.menu;
    const menuPanel: UiPanel = {
      ...MENU_PANEL,
      spec: () => menu.spec(),
      handle: (ev) => {
        menu.handle(ev);
      },
    };
    const resetPanel: UiPanel = {
      ...RESET_PANEL,
      spec: () => RESET_SPEC,
      handle: (ev) => {
        const answer = resetAnswer(ev);
        if (answer !== null) this.acknowledgeReset(answer);
      },
    };
    // the pop-up first: it is shown alone (the menu hides while a reset is pending)
    this.#panels = [resetPanel, menuPanel];
    this.ui = new XrUi(this.#panels);
    this.menu.setStatus(statusEntries(app.model));
    app.events.on("change", (model) => {
      this.menu.setStatus(statusEntries(model));
    });
    const store = hooks.store ?? null;
    if (store !== null) {
      this.menu.setKeepLevel(store.load().keepLevel);
      this.menu.events.on("change", () => {
        if (store.load().keepLevel !== this.menu.keepLevel) store.update({ keepLevel: this.menu.keepLevel });
      });
    }
    this.menu.setFrameStatus(frame.status);
    this.menu.setOffset(frame.offset);
    frame.onOffset((offset) => {
      this.menu.setOffset(offset);
    });
    frame.onStatus((status) => {
      this.menu.setFrameStatus(status);
    });
    frame.onAligned((event) => {
      app.sendAlignment(event);
    });
    app.state.events.on("change", (snapshot) => {
      if (!snapshot.menuOpen) this.menu.closed();
      if (snapshot.xr === "none") {
        this.ui.reset();
        this.#grabber.reset();
        this.#marker = "idle";
        frame.sessionEnded();
      }
    });
  }

  /** The frame marker: idle, pointed at (can be grabbed) or held. */
  get marker(): MarkerState {
    return this.#marker;
  }

  /** World size of one canvas pixel of panel `id`, m. */
  metersPerPixel(id: string): number {
    return this.#panels.find((p) => p.id === id)?.metersPerPixel ?? MENU_PANEL.metersPerPixel;
  }

  /**
   * Answers the tracking-reset pop-up. "Realign now" opens the menu with "Align by hand" active. Returns
   * false if no reset was pending.
   */
  acknowledgeReset(answer: ResetAnswer): boolean {
    if (!this.#app.acknowledgeReset(answer)) return false;
    if (answer === "realign") this.menu.setAlignByHand(true);
    return true;
  }

  /** Registers the camera-window section of the menu (null removes it). */
  setCameraWindows(section: MenuSection | null): void {
    this.menu.setCameraWindows(section);
  }

  /** One XR frame, after `AppController.onXrFrame` read the gamepads. `now` in s. */
  onXrFrame(sample: FrameSample, now: number): void {
    const state = this.#app.state;
    const controls = this.#app.gamepads.state;
    const aligning = state.inXr && state.menuOpen && !state.resetPending && this.menu.alignByHand;
    this.ui.update({
      now,
      viewer: sample.viewer,
      left: { ray: sample.left.ray, trigger: controls.left.index_trigger },
      right: { ray: sample.right.ray, trigger: controls.right.index_trigger },
      visible: {
        [RESET_PANEL.id]: state.inXr && state.resetPending,
        [MENU_PANEL.id]: state.inXr && state.menuOpen && !state.resetPending,
      },
      pointing: aligning,
    });
    const grab = this.#grabber.update({
      active: aligning,
      keepLevel: this.menu.keepLevel,
      frame: this.frame.pose,
      left: { grip: sample.left.grip, pointing: this.ui.pointing("left") },
      right: { grip: sample.right.grip, pointing: this.ui.pointing("right") },
    });
    this.#marker = grab.marker;
    if (grab.move !== null) this.frame.moveTo(grab.move);
    if (grab.place !== null) this.frame.place(grab.place);
  }
}
