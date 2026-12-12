// Maps xr-standard gamepads of the two motion controllers to the button and trigger fields of `input`
// (protocol/README.md section 8.1). Pure: it reads XRInputSource-like objects, so tests pass plain data.
//
// | field           | source                                              |
// | --------------- | --------------------------------------------------- |
// | index_trigger   | buttons[0].value                                    |
// | hand_trigger    | buttons[1].value                                    |
// | thumbstick      | axes[2], axes[3] (y down, as WebXR reports it)      |
// | A / X           | buttons[4].pressed of the right / left controller   |
// | B / Y           | buttons[5].pressed of the right / left controller   |
// | menu (local)    | buttons[7].pressed of the left controller; not sent |
//
// Every value is sanitized so the strict decoder on the server never rejects it: triggers in [0, 1],
// thumbstick axes in [-1, 1], non-finite or missing values read as 0, buttons as booleans.

import type { Buttons } from "../protocol/codec";
import { Emitter } from "../util/emitter";

export type HandName = "left" | "right";

export const BUTTON_INDEX = {
  indexTrigger: 0,
  handTrigger: 1,
  thumbstickClick: 3,
  primary: 4,
  secondary: 5,
  menu: 7,
} as const;
export const AXIS_INDEX = { thumbstickX: 2, thumbstickY: 3 } as const;

export interface GamepadButtonLike {
  readonly pressed: boolean;
  readonly value: number;
}

export interface GamepadLike {
  readonly buttons: ArrayLike<GamepadButtonLike | null | undefined>;
  readonly axes: ArrayLike<number | null | undefined>;
}

export interface InputSourceLike {
  readonly handedness: XRHandedness;
  readonly gamepad?: GamepadLike | null | undefined;
  /** set for tracked hands; hand tracking is not supported, such sources are ignored */
  readonly hand?: unknown;
}

/** Buttons, triggers and thumbstick of one controller, sanitized. */
export interface HandControls {
  /** whether the controller has a gamepad this frame */
  readonly present: boolean;
  readonly index_trigger: number;
  readonly hand_trigger: number;
  readonly thumbstick: readonly [number, number];
  /** buttons[4]: A on the right, X on the left */
  readonly primary: boolean;
  /** buttons[5]: B on the right, Y on the left */
  readonly secondary: boolean;
  /** buttons[7]; only the left one is used (menu) */
  readonly menu: boolean;
}

export interface ControlsState {
  readonly left: HandControls;
  readonly right: HandControls;
  readonly buttons: Buttons;
}

export const NO_CONTROLS: HandControls = {
  present: false,
  index_trigger: 0,
  hand_trigger: 0,
  thumbstick: [0, 0],
  primary: false,
  secondary: false,
  menu: false,
};

/** A trigger value in [0, 1]; NaN, infinities and non-numbers read as 0. */
export function unitValue(value: unknown): number {
  if (typeof value !== "number" || !Number.isFinite(value)) return 0;
  // `+ 0` turns -0 into 0
  return Math.min(1, Math.max(0, value)) + 0;
}

/** An axis value in [-1, 1]; NaN, infinities, null and non-numbers read as 0. */
export function axisValue(value: unknown): number {
  if (typeof value !== "number" || !Number.isFinite(value)) return 0;
  return Math.min(1, Math.max(-1, value)) + 0;
}

function button(gamepad: GamepadLike, index: number): GamepadButtonLike | null {
  return index < gamepad.buttons.length ? (gamepad.buttons[index] ?? null) : null;
}

function buttonValue(gamepad: GamepadLike, index: number): number {
  return unitValue(button(gamepad, index)?.value);
}

function buttonPressed(gamepad: GamepadLike, index: number): boolean {
  return button(gamepad, index)?.pressed === true;
}

function axis(gamepad: GamepadLike, index: number): number {
  return index < gamepad.axes.length ? axisValue(gamepad.axes[index]) : 0;
}

/** Reads one controller's gamepad; a missing gamepad reads as all released. */
export function readHand(gamepad: GamepadLike | null | undefined): HandControls {
  if (gamepad === null || gamepad === undefined) return NO_CONTROLS;
  return {
    present: true,
    index_trigger: buttonValue(gamepad, BUTTON_INDEX.indexTrigger),
    hand_trigger: buttonValue(gamepad, BUTTON_INDEX.handTrigger),
    thumbstick: [axis(gamepad, AXIS_INDEX.thumbstickX), axis(gamepad, AXIS_INDEX.thumbstickY)],
    primary: buttonPressed(gamepad, BUTTON_INDEX.primary),
    secondary: buttonPressed(gamepad, BUTTON_INDEX.secondary),
    menu: buttonPressed(gamepad, BUTTON_INDEX.menu),
  };
}

/** Whether `source` is a motion controller (not a tracked hand, gaze or screen input) of handedness `hand`. */
export function isController(source: InputSourceLike, hand: HandName): boolean {
  return source.handedness === hand && (source.hand === undefined || source.hand === null);
}

/** The first controller of each hand among `sources`; null where there is none. */
export function selectControllers<S extends InputSourceLike>(sources: Iterable<S>): Record<HandName, S | null> {
  const out: Record<HandName, S | null> = { left: null, right: null };
  for (const source of sources) {
    for (const hand of ["left", "right"] as const) {
      if (out[hand] === null && isController(source, hand)) out[hand] = source;
    }
  }
  return out;
}

/** Buttons and triggers of both controllers; a missing controller reads as all released. */
export function mapControls(left: InputSourceLike | null, right: InputSourceLike | null): ControlsState {
  const l = readHand(left?.gamepad);
  const r = readHand(right?.gamepad);
  return { left: l, right: r, buttons: { A: r.primary, B: r.secondary, X: l.primary, Y: l.secondary } };
}

export type GamepadMapperEvents = {
  /** the menu button of the left controller went down (rising edge); handled locally, never sent */
  menuPressed: null;
};

/** Maps the controllers frame by frame and detects the local menu-button edge. */
export class GamepadMapper {
  readonly events = new Emitter<GamepadMapperEvents>();
  #menuDown = false;
  #state: ControlsState = mapControls(null, null);

  get state(): ControlsState {
    return this.#state;
  }

  /** Reads the controllers among `sources` for one frame; emits `menuPressed` on a press of the menu button. */
  update(sources: Iterable<InputSourceLike>): ControlsState {
    const { left, right } = selectControllers(sources);
    this.#state = mapControls(left, right);
    const menuDown = this.#state.left.menu;
    const pressed = menuDown && !this.#menuDown;
    this.#menuDown = menuDown;
    if (pressed) this.events.emit("menuPressed", null);
    return this.#state;
  }

  /** Forgets the button history, e.g. when a session ends. */
  reset(): void {
    this.#menuDown = false;
    this.#state = mapControls(null, null);
  }
}
