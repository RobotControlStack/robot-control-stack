// Plain-data stand-ins for XRInputSource and its xr-standard gamepad.

import type { GamepadLike, InputSourceLike } from "../../../src/xr/gamepad";

export interface PadState {
  trigger?: number;
  squeeze?: number;
  thumbstick?: [number, number];
  thumbstickClick?: boolean;
  primary?: boolean;
  secondary?: boolean;
  thumbrest?: boolean;
  menu?: boolean;
}

function b(pressed: boolean, value = pressed ? 1 : 0): { pressed: boolean; touched: boolean; value: number } {
  return { pressed, touched: pressed, value };
}

/** An xr-standard gamepad as the Quest Touch controllers report it (8 buttons, 4 axes). */
export function gamepad(state: PadState = {}): GamepadLike {
  const trigger = state.trigger ?? 0;
  const squeeze = state.squeeze ?? 0;
  return {
    buttons: [
      b(trigger > 0.5, trigger),
      b(squeeze > 0.5, squeeze),
      null,
      b(state.thumbstickClick ?? false),
      b(state.primary ?? false),
      b(state.secondary ?? false),
      b(state.thumbrest ?? false),
      b(state.menu ?? false),
    ],
    axes: [0, 0, state.thumbstick?.[0] ?? 0, state.thumbstick?.[1] ?? 0],
  };
}

export function controller(handedness: XRHandedness, state: PadState | null = {}): InputSourceLike {
  return { handedness, gamepad: state === null ? null : gamepad(state), hand: null };
}
