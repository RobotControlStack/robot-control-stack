// Controller vibration for `haptic` messages (protocol/README.md section 9): `pulses` pulses of `duration`
// seconds at `strength`, `gap` seconds apart, on the left, right or both controllers. The first pulse starts
// at once, the others are scheduled with timers, so the frame loop never waits. A new command for a
// controller replaces the pulses still pending for it. Where a controller has no haptic actuator, or the
// actuator fails, the command is ignored. Pure: actuators and timers are injected.
//
// Actuator: `gamepad.hapticActuators[0]` (WebXR Gamepads Module), else `gamepad.vibrationActuator`
// (Gamepad API); `pulse(value, durationMs)` where present, else `playEffect("dual-rumble", ...)`.

import type { HapticCommand } from "../protocol/codec";
import type { HandName } from "./gamepad";

export interface HapticActuatorLike {
  pulse?: (value: number, duration: number) => unknown;
  playEffect?: (type: string, params: Record<string, number>) => unknown;
}

export interface HapticGamepadLike {
  readonly hapticActuators?: readonly (HapticActuatorLike | null | undefined)[] | null | undefined;
  readonly vibrationActuator?: HapticActuatorLike | null | undefined;
}

export interface HapticTimers {
  setTimeout(fn: () => void, ms: number): unknown;
  clearTimeout(id: unknown): void;
}

export interface PlannedPulse {
  /** ms after the command */
  readonly at: number;
  /** 0..1 */
  readonly strength: number;
  /** ms */
  readonly duration: number;
}

/** The pulses of a command: one every `duration + gap` seconds, in ms. */
export function pulsePlan(cmd: HapticCommand): PlannedPulse[] {
  const duration = cmd.duration * 1000;
  const period = duration + cmd.gap * 1000;
  return Array.from({ length: cmd.pulses }, (_, i) => ({ at: i * period, strength: cmd.strength, duration }));
}

export function handsOf(cmd: HapticCommand): HandName[] {
  return cmd.hand === "both" ? ["left", "right"] : [cmd.hand];
}

/** The actuator of a gamepad, or null. */
export function actuatorOf(gamepad: HapticGamepadLike | null | undefined): HapticActuatorLike | null {
  if (gamepad === null || gamepad === undefined) return null;
  return gamepad.hapticActuators?.[0] ?? gamepad.vibrationActuator ?? null;
}

function swallow(result: unknown): void {
  // an actuator may reject (e.g. the controller went to sleep): vibration is best effort
  if (result instanceof Promise) result.catch(() => undefined);
}

/** Starts one pulse; false if the actuator cannot vibrate or throws. */
export function vibrate(actuator: HapticActuatorLike, strength: number, durationMs: number): boolean {
  try {
    if (typeof actuator.pulse === "function") {
      swallow(actuator.pulse(strength, durationMs));
      return true;
    }
    if (typeof actuator.playEffect === "function") {
      swallow(
        actuator.playEffect("dual-rumble", {
          duration: durationMs,
          startDelay: 0,
          strongMagnitude: strength,
          weakMagnitude: strength,
        }),
      );
      return true;
    }
  } catch {
    // unsupported in this browser
  }
  return false;
}

export class HapticPlayer {
  readonly #gamepad: (hand: HandName) => HapticGamepadLike | null;
  readonly #timers: HapticTimers;
  readonly #pending: Record<HandName, unknown[]> = { left: [], right: [] };
  #pulses = 0;

  /** `gamepad(hand)` returns the controller's gamepad at the time of each pulse (null: none). */
  constructor(gamepad: (hand: HandName) => HapticGamepadLike | null, timers: HapticTimers) {
    this.#gamepad = gamepad;
    this.#timers = timers;
  }

  /** Number of pulses started so far. */
  get pulses(): number {
    return this.#pulses;
  }

  play(cmd: HapticCommand): void {
    const plan = pulsePlan(cmd);
    for (const hand of handsOf(cmd)) {
      this.#cancel(hand);
      for (const pulse of plan) {
        if (pulse.at === 0) {
          this.#pulse(hand, pulse);
        } else {
          const id = this.#timers.setTimeout(() => {
            this.#pending[hand] = this.#pending[hand].filter((p) => p !== id);
            this.#pulse(hand, pulse);
          }, pulse.at);
          this.#pending[hand].push(id);
        }
      }
    }
  }

  /** Drops every pending pulse (e.g. the session ended). */
  cancelAll(): void {
    this.#cancel("left");
    this.#cancel("right");
  }

  #cancel(hand: HandName): void {
    for (const id of this.#pending[hand]) this.#timers.clearTimeout(id);
    this.#pending[hand] = [];
  }

  #pulse(hand: HandName, pulse: PlannedPulse): void {
    const actuator = actuatorOf(this.#gamepad(hand));
    if (actuator !== null && vibrate(actuator, pulse.strength, pulse.duration)) this.#pulses += 1;
  }
}
