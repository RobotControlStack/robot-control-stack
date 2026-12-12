import { describe, expect, it, vi } from "vitest";

import type { HapticCommand } from "../../../src/protocol/codec";
import { HapticPlayer, actuatorOf, handsOf, pulsePlan, vibrate } from "../../../src/xr/haptics";
import type { HapticActuatorLike, HapticGamepadLike } from "../../../src/xr/haptics";
import { FakeTimers } from "../fakes";

const CMD: HapticCommand = { hand: "right", strength: 0.8, duration: 0.05, pulses: 3, gap: 0.1 };

function recorder() {
  const calls: [string, number, number, number][] = [];
  const make = (name: string, timers: FakeTimers): HapticActuatorLike => ({
    pulse: (value: number, duration: number) => {
      calls.push([name, value, duration, timers.now]);
      return Promise.resolve(true);
    },
  });
  return { calls, make };
}

describe("haptic planning", () => {
  it("plans pulses one duration plus gap apart, in ms", () => {
    expect(pulsePlan(CMD)).toEqual([
      { at: 0, strength: 0.8, duration: 50 },
      { at: 150, strength: 0.8, duration: 50 },
      { at: 300, strength: 0.8, duration: 50 },
    ]);
    expect(pulsePlan({ ...CMD, pulses: 1 })).toHaveLength(1);
    expect(handsOf(CMD)).toEqual(["right"]);
    expect(handsOf({ ...CMD, hand: "both" })).toEqual(["left", "right"]);
  });

  it("finds the actuator: hapticActuators[0], else vibrationActuator", () => {
    const a = { pulse: vi.fn() };
    const b = { playEffect: vi.fn() };
    expect(actuatorOf({ hapticActuators: [a], vibrationActuator: b })).toBe(a);
    expect(actuatorOf({ hapticActuators: [], vibrationActuator: b })).toBe(b);
    expect(actuatorOf({})).toBeNull();
    expect(actuatorOf(null)).toBeNull();
  });

  it("vibrates with pulse, else playEffect, and survives failures", async () => {
    const pulse = vi.fn(() => Promise.reject(new Error("asleep")));
    expect(vibrate({ pulse }, 0.5, 20)).toBe(true);
    expect(pulse).toHaveBeenCalledWith(0.5, 20);
    const playEffect = vi.fn(() => Promise.resolve("complete"));
    expect(vibrate({ playEffect }, 0.3, 40)).toBe(true);
    expect(playEffect).toHaveBeenCalledWith("dual-rumble", { duration: 40, startDelay: 0, strongMagnitude: 0.3, weakMagnitude: 0.3 });
    expect(vibrate({}, 1, 10)).toBe(false);
    expect(
      vibrate(
        {
          pulse: () => {
            throw new Error("not supported");
          },
        },
        1,
        10,
      ),
    ).toBe(false);
    await Promise.resolve();
  });
});

describe("HapticPlayer", () => {
  it("starts the first pulse at once and schedules the rest without blocking", () => {
    const timers = new FakeTimers();
    const { calls, make } = recorder();
    const pads: Record<string, HapticGamepadLike> = { left: { hapticActuators: [make("L", timers)] }, right: { hapticActuators: [make("R", timers)] } };
    const player = new HapticPlayer((hand) => pads[hand] ?? null, timers);
    player.play(CMD);
    expect(calls).toEqual([["R", 0.8, 50, 0]]);
    timers.advance(1000);
    expect(calls).toEqual([
      ["R", 0.8, 50, 0],
      ["R", 0.8, 50, 150],
      ["R", 0.8, 50, 300],
    ]);
    expect(player.pulses).toBe(3);
    player.play({ ...CMD, hand: "both", pulses: 1 });
    expect(calls.slice(3).map((c) => c[0])).toEqual(["L", "R"]);
  });

  it("replaces pending pulses of a controller with a new command and cancels everything on request", () => {
    const timers = new FakeTimers();
    const { calls, make } = recorder();
    const pad: HapticGamepadLike = { hapticActuators: [make("R", timers)] };
    const player = new HapticPlayer((hand) => (hand === "right" ? pad : null), timers);
    player.play(CMD);
    timers.advance(100);
    player.play({ ...CMD, strength: 0.2, pulses: 2 });
    timers.advance(1000);
    expect(calls.map((c) => [c[1], c[3]])).toEqual([
      [0.8, 0],
      [0.2, 100],
      [0.2, 250],
    ]);
    player.play(CMD);
    player.cancelAll();
    timers.advance(1000);
    expect(calls).toHaveLength(4);
    expect(timers.pending).toBe(0);
  });

  it("ignores controllers without a gamepad or actuator", () => {
    const timers = new FakeTimers();
    const player = new HapticPlayer(() => null, timers);
    player.play({ ...CMD, hand: "both" });
    timers.advance(1000);
    expect(player.pulses).toBe(0);
    const noActuator = new HapticPlayer(() => ({ hapticActuators: null }), timers);
    noActuator.play(CMD);
    expect(noActuator.pulses).toBe(0);
  });
});
