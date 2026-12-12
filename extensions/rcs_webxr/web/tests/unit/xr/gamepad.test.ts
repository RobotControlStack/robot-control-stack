import { describe, expect, it } from "vitest";

import {
  GamepadMapper,
  NO_CONTROLS,
  axisValue,
  mapControls,
  readHand,
  selectControllers,
  unitValue,
} from "../../../src/xr/gamepad";
import type { InputSourceLike } from "../../../src/xr/gamepad";
import { encode } from "../../../src/protocol/codec";
import { controller, gamepad } from "./sources";

describe("value sanitizing", () => {
  it("clamps triggers to [0, 1] and reads non-finite values as 0", () => {
    expect([0, 0.25, 1, 1.0000001, -0.001, -0, NaN, Infinity, -Infinity].map(unitValue)).toEqual([
      0, 0.25, 1, 1, 0, 0, 0, 0, 0,
    ]);
    expect(Object.is(unitValue(-0), 0)).toBe(true);
    expect(unitValue("1")).toBe(0);
    expect(unitValue(undefined)).toBe(0);
  });

  it("clamps axes to [-1, 1] and reads null and non-finite values as 0", () => {
    expect([0, -0.5, 1, 1.2, -1.2, -0, NaN, Infinity, null, undefined].map(axisValue)).toEqual([
      0, -0.5, 1, 1, -1, 0, 0, 0, 0, 0,
    ]);
    expect(Object.is(axisValue(-0), 0)).toBe(true);
  });
});

describe("readHand", () => {
  it("maps buttons[0] and [1] values, axes[2] and [3], buttons[4], [5] and [7] pressed", () => {
    const hand = readHand(
      gamepad({ trigger: 0.75, squeeze: 0.3125, thumbstick: [-0.5, 1], primary: true, secondary: false, menu: true }),
    );
    expect(hand).toEqual({
      present: true,
      index_trigger: 0.75,
      hand_trigger: 0.3125,
      thumbstick: [-0.5, 1],
      primary: true,
      secondary: false,
      menu: true,
    });
  });

  it("does not use the thumbstick click or the thumbrest", () => {
    const hand = readHand(gamepad({ thumbstickClick: true, thumbrest: true }));
    expect(hand).toEqual({ ...NO_CONTROLS, present: true });
  });

  it("reads a missing gamepad as all released", () => {
    expect(readHand(null)).toEqual(NO_CONTROLS);
    expect(readHand(undefined)).toBe(NO_CONTROLS);
    expect(NO_CONTROLS.present).toBe(false);
  });

  it("tolerates short, sparse and odd gamepads", () => {
    expect(readHand({ buttons: [], axes: [] })).toEqual({ ...NO_CONTROLS, present: true });
    expect(readHand({ buttons: [null, undefined], axes: [0.5, 0.5] })).toEqual({ ...NO_CONTROLS, present: true });
    const odd = readHand({
      buttons: [
        { pressed: true, value: 1.5 },
        { pressed: false, value: NaN },
        null,
        null,
        { pressed: 1 as unknown as boolean, value: 1 },
      ],
      axes: [0, 0, -3, Number.NaN],
    });
    expect(odd).toMatchObject({ index_trigger: 1, hand_trigger: 0, thumbstick: [-1, 0], primary: false });
  });
});

describe("mapControls", () => {
  it("maps A/B to the right and X/Y to the left controller", () => {
    const state = mapControls(
      controller("left", { primary: true, secondary: false }),
      controller("right", { primary: false, secondary: true }),
    );
    expect(state.buttons).toEqual({ A: false, B: true, X: true, Y: false });
    const swapped = mapControls(
      controller("left", { primary: false, secondary: true }),
      controller("right", { primary: true, secondary: false }),
    );
    expect(swapped.buttons).toEqual({ A: true, B: false, X: false, Y: true });
  });

  it("keeps the hands apart", () => {
    const state = mapControls(
      controller("left", { trigger: 0.1, squeeze: 0.2, thumbstick: [0.3, 0.4] }),
      controller("right", { trigger: 0.5, squeeze: 0.6, thumbstick: [-0.7, -0.8] }),
    );
    expect(state.left).toMatchObject({ index_trigger: 0.1, hand_trigger: 0.2, thumbstick: [0.3, 0.4] });
    expect(state.right).toMatchObject({ index_trigger: 0.5, hand_trigger: 0.6, thumbstick: [-0.7, -0.8] });
  });

  it("reads missing controllers as released", () => {
    expect(mapControls(null, controller("right", null))).toEqual({
      left: NO_CONTROLS,
      right: NO_CONTROLS,
      buttons: { A: false, B: false, X: false, Y: false },
    });
  });

  it("always yields values the strict encoder accepts", () => {
    const wild = { buttons: [{ pressed: true, value: 7 }, { pressed: false, value: -Infinity }], axes: [0, 0, NaN, 9] };
    const state = mapControls({ handedness: "left", gamepad: wild }, { handedness: "right", gamepad: wild });
    const hand = (c: typeof state.left) => ({
      pos: [0, 0, 0] as const,
      rot: [0, 0, 0, 1] as const,
      vel: [0, 0, 0] as const,
      ang_vel: [0, 0, 0] as const,
      index_trigger: c.index_trigger,
      hand_trigger: c.hand_trigger,
      tracked: true,
      thumbstick: c.thumbstick,
    });
    expect(() =>
      encode({
        type: "input",
        left: hand(state.left),
        right: hand(state.right),
        buttons: state.buttons,
        head: { pos: [0, 0, 0], rot: [0, 0, 0, 1] },
        timestamp: 1,
        seq: 0,
      }),
    ).not.toThrow();
  });
});

describe("selectControllers", () => {
  it("picks the first controller per hand and ignores tracked hands and other handedness", () => {
    const handLeft: InputSourceLike = { handedness: "left", gamepad: gamepad(), hand: {} };
    const left = controller("left");
    const left2 = controller("left");
    const right = controller("right");
    const none = controller("none");
    expect(selectControllers([none, handLeft, left, right, left2])).toEqual({ left, right });
    expect(selectControllers([handLeft])).toEqual({ left: null, right: null });
    const noHandField: InputSourceLike = { handedness: "right", gamepad: gamepad() };
    expect(selectControllers([noHandField]).right).toBe(noHandField);
  });
});

describe("GamepadMapper", () => {
  it("emits menuPressed once per press of the left menu button", () => {
    const mapper = new GamepadMapper();
    let presses = 0;
    mapper.events.on("menuPressed", () => presses++);
    const frames = [false, true, true, false, true, false, false];
    for (const menu of frames) mapper.update([controller("left", { menu }), controller("right")]);
    expect(presses).toBe(2);
  });

  it("ignores buttons[7] of the right controller", () => {
    const mapper = new GamepadMapper();
    let presses = 0;
    mapper.events.on("menuPressed", () => presses++);
    mapper.update([controller("right", { menu: false })]);
    mapper.update([controller("right", { menu: true })]);
    expect(presses).toBe(0);
  });

  it("does not put the menu button into the mapped state's buttons", () => {
    const mapper = new GamepadMapper();
    const state = mapper.update([controller("left", { menu: true })]);
    expect(state.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    expect(Object.keys(state.buttons)).toEqual(["A", "B", "X", "Y"]);
  });

  it("treats a vanished controller as released and forgets history on reset", () => {
    const mapper = new GamepadMapper();
    let presses = 0;
    mapper.events.on("menuPressed", () => presses++);
    mapper.update([controller("left", { menu: true, trigger: 1 })]);
    expect(mapper.state.left.index_trigger).toBe(1);
    mapper.update([]);
    expect(mapper.state.left).toEqual(NO_CONTROLS);
    mapper.update([controller("left", { menu: true })]);
    expect(presses).toBe(2);
    mapper.reset();
    expect(mapper.state.left).toEqual(NO_CONTROLS);
    mapper.update([controller("left", { menu: true })]);
    expect(presses).toBe(3);
  });
});
