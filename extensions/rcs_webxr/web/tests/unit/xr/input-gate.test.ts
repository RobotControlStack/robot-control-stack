import { describe, expect, it } from "vitest";

import { mapControls } from "../../../src/xr/gamepad";
import type { ControlsState } from "../../../src/xr/gamepad";
import { InputGate } from "../../../src/xr/input-gate";
import type { PadState } from "./sources";
import { controller } from "./sources";

function controls(left: PadState, right: PadState): ControlsState {
  return mapControls(controller("left", left), controller("right", right));
}

const HELD = controls({ trigger: 0.5, squeeze: 0.3, primary: true, thumbstick: [0.2, 0] }, { trigger: 1, secondary: true });

describe("InputGate", () => {
  it("passes controls through when not holding", () => {
    const gate = new InputGate();
    expect(gate.apply(HELD, false)).toEqual(HELD);
    gate.commit();
    expect(gate.releasePending).toBe(false);
  });

  it("releases index triggers and face buttons while holding, keeping grips and thumbsticks", () => {
    const gate = new InputGate();
    const out = gate.apply(HELD, true);
    expect(out.left).toMatchObject({ index_trigger: 0, hand_trigger: 0.3, thumbstick: [0.2, 0] });
    expect(out.right.index_trigger).toBe(0);
    expect(out.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    expect(gate.releasePending).toBe(true);
    // a hand with the trigger already released is passed as it is
    const idle = controls({}, {});
    expect(gate.apply(idle, true).left).toBe(idle.left);
  });

  it("sends one input with released triggers after the hold, then the real values", () => {
    const gate = new InputGate();
    gate.apply(HELD, true);
    gate.commit();
    let out = gate.apply(controls({ trigger: 0.5 }, { trigger: 1 }), false);
    expect([out.left.index_trigger, out.right.index_trigger]).toEqual([0, 0]);
    // not sent (e.g. the socket was busy): the next one is still released
    out = gate.apply(controls({ trigger: 0.5 }, { trigger: 1 }), false);
    expect(out.right.index_trigger).toBe(0);
    gate.commit();
    expect(gate.releasePending).toBe(false);
    out = gate.apply(controls({ trigger: 0.5 }, { trigger: 1 }), false);
    expect([out.left.index_trigger, out.right.index_trigger]).toEqual([0.5, 1]);
  });

  it("keeps a button held across the hold released until it is let go", () => {
    const gate = new InputGate();
    gate.apply(HELD, true);
    gate.commit();
    let out = gate.apply(HELD, false);
    expect(out.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    gate.commit();
    out = gate.apply(controls({ primary: true }, {}), false);
    // B (right secondary) was let go; X still held
    expect(out.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    out = gate.apply(controls({}, { secondary: true }), false);
    expect(out.buttons).toEqual({ A: false, B: true, X: false, Y: false });
    out = gate.apply(controls({ primary: true }, {}), false);
    expect(out.buttons.X).toBe(true);
  });

  it("forgets everything on reset", () => {
    const gate = new InputGate();
    gate.apply(HELD, true);
    gate.reset();
    expect(gate.releasePending).toBe(false);
    expect(gate.apply(HELD, false)).toEqual(HELD);
  });
});
