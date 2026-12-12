import { describe, expect, it } from "vitest";

import { encode } from "../../../src/protocol/codec";
import type { Pose7 } from "../../../src/protocol/conventions";
import { mapControls } from "../../../src/xr/gamepad";
import { InputBuilder } from "../../../src/xr/input-builder";
import { frameSample } from "./sources";

const IDENTITY: Pose7 = [0, 0, 0, 0, 0, 0, 1];
const OPTS = { frameRcs: IDENTITY, holdTriggers: false, timestamp: 1_765_540_800.0125 };

function closeTo(actual: readonly number[], expected: readonly number[]): void {
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, 9);
  });
}

describe("InputBuilder", () => {
  it("builds a complete, valid input message in rcs axes", () => {
    const b = new InputBuilder();
    const sample = frameSample({
      left: { pad: { trigger: 0.25, squeeze: 0.5, thumbstick: [0.1, -0.2], primary: true }, grip: { position: [-0.2, 1, -0.4] } },
      right: {
        pad: { trigger: 0.75, squeeze: 1, thumbstick: [-1, 1], secondary: true },
        grip: { position: [0.2, 1.1, -0.5], linearVelocity: [0, 0, -0.5] },
      },
      viewer: { position: [0, 1.6, 0.1] },
    });
    const msg = b.build(sample, mapControls(sample.left.source, sample.right.source), OPTS);
    expect(msg).toMatchObject({
      type: "input",
      buttons: { A: false, B: true, X: true, Y: false },
      timestamp: 1_765_540_800.0125,
      seq: 0,
    });
    closeTo(msg.left.pos, [0.4, 0.2, 1]);
    closeTo(msg.right.pos, [0.5, -0.2, 1.1]);
    closeTo(msg.right.vel, [0.5, 0, 0]);
    closeTo(msg.head.pos, [-0.1, 0, 1.6]);
    expect(msg.left).toMatchObject({ index_trigger: 0.25, hand_trigger: 0.5, tracked: true, thumbstick: [0.1, -0.2] });
    expect(msg.right).toMatchObject({ index_trigger: 0.75, hand_trigger: 1, tracked: true, thumbstick: [-1, 1] });
    expect(typeof encode(msg)).toBe("string");
  });

  it("counts seq per sent message and restarts at 0", () => {
    const b = new InputBuilder();
    const sample = frameSample({});
    const controls = mapControls(null, null);
    expect(b.build(sample, controls, OPTS).seq).toBe(0);
    expect(b.build(sample, controls, OPTS).seq).toBe(0);
    b.advance();
    b.advance();
    expect(b.seq).toBe(2);
    expect(b.build(sample, controls, OPTS).seq).toBe(2);
    b.resetSeq();
    expect(b.build(sample, controls, OPTS).seq).toBe(0);
  });

  it("forces both index triggers to 0 while holding, and only those", () => {
    const b = new InputBuilder();
    const sample = frameSample({
      left: { pad: { trigger: 1, squeeze: 0.5 }, grip: { position: [0, 1, 0] } },
      right: { pad: { trigger: 0.8, squeeze: 0.25, thumbstick: [0.5, 0.5], primary: true } },
    });
    const msg = b.build(sample, mapControls(sample.left.source, sample.right.source), { ...OPTS, holdTriggers: true });
    expect(msg.left).toMatchObject({ index_trigger: 0, hand_trigger: 0.5 });
    expect(msg.right).toMatchObject({ index_trigger: 0, hand_trigger: 0.25, thumbstick: [0.5, 0.5] });
    expect(msg.buttons.A).toBe(true);
  });

  it("sends an untracked hand with its last known pose, zero velocity and the triggers as read", () => {
    const b = new InputBuilder();
    const first = frameSample({ right: { pad: { trigger: 0.3 }, grip: { position: [0, 1, -0.5], linearVelocity: [1, 0, 0] } } });
    const controls = mapControls(null, first.right.source);
    const tracked = b.build(first, controls, OPTS);
    const lost = frameSample({ right: { pad: { trigger: 0.9 }, grip: null } });
    const msg = b.build(lost, mapControls(null, lost.right.source), OPTS);
    expect(msg.right).toEqual({ ...tracked.right, vel: [0, 0, 0], ang_vel: [0, 0, 0], index_trigger: 0.9, tracked: false });
  });

  it("uses identity poses before the first tracked frame and for missing controllers", () => {
    const b = new InputBuilder();
    const msg = b.build(frameSample({}), mapControls(null, null), OPTS);
    for (const hand of [msg.left, msg.right]) {
      expect(hand).toEqual({
        pos: [0, 0, 0],
        rot: [0, 0, 0, 1],
        vel: [0, 0, 0],
        ang_vel: [0, 0, 0],
        index_trigger: 0,
        hand_trigger: 0,
        tracked: false,
        thumbstick: [0, 0],
      });
    }
    expect(msg.head).toEqual({ pos: [0, 0, 0], rot: [0, 0, 0, 1] });
  });

  it("keeps the last head pose when the viewer pose is missing", () => {
    const b = new InputBuilder();
    const controls = mapControls(null, null);
    const head = b.build(frameSample({ viewer: { position: [0, 1.5, 0] } }), controls, OPTS).head;
    expect(b.build(frameSample({}), controls, OPTS).head).toEqual(head);
  });

  it("expresses poses in the robot frame", () => {
    const b = new InputBuilder();
    const sample = frameSample({ right: { grip: { position: [0, 1, -1] } } });
    // robot frame 1 m in front of the origin (RCS x), at floor height
    const msg = b.build(sample, mapControls(null, sample.right.source), { ...OPTS, frameRcs: [1, 0, 0, 0, 0, 0, 1] });
    closeTo(msg.right.pos, [0, 0, 1]);
  });
});
