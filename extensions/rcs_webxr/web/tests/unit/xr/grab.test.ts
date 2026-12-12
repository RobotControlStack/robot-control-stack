import { describe, expect, it } from "vitest";

import type { Pose7 } from "../../../src/protocol/conventions";
import { FrameGrabber, PICK_RADIUS, REACH_RADIUS, canGrab } from "../../../src/xr/grab";
import type { GrabHandInput, GrabInput } from "../../../src/xr/grab";
import type { TriggerEdge } from "../../../src/panel/pointer";
import { rayFromPose } from "../../../src/xr/placement";
import { xrPose } from "./sources";
import type { XrPoseInit } from "./sources";

const S = Math.SQRT1_2;
const IDENTITY: Pose7 = [0, 0, 0, 0, 0, 0, 1];

function hand(
  grip: XrPoseInit | null,
  opts: { ray?: XrPoseInit; onPanel?: boolean; edge?: TriggerEdge; held?: boolean; outside?: boolean } = {},
): GrabHandInput {
  const ray = opts.ray === undefined ? null : rayFromPose(xrPose(opts.ray));
  return {
    grip: grip === null ? null : xrPose(grip),
    pointing: {
      ray,
      onPanel: opts.onPanel ?? false,
      edge: opts.edge ?? null,
      held: opts.held ?? false,
      pressedOutside: opts.outside ?? opts.edge === "down",
    },
  };
}

const AWAY = hand({ position: [1, 1, 1] });

function input(left: GrabHandInput, right: GrabHandInput, extra: Partial<GrabInput> = {}): GrabInput {
  return { active: true, keepLevel: true, frame: IDENTITY, left, right, ...extra };
}

function close(actual: readonly number[] | null, expected: readonly number[]): void {
  if (actual === null) throw new Error("no pose");
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, 9);
  });
}

describe("canGrab", () => {
  it("reaches the marker with the grip or points at it with the ray, but not through a panel", () => {
    expect(canGrab(hand({ position: [0, REACH_RADIUS * 0.9, 0] }), IDENTITY)).toBe(true);
    expect(canGrab(hand({ position: [0, REACH_RADIUS * 1.1, 0] }), IDENTITY)).toBe(false);
    // a ray from 1 m up pointing down (orientation: -90 degrees about x turns -z into -y)
    const down = { position: [PICK_RADIUS * 0.5, 1, 0] as [number, number, number], orientation: [-S, 0, 0, S] as [number, number, number, number] };
    expect(canGrab(hand(null, { ray: down }), IDENTITY)).toBe(true);
    expect(canGrab(hand(null, { ray: { ...down, position: [PICK_RADIUS * 1.5, 1, 0] } }), IDENTITY)).toBe(false);
    expect(canGrab(hand({ position: [0, 0, 0] }, { onPanel: true }), IDENTITY)).toBe(false);
    // the marker is at the frame: RCS (1, 0, 0) is WebXR (0, 0, -1)
    expect(canGrab(hand({ position: [0, 0, -1] }), [1, 0, 0, 0, 0, 0, 1])).toBe(true);
    expect(canGrab(hand(null), IDENTITY)).toBe(false);
  });
});

describe("FrameGrabber", () => {
  it("hovers, grabs on the trigger, moves rigidly with the grip and places on release", () => {
    const g = new FrameGrabber();
    // grip 5 cm above the marker
    expect(g.update(input(AWAY, hand({ position: [0, 0.05, 0] })))).toEqual({ marker: "hover", hand: "right", move: null, place: null });
    const grabbed = g.update(input(AWAY, hand({ position: [0, 0.05, 0] }, { edge: "down", held: true })));
    expect(grabbed.marker).toBe("held");
    close(grabbed.move, IDENTITY);
    expect(g.holding).toBe("right");
    // move the grip 0.3 m along WebXR -z (RCS +x) and turn it 90 degrees left (about WebXR +y = RCS +z)
    const moved = g.update(input(AWAY, hand({ position: [0, 0.05, -0.3], orientation: [0, S, 0, S] }, { held: true })));
    // the frame origin was 5 cm below the grip; after turning it is still 5 cm below (turn about the vertical)
    close(moved.move, [0.3, 0, 0, 0, 0, S, S]);
    // tracking lost: stays
    const lost = g.update(input(AWAY, hand(null, { held: true })));
    close(lost.move, [0.3, 0, 0, 0, 0, S, S]);
    const placed = g.update(input(AWAY, hand({ position: [0, 0.05, -0.3], orientation: [0, S, 0, S] }, { edge: "up" })));
    expect(placed.marker).toBe("idle");
    expect(placed.hand).toBe("right");
    close(placed.place, [0.3, 0, 0, 0, 0, S, S]);
    expect(g.holding).toBeNull();
  });

  it("keeps the frame level, or follows a tilt with keep level off", () => {
    // tilt 90 degrees about WebXR x (= RCS -y)
    const tilt: [number, number, number, number] = [S, 0, 0, S];
    for (const keepLevel of [true, false]) {
      const g = new FrameGrabber();
      g.update(input(AWAY, hand({ position: [0, 0, 0] }, { edge: "down", held: true }), { keepLevel }));
      const r = g.update(input(AWAY, hand({ position: [0, 0, 0], orientation: tilt }, { held: true }), { keepLevel }));
      if (keepLevel) close(r.move, IDENTITY);
      else close(r.move, [0, 0, 0, 0, -S, 0, S]);
    }
  });

  it("does not grab when the pull started on a panel item, without a grip pose, or while inactive", () => {
    const g = new FrameGrabber();
    expect(g.update(input(AWAY, hand({ position: [0, 0, 0] }, { edge: "down", held: true, outside: false }))).marker).toBe("hover");
    const pointing = { position: [0, 1, 0] as [number, number, number], orientation: [-S, 0, 0, S] as [number, number, number, number] };
    expect(g.update(input(AWAY, hand(null, { ray: pointing, edge: "down", held: true }))).marker).toBe("hover");
    expect(g.update(input(AWAY, hand({ position: [0, 0, 0] }, { edge: "down", held: true }), { active: false }))).toEqual({
      marker: "idle",
      hand: null,
      move: null,
      place: null,
    });
    expect(g.holding).toBeNull();
  });

  it("prefers the hand that already hovers and places when alignment ends while held", () => {
    const g = new FrameGrabber();
    const near = hand({ position: [0, 0, 0] });
    expect(g.update(input(near, near)).hand).toBe("left");
    // once the right hand hovers alone, it keeps the hover when both qualify
    expect(g.update(input(AWAY, near)).hand).toBe("right");
    expect(g.update(input(near, near)).hand).toBe("right");
    g.update(input(near, hand({ position: [0, 0, 0] }, { edge: "down", held: true })));
    const ended = g.update(input(near, hand({ position: [0, 0, 0] }, { held: true }), { active: false }));
    close(ended.place, IDENTITY);
    g.update(input(near, hand({ position: [0, 0, 0] }, { edge: "down", held: true })));
    g.reset();
    expect(g.holding).toBeNull();
  });
});
