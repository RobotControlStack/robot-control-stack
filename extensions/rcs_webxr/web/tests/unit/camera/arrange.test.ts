import { describe, expect, it } from "vitest";

import { SCALE_RATE, WindowArranger, facingHead, pickWindow, stickScale, windowOutline } from "../../../src/camera/arrange";
import type { ArrangeHand, ArrangeInput, ArrangeWindow } from "../../../src/camera/arrange";
import { windowWorld } from "../../../src/camera/geometry";
import { SCALE_LIMITS } from "../../../src/camera/layout-store";
import type { Pose7 } from "../../../src/protocol/conventions";
import { quatRotate } from "../../../src/protocol/conventions";
import type { HandPointing } from "../../../src/xr/xr-ui";
import { aimRay, xrPose } from "../xr/sources";

const FRAME: Pose7 = [0, 0, 0, 0, 0, 0, 1];
/** straight ahead of a head at (0, 1.6, 0): WebXR (0, 1.6, -1) */
const AHEAD: ArrangeWindow = { name: "wrist", pose: { pos: [1, 0, 1.6], rot: [0, 0, 0, 1] }, width: 0.4, scale: 1, aspect: 0.75, visible: true };
const LEFT: ArrangeWindow = { name: "head", pose: { pos: [1, 0.8, 1.6], rot: [0, 0, 0, 1] }, width: 0.4, scale: 1, aspect: 0.75, visible: true };
const VIEWER = xrPose({ position: [0, 1.6, 0] });
const FROM: [number, number, number] = [0.1, 1.3, -0.1];

const idle: HandPointing = { ray: null, onPanel: false, edge: null, held: false, pressedOutside: false };

function hand(target: readonly number[] | null, pointing: Partial<HandPointing> = {}, stickY = 0, from = FROM): ArrangeHand {
  return { ray: target === null ? null : xrPose(aimRay(from, target)), pointing: { ...idle, ...pointing }, stickY };
}

function input(patch: Partial<ArrangeInput>): ArrangeInput {
  return { active: true, faceViewer: false, frame: FRAME, viewer: VIEWER, windows: [AHEAD, LEFT], left: hand(null), right: hand(null), dt: 1 / 72, ...patch };
}

const CENTRE = [0, 1.6, -1];

describe("window picking", () => {
  it("hits the window a ray points at, picture or title bar, and the nearest one", () => {
    expect(pickWindow(FRAME, xrPose(aimRay(FROM, CENTRE)), [AHEAD, LEFT])?.name).toBe("wrist");
    // the title bar above the picture (0.15 m half height + border) belongs to the window
    expect(pickWindow(FRAME, xrPose(aimRay(FROM, [0, 1.6 + 0.165, -1])), [AHEAD])?.name).toBe("wrist");
    expect(pickWindow(FRAME, xrPose(aimRay(FROM, [0, 1.6 - 0.2, -1])), [AHEAD])).toBeNull();
    expect(pickWindow(FRAME, xrPose(aimRay(FROM, CENTRE)), [{ ...AHEAD, visible: false }])).toBeNull();
    expect(pickWindow(FRAME, null, [AHEAD])).toBeNull();
    const behind = { ...AHEAD, name: "far", pose: { ...AHEAD.pose, pos: [2, 0, 1.6] as const } };
    expect(pickWindow(FRAME, xrPose(aimRay(FROM, CENTRE)), [behind, AHEAD])?.name).toBe("wrist");
  });

  it("outlines the whole window", () => {
    const o = windowOutline(FRAME, AHEAD);
    expect(o.width).toBeCloseTo(0.4 * 1.03);
    expect(o.height).toBeCloseTo(0.4 * (0.75 + 0.03 + 0.09));
    expect(o.placement.position[1]).toBeGreaterThan(1.6);
  });
});

describe("helpers", () => {
  it("turns a window to face the head", () => {
    const q = facingHead([1, 1.6, 0], [0, 1.6, 0], [0, 0, 0, 1]);
    const front = quatRotate(q, [0, 0, 1]);
    expect(front[0]).toBeCloseTo(-1);
    expect(front[1]).toBeCloseTo(0);
    expect(facingHead([0, 1, 0], [0, 2, 0], [0, 0, 0, 1])).toEqual([0, 0, 0, 1]);
  });

  it("scales with the thumbstick, up enlarges, within limits", () => {
    expect(stickScale(1, 0.1, 1)).toBe(1);
    expect(stickScale(1, -1, 0)).toBe(1);
    expect(stickScale(1, -1, 0.05)).toBeCloseTo(Math.exp(SCALE_RATE * 0.05));
    expect(stickScale(1, 1, 0.05)).toBeLessThan(1);
    // a long frame gap counts as at most 0.1 s
    expect(stickScale(1, -1, 5)).toBeCloseTo(Math.exp(SCALE_RATE * 0.1));
    expect(stickScale(SCALE_LIMITS.max, -1, 0.1)).toBe(SCALE_LIMITS.max);
    expect(stickScale(SCALE_LIMITS.min, 1, 0.1)).toBe(SCALE_LIMITS.min);
  });
});

describe("WindowArranger", () => {
  it("hovers, grabs on a trigger pull away from the panels, moves rigidly and places on release", () => {
    const a = new WindowArranger();
    expect(a.update(input({ right: hand(CENTRE) }))).toMatchObject({ hover: "wrist", held: null });
    // a pull that started on a panel item is not a grab
    expect(a.update(input({ right: hand(CENTRE, { edge: "down", held: true }) })).held).toBeNull();
    const grab = a.update(input({ right: hand(CENTRE, { edge: "down", held: true, pressedOutside: true }) }));
    expect(grab).toMatchObject({ hover: "wrist", held: "wrist", move: { name: "wrist", pose: AHEAD.pose, scale: 1 } });
    expect(a.holding).toBe("wrist");
    // move the controller 0.2 m to the right (WebXR +x), keeping its direction: the window follows rigidly
    const moved = a.update(input({ right: hand([0.2, 1.6, -1], { held: true }, 0, [0.3, 1.3, -0.1]) }));
    const pos = moved.move?.pose.pos ?? [0, 0, 0];
    // WebXR +x is RCS -y
    expect(pos[0]).toBeCloseTo(1);
    expect(pos[1]).toBeCloseTo(-0.2);
    expect(pos[2]).toBeCloseTo(1.6);
    const release = a.update(input({ right: hand([0.2, 1.6, -1], { held: false }, 0, [0.3, 1.3, -0.1]) }));
    expect(release.place?.pose.pos[1]).toBeCloseTo(-0.2);
    expect(release.held).toBeNull();
    expect(a.holding).toBeNull();
  });

  it("keeps a moved window upright and facing the head with face-me", () => {
    const a = new WindowArranger();
    a.update(input({ faceViewer: true, right: hand(CENTRE, { edge: "down", held: true, pressedOutside: true }) }));
    // turn the controller to point 45 degrees to the left: the window swings there and turns to the head
    const r = a.update(input({ faceViewer: true, right: hand([-1, 1.6, -1], { held: true }, 0, FROM) }));
    const pose = r.move?.pose;
    if (pose === undefined) throw new Error("no move");
    const world = windowWorld(FRAME, pose);
    const front = quatRotate(world.quaternion, [0, 0, 1]);
    const toHead = [0 - world.position[0], 0, 0 - world.position[2]];
    const n = Math.hypot(toHead[0] ?? 0, toHead[2] ?? 0);
    expect(front[0]).toBeCloseTo((toHead[0] ?? 0) / n);
    expect(front[2]).toBeCloseTo((toHead[2] ?? 0) / n);
    expect(front[1]).toBeCloseTo(0);
    expect(quatRotate(world.quaternion, [0, 1, 0])[1]).toBeCloseTo(1);
  });

  it("scales the held window with its controller's thumbstick", () => {
    const a = new WindowArranger();
    a.update(input({ right: hand(CENTRE, { edge: "down", held: true, pressedOutside: true }) }));
    const r = a.update(input({ dt: 0.05, right: hand(CENTRE, { held: true }, -1) }));
    expect(r.move?.scale).toBeCloseTo(Math.exp(SCALE_RATE * 0.05));
  });

  it("keeps the window in place while the controller has no pose", () => {
    const a = new WindowArranger();
    a.update(input({ right: hand(CENTRE, { edge: "down", held: true, pressedOutside: true }) }));
    const r = a.update(input({ right: { ray: null, pointing: { ...idle, held: true }, stickY: 0 } }));
    expect(r.move?.pose).toEqual(AHEAD.pose);
  });

  it("places the window when the mode ends while held, and drops it when the window is gone", () => {
    const a = new WindowArranger();
    a.update(input({ right: hand(CENTRE, { edge: "down", held: true, pressedOutside: true }) }));
    expect(a.update(input({ active: false, right: hand(CENTRE, { held: true }) })).place?.name).toBe("wrist");
    a.update(input({ right: hand(CENTRE, { edge: "down", held: true, pressedOutside: true }) }));
    expect(a.update(input({ windows: [LEFT], right: hand(CENTRE, { held: true }) })).place).toBeNull();
    a.update(input({ right: hand(CENTRE, { edge: "down", held: true, pressedOutside: true }) }));
    a.reset();
    expect(a.holding).toBeNull();
  });

  it("does nothing while inactive or pointing at a panel", () => {
    const a = new WindowArranger();
    expect(a.update(input({ active: false, right: hand(CENTRE) })).hover).toBeNull();
    expect(a.update(input({ right: hand(CENTRE, { onPanel: true }) })).hover).toBeNull();
    // the nearer hit of two hands wins
    expect(a.update(input({ left: hand(CENTRE, {}, 0, [-0.1, 1.3, -0.1]), right: hand([-0.8, 1.6, -1]) })).hover).toBe("wrist");
  });
});
