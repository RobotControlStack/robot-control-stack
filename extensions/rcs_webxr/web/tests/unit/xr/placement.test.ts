import { describe, expect, it } from "vitest";

import {
  attachAbove,
  distance,
  headLocked,
  horizontalForward,
  localToPixel,
  panelPoint,
  pixelToLocal,
  placeInFront,
  rayFromPose,
  rayPanelHit,
  rayPoint,
  raySphereHit,
  yawQuat,
} from "../../../src/xr/placement";
import type { Placement } from "../../../src/xr/placement";
import { quatMultiply, quatRotate } from "../../../src/protocol/conventions";
import { xrPose } from "./sources";

const S = Math.SQRT1_2;

function close(actual: readonly number[], expected: readonly number[], digits = 9): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, digits);
  });
}

describe("placeInFront", () => {
  it("places a panel in front of a viewer looking along -z, facing it", () => {
    const p = placeInFront(xrPose({ position: [0, 1.6, 0] }), 0.6, 0.1);
    if (p === null) throw new Error("no placement");
    close(p.position, [0, 1.5, -0.6]);
    // the panel's front normal points back at the viewer
    close(quatRotate(p.quaternion, [0, 0, 1]), [0, 0, 1]);
  });

  it("uses only the heading of a tilted, turned viewer", () => {
    // turned 90 degrees left (looking along -x), then pitched down 30 degrees
    const q = quatMultiply([0, S, 0, S], [Math.sin(-Math.PI / 12), 0, 0, Math.cos(-Math.PI / 12)]);
    const p = placeInFront(xrPose({ position: [1, 1.5, 2], orientation: [...q] }), 0.5);
    if (p === null) throw new Error("no placement");
    close(p.position, [0.5, 1.5, 2]);
    close(quatRotate(p.quaternion, [0, 0, 1]), [1, 0, 0]);
    close(quatRotate(p.quaternion, [0, 1, 0]), [0, 1, 0]);
  });

  it("falls back to the head's up direction when looking straight down, and rejects unusable poses", () => {
    // looking straight down (pitched -90 degrees): the top of the head points forward (-z)
    const down: [number, number, number, number] = [-S, 0, 0, S];
    close(horizontalForward(down), [0, 0, -1]);
    const up: [number, number, number, number] = [S, 0, 0, S];
    close(horizontalForward(up), [0, 0, -1]);
    expect(placeInFront(xrPose({ position: [Number.NaN, 0, 0] }), 1)).toBeNull();
  });
});

describe("rays", () => {
  it("points along the pose's -z axis", () => {
    const r = rayFromPose(xrPose({ position: [1, 2, 3], orientation: [0, S, 0, S] }));
    if (r === null) throw new Error("no ray");
    close(r.origin, [1, 2, 3]);
    close(r.direction, [-1, 0, 0]);
    close(rayPoint(r, 2), [-1, 2, 3]);
    expect(rayFromPose(xrPose({ position: [0, 0, 0], orientation: [0, 0, 0, 0] }))).toBeNull();
  });

  const panel: Placement = { position: [0, 1.5, -1], quaternion: [0, 0, 0, 1] };

  it("hits a panel in local metres from its centre", () => {
    const hit = rayPanelHit({ origin: [0.1, 1.6, 0], direction: [0, 0, -1] }, panel, 0.5, 0.4);
    expect(hit?.distance).toBeCloseTo(1, 9);
    expect(hit?.x).toBeCloseTo(0.1, 9);
    expect(hit?.y).toBeCloseTo(0.1, 9);
    // the back side counts too
    expect(rayPanelHit({ origin: [0, 1.5, -2], direction: [0, 0, 1] }, panel, 0.5, 0.4)?.distance).toBeCloseTo(1, 9);
  });

  it("misses outside the panel, behind the origin and parallel to it", () => {
    expect(rayPanelHit({ origin: [0.3, 1.5, 0], direction: [0, 0, -1] }, panel, 0.5, 0.4)).toBeNull();
    expect(rayPanelHit({ origin: [0, 1.75, 0], direction: [0, 0, -1] }, panel, 0.5, 0.4)).toBeNull();
    expect(rayPanelHit({ origin: [0, 1.5, 0], direction: [0, 0, 1] }, panel, 0.5, 0.4)).toBeNull();
    expect(rayPanelHit({ origin: [0, 1.5, 0], direction: [1, 0, 0] }, panel, 0.5, 0.4)).toBeNull();
  });

  it("hits a turned panel and maps back to the same world point", () => {
    const turned: Placement = { position: [-1, 1, 0], quaternion: yawQuat(Math.PI / 2) };
    const target = panelPoint(turned, 0.1, -0.05);
    close(target, [-1, 0.95, -0.1]);
    const hit = rayPanelHit({ origin: [0, 0.95, -0.1], direction: [-1, 0, 0] }, turned, 0.4, 0.3);
    expect(hit?.x).toBeCloseTo(0.1, 9);
    expect(hit?.y).toBeCloseTo(-0.05, 9);
  });

  it("converts between panel metres and canvas pixels", () => {
    expect(localToPixel(0, 0, 1000, 800, 0.0005)).toEqual([500, 400]);
    const [px, py] = localToPixel(0.1, 0.05, 1000, 800, 0.0005);
    expect(px).toBeCloseTo(700, 9);
    expect(py).toBeCloseTo(300, 9);
    const [x, y] = pixelToLocal(px, py, 1000, 800, 0.0005);
    expect(x).toBeCloseTo(0.1, 12);
    expect(y).toBeCloseTo(0.05, 12);
  });

  it("hits spheres in front, from inside, and misses behind or beside", () => {
    const ray = { origin: [0, 0, 0] as const, direction: [0, 0, -1] as const };
    expect(raySphereHit(ray, [0, 0, -1], 0.1)).toBeCloseTo(0.9, 9);
    expect(raySphereHit(ray, [0, 0, 0.05], 0.1)).toBe(0);
    expect(raySphereHit(ray, [0, 0, 1], 0.1)).toBeNull();
    expect(raySphereHit(ray, [0.2, 0, -1], 0.1)).toBeNull();
    expect(distance([0, 0, 0], [3, 4, 0])).toBe(5);
  });
});

describe("attached and head-locked placements", () => {
  it("puts a panel above the grip, facing the viewer", () => {
    const p = attachAbove(xrPose({ position: [1, 1, 0], orientation: [0.3, 0.2, 0.1, 0.927] }), xrPose({ position: [0, 1.6, 0] }), 0.1);
    if (p === null) throw new Error("no placement");
    close(p.position, [1, 1.1, 0]);
    // front normal points at the viewer (towards -x)
    close(quatRotate(p.quaternion, [0, 0, 1]), [-1, 0, 0]);
    const same = attachAbove(xrPose({ position: [0, 1, 0] }), xrPose({ position: [0, 2, 0] }), 0.1);
    close(same?.quaternion ?? [], [0, 0, 0, 1]);
    expect(attachAbove(xrPose({ position: [Number.NaN, 0, 0] }), xrPose({ position: [0, 0, 0] }), 0.1)).toBeNull();
  });

  it("keeps a point fixed in the viewer's view", () => {
    const p = headLocked(xrPose({ position: [0, 1.6, 0], orientation: [0, S, 0, S] }), [0.3, 0.2, -0.8]);
    // turned 90 degrees left: ahead is -x, right is -z
    close(p?.position ?? [], [-0.8, 1.8, -0.3]);
    expect(headLocked(xrPose({ position: [0, 0, 0], orientation: [0, 0, 0, 0] }), [0, 0, -1])).toBeNull();
  });
});
