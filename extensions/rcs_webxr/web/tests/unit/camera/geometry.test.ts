import { describe, expect, it } from "vitest";

import {
  BORDER,
  DEFAULT_ROW,
  PLANE_BASIS,
  TITLE_HEIGHT,
  defaultRow,
  pictureHeight,
  samePosition,
  windowBounds,
  windowFromWorld,
  windowLocalTransform,
  windowWorld,
} from "../../../src/camera/geometry";
import { quatRotate } from "../../../src/protocol/conventions";
import type { Pose7, Quat, Vec3 } from "../../../src/protocol/conventions";

function close(a: readonly number[], b: readonly number[], eps = 1e-9): void {
  expect(a.length).toBe(b.length);
  a.forEach((v, i) => {
    expect(v).toBeCloseTo(b[i] ?? NaN, -Math.log10(eps));
  });
}

/** q and -q are the same rotation */
function closeQuat(a: Quat, b: Quat): void {
  const dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  expect(Math.abs(dot)).toBeCloseTo(1, 9);
}

const IDENTITY: Pose7 = [0, 0, 0, 0, 0, 0, 1];

describe("window placement", () => {
  it("maps the plane's axes to image right -y, image up +z and front -x", () => {
    close(quatRotate(PLANE_BASIS, [1, 0, 0]), [0, -1, 0]);
    close(quatRotate(PLANE_BASIS, [0, 1, 0]), [0, 0, 1]);
    close(quatRotate(PLANE_BASIS, [0, 0, 1]), [-1, 0, 0]);
  });

  it("puts the node at the placement under the robot-frame node", () => {
    const t = windowLocalTransform({ pos: [0.9, 0.1, 0.8], rot: [0, 0, 0, 1] });
    close(t.position, [0.9, 0.1, 0.8]);
    closeQuat(t.quaternion, PLANE_BASIS);
    // a window turned 90 degrees about z faces -y: its front normal (plane +z) points along -y
    const s = Math.SQRT1_2;
    const turned = windowLocalTransform({ pos: [0, 0, 0], rot: [0, 0, s, s] });
    close(quatRotate(turned.quaternion, [0, 0, 1]), [0, -1, 0]);
  });

  it("faces an operator at -x in the reference space for the default robot frame", () => {
    const world = windowWorld(IDENTITY, { pos: [1, 0, 1.6], rot: [0, 0, 0, 1] });
    // RCS (1, 0, 1.6) is WebXR (0, 1.6, -1): straight ahead of a viewer at the origin looking along -z
    close(world.position, [0, 1.6, -1]);
    // its front faces the viewer (+z in WebXR), image right is WebXR +x, image up +y
    close(quatRotate(world.quaternion, [0, 0, 1]), [0, 0, 1]);
    close(quatRotate(world.quaternion, [1, 0, 0]), [1, 0, 0]);
  });

  it("follows the robot frame and inverts", () => {
    const frame: Pose7 = [0.5, -0.2, 0.1, 0, 0, Math.sin(0.4), Math.cos(0.4)];
    const pose = { pos: [0.7, 0.3, 0.9] as Vec3, rot: [0.1, 0.2, 0.3, 0.927] as Quat };
    const norm = Math.hypot(...pose.rot);
    const rot = pose.rot.map((v) => v / norm) as unknown as Quat;
    const world = windowWorld(frame, { pos: pose.pos, rot });
    const back = windowFromWorld(frame, world);
    close(back.pos, pose.pos);
    closeQuat(back.rot, rot);
    const moved = windowWorld([1, 1, 0, 0, 0, 0, 1], { pos: pose.pos, rot });
    // a frame moved 1 m along RCS x and y moves the window along WebXR -z and -x
    const base = windowWorld(IDENTITY, { pos: pose.pos, rot });
    close([moved.position[0] - base.position[0], moved.position[2] - base.position[2]], [-1, -1]);
  });

  it("sizes the picture from one eye's image and outlines the window", () => {
    expect(pictureHeight(0.4, 640, 480)).toBeCloseTo(0.3);
    const b = windowBounds(0.75);
    expect(b).toEqual({ left: -0.5 - BORDER, right: 0.5 + BORDER, bottom: -0.375 - BORDER, top: 0.375 + BORDER + TITLE_HEIGHT });
  });

  it("lays out a default row from the operator's left", () => {
    const row = defaultRow([{ stereo: false }, { stereo: true }, { stereo: false }]);
    const total = DEFAULT_ROW.monoWidth * 2 + DEFAULT_ROW.stereoWidth + 2 * DEFAULT_ROW.gap;
    expect(row.map((p) => p.width)).toEqual([DEFAULT_ROW.monoWidth, DEFAULT_ROW.stereoWidth, DEFAULT_ROW.monoWidth]);
    expect(row[0]?.pos[1]).toBeCloseTo(total / 2 - DEFAULT_ROW.monoWidth / 2);
    expect(row[1]?.pos[1]).toBeCloseTo(0);
    expect(row[2]?.pos[1]).toBeCloseTo(-(total / 2 - DEFAULT_ROW.monoWidth / 2));
    for (const p of row) {
      expect([p.pos[0], p.pos[2]]).toEqual([DEFAULT_ROW.x, DEFAULT_ROW.z]);
      expect(p.rot).toEqual([0, 0, 0, 1]);
    }
    expect(defaultRow([])).toEqual([]);
  });

  it("compares positions to the millimetre", () => {
    expect(samePosition([1, 2, 3], [1, 2, 3.0005])).toBe(true);
    expect(samePosition([1, 2, 3], [1, 2, 3.002])).toBe(false);
  });
});
