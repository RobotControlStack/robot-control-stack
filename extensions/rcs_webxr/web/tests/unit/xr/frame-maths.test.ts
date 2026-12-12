import { describe, expect, it } from "vitest";

import { quatRotate } from "../../../src/protocol/conventions";
import type { Pose7, Vec3 } from "../../../src/protocol/conventions";
import {
  IDENTITY_POSE_DATA,
  RCS_TO_WEBXR_QUAT,
  ZERO_VEC,
  frameFromTransform,
  handPose,
  headPose,
  poseInRobotFrame,
  robotFrameTransform,
  velocityInRobotFrame,
} from "../../../src/xr/frame-maths";
import type { PoseData } from "../../../src/xr/frame-maths";
import { readJson } from "../protocol/fixtures";
import { xrPose } from "./sources";

function close(actual: readonly number[], expected: readonly number[]): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, 9);
  });
}

/** World point (WebXR axes) of the point p given in RCS axes relative to the robot-frame node. */
function world(frame: Pose7, p: Vec3): Vec3 {
  const t = robotFrameTransform(frame);
  const r = quatRotate(t.quaternion, p);
  return [r[0] + t.position[0], r[1] + t.position[1], r[2] + t.position[2]];
}

describe("robot frame node transform", () => {
  it("maps RCS axes to WebXR axes: x forward to -z, y left to -x, z up to +y", () => {
    close(quatRotate(RCS_TO_WEBXR_QUAT, [1, 0, 0]), [0, 0, -1]);
    close(quatRotate(RCS_TO_WEBXR_QUAT, [0, 1, 0]), [-1, 0, 0]);
    close(quatRotate(RCS_TO_WEBXR_QUAT, [0, 0, 1]), [0, 1, 0]);
  });

  it("places the identity frame at the reference-space origin", () => {
    const identity: Pose7 = [0, 0, 0, 0, 0, 0, 1];
    close(world(identity, [0, 0, 0]), [0, 0, 0]);
    close(world(identity, [0.15, 0, 0]), [0, 0, -0.15]);
  });

  it("applies a translated and rotated frame", () => {
    // frame 1 m forward, 0.5 m left, 0.8 m up (RCS), turned 90 degrees about z (x now points left)
    const s = Math.SQRT1_2;
    const frame: Pose7 = [1, 0.5, 0.8, 0, 0, s, s];
    // origin: RCS (1, 0.5, 0.8) is WebXR (-0.5, 0.8, -1)
    close(world(frame, [0, 0, 0]), [-0.5, 0.8, -1]);
    // the frame's x axis points along RCS +y, i.e. WebXR -x
    close(world(frame, [1, 0, 0]), [-1.5, 0.8, -1]);
    // its z axis is still up
    close(world(frame, [0, 0, 1]), [-0.5, 1.8, -1]);
  });
});

describe("poses in the robot frame", () => {
  const IDENTITY: Pose7 = [0, 0, 0, 0, 0, 0, 1];
  const S = Math.SQRT1_2;
  const LAST: PoseData = { pos: [9, 8, 7], rot: [0, 0, 1, 0] };

  it("converts a WebXR position to RCS axes: x forward, y left, z up", () => {
    // 0.1 m right, 1.2 m up, 0.3 m in front of the origin
    const p = poseInRobotFrame(IDENTITY, xrPose({ position: [0.1, 1.2, -0.3] }));
    close(p?.pos ?? [], [0.3, -0.1, 1.2]);
    close(p?.rot ?? [], [0, 0, 0, 1]);
  });

  it("converts a yaw about WebXR y into a yaw about RCS z", () => {
    const p = poseInRobotFrame(IDENTITY, xrPose({ position: [0, 0, 0], orientation: [0, S, 0, S] }));
    close(p?.rot ?? [], [0, 0, S, S]);
  });

  it("expresses poses relative to a moved and turned robot frame", () => {
    // robot frame at RCS (1, 0, 0), turned 90 degrees about z; a grip at RCS (1, 1, 0) is 1 m along its x
    const frame: Pose7 = [1, 0, 0, 0, 0, S, S];
    const grip = xrPose({ position: [-1, 0, -1] });
    const p = poseInRobotFrame(frame, grip);
    close(p?.pos ?? [], [1, 0, 0]);
    close(p?.rot ?? [], [0, 0, -S, S]);
    // a velocity along RCS +y is along the frame's +x
    close(velocityInRobotFrame(frame, { x: -1, y: 0, z: 0, w: 0 }), [1, 0, 0]);
  });

  it("matches the shared reference vectors", () => {
    type Vector = { frame_rcs: number[]; pose_webxr: number[]; result: number[] };
    const vectors = (readJson("conventions.json") as { webxr_pose_in_frame: Vector[] }).webxr_pose_in_frame;
    expect(vectors.length).toBeGreaterThan(0);
    for (const v of vectors) {
      const [x, y, z, qx, qy, qz, qw] = v.pose_webxr as unknown as Pose7;
      const p = poseInRobotFrame(v.frame_rcs as unknown as Pose7, xrPose({ position: [x, y, z], orientation: [qx, qy, qz, qw] }));
      const actual = [...(p?.pos ?? []), ...(p?.rot ?? [])];
      actual.forEach((value, i) => {
        expect(value).toBeCloseTo(v.result[i] as number, 5);
      });
    }
  });

  it("normalizes the quaternion and rejects unusable poses", () => {
    close(poseInRobotFrame(IDENTITY, xrPose({ position: [0, 0, 0], orientation: [0, 0, 0, 2] }))?.rot ?? [], [0, 0, 0, 1]);
    expect(poseInRobotFrame(IDENTITY, xrPose({ position: [NaN, 0, 0] }))).toBeNull();
    expect(poseInRobotFrame(IDENTITY, xrPose({ position: [0, 0, 0], orientation: [0, 0, 0, 0] }))).toBeNull();
    expect(poseInRobotFrame(IDENTITY, xrPose({ position: [1e308, 0, 0], orientation: [0, 0, 0, 1] }))).not.toBeNull();
    expect(poseInRobotFrame([0, 0, 0, 0, 0, 0, 1], xrPose({ position: [0, 0, 0], orientation: [Infinity, 0, 0, 1] }))).toBeNull();
  });

  it("reads velocities, zero when absent or not finite", () => {
    close(velocityInRobotFrame(IDENTITY, { x: 1, y: 2, z: 3, w: 0 }), [-3, -1, 2]);
    expect(velocityInRobotFrame(IDENTITY, undefined)).toEqual(ZERO_VEC);
    expect(velocityInRobotFrame(IDENTITY, null)).toEqual(ZERO_VEC);
    expect(velocityInRobotFrame(IDENTITY, { x: NaN, y: 0, z: 0, w: 0 })).toEqual(ZERO_VEC);
    expect(velocityInRobotFrame(IDENTITY, { x: 1e308, y: 0, z: 1e308, w: 0 })).not.toEqual(ZERO_VEC);
  });

  it("reports a tracked hand with velocities", () => {
    const h = handPose(
      IDENTITY,
      xrPose({ position: [0, 1, 0], linearVelocity: [0, 0, -1], angularVelocity: [0, 1, 0] }),
      LAST,
    );
    expect(h.tracked).toBe(true);
    close(h.pose.pos, [0, 0, 1]);
    close(h.vel, [1, 0, 0]);
    close(h.angVel, [0, 0, 1]);
  });

  it("reports the last pose, zero velocity and not tracked when the pose is missing, emulated or unusable", () => {
    for (const grip of [
      null,
      xrPose({ position: [0, 1, 0], emulatedPosition: true, linearVelocity: [1, 1, 1] }),
      xrPose({ position: [0, NaN, 0] }),
    ]) {
      expect(handPose(IDENTITY, grip, LAST)).toEqual({ pose: LAST, vel: ZERO_VEC, angVel: ZERO_VEC, tracked: false });
    }
  });

  it("reports the head pose, or the last one", () => {
    close(headPose(IDENTITY, xrPose({ position: [0, 1.6, 0] }), LAST).pos, [0, 0, 1.6]);
    expect(headPose(IDENTITY, null, LAST)).toBe(LAST);
    expect(headPose(IDENTITY, xrPose({ position: [NaN, 0, 0] }), LAST)).toBe(LAST);
    expect(IDENTITY_POSE_DATA).toEqual({ pos: [0, 0, 0], rot: [0, 0, 0, 1] });
  });
});

describe("frameFromTransform", () => {
  it("inverts robotFrameTransform", () => {
    const frames: Pose7[] = [
      [0, 0, 0, 0, 0, 0, 1],
      [1, -2, 0.5, 0, 0, Math.SQRT1_2, Math.SQRT1_2],
      [0.3, 0.2, 0.1, 0.1, -0.2, 0.3, Math.sqrt(1 - 0.14)],
    ];
    for (const f of frames) {
      const back = frameFromTransform(robotFrameTransform(f));
      const sign = back[6] * f[6] + back[3] * f[3] + back[4] * f[4] + back[5] * f[5] < 0 ? -1 : 1;
      back.forEach((v, i) => {
        expect(v).toBeCloseTo((i < 3 ? 1 : sign) * (f[i] as number), 12);
      });
    }
  });
});
