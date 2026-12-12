import { describe, expect, it } from "vitest";

import * as cv from "../../../src/protocol/conventions";
import { readJson } from "./fixtures";

type Numbers = readonly number[];

interface Reference {
  tolerance: number;
  webxr_to_rcs: Numbers[];
  positions: { webxr: Numbers; rcs: Numbers }[];
  quaternions: { webxr: Numbers; rcs: Numbers }[];
  poses: { webxr: Numbers; rcs: Numbers }[];
  quat_multiply: { a: Numbers; b: Numbers; result: Numbers }[];
  quat_rotate: { quat: Numbers; vector: Numbers; result: Numbers }[];
  pose_compose: { a: Numbers; b: Numbers; result: Numbers }[];
  pose_inverse: { pose: Numbers; result: Numbers }[];
  pose_relative: { frame: Numbers; pose: Numbers; result: Numbers }[];
  webxr_pose_in_frame: { frame_rcs: Numbers; pose_webxr: Numbers; result: Numbers }[];
  webxr_vector_in_frame: { frame_rcs: Numbers; vector_webxr: Numbers; result: Numbers }[];
}

const REF = readJson("conventions.json") as Reference;
const TOL = REF.tolerance;

function close(actual: Numbers, expected: Numbers): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(Math.abs(v - (expected[i] as number)), `element ${String(i)}: ${String(v)} vs ${String(expected[i])}`).toBeLessThan(TOL);
  });
}

describe("reference vectors", () => {
  it("use the same basis change", () => {
    expect(cv.WEBXR_TO_RCS.map((row) => [...row])).toEqual(REF.webxr_to_rcs);
  });

  it("positions and vectors", () => {
    for (const c of REF.positions) {
      close(cv.positionWebxrToRcs(c.webxr), c.rcs);
      close(cv.positionRcsToWebxr(c.rcs), c.webxr);
      close(cv.vectorWebxrToRcs(c.webxr), c.rcs);
      close(cv.vectorRcsToWebxr(c.rcs), c.webxr);
    }
  });

  it("quaternions", () => {
    for (const c of REF.quaternions) {
      close(cv.quatWebxrToRcs(c.webxr), c.rcs);
      close(cv.quatRcsToWebxr(c.rcs), c.webxr);
    }
  });

  it("poses", () => {
    for (const c of REF.poses) {
      close(cv.poseWebxrToRcs(c.webxr), c.rcs);
      close(cv.poseRcsToWebxr(c.rcs), c.webxr);
    }
  });

  it("quaternion product and rotation", () => {
    for (const c of REF.quat_multiply) close(cv.quatMultiply(c.a, c.b), c.result);
    for (const c of REF.quat_rotate) close(cv.quatRotate(c.quat, c.vector), c.result);
  });

  it("pose composition, inverse and relative poses", () => {
    for (const c of REF.pose_compose) close(cv.poseCompose(c.a, c.b), c.result);
    for (const c of REF.pose_inverse) close(cv.poseInverse(c.pose), c.result);
    for (const c of REF.pose_relative) close(cv.poseRelative(c.frame, c.pose), c.result);
  });

  it("poses and vectors in the aligned frame", () => {
    for (const c of REF.webxr_pose_in_frame) close(cv.webxrPoseInFrame(c.frame_rcs, c.pose_webxr), c.result);
    for (const c of REF.webxr_vector_in_frame) close(cv.webxrVectorInFrame(c.frame_rcs, c.vector_webxr), c.result);
  });
});

describe("conventions", () => {
  it("maps webxr forward to rcs forward and keeps identity", () => {
    close(cv.positionWebxrToRcs([0, 0, -1]), [1, 0, 0]);
    close(cv.positionWebxrToRcs([-1, 0, 0]), [0, 1, 0]);
    close(cv.positionWebxrToRcs([0, 1, 0]), [0, 0, 1]);
    expect(cv.quatWebxrToRcs([0, 0, 0, 1])).toEqual([-0, -0, 0, 1]);
  });

  it("matrix round trips cover every branch", () => {
    const h = Math.SQRT1_2;
    for (const q of [
      [0, 0, 0, 1],
      [1, 0, 0, 0],
      [0, 1, 0, 0],
      [0, 0, 1, 0],
      [h, 0, 0, h],
      [0.5, 0.5, 0.5, -0.5],
    ]) {
      const back = cv.quatFromMatrix(cv.quatToMatrix(q));
      const sign = back[3] * (q[3] ?? 0) < 0 || (back[3] === 0 && back.some((v, i) => v * (q[i] ?? 0) < 0)) ? -1 : 1;
      close(
        back.map((v) => v * sign),
        q,
      );
      expect(back[3]).toBeGreaterThanOrEqual(0);
    }
  });

  it("inverse composes to identity and normalizes", () => {
    const p = [0.3, -1.2, 2, 0.5, -0.5, 0.5, 0.5];
    close(cv.poseCompose(p, cv.poseInverse(p)), [0, 0, 0, 0, 0, 0, 1]);
    close(cv.quatNormalize([0, 0, 0, 2]), [0, 0, 0, 1]);
    close(cv.vectorInFrame([0, 0, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2], [1, 0, 0]), [0, -1, 0]);
  });

  it("rejects wrong lengths and degenerate quaternions", () => {
    expect(() => cv.positionWebxrToRcs([1, 2])).toThrow(RangeError);
    expect(() => cv.quatMultiply([0, 0, 0], [0, 0, 0, 1])).toThrow("must have 4 elements");
    expect(() => cv.poseInverse([0, 0, 0])).toThrow("must have 7 elements");
    expect(() => cv.quatNormalize([0, 0, 0, 0])).toThrow("cannot normalize");
    expect(() => cv.quatNormalize([NaN, 0, 0, 1])).toThrow("cannot normalize");
  });

  it("accepts typed arrays", () => {
    close(cv.positionWebxrToRcs(new Float32Array([1, 2, 3])), [-3, -1, 2]);
  });
});
