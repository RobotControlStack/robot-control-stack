import { describe, expect, it } from "vitest";

import type { PoseLike } from "../../../src/xr/frame-maths";
import { sampleFrame } from "../../../src/xr/sample";
import type { XrFrameLike, XrInputSourceLike } from "../../../src/xr/sample";
import { gamepad, xrPose } from "./sources";

const REF = { name: "local-floor" };

function frame(sources: XrInputSourceLike[], poses: Map<object, PoseLike | null | "throw">, viewer: PoseLike | null): XrFrameLike {
  return {
    session: { inputSources: sources },
    getPose(space, base) {
      expect(base).toBe(REF);
      const p = poses.get(space);
      if (p === "throw") throw new DOMException("gone", "InvalidStateError");
      return p ?? null;
    },
    getViewerPose(base) {
      expect(base).toBe(REF);
      return viewer;
    },
  };
}

describe("sampleFrame", () => {
  it("reads the grip poses of both controllers and the viewer pose in the reference space", () => {
    const leftGrip = {};
    const rightGrip = {};
    const left: XrInputSourceLike = { handedness: "left", gamepad: gamepad(), gripSpace: leftGrip, hand: null };
    const right: XrInputSourceLike = { handedness: "right", gamepad: gamepad(), gripSpace: rightGrip, hand: null };
    const lp = xrPose({ position: [-0.2, 1, -0.3] });
    const rp = xrPose({ position: [0.2, 1, -0.3] });
    const head = xrPose({ position: [0, 1.6, 0] });
    const s = sampleFrame(frame([right, left], new Map<object, PoseLike>([[leftGrip, lp], [rightGrip, rp]]), head), REF, 123.5);
    expect(s.time).toBe(123.5);
    expect(s.sources).toEqual([right, left]);
    expect(s.left).toEqual({ source: left, grip: lp, ray: null });
    expect(s.right).toEqual({ source: right, grip: rp, ray: null });
    expect(s.viewer).toBe(head);
  });

  it("yields null poses for missing sources, grip spaces, poses and for getPose errors", () => {
    const space = {};
    const noGrip: XrInputSourceLike = { handedness: "left", gamepad: gamepad(), hand: null };
    const failing: XrInputSourceLike = { handedness: "right", gamepad: gamepad(), gripSpace: space, hand: null };
    let s = sampleFrame(frame([noGrip, failing], new Map([[space, "throw" as const]]), null), REF, 0);
    expect(s.left).toEqual({ source: noGrip, grip: null, ray: null });
    expect(s.right).toEqual({ source: failing, grip: null, ray: null });
    expect(s.viewer).toBeNull();

    s = sampleFrame(frame([{ ...failing, gripSpace: null }], new Map(), null), REF, 0);
    expect(s.right.grip).toBeNull();
    s = sampleFrame(frame([failing], new Map(), null), REF, 0);
    expect(s.right.grip).toBeNull();
    s = sampleFrame(frame([], new Map(), null), REF, 0);
    expect(s.left).toEqual({ source: null, grip: null, ray: null });
  });

  it("ignores tracked hands", () => {
    const space = {};
    const hand: XrInputSourceLike = { handedness: "left", gamepad: null, gripSpace: space, hand: {} };
    const s = sampleFrame(frame([hand], new Map([[space, xrPose({ position: [0, 0, 0] })]]), null), REF, 0);
    expect(s.left).toEqual({ source: null, grip: null, ray: null });
  });

  it("reads the target-ray pose next to the grip pose", () => {
    const grip = {};
    const ray = {};
    const right: XrInputSourceLike = { handedness: "right", gamepad: gamepad(), gripSpace: grip, targetRaySpace: ray, hand: null };
    const gp = xrPose({ position: [0.2, 1, -0.3] });
    const rp = xrPose({ position: [0.2, 1.01, -0.32] });
    const s = sampleFrame(frame([right], new Map<object, PoseLike>([[grip, gp], [ray, rp]]), null), REF, 0);
    expect(s.right).toEqual({ source: right, grip: gp, ray: rp });
    const noRayPose = sampleFrame(frame([right], new Map<object, PoseLike>([[grip, gp]]), null), REF, 0);
    expect(noRayPose.right.ray).toBeNull();
  });

  it("treats a throwing viewer pose as missing", () => {
    const f = frame([], new Map(), null);
    f.getViewerPose = () => {
      throw new Error("no viewer");
    };
    expect(sampleFrame(f, REF, 0).viewer).toBeNull();
  });
});
