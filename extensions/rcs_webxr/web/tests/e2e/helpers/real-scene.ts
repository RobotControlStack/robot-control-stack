// Scene checks against the real Python server: the three.js scene (through the `?debug=1` hook) against the
// world poses MuJoCo computes in the backend from `mjData` (geom_xpos/geom_xmat).

import type { Page } from "@playwright/test";

import type { GeomPose } from "./backend";
import { geomPose, poseError, sceneInfo } from "./scene";

export const POS_TOLERANCE = 1e-4; // m; state frames carry float32
export const ROT_TOLERANCE = 1e-3; // rad

/** The largest position and rotation error of the drawn geoms against `expected`, and the worst geom. */
export async function worstError(page: Page, expected: readonly GeomPose[]): Promise<{ pos: number; rot: number; geom: string }> {
  let worst = { pos: 0, rot: 0, geom: "" };
  for (const g of expected) {
    const actual = await geomPose(page, g.index);
    const err = poseError(actual.rcs, g);
    if (err.pos > worst.pos || err.rot > worst.rot) {
      worst = { pos: Math.max(err.pos, worst.pos), rot: Math.max(err.rot, worst.rot), geom: `${String(g.index)} ${g.name}` };
    }
  }
  return worst;
}

/** Waits until every geom in `expected` is drawn where MuJoCo has it (the publisher sends at 60 Hz). */
export async function waitForPoses(page: Page, expected: readonly GeomPose[], timeoutMs = 10_000): Promise<void> {
  const end = Date.now() + timeoutMs;
  for (;;) {
    const err = await worstError(page, expected);
    if (err.pos < POS_TOLERANCE && err.rot < ROT_TOLERANCE) return;
    if (Date.now() > end) {
      const info = await sceneInfo(page);
      throw new Error(
        `the drawn scene does not match MuJoCo: ${err.pos.toExponential(2)} m / ${err.rot.toExponential(2)} rad at geom ${err.geom}; scene ${JSON.stringify(info.status)}, applied seq ${String(info.appliedSeq)}`,
      );
    }
    await new Promise((resolve) => setTimeout(resolve, 50));
  }
}
