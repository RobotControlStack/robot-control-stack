// End to end: aligning the robot frame by hand. With "Align by hand" active in the menu, the frame marker is
// grabbed with the index trigger (by reaching it with the grip or pointing at it), moved rigidly with the
// controller and placed on release; the page then sends `alignment` (method manual) and reports every
// controller pose in the new frame. Expected poses are computed here with three.js, independently of the app.

import { Matrix4, Quaternion, Vector3 } from "three";

import type { Alignment, Input } from "../../src/protocol/codec";
import {
  alignmentPose,
  closeMenu,
  expectPose,
  expectVec,
  frameInfo,
  grabAndPlace,
  matrix,
  rcsPose,
  setGrip,
  startAligning,
  yawQuat,
} from "./helpers/alignment";
import { clickButton, enterXr, expect, openApp, settledInput, test } from "./helpers/fixtures";
import { lookQuat } from "./helpers/quest";
import type { Q4, V3 } from "./helpers/quest";

const DEBUG = { debug: "1" };

test.describe("aligning the robot frame by hand", () => {
  test("grab by reach, move and release: manual alignment, and inputs in the new frame", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    expectPose((await frameInfo(page)).pose, [0, 0, 0, 0, 0, 0, 1]);
    await startAligning(page, quest, conn);

    // the grip exactly at the default frame (reference space origin), then moved and turned 30 degrees left
    const target = matrix([0.4, 0.2, -0.8], yawQuat(30));
    const a = await grabAndPlace(page, quest, conn, new Matrix4(), target);
    const expected = rcsPose(target);
    // RCS: 0.8 forward, 0.4 right (y = -0.4), 0.2 up, turned 30 degrees about z
    expectVec(expected.slice(0, 3), [0.8, -0.4, 0.2]);
    expectPose(alignmentPose(a), expected);
    expect(a.alignment.method).toBe("manual");
    expectPose((await frameInfo(page)).pose, expected);
    expect((await frameInfo(page)).status.source).toBe("manual");
    await expect(page.getByTestId("menu.frame-status")).toHaveText("Robot frame: placed by hand");

    // the controller is at the marker: its grip reads as the frame origin
    await closeMenu(quest, conn);
    const msg: Input = await settledInput(conn);
    expectPose([...msg.right.pos, ...msg.right.rot], [0, 0, 0, 0, 0, 0, 1]);
    // the head is reported in the new frame too: IWER's head at (0, 1.6, 0) in WebXR axes
    const head = new Matrix4().copy(target).invert().multiply(matrix([0, 1.6, 0]));
    expectPose([...msg.head.pos, ...msg.head.rot], rcsPose(head));
  });

  test("keep level: on (default) only position and heading change; off the frame follows the tilt", async ({
    page,
    server,
    quest,
  }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await startAligning(page, quest, conn);
    // turned 20 degrees left and rolled 25 degrees about the forward axis
    const roll: Q4 = [0, 0, Math.sin((25 * Math.PI) / 360), Math.cos((25 * Math.PI) / 360)];
    const turnAndRoll = new Quaternion(...yawQuat(20)).multiply(new Quaternion(...roll));
    const target = matrix([0.1, 0.3, -0.5], [turnAndRoll.x, turnAndRoll.y, turnAndRoll.z, turnAndRoll.w]);

    let a = await grabAndPlace(page, quest, conn, new Matrix4(), target);
    expectPose(alignmentPose(a), rcsPose(matrix([0.1, 0.3, -0.5], yawQuat(20))));

    await clickButton(page, "menu.keep-level");
    await expect(page.getByTestId("menu.keep-level")).toHaveAttribute("aria-pressed", "false");
    // grab where the grip is now (on the frame origin) and roll back to level and further
    const tilted = matrix([0.1, 0.3, -0.5], yawQuat(20)).multiply(matrix([0, 0, 0], roll));
    a = await grabAndPlace(page, quest, conn, matrix([0.1, 0.3, -0.5], yawQuat(20)), tilted);
    expectPose(alignmentPose(a), rcsPose(tilted));
    const z = new Vector3(0, 0, 1).applyQuaternion(new Quaternion(...a.alignment.robot_pose.rot));
    expect(z.z).toBeLessThan(0.99);
  });

  test("grab by pointing the ray at the marker from a distance", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await startAligning(page, quest, conn);
    const from: V3 = [0.25, 1.1, -0.3];
    await quest.aimAt("right", from, [0, 0, 0]);
    await settledInput(conn);
    const info = await frameInfo(page);
    expect(info.marker).toBe("hover");
    const ray = await page.evaluate(() => (window as unknown as { rcsWebxr: { ui: { ray(h: string): { visible: boolean } } } }).rcsWebxr.ui.ray("right"));
    expect(ray.visible).toBe(true);
    await quest.setButton("right", 0, 1);
    await settledInput(conn);
    // move the controller 0.1 m to the right and 0.05 m down, without turning it
    const q = lookQuat(from, [0, 0, 0]);
    await quest.setControllerPose("right", [from[0] + 0.1, from[1] - 0.05, from[2]], q);
    await settledInput(conn);
    const count = conn.of("alignment").length;
    await quest.setButton("right", 0, 0);
    await expect.poll(() => conn.of("alignment").length).toBe(count + 1);
    const a = conn.of("alignment")[count] as Alignment;
    // WebXR (+0.1 x, -0.05 y) is RCS (y -0.1, z -0.05)
    expectPose(alignmentPose(a), [0, -0.1, -0.05, 0, 0, 0, 1]);
  });

  test("nothing is grabbed without Align by hand", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await setGrip(quest, "right", new Matrix4());
    await settledInput(conn);
    expect((await frameInfo(page)).marker).toBe("idle");
    await quest.setButton("right", 0, 1);
    await setGrip(quest, "right", matrix([0.3, 0, 0]));
    await settledInput(conn);
    await quest.setButton("right", 0, 0);
    await settledInput(conn);
    expectPose((await frameInfo(page)).pose, [0, 0, 0, 0, 0, 0, 1]);
    expect(conn.of("alignment")).toEqual([]);
  });
});
