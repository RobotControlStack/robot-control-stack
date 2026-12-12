// End to end: the built app in headless Chromium with an emulated Quest 3 (IWER) against the mock server.
// Controller poses and buttons set on the emulated device must arrive in `input` messages exactly as
// protocol/README.md section 8.1 says, in RCS axes (x forward, y left, z up).

import { Matrix4, Quaternion, Vector3 } from "three";

import type { HandState, Input } from "../../src/protocol/codec";
import { clickButton, enterXr, expect, openApp, settledInput, test } from "./helpers/fixtures";
import type { MockConnection } from "./helpers/mock-server";
import type { Hand, Q4, Quest, V3 } from "./helpers/quest";

const TOLERANCE = 1e-4;
const S = Math.SQRT1_2;

/**
 * Expected grip pose in RCS axes, computed independently of the app: the controller pose set on IWER times
 * IWER's grip offset, then the WebXR-to-RCS basis change written out by hand (x = -z, y = -x, z = y).
 */
function expectedGrip(position: V3, quaternion: Q4, gripOffset: number[]): { pos: V3; rot: Q4 } {
  const m = new Matrix4()
    .compose(new Vector3(...position), new Quaternion(...quaternion), new Vector3(1, 1, 1))
    .multiply(new Matrix4().fromArray(gripOffset));
  const p = new Vector3();
  const q = new Quaternion();
  m.decompose(p, q, new Vector3());
  return { pos: [-p.z, -p.x, p.y], rot: [-q.z, -q.x, q.y, q.w] };
}

function expectVec(actual: readonly number[], expected: readonly number[]): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(Math.abs(v - (expected[i] as number)), `component ${String(i)}: ${String(v)} vs ${String(expected[i])}`).toBeLessThan(
      TOLERANCE,
    );
  });
}

/** Quaternions q and -q are the same rotation. */
function expectQuat(actual: readonly number[], expected: Q4): void {
  const dot = actual.reduce((sum, v, i) => sum + v * (expected[i] as number), 0);
  expectVec(actual, dot < 0 ? expected.map((v) => -v) : expected);
}

async function setPoseAndRead(quest: Quest, conn: MockConnection, hand: Hand, position: V3, quaternion: Q4): Promise<HandState> {
  await quest.setControllerPose(hand, position, quaternion);
  const msg = await settledInput(conn);
  return msg[hand];
}

test.describe("controller input with an emulated Quest 3", () => {
  test("enters AR, reports xr_entered and sends one input per frame with consecutive seq", async ({ page, server, quest }) => {
    expect(quest).toBeDefined();
    const conn = await openApp(page, server);
    expect(conn.hello?.xr_available).toBe(true);
    await expect(page.getByTestId("enter-xr")).toBeEnabled();
    await enterXr(page, conn);
    expect(conn.sessionEvents).toEqual(["xr_entered"]);
    await expect(page.getByTestId("xr")).toHaveText("in AR");
    await conn.nextInput();
    await conn.nextInput();
    const seqs = conn.inputs.map((m) => m.seq);
    expect(seqs[0]).toBe(0);
    expect(seqs).toEqual(seqs.map((_, i) => i));
    // the session event comes before the first input
    const types = conn.received.map((m) => m.type);
    expect(types.indexOf("session")).toBeLessThan(types.indexOf("input"));
    expect(conn.invalid).toEqual([]);
  });

  test("reports controller poses in the robot frame in rcs axes", async ({ page, server, quest }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    const offset = await quest.gripOffset("right");
    expect(offset).toHaveLength(16);

    const p0: V3 = [0.2, 1.1, -0.4];
    const q0: Q4 = [0, 0, 0, 1];
    const first = await setPoseAndRead(quest, conn, "right", p0, q0);
    const e0 = expectedGrip(p0, q0, offset);
    expect(first.tracked).toBe(true);
    expectVec(first.pos, e0.pos);
    expectQuat(first.rot, e0.rot);

    // move 0.1 m forward (WebXR -z), 0.05 m left (WebXR -x) and 0.2 m up: RCS +x, +y, +z
    const p1: V3 = [0.15, 1.3, -0.5];
    const moved = await setPoseAndRead(quest, conn, "right", p1, q0);
    expectVec(
      [moved.pos[0] - first.pos[0], moved.pos[1] - first.pos[1], moved.pos[2] - first.pos[2]],
      [0.1, 0.05, 0.2],
    );
    expectQuat(moved.rot, e0.rot);

    // turn 90 degrees to the left (about WebXR +y, which is RCS +z) at the same place
    const q2: Q4 = [0, S, 0, S];
    const turned = await setPoseAndRead(quest, conn, "right", p1, q2);
    const e2 = expectedGrip(p1, q2, offset);
    expectVec(turned.pos, e2.pos);
    expectQuat(turned.rot, e2.rot);
    // the relative rotation between the two grip orientations is 90 degrees about RCS z
    const rel = new Quaternion(...moved.rot).invert().multiply(new Quaternion(...turned.rot));
    const relAxisAngle = 2 * Math.acos(Math.min(1, Math.abs(rel.w)));
    expect(Math.abs(relAxisAngle - Math.PI / 2)).toBeLessThan(TOLERANCE);

    // the left hand is independent of the right
    const pl: V3 = [-0.3, 0.9, -0.2];
    const ql: Q4 = [0.2, 0.1, -0.3, 0.927];
    const qlNorm = new Quaternion(...ql).normalize();
    const qln: Q4 = [qlNorm.x, qlNorm.y, qlNorm.z, qlNorm.w];
    const left = await setPoseAndRead(quest, conn, "left", pl, qln);
    const el = expectedGrip(pl, qln, await quest.gripOffset("left"));
    expectVec(left.pos, el.pos);
    expectQuat(left.rot, el.rot);
    expect(left.vel).toEqual([0, 0, 0]);
    expect(left.ang_vel).toEqual([0, 0, 0]);
  });

  test("reports the head pose in rcs axes", async ({ page, server, quest }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    await quest.setHeadsetPose([0.1, 1.5, -0.2], [0, S, 0, S]);
    const msg = await settledInput(conn);
    expectVec(msg.head.pos, [0.2, -0.1, 1.5]);
    expectQuat(msg.head.rot, [0, 0, S, S]);
  });

  test("maps triggers, grips, thumbsticks and face buttons of both hands", async ({ page, server, quest }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    await quest.setButton("left", 0, 0.25);
    await quest.setButton("left", 1, 0.5);
    await quest.setThumbstick("left", 0.5, -0.25);
    await quest.setButton("left", 4, 1);
    await quest.setButton("right", 0, 0.75);
    await quest.setButton("right", 1, 1);
    await quest.setThumbstick("right", -1, 1);
    await quest.setButton("right", 5, 1);
    let msg = await settledInput(conn);
    expect(msg.left).toMatchObject({ index_trigger: 0.25, hand_trigger: 0.5, thumbstick: [0.5, -0.25] });
    expect(msg.right).toMatchObject({ index_trigger: 0.75, hand_trigger: 1, thumbstick: [-1, 1] });
    expect(msg.buttons).toEqual({ A: false, B: true, X: true, Y: false });

    await quest.setButton("left", 4, 0);
    await quest.setButton("left", 5, 1);
    await quest.setButton("right", 5, 0);
    await quest.setButton("right", 4, 1);
    // the thumbstick click (buttons[3]) is not part of the input
    await quest.setButton("right", 3, 1);
    msg = await settledInput(conn);
    expect(msg.buttons).toEqual({ A: true, B: false, X: false, Y: true });
  });

  test("handles the menu button locally: not sent, raises the local event, holds the index triggers", async ({
    page,
    server,
    quest,
  }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    await quest.setButton("right", 0, 0.8);
    await quest.setButton("left", 0, 0.6);
    expect((await settledInput(conn)).right.index_trigger).toBeCloseTo(0.8, 6);

    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await expect(page.getByTestId("menu-presses")).toHaveText("1");
    const held = await settledInput(conn);
    expect(held.right.index_trigger).toBe(0);
    expect(held.left.index_trigger).toBe(0);
    // grip triggers are not held
    expect(held.left.hand_trigger).toBe(0);
    await quest.setButton("left", 7, 0);
    await quest.setButton("left", 1, 0.5);
    expect((await settledInput(conn)).left.hand_trigger).toBe(0.5);

    // press again: the menu closes and the triggers come back
    const closed = conn.nextSession("menu_closed");
    await quest.setButton("left", 7, 1);
    await closed;
    await expect(page.getByTestId("menu-presses")).toHaveText("2");
    expect((await settledInput(conn)).right.index_trigger).toBeCloseTo(0.8, 6);

    // nothing about the menu button is in any input
    for (const m of conn.inputs) {
      expect(Object.keys(m.buttons)).toEqual(["A", "B", "X", "Y"]);
    }
  });

  test("reports a disconnected or position-emulated controller as not tracked with its last pose", async ({
    page,
    server,
    quest,
  }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    const tracked = await setPoseAndRead(quest, conn, "right", [0.2, 1.0, -0.3], [0, 0, 0, 1]);
    expect(tracked.tracked).toBe(true);

    await quest.setConnected("right", false);
    let msg: Input = await settledInput(conn, (m) => !m.right.tracked);
    expect(msg.right).toMatchObject({ tracked: false, pos: tracked.pos, rot: tracked.rot, vel: [0, 0, 0] });
    expect(msg.left.tracked).toBe(true);

    await quest.setConnected("right", true);
    msg = await settledInput(conn, (m) => m.right.tracked);
    expect(msg.right.tracked).toBe(true);

    const lastLeft = msg.left;
    expect(lastLeft.tracked).toBe(true);
    await quest.setEmulatedPosition("left", true);
    await quest.setControllerPose("left", [-0.5, 1.5, -0.5]);
    msg = await settledInput(conn, (m) => !m.left.tracked);
    expect(msg.left).toMatchObject({ tracked: false, pos: lastLeft.pos, rot: lastLeft.rot });
    await quest.setEmulatedPosition("left", false);
    msg = await settledInput(conn, (m) => m.left.tracked);
    expect(msg.left.tracked).toBe(true);
  });

  test("sends tracking_reset after a reference-space reset and holds the triggers until acknowledged", async ({
    page,
    server,
    quest,
  }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    await quest.setButton("right", 0, 1);
    expect((await settledInput(conn)).right.index_trigger).toBe(1);

    await quest.recenter();
    await conn.waitForSession("tracking_reset");
    await expect(page.getByTestId("xr")).toHaveText("in AR, tracking reset pending");
    for (let i = 0; i < 3; i++) expect((await conn.nextInput()).right.index_trigger).toBe(0);

    await clickButton(page, "ack-frame-ok");
    const ack = await conn.waitForSession("reset_acknowledged");
    expect(ack.reset_answer).toBe("frame_ok");
    expect((await settledInput(conn)).right.index_trigger).toBe(1);

    // "realign" acknowledges and opens the menu, which keeps holding
    const second = conn.nextSession("tracking_reset");
    await quest.recenter();
    await second;
    await clickButton(page, "ack-realign");
    await conn.waitForSession("menu_opened");
    expect(conn.sessions.at(-2)).toMatchObject({ event: "reset_acknowledged", reset_answer: "realign" });
    expect((await settledInput(conn)).right.index_trigger).toBe(0);
  });

  test("reports visibility changes and stops sending input after Exit AR", async ({ page, server, quest }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    await quest.setVisibility("visible-blurred");
    await conn.waitForSession("hidden");
    await quest.setVisibility("visible");
    await conn.waitForSession("visible");

    await clickButton(page, "exit-xr");
    await conn.waitForSession("xr_exited");
    await expect(page.getByTestId("xr")).toHaveText("not in AR");
    await expect(page.getByTestId("enter-xr")).toBeEnabled();
    const count = conn.inputs.length;
    await page.waitForTimeout(300);
    expect(conn.inputs.length).toBe(count);
    expect(conn.sessionEvents).toEqual(["xr_entered", "hidden", "visible", "xr_exited"]);
  });
});
