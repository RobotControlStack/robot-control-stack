// End to end against the real Python server: what `MetaQuest3.get_controller_data()` returns for the emulated
// Quest 3's controllers, head and buttons, the SimPublisher-style callbacks, and the hold rules of protocol
// README section 8.3, asserted on the Python side.

import { Matrix4, Quaternion, Vector3 } from "three";

import type { Backend, ControllerReading, ServerInput } from "../helpers/backend";
import { poll } from "../helpers/backend";
import { clickButton } from "../helpers/fixtures";
import type { Q4, V3 } from "../helpers/quest";
import { enterXrReal, expect, freezeFrames, openReal, test, unfreezeFrames } from "../helpers/real";

const TOLERANCE = 1e-4;
const S = Math.SQRT1_2;

/** Expected grip pose in RCS axes: controller pose times IWER's grip offset, then x = -z, y = -x, z = y. */
function expectedGrip(position: V3, quaternion: Q4, gripOffset: number[]): { pos: number[]; rot: number[] } {
  const m = new Matrix4()
    .compose(new Vector3(...position), new Quaternion(...quaternion), new Vector3(1, 1, 1))
    .multiply(new Matrix4().fromArray(gripOffset));
  const p = new Vector3();
  const q = new Quaternion();
  m.decompose(p, q, new Vector3());
  return { pos: [-p.z, -p.x, p.y], rot: [-q.z, -q.x, q.y, q.w] };
}

function expectVec(actual: readonly number[], expected: readonly number[], tolerance = TOLERANCE): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(Math.abs(v - (expected[i] as number)), `component ${String(i)}: ${String(v)} vs ${String(expected[i])}`).toBeLessThan(tolerance);
  });
}

function expectQuat(actual: readonly number[], expected: readonly number[]): void {
  const dot = actual.reduce((sum, v, i) => sum + v * (expected[i] as number), 0);
  expectVec(actual, dot < 0 ? expected.map((v) => -v) : expected);
}

type Data = NonNullable<ControllerReading["data"]>;

async function data(backend: Backend): Promise<Data> {
  const reading = await backend.controller();
  expect(reading.data, `get_controller_data() returned None (hold: ${String(reading.hold)})`).not.toBeNull();
  return reading.data as Data;
}

/** Enters AR and consumes the one sample that is released after the "no XR session" hold. */
async function enterAndSettle(page: Parameters<typeof enterXrReal>[0], backend: Backend): Promise<void> {
  await enterXrReal(page, backend);
  await backend.waitHold((h) => h.hold === null);
  await backend.settledInput();
  const first = await data(backend);
  expect(first.left.index_trigger).toBe(0);
  expect(first.right.index_trigger).toBe(0);
}

/**
 * After a hold has ended: waits (without reading the device) until the server has received an input in which the
 * right index trigger is pulled again, then checks that the first `get_controller_data()` still reports it
 * released and the next one reports it pulled (protocol README 8.3).
 */
async function expectReleasedOnceThenPulled(backend: Backend, value = 1): Promise<void> {
  await backend.waitHold((h) => h.hold === null && h.connected, 10_000, "the hold to end");
  const from = await backend.inputCount();
  await poll(async () => (await backend.inputs(from)).find((m) => m.right.index_trigger === value), 10_000, "a pulled trigger");
  const first = await data(backend);
  expect(first.right.index_trigger, "first data after the hold").toBe(0);
  expect(first.left.index_trigger, "first data after the hold").toBe(0);
  const second = await data(backend);
  expect(second.right.index_trigger, "second data after the hold").toBe(value);
}

/** Polls get_controller_data() until the device holds for `reason`; the right index trigger then reads 0. */
async function expectHeld(backend: Backend, reason: string): Promise<void> {
  // data: after a reconnect the hold (replayed session events) can come before the first input
  const reading = await backend.waitController((r) => r.hold === reason && r.data !== null, 10_000, `hold "${reason}" with data`);
  expect(reading.data, `data while holding (${reason})`).not.toBeNull();
  expect(reading.data?.right.index_trigger).toBe(0);
  expect(reading.data?.left.index_trigger).toBe(0);
}

test.describe("controller input in Python", () => {
  test("poses of both controllers and the head arrive in RCS axes in the robot frame", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    const p0: V3 = [0.2, 1.1, -0.4];
    const q0: Q4 = [0, S, 0, S];
    const pl: V3 = [-0.3, 0.9, -0.2];
    const ql = new Quaternion(0.2, 0.1, -0.3, 0.927).normalize();
    const qln: Q4 = [ql.x, ql.y, ql.z, ql.w];
    await quest.setControllerPose("right", p0, q0);
    await quest.setControllerPose("left", pl, qln);
    await quest.setHeadsetPose([0.1, 1.5, -0.2], [0, S, 0, S]);
    const sent = await backend.settledInput();
    const d = await data(backend);
    const right = expectedGrip(p0, q0, await quest.gripOffset("right"));
    const left = expectedGrip(pl, qln, await quest.gripOffset("left"));
    expectVec(d.right.pos, right.pos);
    expectQuat(d.right.rot, right.rot);
    expectVec(d.left.pos, left.pos);
    expectQuat(d.left.rot, left.rot);
    expectVec(d.head.pos, [0.2, -0.1, 1.5]);
    expectQuat(d.head.rot, [0, 0, S, S]);
    expect(d.right.tracked && d.left.tracked).toBe(true);
    expect(d.right.vel).toEqual([0, 0, 0]);
    expect(d.right.ang_vel).toEqual([0, 0, 0]);
    // Python passes the input through without conversion: the device returns the newest packet's values
    expect(d.seq).toBeGreaterThanOrEqual(sent.seq);
    // the headset clock: Unix-epoch seconds of the page
    expect(Math.abs(d.timestamp - Date.now() / 1000)).toBeLessThan(5);

    // move 0.1 m forward (WebXR -z), 0.05 m left (-x), 0.2 m up: +x, +y, +z in RCS
    await quest.setControllerPose("right", [0.15, 1.3, -0.5], q0);
    await backend.settledInput();
    const moved = await data(backend);
    expectVec(
      [0, 1, 2].map((i) => (moved.right.pos[i] as number) - (d.right.pos[i] as number)),
      [0.1, 0.05, 0.2],
    );
  });

  test("triggers, grips, thumbsticks and face buttons of both hands; the menu button is not sent", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("left", 0, 0.25);
    await quest.setButton("left", 1, 0.5);
    await quest.setThumbstick("left", 0.5, -0.25);
    await quest.setButton("left", 4, 1);
    await quest.setButton("right", 0, 0.75);
    await quest.setButton("right", 1, 1);
    await quest.setThumbstick("right", -1, 1);
    await quest.setButton("right", 5, 1);
    await quest.setButton("right", 3, 1); // thumbstick click: not part of ControllerData
    await backend.settledInput();
    let d = await data(backend);
    expect(d.left).toMatchObject({ index_trigger: 0.25, hand_trigger: 0.5, thumbstick: [0.5, -0.25] });
    expect(d.right).toMatchObject({ index_trigger: 0.75, hand_trigger: 1, thumbstick: [-1, 1] });
    expect(d.buttons).toEqual({ A: false, B: true, X: true, Y: false });

    await quest.setButton("left", 4, 0);
    await quest.setButton("left", 5, 1);
    await quest.setButton("right", 5, 0);
    await quest.setButton("right", 4, 1);
    await backend.settledInput();
    d = await data(backend);
    expect(d.buttons).toEqual({ A: true, B: false, X: false, Y: true });
    expect(Object.keys(d).sort()).toEqual(["buttons", "head", "left", "right", "seq", "timestamp"]);
  });

  test("button and trigger callbacks fire on SimPublisher's edges and thresholds (0.9 press, 0.1 release)", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    const callbacks = async (): Promise<string[]> =>
      (await backend.events()).callbacks.map((c) => (c.kind === "button" ? `button ${String(c.button)}` : `${c.kind} ${String(c.hand)} ${String(c.trigger)}`));
    expect(await callbacks()).toEqual([]);
    const step = async (fn: () => Promise<void>): Promise<string[]> => {
      const before = (await callbacks()).length;
      await fn();
      await backend.settledInput();
      return (await callbacks()).slice(before);
    };
    expect(await step(() => quest.setButton("right", 0, 0.85))).toEqual([]); // not above 0.9
    expect(await step(() => quest.setButton("right", 0, 0.95))).toEqual(["press right index_trigger"]);
    expect(await step(() => quest.setButton("right", 0, 1))).toEqual([]); // still pressed: no new edge
    expect(await step(() => quest.setButton("right", 0, 0.5))).toEqual([]); // not below 0.1
    expect(await step(() => quest.setButton("right", 0, 0.05))).toEqual(["release right index_trigger"]);
    expect(await step(() => quest.setButton("left", 1, 1))).toEqual(["press left hand_trigger"]);
    expect(await step(() => quest.setButton("left", 1, 0))).toEqual(["release left hand_trigger"]);
    for (const [hand, index, name] of [
      ["right", 4, "A"],
      ["right", 5, "B"],
      ["left", 4, "X"],
      ["left", 5, "Y"],
    ] as const) {
      expect(await step(() => quest.setButton(hand, index, 1))).toEqual([`button ${name}`]);
      expect(await step(() => quest.setButton(hand, index, 0))).toEqual([]); // only presses fire
    }
  });

  test("the input rate: one input per XR frame, shown in the page and seen by the server", async ({ page, backend, quest }) => {
    expect(quest).toBeDefined();
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await expect(page.getByTestId("input-rate")).toHaveText(/^\d+ Hz$/);
    const pageRate = Number((await page.getByTestId("input-rate").textContent())?.split(" ")[0]);
    await page.waitForTimeout(1100);
    const { rate } = await backend.request<{ rate: number }>("input_rate", { window: 1.0 });
    expect(pageRate).toBeGreaterThan(20);
    expect(rate).toBeGreaterThan(20);
    // the server sees the rate the page sends
    expect(Math.abs(rate - pageRate) / pageRate).toBeLessThan(0.5);
    // consecutive seq numbers: nothing lost on the way
    const inputs: ServerInput[] = await backend.inputs(0);
    const seqs = inputs.map((m) => m.seq);
    expect(seqs).toEqual(seqs.map((_, i) => (seqs[0] as number) + i));
  });
});

test.describe("hold rules in Python", () => {
  test("before XR there is no data; after entering, the first data has released triggers", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    expect(await backend.controller()).toMatchObject({ data: null, hold: "no XR session", connected: true });
    await quest.setButton("right", 0, 1);
    await page.getByTestId("enter-xr").click();
    await expectReleasedOnceThenPulled(backend);
    // Exit AR: held again (no XR session), data kept with released triggers until it goes stale
    await clickButton(page, "exit-xr");
    await backend.waitForSession("xr_exited");
    const after = await backend.waitController((r) => r.hold === "no XR session" || r.data === null);
    if (after.data !== null) expect(after.data.right.index_trigger).toBe(0);
  });

  test("hidden and visible-blurred hold; visible again releases once", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("right", 0, 1);
    await backend.settledInput((m) => m.right.index_trigger === 1);
    expect((await data(backend)).right.index_trigger).toBe(1);
    for (const state of ["hidden", "visible-blurred"] as const) {
      await quest.setVisibility(state);
      await backend.waitForSession("hidden", (await backend.events()).sessions.length - 1);
      // IWER sends no frames while hidden; while blurred the data (if any) has released triggers
      const reading = await backend.waitController((r) => r.hold === "session hidden" || r.data === null, 10_000, "hidden hold");
      if (reading.data !== null) expect(reading.data.right.index_trigger).toBe(0);
      await quest.setVisibility("visible");
      // IWER drops the input sources while the session is not visible and adds them back with released
      // buttons; the operator still holds the trigger
      await quest.setButton("right", 0, 1);
      await expectReleasedOnceThenPulled(backend);
    }
  });

  test("the menu button holds until the menu closes", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("right", 0, 1);
    await quest.setButton("left", 0, 1);
    await backend.settledInput((m) => m.right.index_trigger === 1);
    expect((await data(backend)).right.index_trigger).toBe(1);
    await quest.setButton("left", 7, 1);
    await backend.waitForSession("menu_opened");
    await quest.setButton("left", 7, 0);
    await expectHeld(backend, "menu open");
    // buttons pressed in the menu do not fire callbacks
    const before = (await backend.events()).callbacks.length;
    await quest.setButton("right", 4, 1);
    await backend.settledInput();
    await quest.setButton("right", 4, 0);
    await backend.settledInput();
    expect((await backend.events()).callbacks.slice(before).filter((c) => c.kind === "button")).toEqual([]);
    await quest.setButton("left", 7, 1);
    await backend.waitForSession("menu_closed");
    await quest.setButton("left", 7, 0);
    await expectReleasedOnceThenPulled(backend);
  });

  test("a tracking reset holds until either answer; realign keeps holding in the menu", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("right", 0, 1);
    await backend.settledInput((m) => m.right.index_trigger === 1);
    await quest.recenter();
    await backend.waitForSession("tracking_reset");
    await expectHeld(backend, "tracking reset not acknowledged");
    await clickButton(page, "ack-frame-ok");
    const ack = await backend.waitForSession("reset_acknowledged");
    expect(ack.answer).toBe("frame_ok");
    await expectReleasedOnceThenPulled(backend);

    const count = (await backend.events()).sessions.length;
    await quest.recenter();
    await backend.waitForSession("tracking_reset", count);
    await expectHeld(backend, "tracking reset not acknowledged");
    await clickButton(page, "ack-realign");
    expect((await backend.waitForSession("reset_acknowledged", count)).answer).toBe("realign");
    await backend.waitForSession("menu_opened", count);
    await expectHeld(backend, "menu open");
    await quest.setButton("left", 7, 1);
    await backend.waitForSession("menu_closed", count);
    await quest.setButton("left", 7, 0);
    await expectReleasedOnceThenPulled(backend);
  });

  test("an untracked controller holds its own index trigger only", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("right", 0, 1);
    await quest.setButton("left", 0, 1);
    await backend.settledInput((m) => m.right.index_trigger === 1 && m.left.index_trigger === 1);
    expect(await data(backend)).toMatchObject({ right: { index_trigger: 1 }, left: { index_trigger: 1 } });
    for (const lose of [() => quest.setEmulatedPosition("right", true), () => quest.setConnected("right", false)]) {
      await lose();
      await backend.settledInput((m) => !m.right.tracked);
      const d = await data(backend);
      expect(d.right).toMatchObject({ tracked: false, index_trigger: 0 });
      expect(d.left).toMatchObject({ tracked: true, index_trigger: 1 });
      await quest.setEmulatedPosition("right", false);
      await quest.setConnected("right", true);
      await quest.setButton("right", 0, 1); // a reconnected IWER controller starts with released buttons
      await backend.settledInput((m) => m.right.tracked && m.right.index_trigger === 1);
      const first = await data(backend);
      expect(first.right.index_trigger, "first data after tracking came back").toBe(0);
      expect(first.left.index_trigger).toBe(1);
      expect((await data(backend)).right.index_trigger).toBe(1);
    }
  });

  test("a dropped WebSocket mid-grip: no data while disconnected, released triggers after the reconnect", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("right", 0, 1);
    await backend.settledInput((m) => m.right.index_trigger === 1);
    expect((await data(backend)).right.index_trigger).toBe(1);
    const sessions = (await backend.events()).sessions.length;
    await backend.request("drop_operator", { mode: "abort" });
    await backend.waitController((r) => !r.connected && r.data === null, 5000, "no data after the drop");
    // the page reconnects (1 s back-off), replays its session state and streams again
    await backend.waitForSession("xr_entered", sessions);
    await expect(page.getByTestId("connection")).toHaveText("connected");
    await expectReleasedOnceThenPulled(backend);
  });

  test("a reconnect while the menu is open or a reset is pending keeps holding (the page replays its state)", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("right", 0, 1);
    await quest.recenter();
    await backend.waitForSession("tracking_reset");
    await quest.setButton("left", 7, 1);
    await backend.waitForSession("menu_opened");
    await quest.setButton("left", 7, 0);
    for (const answer of [null, "frame_ok"] as const) {
      const sessions = (await backend.events()).sessions.length;
      await backend.request("drop_operator", { mode: "abort" });
      await backend.waitForSession("xr_entered", sessions);
      const replayed = (await backend.events()).sessions.slice(sessions).map((s) => s.event);
      // a new connection starts without a session; the page tells the server what still applies
      expect(replayed.slice(0, answer === null ? 3 : 2)).toEqual(answer === null ? ["xr_entered", "menu_opened", "tracking_reset"] : ["xr_entered", "menu_opened"]);
      await expectHeld(backend, "menu open");
      if (answer === null) {
        await clickButton(page, "ack-frame-ok");
        await backend.waitForSession("reset_acknowledged", sessions);
      }
    }
    await quest.setButton("left", 7, 1);
    await backend.waitForSession("menu_closed");
    await quest.setButton("left", 7, 0);
    await quest.setButton("right", 0, 1);
    await expectReleasedOnceThenPulled(backend);
  });

  test("stale input (the page's XR loop stops): None after the timeout, released triggers when frames resume", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterAndSettle(page, backend);
    await quest.setButton("right", 0, 1);
    await backend.settledInput((m) => m.right.index_trigger === 1);
    expect((await data(backend)).right.index_trigger).toBe(1);
    await freezeFrames(page);
    const frozenAt = await backend.inputCount();
    const reading = await backend.waitController((r) => r.data === null, 5000, "stale input to give None");
    expect(reading.connected).toBe(true); // the socket is fine, only the frames stopped
    expect(reading.hold).toBeNull();
    expect(await backend.inputCount()).toBeLessThanOrEqual(frozenAt + 1);
    await unfreezeFrames(page);
    await expectReleasedOnceThenPulled(backend);
  });
});
