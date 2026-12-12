// End to end against the real Python server with the simulated FR3 duo: its scene in the browser, and the
// full teleop loop (emulated Quest 3 -> browser -> WebXRServer -> MetaQuest3 -> QuestOperator -> TeleopLoop ->
// EmptyWorldFR3Duo), lockstepped as in tests/teleop_session.py so that every check is deterministic.
//
// Tagged @slow (run them alone with `--grep @slow`, skip them with `--grep-invert @slow`). The tests of this
// file run one after the other, and their backends hold the machine-wide lock "fr3", so at most one FR3
// backend is alive at a time.
//
// Frames and tolerances as in tests/test_teleop_fr3_duo.py: the right controller moving 5 cm along the robot
// frame's x moves the right TCP 5 cm along the shared base frame's x within 3 mm; "holds" means no TCP step
// above 2 mm and no drift above 3 mm.

import type { Page } from "@playwright/test";

import type { Backend, SceneInfo } from "../helpers/backend";
import { poll } from "../helpers/backend";
import { matrix, setGrip } from "../helpers/alignment";
import { clickButton } from "../helpers/fixtures";
import type { Quest, V3 } from "../helpers/quest";
import { enterXrReal, expect, openReal, test } from "../helpers/real";
import { waitForPoses } from "../helpers/real-scene";
import { waitForScene } from "../helpers/scene";

test.describe.configure({ mode: "serial" });
// at most one FR3 simulation on the machine, also with several workers or --repeat-each
test.use({ backendOptions: { exclusive: "fr3" } });

const POS_TOL = 0.003; // m
const ANGLE_TOL = (1 * Math.PI) / 180;
const STEP_BOUND = 0.002; // m between two env steps while holding
const HOLD_BOUND = 0.003; // m in total while holding
const SETTLE = 30; // env steps (1 s of simulated time)

type Pose7 = [number, number, number, number, number, number, number];

interface TeleopState {
  tcp: { left: Pose7; right: Pose7 };
  gripper: { left: number; right: number };
  observations: number;
  steps: number;
  resets: number;
}

interface OperatorSample {
  seq: number;
  right: { pos: number[]; index_trigger: number; hand_trigger: number };
  buttons: Record<string, boolean>;
}

/** Waits until QuestOperator has processed an input sent after everything set so far; returns that sample. */
async function sync(backend: Backend): Promise<OperatorSample> {
  const sent = await backend.settledInput();
  return backend.request<OperatorSample>("teleop_wait", { seq: sent.seq });
}

async function run(backend: Backend, steps = 1): Promise<TeleopState> {
  return backend.request<TeleopState>("teleop_run", { steps }, 120_000);
}

async function state(backend: Backend): Promise<TeleopState> {
  return backend.request<TeleopState>("teleop_state");
}

function sub(a: readonly number[], b: readonly number[]): number[] {
  return a.slice(0, 3).map((v, i) => v - (b[i] as number));
}

function expectNear(actual: readonly number[], expected: readonly number[], tol: number, what: string): void {
  actual.forEach((v, i) => {
    expect(Math.abs(v - (expected[i] as number)), `${what}: component ${String(i)} is ${v.toFixed(4)}, expected ${String(expected[i])}`).toBeLessThan(tol);
  });
}

function angleBetween(a: Pose7, b: Pose7): number {
  const dot = Math.abs(a[3] * b[3] + a[4] * b[4] + a[5] * b[5] + a[6] * b[6]);
  return 2 * Math.acos(Math.min(1, dot));
}

/** The right TCP held still from observation `since` on: no step above STEP_BOUND, no drift above HOLD_BOUND. */
async function expectHolds(backend: Backend, since: number, what: string): Promise<void> {
  const positions = await backend.request<number[][]>("teleop_positions", { since });
  const first = positions[0] ?? [0, 0, 0];
  let step = 0;
  let drift = 0;
  positions.forEach((p, i) => {
    if (i > 0) step = Math.max(step, Math.hypot(...sub(p, positions[i - 1] ?? p)));
    drift = Math.max(drift, Math.hypot(...sub(p, first)));
  });
  expect(step, `${what}: the TCP jumped ${(step * 1000).toFixed(1)} mm in one step`).toBeLessThan(STEP_BOUND);
  expect(drift, `${what}: the TCP drifted ${(drift * 1000).toFixed(1)} mm`).toBeLessThan(HOLD_BOUND);
}

/** The emulated right controller, moved in RCS axes of the (default) robot frame. */
class RightHand {
  // WebXR position of the controller (not the grip; the offset between them is constant)
  position: V3 = [0.2, 1.0, -0.3];

  constructor(
    readonly quest: Quest,
    readonly backend: Backend,
  ) {}

  async set(position: V3): Promise<OperatorSample> {
    this.position = position;
    await this.quest.setControllerPose("right", position);
    return sync(this.backend);
  }

  /** Moves by `rcs` (x forward, y left, z up) in `steps` increments, one env step each. */
  async move(rcs: V3, steps = 30): Promise<void> {
    const start = this.position;
    const webxr: V3 = [-rcs[1], rcs[2], -rcs[0]];
    for (let i = 1; i <= steps; i++) {
      await this.set([start[0] + (webxr[0] * i) / steps, start[1] + (webxr[1] * i) / steps, start[2] + (webxr[2] * i) / steps]);
      await run(this.backend, 1);
    }
  }

  async trigger(value: number): Promise<OperatorSample> {
    await this.quest.setButton("right", 0, value);
    return sync(this.backend);
  }
}

/** Presses a face button until the server's status shows `command`, then releases it. */
async function press(backend: Backend, quest: Quest, hand: "left" | "right", index: number, command: string): Promise<void> {
  await quest.setButton(hand, index, 1);
  await poll(async () => {
    const info = await backend.request<{ status: { last_command: string | null } }>("info");
    return info.status.last_command === command ? true : undefined;
  }, 10_000, `status ${command}`);
  await quest.setButton(hand, index, 0);
  await sync(backend);
}

async function dotVisible(page: Page): Promise<boolean> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { ui: { recordingDot(): { visible: boolean } } } }).rcsWebxr.ui.recordingDot().visible);
}

test.describe("FR3 duo", { tag: "@slow" }, () => {
  test("the simplified FR3 scene in the browser matches MuJoCo, before and after the joints move", async ({ page, backend }) => {
    test.setTimeout(120_000);
    const scene = await backend.request<SceneInfo>("scene", { model: "fr3" }, 120_000);
    expect(scene.max_triangles).not.toBeNull();
    expect(scene.rendered_triangles).toBeLessThanOrEqual(scene.max_triangles ?? 0);
    await openReal(page, backend);
    const info = await waitForScene(page, (i) => i.sceneId === scene.scene_id && i.appliedSeq !== null, 60_000);
    expect(info.geoms).toBe(scene.geoms);
    expect(info.triangles).toBe(scene.rendered_triangles);
    await waitForPoses(page, scene.expected);
    const moved = await backend.request<SceneInfo["expected"]>("scene_move", { seed: 5 });
    await waitForPoses(page, moved);
  });

  test("full loop: controller motion moves the simulated arm, buttons record episodes, the menu holds", async ({ page, backend, quest }) => {
    test.setTimeout(240_000);
    const started = await backend.request<{ state: TeleopState }>("teleop_start", { simplify: true }, 180_000);
    expect(started.state.resets).toBe(1);
    await openReal(page, backend);
    // the scene of the running simulation is in the browser
    await waitForScene(page, (i) => i.geoms > 0 && i.appliedSeq !== null, 60_000);
    await expect(page.getByTestId("mode")).toHaveText("simulation");
    await enterXrReal(page, backend);
    const hand = new RightHand(quest, backend);
    await hand.set(hand.position);
    await run(backend, 5);

    // --- 1. hold the index trigger and move 5 cm forward: the right TCP moves 5 cm along the shared x ---------
    const start = (await state(backend)).tcp.right;
    expect((await hand.trigger(1)).right.index_trigger).toBe(1);
    await run(backend, 2);
    await expectHolds(backend, (await state(backend)).observations - 3, "clutching");
    await hand.move([0.05, 0, 0]);
    let s = await run(backend, SETTLE);
    expectNear(sub(s.tcp.right, start), [0.05, 0, 0], POS_TOL, "5 cm forward");
    expect(angleBetween(s.tcp.right, start)).toBeLessThan(ANGLE_TOL);
    await hand.trigger(0);
    await run(backend, 5);

    // --- 2. A starts recording (status line, dot, vibration); B ends it with success -----------------------
    await press(backend, quest, "right", 4, "start");
    await expect(page.getByTestId("status-line-main")).toHaveText("Connected · REC");
    await expect.poll(() => dotVisible(page)).toBe(true);
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(2);
    await run(backend, 1);
    await hand.trigger(1);
    await hand.move([0, 0.02, 0], 12);
    await hand.trigger(0);
    const resets = (await state(backend)).resets;
    await press(backend, quest, "right", 5, "success");
    s = await run(backend, 1);
    expect(s.resets).toBe(resets + 1);
    expectNear(sub(s.tcp.right, start), [0, 0, 0], POS_TOL, "homed after the reset");
    await expect(page.getByTestId("status-line-main")).toHaveText("Connected · not recording");
    await expect(page.getByTestId("status-line-detail")).toHaveText("Last: saved (success)");
    await expect.poll(() => dotVisible(page)).toBe(false);

    // --- 3. A again, Y ends it as a failure -------------------------------------------------------------------
    await press(backend, quest, "right", 4, "start");
    await run(backend, 1);
    await run(backend, 7);
    await press(backend, quest, "left", 5, "failure");
    s = await run(backend, 1);
    expect(s.resets).toBe(resets + 2);
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(2 + 4 + 2 + 6);

    // --- 4. the menu opens mid-motion: the robot holds, and does not jump after it closes -------------------
    await hand.trigger(1);
    await run(backend, 2);
    await hand.move([0.03, 0, 0], 10);
    await quest.setButton("left", 7, 1);
    await backend.waitForSession("menu_opened");
    await quest.setButton("left", 7, 0);
    expect((await sync(backend)).right.index_trigger).toBe(0); // QuestOperator sees the trigger released
    await run(backend, 2); // the waiting step still carries the last target
    let mark = (await state(backend)).observations - 1;
    await hand.move([0, 0.05, 0], 10); // the hand keeps moving while the menu is open
    await run(backend, 5);
    await expectHolds(backend, mark, "menu open");
    const sessions = (await backend.events()).sessions.length;
    await quest.setButton("left", 7, 1);
    await backend.waitForSession("menu_closed", sessions);
    await quest.setButton("left", 7, 0);
    await sync(backend);
    await run(backend, 10);
    await expectHolds(backend, mark, "after the menu closed");
    await hand.trigger(0);
    await run(backend, 3);

    // --- 5. regression: the index trigger held while B is pressed; after the reset the TCP must not jump -----
    // a hand close to the robot frame's origin, so that the absolute pose the old bug used was reachable
    await setGrip(quest, "right", matrix([-0.06, 0.0, -0.08]));
    await sync(backend);
    hand.position = await quest.page.evaluate((): V3 => {
      const p = (window as unknown as { __iwer: { controllers: { right: { position: { x: number; y: number; z: number } } } } }).__iwer
        .controllers.right.position;
      return [p.x, p.y, p.z];
    });
    await run(backend, 5);
    await press(backend, quest, "right", 4, "start");
    await run(backend, 1);
    await hand.trigger(1);
    await run(backend, 2);
    await hand.move([0.05, 0, 0], 15);
    await run(backend, 5);
    const before = (await state(backend)).resets;
    await press(backend, quest, "right", 5, "success"); // the index trigger stays held through the reset
    s = await run(backend, 1);
    expect(s.resets).toBe(before + 1);
    mark = s.observations - 1; // the observation of the reset
    expectNear(sub(s.tcp.right, start), [0, 0, 0], POS_TOL, "homed");
    expect((await sync(backend)).right.index_trigger).toBe(1);
    await run(backend, SETTLE);
    await expectHolds(backend, mark, "trigger held through the reset");
    // and it follows relative motion from where the hand is now
    await hand.move([0, 0, 0.03], 15);
    s = await run(backend, SETTLE);
    expectNear(sub(s.tcp.right, start), [0, 0, 0.03], POS_TOL, "3 cm up after the reset");
    await hand.trigger(0);
    await run(backend, 2);

    // --- the recorded episodes ----------------------------------------------------------------------------------
    await clickButton(page, "exit-xr");
    const { episodes } = await backend.request<{ episodes: [number, boolean][][] }>("teleop_stop", {}, 60_000);
    expect(episodes).toHaveLength(3);
    const outcome = episodes.map((rows) => ({
      steps: rows.map(([step]) => step),
      success: rows.map(([, ok]) => ok),
    }));
    for (const e of outcome) expect(e.steps).toEqual(e.steps.map((_, i) => i)); // consecutive steps from 0
    const successes = outcome.filter((e) => e.success.at(-1) === true);
    const failures = outcome.filter((e) => e.success.every((ok) => !ok));
    expect(successes).toHaveLength(2);
    expect(failures).toHaveLength(1);
    expect(failures[0]?.steps).toHaveLength(7 + 1);
    for (const e of successes) expect(e.success.slice(0, -1).every((ok) => !ok)).toBe(true);
    expect(successes.map((e) => e.steps.length).sort((a, b) => a - b)).toEqual([12 + 1, 2 + 15 + 5 + 1].sort((a, b) => a - b));
  });
});
