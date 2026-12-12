// End to end against the real Python server: aligning the robot frame in the headset. Python receives
// `alignment` (MetaQuest3 does not use it, the server keeps the newest for diagnostics) and, more importantly,
// every controller pose `get_controller_data()` returns is expressed in the new frame.

import { Matrix4, Quaternion, Vector3 } from "three";

import type { Backend } from "../helpers/backend";
import { poll } from "../helpers/backend";
import type { AlignmentRecord } from "../helpers/backend";
import { expectPose, frameInfo, matrix, rcsPose, setGrip, yawQuat } from "../helpers/alignment";
import { clickButton } from "../helpers/fixtures";
import type { Quest } from "../helpers/quest";
import { enterXrReal, expect, openReal, test } from "../helpers/real";

async function alignments(backend: Backend): Promise<AlignmentRecord[]> {
  return (await backend.events()).alignments;
}

async function nextAlignment(backend: Backend, from: number, method: string): Promise<AlignmentRecord> {
  return poll(async () => (await alignments(backend)).slice(from).find((a) => a.method === method), 10_000, `alignment ${method}`);
}

function pose(a: AlignmentRecord): number[] {
  return [...a.robot_pose.pos, ...a.robot_pose.rot];
}

/** An RCS-axes pose [x, y, z, qx, qy, qz, qw] as a matrix (in RCS axes). */
function rcsMatrix(p: readonly number[]): Matrix4 {
  return new Matrix4().compose(
    new Vector3(p[0], p[1], p[2]),
    new Quaternion(p[3], p[4], p[5], p[6]),
    new Vector3(1, 1, 1),
  );
}

function asPose(m: Matrix4): number[] {
  const p = new Vector3();
  const q = new Quaternion();
  m.decompose(p, q, new Vector3());
  return [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
}

/** Opens the menu with the menu button and turns "Align by hand" on. */
async function startAligning(page: Parameters<typeof clickButton>[0], quest: Quest, backend: Backend): Promise<void> {
  const from = (await backend.events()).sessions.length;
  await quest.setButton("left", 7, 1);
  await backend.waitForSession("menu_opened", from);
  await quest.setButton("left", 7, 0);
  await clickButton(page, "menu.align-by-hand");
  await expect(page.getByTestId("menu.align-by-hand")).toHaveAttribute("aria-pressed", "true");
}

async function closeMenu(quest: Quest, backend: Backend): Promise<void> {
  const from = (await backend.events()).sessions.length;
  await quest.setButton("left", 7, 1);
  await backend.waitForSession("menu_closed", from);
  await quest.setButton("left", 7, 0);
  await backend.waitHold((h) => h.hold === null);
}

/** Grabs the marker with the right grip at `from`, moves it to `to`, releases; returns the `alignment` Python got. */
async function grabAndPlace(page: Parameters<typeof frameInfo>[0], quest: Quest, backend: Backend, from: Matrix4, to: Matrix4): Promise<AlignmentRecord> {
  await setGrip(quest, "right", from);
  await backend.settledInput();
  expect((await frameInfo(page)).marker).toBe("hover");
  await quest.setButton("right", 0, 1);
  await backend.settledInput();
  expect((await frameInfo(page)).marker).toBe("held");
  await setGrip(quest, "right", to);
  await backend.settledInput();
  const count = (await alignments(backend)).length;
  await quest.setButton("right", 0, 0);
  return nextAlignment(backend, count, "manual");
}

/** The right grip pose Python reports, after everything set so far took effect (two reads: the first after a hold is released). */
async function rightPose(backend: Backend): Promise<number[]> {
  await backend.settledInput();
  await backend.controller();
  const reading = await backend.controller();
  expect(reading.data).not.toBeNull();
  const right = reading.data?.right;
  return [...(right?.pos ?? []), ...(right?.rot ?? [])];
}

test.describe("robot frame alignment, seen from Python", () => {
  test("grab-to-place sends a manual alignment and controller poses arrive in the new frame", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterXrReal(page, backend);
    expect(await alignments(backend)).toEqual([]); // the default frame is not announced
    await startAligning(page, quest, backend);
    const target = matrix([0.4, 0.2, -0.8], yawQuat(30));
    const a = await grabAndPlace(page, quest, backend, new Matrix4(), target);
    expect(a.method).toBe("manual");
    expect(a.persistent).toBe(true);
    expectPose(pose(a), rcsPose(target));
    const info = (await backend.request<{ last_alignment: { alignment: { method: string } } | null }>("info")).last_alignment;
    expect(info?.alignment.method).toBe("manual");
    await closeMenu(quest, backend);

    // the grip at the marker reads as the frame origin; 10 cm further along the frame's own x it reads (0.1, 0, 0)
    expectPose(await rightPose(backend), [0, 0, 0, 0, 0, 0, 1]);
    const forward = target.clone().multiply(matrix([0, 0, -0.1])); // WebXR -z is RCS +x
    await setGrip(quest, "right", forward);
    expectPose(await rightPose(backend), [0.1, 0, 0, 0, 0, 0, 1]);
    // the head in the new frame: IWER's head at (0, 1.6, 0)
    await backend.settledInput();
    const head = (await backend.controller()).data?.head;
    expectPose([...(head?.pos ?? []), ...(head?.rot ?? [])], rcsPose(target.clone().invert().multiply(matrix([0, 1.6, 0]))));

    // a new connection (e.g. after a server restart) learns the frame again from the page
    const count = (await alignments(backend)).length;
    await backend.request("drop_operator", { mode: "abort" });
    const again = await nextAlignment(backend, count, "manual");
    expectPose(pose(again), rcsPose(target));
    expectPose(await rightPose(backend), [0.1, 0, 0, 0, 0, 0, 1]);
  });

  test("offset steppers move the frame by 1 mm and 1 degree; Python gets method offset", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterXrReal(page, backend);
    await startAligning(page, quest, backend);
    const target = matrix([0.3, 0.1, -0.6], yawQuat(-20));
    const placed = pose(await grabAndPlace(page, quest, backend, new Matrix4(), target));
    let count = (await alignments(backend)).length;
    await clickButton(page, "menu.offset-z-p1");
    let a = await nextAlignment(backend, count, "offset");
    // 1 mm along the placed frame's own z (up)
    expectPose(pose(a), asPose(rcsMatrix(placed).multiply(rcsMatrix([0, 0, 0.001, 0, 0, 0, 1]))));
    count = (await alignments(backend)).length;
    await clickButton(page, "menu.offset-rz-p1");
    a = await nextAlignment(backend, count, "offset");
    const rz = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 180);
    const expected = rcsMatrix(placed).multiply(rcsMatrix([0, 0, 0.001, rz.x, rz.y, rz.z, rz.w]));
    expectPose(pose(a), asPose(expected));
    expectPose((await frameInfo(page)).pose, asPose(expected));
    await closeMenu(quest, backend);
    // the grip still at the placed marker: in the offset frame it is 1 mm below and turned -1 degree
    expectPose(await rightPose(backend), asPose(expected.clone().invert().multiply(rcsMatrix(placed))));
  });

  test("the frame is restored after leaving and re-entering AR and after a reload", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterXrReal(page, backend);
    await startAligning(page, quest, backend);
    const target = matrix([-0.2, 0.0, -0.7], yawQuat(45));
    const placed = pose(await grabAndPlace(page, quest, backend, new Matrix4(), target));
    await closeMenu(quest, backend);

    let count = (await alignments(backend)).length;
    await clickButton(page, "exit-xr");
    await backend.waitForSession("xr_exited");
    await enterXrReal(page, backend);
    let r = await nextAlignment(backend, count, "restored");
    expect(r.persistent).toBe(true);
    expectPose(pose(r), placed);
    // the grip where the marker was placed reads as the origin of the restored frame
    await setGrip(quest, "right", target);
    expectPose(await rightPose(backend), [0, 0, 0, 0, 0, 0, 1]);

    count = (await alignments(backend)).length;
    await page.reload();
    await expect(page.getByTestId("connection")).toHaveText("connected");
    await enterXrReal(page, backend);
    r = await nextAlignment(backend, count, "restored");
    expectPose(pose(r), placed);
    await setGrip(quest, "right", target);
    expectPose(await rightPose(backend), [0, 0, 0, 0, 0, 0, 1]);
  });
});
