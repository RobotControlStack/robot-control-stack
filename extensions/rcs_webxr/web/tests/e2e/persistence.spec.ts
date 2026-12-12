// End to end: the aligned robot frame persists across sessions as a persistent WebXR anchor (IWER implements
// anchors and persistent handles, stored on its own localStorage key), and falls back to a frame that holds
// for one session only where anchors or persistence are missing.

import type { Page } from "@playwright/test";
import { Matrix4 } from "three";

import type { Alignment } from "../../src/protocol/codec";
import {
  alignmentPose,
  expectPose,
  frameInfo,
  grabAndPlace,
  matrix,
  rcsPose,
  startAligning,
  yawQuat,
} from "./helpers/alignment";
import { appUrl, clickButton, enterXr, expect, settledInput, test } from "./helpers/fixtures";
import type { MockConnection } from "./helpers/mock-server";

const DEBUG = { debug: "1" };
const PLACE_AT = matrix([0.3, 0, -0.9], yawQuat(-40));

async function exitXr(page: Page, conn: MockConnection): Promise<void> {
  await clickButton(page, "exit-xr");
  await conn.waitForSession("xr_exited");
}

async function restored(conn: MockConnection, from: number): Promise<Alignment> {
  return conn.waitFor((m): m is Alignment => m.type === "alignment" && m.alignment.method === "restored", { from });
}

test.describe("alignment persistence with persistent anchors", () => {
  test("is restored after leaving and re-entering AR and after reloading the page", async ({ page, server, quest }) => {
    await page.goto(appUrl(server.url, DEBUG));
    let conn = await server.connection(0);
    await expect(page.getByTestId("connection")).toHaveText("connected");
    await enterXr(page, conn);
    await startAligning(page, quest, conn);
    const placed = await grabAndPlace(page, quest, conn, new Matrix4(), PLACE_AT);
    expect(placed.alignment).toMatchObject({ method: "manual", persistent: true });
    expectPose(alignmentPose(placed), rcsPose(PLACE_AT));
    // fine-tune: +1 mm along the frame's z axis; the offset is stored with the anchor
    await clickButton(page, "menu.offset-z-p1");
    await expect(page.getByTestId("menu.offset-z-value")).toHaveText("+1 mm");
    const expected = (await frameInfo(page)).pose;
    expect(expected[2]).toBeCloseTo(0.001, 6);
    await expect(page.getByTestId("menu.frame-persistence")).toHaveCount(0);

    await exitXr(page, conn);
    expectPose((await frameInfo(page)).pose, [0, 0, 0, 0, 0, 0, 1]);
    let from = conn.received.length;
    await enterXr(page, conn);
    let r = await restored(conn, from);
    expect(r.alignment.persistent).toBe(true);
    expectPose(alignmentPose(r), expected);
    expect((await frameInfo(page)).status).toMatchObject({ source: "restored", persistent: true });
    await expect(page.getByTestId("menu.frame-status")).toHaveText("Robot frame: restored from the last session");
    await expect(page.getByTestId("menu.offset-z-value")).toHaveText("+1 mm");
    // the controller poses are reported in the restored frame
    const msg = await settledInput(conn);
    expect(msg.head.pos[0]).not.toBeCloseTo(0, 2);

    // a new page (same browser profile, same server) restores it too
    await page.reload();
    conn = await server.connection(1);
    await expect(page.getByTestId("connection")).toHaveText("connected");
    from = conn.received.length;
    await enterXr(page, conn);
    r = await restored(conn, from);
    expectPose(alignmentPose(r), expected);
    expect(conn.of("alignment").map((a) => a.alignment.method)).toEqual(["restored"]);
  });

  test("placing again replaces the stored anchor", async ({ page, server, quest }) => {
    await page.goto(appUrl(server.url, DEBUG));
    const conn = await server.connection(0);
    await enterXr(page, conn);
    await startAligning(page, quest, conn);
    await grabAndPlace(page, quest, conn, new Matrix4(), PLACE_AT);
    const second = matrix([-0.2, 0.1, -0.5], yawQuat(15));
    // the grip still is where the first placement left it, at the frame origin
    const again = await grabAndPlace(page, quest, conn, PLACE_AT, second);
    expect(again.alignment.persistent).toBe(true);
    // the previous persistent anchor was deleted (IWER 2.9 drops it from the session's list, not from its own
    // localStorage copy, so the list is what is checked)
    const persistent = await page.evaluate(
      () => (window as unknown as { __iwer: { activeSession: { persistentAnchors: string[] } } }).__iwer.activeSession.persistentAnchors,
    );
    expect(persistent).toHaveLength(1);
    await exitXr(page, conn);
    const from = conn.received.length;
    await enterXr(page, conn);
    expectPose(alignmentPose(await restored(conn, from)), rcsPose(second));
  });
});

test.describe("without anchors", () => {
  test.use({ questOptions: { anchors: false } });

  test("the frame holds for the session only and the menu says so", async ({ page, server, quest }) => {
    await page.goto(appUrl(server.url, DEBUG));
    const conn = await server.connection(0);
    await enterXr(page, conn);
    await expect(page.getByTestId("menu.frame-persistence")).toHaveText("Alignment will not persist (no persistent anchors)");
    await startAligning(page, quest, conn);
    const placed = await grabAndPlace(page, quest, conn, new Matrix4(), PLACE_AT);
    expect(placed.alignment).toMatchObject({ method: "manual", persistent: false });
    expectPose((await frameInfo(page)).pose, rcsPose(PLACE_AT));
    await expect(page.getByTestId("menu.frame-persistence")).toHaveText("Alignment will not persist");

    await exitXr(page, conn);
    const from = conn.received.length;
    await enterXr(page, conn);
    await settledInput(conn);
    await settledInput(conn);
    expect(conn.received.slice(from).filter((m) => m.type === "alignment")).toEqual([]);
    expectPose((await frameInfo(page)).pose, [0, 0, 0, 0, 0, 0, 1]);
  });
});

test.describe("with anchors but without persistent anchors (private window)", () => {
  test.use({ questOptions: { persistentAnchors: false } });

  test("the frame is anchored for the session but not stored", async ({ page, server, quest }) => {
    await page.goto(appUrl(server.url, DEBUG));
    const conn = await server.connection(0);
    await enterXr(page, conn);
    await startAligning(page, quest, conn);
    const placed = await grabAndPlace(page, quest, conn, new Matrix4(), PLACE_AT);
    expect(placed.alignment).toMatchObject({ method: "manual", persistent: false });
    await expect(page.getByTestId("menu.frame-persistence")).toHaveText("Alignment will not persist");
    // the anchor keeps the frame where it was placed
    await settledInput(conn);
    expectPose((await frameInfo(page)).pose, rcsPose(PLACE_AT));
    await exitXr(page, conn);
    const from = conn.received.length;
    await enterXr(page, conn);
    await settledInput(conn);
    expect(conn.received.slice(from).filter((m) => m.type === "alignment")).toEqual([]);
  });
});
