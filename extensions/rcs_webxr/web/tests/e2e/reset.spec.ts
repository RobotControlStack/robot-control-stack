// End to end: a tracking reset (IWER's recenter fires the reference space's `reset`) shows a pop-up in
// front of the operator that must be answered; until then the robot holds (index triggers and face buttons
// released in every input), and teleop resumes with the triggers released first.

import type { Input } from "../../src/protocol/codec";
import { enterXr, expect, openApp, settledInput, test } from "./helpers/fixtures";
import type { MockConnection } from "./helpers/mock-server";
import type { Quest } from "./helpers/quest";
import { clickItem, panelInfo } from "./helpers/ui";

const DEBUG = { debug: "1" };

async function reset(quest: Quest, conn: MockConnection): Promise<number> {
  const pending = conn.nextSession("tracking_reset");
  await quest.recenter();
  const msg = await pending;
  await settledInput(conn);
  return conn.received.indexOf(msg);
}

function inputsBetween(conn: MockConnection, from: number, to: number): Input[] {
  return conn.received.slice(from, to).filter((m): m is Input => m.type === "input");
}

test.describe("tracking reset pop-up", () => {
  test("is shown in front of the operator; Frame is still correct resumes with the triggers released first", async ({
    page,
    server,
    quest,
  }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setButton("left", 0, 1);
    expect((await settledInput(conn)).left.index_trigger).toBe(1);

    const resetAt = await reset(quest, conn);
    const popup = await panelInfo(page, "reset");
    expect(popup.visible).toBe(true);
    expect(popup.buttons).toEqual(["reset-realign", "reset-frame-ok"]);
    // IWER's recenter moves the head to the origin; the pop-up is 0.5 m in front of it
    const pos = popup.position ?? [0, 0, 0];
    expect(Math.hypot(pos[0], pos[2])).toBeCloseTo(0.5, 2);
    expect((await panelInfo(page, "menu")).visible).toBe(false);

    // answered with the right controller while the left trigger stays pulled
    await clickItem(quest, conn, "reset", "reset-frame-ok");
    const ack = await conn.waitForSession("reset_acknowledged");
    expect(ack.reset_answer).toBe("frame_ok");
    const ackAt = conn.received.indexOf(ack);
    const held = inputsBetween(conn, resetAt, ackAt);
    expect(held.length).toBeGreaterThan(3);
    for (const m of held) {
      expect([m.left.index_trigger, m.right.index_trigger]).toEqual([0, 0]);
      expect(m.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    }
    await settledInput(conn);
    const after = inputsBetween(conn, ackAt, conn.received.length);
    expect(after[0]?.left.index_trigger).toBe(0);
    expect(after.at(-1)?.left.index_trigger).toBe(1);
    expect((await panelInfo(page, "reset")).visible).toBe(false);
    expect(conn.sessionEvents).toEqual(["xr_entered", "tracking_reset", "reset_acknowledged"]);
  });

  test("Realign now opens the menu with Align by hand active, and the robot keeps holding", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setButton("left", 0, 1);
    await reset(quest, conn);
    await clickItem(quest, conn, "reset", "reset-realign");
    await conn.waitForSession("menu_opened");
    expect(conn.sessions.slice(-2).map((s) => [s.event, s.reset_answer])).toEqual([
      ["reset_acknowledged", "realign"],
      ["menu_opened", null],
    ]);
    await settledInput(conn);
    expect((await panelInfo(page, "menu")).visible).toBe(true);
    await expect(page.getByTestId("menu.align-by-hand")).toHaveAttribute("aria-pressed", "true");
    expect((await settledInput(conn)).left.index_trigger).toBe(0);
  });

  test("hides an open menu while pending and shows it again after the answer", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await quest.setButton("left", 7, 0);
    await reset(quest, conn);
    expect((await panelInfo(page, "menu")).visible).toBe(false);
    expect((await panelInfo(page, "reset")).visible).toBe(true);
    await clickItem(quest, conn, "reset", "reset-frame-ok");
    await conn.waitForSession("reset_acknowledged");
    await settledInput(conn);
    expect((await panelInfo(page, "menu")).visible).toBe(true);
    expect((await panelInfo(page, "reset")).visible).toBe(false);
  });
});
