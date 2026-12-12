// End to end: the menu window. The left menu button opens a panel in front of the operator, which is operated
// with a controller ray and the index trigger; the desktop page shows the same menu as HTML.

import { clickButton, enterXr, expect, openApp, settledInput, test } from "./helpers/fixtures";
import { clickItem, itemText, panelInfo, pointAt } from "./helpers/ui";

const DEBUG = { debug: "1" };

test.describe("menu window in the headset", () => {
  test("opens with the menu button in front of the operator and closes with it again", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    expect((await panelInfo(page, "menu")).visible).toBe(false);

    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await settledInput(conn);
    const open = await panelInfo(page, "menu");
    expect(open.visible).toBe(true);
    // 0.6 m in front of the head (IWER starts at (0, 1.6, 0) looking along -z), 0.15 m below eye height
    expect(open.position?.[0]).toBeCloseTo(0, 3);
    expect(open.position?.[1]).toBeCloseTo(1.45, 3);
    expect(open.position?.[2]).toBeCloseTo(-0.6, 3);
    expect(open.width).toBeCloseTo(0.5, 6);
    expect(open.items).toEqual(expect.arrayContaining(["align-by-hand", "status-connection", "status-rtt", "close", "exit-ar"]));
    expect(open.draws).toBeGreaterThan(0);

    // the panel stays where it was placed when the operator turns away
    await quest.setHeadsetPose([0.5, 1.6, 0], [0, Math.SQRT1_2, 0, Math.SQRT1_2]);
    await settledInput(conn);
    expect((await panelInfo(page, "menu")).position).toEqual(open.position);

    await quest.setButton("left", 7, 0);
    const closed = conn.nextSession("menu_closed");
    await quest.setButton("left", 7, 1);
    await closed;
    await settledInput(conn);
    expect((await panelInfo(page, "menu")).visible).toBe(false);
  });

  test("is operated with the controller ray: Close closes the menu", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await settledInput(conn);

    await pointAt(quest, conn, "menu", "close");
    const hovered = await panelInfo(page, "menu");
    expect(hovered.hover).toEqual(["close"]);
    const ray = await page.evaluate(() => (window as unknown as { rcsWebxr: { ui: { ray(h: string): unknown } } }).rcsWebxr.ui.ray("right"));
    expect(ray).toMatchObject({ visible: true, panel: "menu" });

    const closed = conn.nextSession("menu_closed");
    await clickItem(quest, conn, "menu", "close");
    await closed;
    expect((await panelInfo(page, "menu")).visible).toBe(false);
    expect(conn.sessionEvents).toEqual(["xr_entered", "menu_opened", "menu_closed"]);
  });

  test("toggles Align by hand with the left controller and leaves AR with Exit AR", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await quest.setButton("left", 7, 0);
    await settledInput(conn);

    await clickItem(quest, conn, "menu", "align-by-hand", "left");
    await expect(page.getByTestId("menu.align-by-hand")).toHaveAttribute("aria-pressed", "true");

    // the session ends on release, so no input follows it
    await pointAt(quest, conn, "menu", "exit-ar");
    await quest.setButton("right", 0, 1);
    await settledInput(conn);
    await quest.setButton("right", 0, 0);
    await conn.waitForSession("xr_exited");
    await expect(page.getByTestId("xr")).toHaveText("not in AR");
    // the menu closed with the session; alignment by hand ended with it
    await expect(page.getByTestId("menu.align-by-hand")).toHaveAttribute("aria-pressed", "false");
  });

  test("shows the status section with connection, round trip, input rate, recording and mode", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    conn.send({ type: "status", status: { recording: true, last_command: "start", text: "" } });
    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await settledInput(conn);
    expect(await itemText(page, "menu", "status-connection")).toBe("connected");
    expect(await itemText(page, "menu", "status-recording")).toBe("on");
    expect(await itemText(page, "menu", "status-mode")).toBe("simulation");
    await expect.poll(async () => itemText(page, "menu", "status-input-rate")).toMatch(/^\d+ Hz$/);
    await expect.poll(async () => itemText(page, "menu", "status-rtt")).toMatch(/^\d+ ms$/);
  });
});

test.describe("teleop input while the menu is open", () => {
  test("sends triggers and face buttons released while open and resumes with the triggers released", async ({
    page,
    server,
    quest,
  }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setButton("right", 0, 0.9);
    await quest.setButton("left", 0, 0.7);
    await quest.setButton("left", 1, 0.4);
    let msg = await settledInput(conn);
    expect([msg.left.index_trigger, msg.right.index_trigger]).toEqual([expect.closeTo(0.7, 6), expect.closeTo(0.9, 6)]);

    await quest.setButton("left", 7, 1);
    const opened = await conn.waitForSession("menu_opened");
    const openedAt = conn.received.indexOf(opened);
    // pressing face buttons while the menu is open sends nothing
    for (const [hand, index] of [
      ["right", 4],
      ["right", 5],
      ["left", 4],
      ["left", 5],
    ] as const) {
      await quest.setButton(hand, index, 1);
    }
    msg = await settledInput(conn);
    expect(msg.buttons).toEqual({ A: false, B: false, X: false, Y: false });
    expect([msg.left.index_trigger, msg.right.index_trigger]).toEqual([0, 0]);
    // grip triggers are not held
    expect(msg.left.hand_trigger).toBeCloseTo(0.4, 6);
    for (const hand of ["right", "left"] as const) for (const index of [4, 5]) await quest.setButton(hand, index, 0);
    await quest.setButton("right", 4, 1);
    await settledInput(conn);

    await quest.setButton("left", 7, 0);
    const closed = conn.nextSession("menu_closed");
    await quest.setButton("left", 7, 1);
    const closedAt = conn.received.indexOf(await closed);
    msg = await settledInput(conn);
    expect(msg.right.index_trigger).toBeCloseTo(0.9, 6);
    // A, held since the menu was open, stays released until it is let go
    expect(msg.buttons.A).toBe(false);
    const whileOpen = conn.received.slice(openedAt, closedAt).filter((m) => m.type === "input");
    expect(whileOpen.length).toBeGreaterThan(3);
    for (const m of whileOpen) {
      expect(m.buttons).toEqual({ A: false, B: false, X: false, Y: false });
      expect([m.left.index_trigger, m.right.index_trigger]).toEqual([0, 0]);
    }
    // the first input after the menu closed still has the index triggers released
    const firstAfter = conn.received.slice(closedAt).find((m) => m.type === "input");
    expect(firstAfter?.type === "input" && firstAfter.right.index_trigger).toBe(0);

    await quest.setButton("right", 4, 0);
    await settledInput(conn);
    await quest.setButton("right", 4, 1);
    expect((await settledInput(conn)).buttons.A).toBe(true);
  });
});

test.describe("menu window on the desktop page", () => {
  test("is shown as HTML with the same content and actions", async ({ page, server }) => {
    const conn = await openApp(page, server);
    await expect(page.getByTestId("menu-panel")).toBeVisible();
    await expect(page.getByTestId("menu.menu-alignment")).toHaveText("Alignment");
    await expect(page.getByTestId("menu.menu-cameras")).toHaveText("Camera windows");
    await expect(page.getByTestId("menu.camera-none")).toHaveText("No camera windows");
    await expect(page.getByTestId("menu.status-connection")).toHaveText("connected");
    // the mock server sends status (recording off) after welcome
    await expect(page.getByTestId("menu.status-recording")).toHaveText("off");
    conn.send({ type: "status", status: { recording: true, last_command: "start", text: "" } });
    await expect(page.getByTestId("menu.status-recording")).toHaveText("on");
    await clickButton(page, "menu.align-by-hand");
    await expect(page.getByTestId("menu.align-by-hand")).toHaveAttribute("aria-pressed", "true");
    // Close only acts on an open menu in a session; on the desktop nothing is sent
    await clickButton(page, "menu.close");
    expect(conn.sessions).toEqual([]);
  });
});
