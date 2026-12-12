// End to end: operator feedback. `status` from the server drives the status line above the left controller
// and the red recording dot at the edge of the view (checked through the `?debug=1` hook), and the same line
// and dot on the page.

import type { Page } from "@playwright/test";

import type { UiDebug } from "../../src/render/ui-debug";
import { enterXr, expect, openApp, settledInput, test } from "./helpers/fixtures";

const DEBUG = { debug: "1" };

type StatusLineInfo = ReturnType<UiDebug["statusLine"]>;
type DotInfo = ReturnType<UiDebug["recordingDot"]>;

async function statusLine(page: Page): Promise<StatusLineInfo> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { ui: UiDebug } }).rcsWebxr.ui.statusLine());
}

async function recordingDot(page: Page): Promise<DotInfo> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { ui: UiDebug } }).rcsWebxr.ui.recordingDot());
}

test.describe("status line and recording indicator", () => {
  test("in the headset: the line follows the left controller, the dot shows while recording", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.setControllerPose("left", [-0.25, 1.0, -0.35]);
    await settledInput(conn);
    let line = await statusLine(page);
    expect(line.visible).toBe(true);
    // above the left controller (its grip is a few cm from the controller origin)
    expect(line.position?.[0]).toBeCloseTo(-0.25, 1);
    expect(line.position?.[1]).toBeGreaterThan(1.05);
    expect(line.line.main).toBe("Connected · not recording");
    expect(line.line.detail).toBe("Last: - · mock server");
    expect((await recordingDot(page)).visible).toBe(false);

    conn.send({ type: "status", status: { recording: true, last_command: "start", text: "episode 3" } });
    await expect.poll(async () => (await recordingDot(page)).visible).toBe(true);
    line = await statusLine(page);
    expect(line.line).toMatchObject({ main: "Connected · REC", detail: "Last: started · episode 3", recording: true });
    // head-locked: up and to the right of the line of sight (IWER's head at (0, 1.6, 0) looking along -z)
    const dot = (await recordingDot(page)).position ?? [0, 0, 0];
    expect(dot[0]).toBeCloseTo(0.3, 3);
    expect(dot[1]).toBeCloseTo(1.82, 3);
    expect(dot[2]).toBeCloseTo(-0.8, 3);
    await expect(page.getByTestId("recording-dot")).toBeVisible();
    await expect(page.getByTestId("status-line-main")).toHaveText("Connected · REC");

    // the dot moves with the head
    await quest.setHeadsetPose([0, 1.6, 0], [0, Math.SQRT1_2, 0, Math.SQRT1_2]);
    await settledInput(conn);
    const turned = (await recordingDot(page)).position ?? [0, 0, 0];
    expect(turned[0]).toBeCloseTo(-0.8, 3);
    expect(turned[2]).toBeCloseTo(-0.3, 3);

    conn.send({ type: "status", status: { recording: false, last_command: "success", text: "" } });
    await expect.poll(async () => (await recordingDot(page)).visible).toBe(false);
    expect((await statusLine(page)).line.detail).toBe("Last: saved (success)");
    await expect(page.getByTestId("recording-dot")).toBeHidden();
  });

  test("the warning slot shows a pending tracking reset", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    await quest.recenter();
    await conn.waitForSession("tracking_reset");
    await expect(page.getByTestId("status-line-warning")).toHaveText("Tracking reset: answer the pop-up");
    expect((await statusLine(page)).line.warning).toBe("Tracking reset: answer the pop-up");
  });

  test("on the desktop page: line, dot and disconnection warning", async ({ page, server }) => {
    const conn = await openApp(page, server);
    await expect(page.getByTestId("status-line-main")).toHaveText("Connected · not recording");
    await expect(page.getByTestId("status-line-timing")).toContainText("RTT");
    await expect(page.getByTestId("recording-dot")).toBeHidden();
    await expect(page.getByTestId("status-line-warning")).toBeHidden();
    conn.send({ type: "status", status: { recording: true, last_command: "start", text: "" } });
    await expect(page.getByTestId("recording-dot")).toBeVisible();
    conn.closeWith(1011, "gone");
    await expect(page.getByTestId("status-line-main")).toHaveText("Disconnected");
    await expect(page.getByTestId("recording-dot")).toBeHidden();
    await expect(page.getByTestId("status-line-warning")).toContainText("the robot holds");
  });
});

test.describe("controller vibration", () => {
  test("haptic commands pulse the emulated controllers' actuators in a train", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    await enterXr(page, conn);
    conn.send({ type: "haptic", haptic: { hand: "right", strength: 0.8, duration: 0.05, pulses: 3, gap: 0.1 } });
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(3);
    const right = await quest.hapticPulses();
    expect(right.map((p) => [p.hand, p.value, p.duration])).toEqual([
      ["right", 0.8, 50],
      ["right", 0.8, 50],
      ["right", 0.8, 50],
    ]);
    // one pulse every duration + gap = 150 ms (timers may run late, never early)
    for (let i = 1; i < right.length; i++) {
      const dt = (right[i]?.time ?? 0) - (right[i - 1]?.time ?? 0);
      expect(dt).toBeGreaterThanOrEqual(145);
      expect(dt).toBeLessThan(400);
    }
    // the frame loop keeps running meanwhile
    await settledInput(conn);

    conn.send({ type: "haptic", haptic: { hand: "both", strength: 0.3, duration: 0.02, pulses: 1, gap: 0 } });
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(5);
    const both = (await quest.hapticPulses()).slice(3);
    expect(both.map((p) => p.hand).sort()).toEqual(["left", "right"]);
    expect(both.every((p) => p.value === 0.3 && p.duration === 20)).toBe(true);
  });

  test("is ignored outside an XR session", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, DEBUG);
    conn.send({ type: "haptic", haptic: { hand: "both", strength: 1, duration: 0.05, pulses: 2, gap: 0.05 } });
    await page.waitForTimeout(300);
    expect(await quest.hapticPulses()).toEqual([]);
    await expect(page.getByTestId("connection")).toHaveText("connected");
  });
});
