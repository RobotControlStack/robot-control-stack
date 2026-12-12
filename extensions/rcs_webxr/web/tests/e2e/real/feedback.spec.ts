// End to end against the real Python server: `MetaQuest3.report(...)` drives the status line, the recording
// dot and the controller vibration of the emulated Quest 3 (1 pulse on start, 2 on success, 3 on failure).

import type { Page } from "@playwright/test";

import type { UiDebug } from "../../../src/render/ui-debug";
import { enterXrReal, expect, openReal, test } from "../helpers/real";

async function statusLine(page: Page): Promise<ReturnType<UiDebug["statusLine"]>> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { ui: UiDebug } }).rcsWebxr.ui.statusLine());
}

async function dotVisible(page: Page): Promise<boolean> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { ui: UiDebug } }).rcsWebxr.ui.recordingDot().visible);
}

test.describe("feedback from MetaQuest3.report()", () => {
  test("recording state and commands: status line, recording dot and vibration", async ({ page, backend, quest }) => {
    await openReal(page, backend);
    await enterXrReal(page, backend);
    await expect(page.getByTestId("status-line-main")).toHaveText("Connected · not recording");
    expect(await dotVisible(page)).toBe(false);

    await backend.request("report", { recording: true, command: "start", text: "episode 1" });
    await expect(page.getByTestId("status-line-main")).toHaveText("Connected · REC");
    await expect(page.getByTestId("status-line-detail")).toHaveText("Last: started · episode 1");
    await expect.poll(() => dotVisible(page)).toBe(true);
    expect((await statusLine(page)).line).toMatchObject({ main: "Connected · REC", recording: true });
    // start: one pulse on each controller
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(2);
    const start = await quest.hapticPulses();
    expect(start.map((p) => p.hand).sort()).toEqual(["left", "right"]);
    expect(start.every((p) => p.value === 0.6 && p.duration === 120)).toBe(true);

    await backend.request("report", { recording: false, command: "success" });
    await expect(page.getByTestId("status-line-main")).toHaveText("Connected · not recording");
    await expect(page.getByTestId("status-line-detail")).toHaveText("Last: saved (success) · episode 1");
    await expect.poll(() => dotVisible(page)).toBe(false);
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(2 + 4);

    await backend.request("report", { recording: false, command: "failure", text: "" });
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(2 + 4 + 6);
    const failure = (await quest.hapticPulses()).slice(6);
    expect(failure.every((p) => p.value === 0.8 && p.duration === 100)).toBe(true);
    await expect(page.getByTestId("status-line-detail")).toHaveText("Last: saved (failure)"); // the episode is stored with success = false
  });

  test("a page that connects later shows the current status; vibration goes to the operator only", async ({ page, backend, quest, context }) => {
    await openReal(page, backend);
    await enterXrReal(page, backend);
    await backend.request("report", { recording: true, command: "start", text: "" });
    await expect.poll(async () => (await quest.hapticPulses()).length).toBe(2);
    const viewer = await context.newPage();
    await openReal(viewer, backend, { role: "viewer" });
    await expect(viewer.getByTestId("status-line-main")).toHaveText("Connected · REC");
    await expect(viewer.getByTestId("recording-dot")).toBeVisible();
    await viewer.close();
  });

  test("haptics outside an XR session are dropped without errors", async ({ page, backend, quest }) => {
    const errors: string[] = [];
    page.on("pageerror", (e) => errors.push(e.message));
    await openReal(page, backend);
    await backend.request("vibrate", { hand: "right", strength: 1.0, duration: 0.05, pulses: 2, gap: 0.05 });
    await backend.request("report", { recording: true, command: "start" });
    await expect(page.getByTestId("recording-dot")).toBeVisible();
    expect(await quest.hapticPulses()).toEqual([]);
    expect(errors).toEqual([]);
  });
});
