// Camera windows end to end over real WebRTC: a second page of the browser sends canvas test patterns
// (helpers/camera-sender.ts), the mock server relays the signalling, and the debug hook reads back what the
// app drew.

import type { Page } from "@playwright/test";

import { CameraSender, COLORS, facing, near } from "./helpers/camera-sender";
import type { Rgb, SenderWindow } from "./helpers/camera-sender";
import { expect, openApp, test } from "./helpers/fixtures";
import { waitUntil } from "./helpers/mock-server";

interface WindowInfo {
  name: string;
  stereo: boolean;
  trackId: string | null;
  hasTrack: boolean;
  frames: number;
  videoSize: [number, number] | null;
  playing: boolean;
  visible: boolean;
  pose: { pos: number[]; rot: number[] };
  width: number;
  pictureLayers: number[];
}

interface CameraInfo {
  link: string;
  answers: number;
  tracks: number;
  windows: WindowInfo[];
  videoElements: number;
  textures: number;
}

interface Probe {
  at: [number, number] | null;
  rgba: [number, number, number, number] | null;
}

type CameraHook = {
  info(): CameraInfo;
  lookAt(name: string, distance?: number): void;
  probeDesktop(name: string, points: readonly (readonly [number, number])[]): Probe[];
};

async function cameraInfo(page: Page): Promise<CameraInfo> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera.info());
}

async function waitForFrames(page: Page, name: string, frames = 5): Promise<WindowInfo> {
  let last: WindowInfo | undefined;
  await expect
    .poll(
      async () => {
        last = (await cameraInfo(page)).windows.find((w) => w.name === name);
        return last?.frames ?? 0;
      },
      { timeout: 15_000 },
    )
    .toBeGreaterThanOrEqual(frames);
  return last as WindowInfo;
}

async function probeDesktop(page: Page, name: string, points: readonly (readonly [number, number])[]): Promise<Probe[]> {
  return page.evaluate(
    ([n, pts]) => {
      const cam = (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera;
      cam.lookAt(n);
      return cam.probeDesktop(n, pts);
    },
    [name, points] as const,
  );
}

/** Waits until the window's picture shows `expected` colours at `points` (frames take a moment to arrive). */
async function expectColors(page: Page, name: string, points: readonly (readonly [number, number])[], expected: readonly Rgb[]): Promise<Probe[]> {
  let probes: Probe[] = [];
  await expect
    .poll(
      async () => {
        probes = await probeDesktop(page, name, points);
        return probes.every((p, i) => near(p.rgba, expected[i] as Rgb));
      },
      { timeout: 10_000 },
    )
    .toBe(true);
  return probes;
}

const QUADRANT_POINTS = [
  [0.25, 0.25],
  [0.75, 0.25],
  [0.25, 0.75],
  [0.75, 0.75],
] as const;
const QUADRANT_COLORS = [COLORS.red, COLORS.green, COLORS.blue, COLORS.yellow];

const WRIST: SenderWindow = {
  name: "wrist",
  width: 320,
  height: 240,
  stereo: false,
  pattern: { kind: "quadrants" },
  placement: facing([-0.2, 0, 0.3], 0.4),
};

test.describe("camera windows", () => {
  let sender: CameraSender | null = null;

  test.afterEach(async () => {
    await sender?.close();
    sender = null;
  });

  test("a mono window shows the sender's picture in the desktop viewer", async ({ page, server }) => {
    const videoWarnings: string[] = [];
    page.on("console", (msg) => {
      if (msg.text().includes("rcs_webxr: video")) videoWarnings.push(msg.text());
    });
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    const peer = await sender.connect(conn, [WRIST]);
    await expect(page.getByTestId("video")).toHaveText("ok", { timeout: 15_000 });
    const info = await waitForFrames(page, "wrist");
    expect(info).toMatchObject({ trackId: "0", hasTrack: true, playing: true, stereo: false, videoSize: [320, 240] });
    expect(info.pose.pos).toEqual([-0.2, 0, 0.3]);
    // the app answered and trickled its candidates, ending with the end-of-candidates marker
    expect(conn.of("rtc_answer")).toHaveLength(1);
    await waitUntil(() => (peer.candidates.some((c) => c.type === "rtc_candidate" && c.candidate === "") ? true : undefined));
    expect(peer.errors).toEqual([]);
    expect(await peer.codecs()).toEqual(["video/H264"]);
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    // the server's end-of-candidates marker and every candidate were accepted
    expect(videoWarnings).toEqual([]);
  });

  test("the window list may come before the offer, and a removed window is disposed", async ({ page, server }) => {
    const conn = await openApp(page, server, { debug: "1" });
    // the list without track ids first (a browser that connects while windows exist)
    const { name, width, height, stereo, placement } = WRIST;
    conn.send({ type: "video_windows", windows: [{ name, width, height, stereo, placement, track_id: null }] });
    await expect.poll(async () => (await cameraInfo(page)).windows.map((w) => [w.name, w.hasTrack])).toEqual([["wrist", false]]);
    sender = await CameraSender.open(page.context());
    await sender.connect(conn, [WRIST], { windowsFirst: true });
    await waitForFrames(page, "wrist");
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    expect((await cameraInfo(page)).videoElements).toBe(1);
    const textures = (await cameraInfo(page)).textures;
    conn.send({ type: "video_windows", windows: [] });
    await expect.poll(async () => (await cameraInfo(page)).windows).toEqual([]);
    const after = await cameraInfo(page);
    expect(after.videoElements).toBe(0);
    // the video texture and the title texture are released
    expect(after.textures).toBeLessThanOrEqual(textures - 2);
  });
});
