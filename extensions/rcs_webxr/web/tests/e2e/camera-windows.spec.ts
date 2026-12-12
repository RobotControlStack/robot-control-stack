// Camera windows end to end over real WebRTC: a second page of the browser sends canvas test patterns
// (helpers/camera-sender.ts), the mock server relays the signalling, and the debug hook reads back what the
// app drew.

import type { Page } from "@playwright/test";

import { CameraSender, COLORS, facing, near } from "./helpers/camera-sender";
import type { Rgb, SenderWindow } from "./helpers/camera-sender";
import { enterXr, expect, openApp, settledInput, test } from "./helpers/fixtures";
import { waitUntil } from "./helpers/mock-server";
import { clickItem } from "./helpers/ui";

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
  scale: number;
  moved: boolean;
  signal: string;
  dimmed: boolean;
  label: boolean;
  pictureLayers: number[];
}

interface CameraInfo {
  link: string;
  arrange: { arranging: boolean; hover: string | null; held: string | null };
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

interface EyeProbe {
  viewport: [number, number, number, number];
  layers: number;
  pixels: Probe[];
}

type CameraHook = {
  info(): CameraInfo;
  picturePoint(name: string, u: number, v: number): [number, number, number];
  probeXr(name: string, points: readonly (readonly [number, number])[]): Promise<EyeProbe[] | null>;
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

/** The colours drawn at `points` of a window in the next XR frame, per eye camera. */
async function probeXr(page: Page, name: string, points: readonly (readonly [number, number])[]): Promise<EyeProbe[]> {
  const eyes = await page.evaluate(
    ([n, pts]) => (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera.probeXr(n, pts),
    [name, points] as const,
  );
  if (eyes === null) throw new Error(`no window ${name}`);
  return eyes;
}

async function setStereo(page: Page, on: boolean): Promise<void> {
  await page.evaluate((s) => {
    (window as unknown as { __iwer: { stereoEnabled: boolean } }).__iwer.stereoEnabled = s;
  }, on);
}

const CENTRE_POINTS = [
  [0.5, 0.5],
  [0.25, 0.3],
  [0.75, 0.7],
] as const;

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

const HEAD: SenderWindow = {
  name: "head",
  width: 320,
  height: 240,
  stereo: true,
  pattern: { kind: "stereo" },
  // straight ahead of the emulated headset (WebXR (0, 1.6, -1) for the default robot frame)
  placement: facing([1.0, 0, 1.6], 0.5),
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

  test("a stereo window shows the left image in the desktop viewer", async ({ page, server }) => {
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    await sender.connect(conn, [HEAD]);
    const info = await waitForFrames(page, "head");
    // the track is twice as wide as one eye's picture
    expect(info).toMatchObject({ stereo: true, videoSize: [640, 240] });
    // the left quad is on layer 1, the right one on layer 2
    expect(info.pictureLayers).toEqual([1 << 1, 1 << 2]);
    await expectColors(page, "head", CENTRE_POINTS, [COLORS.red, COLORS.red, COLORS.red]);
  });

  test("in XR each eye sees only its own image of a stereo window", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, { debug: "1" });
    await setStereo(page, true);
    sender = await CameraSender.open(page.context());
    await sender.connect(conn, [HEAD]);
    await waitForFrames(page, "head");
    await enterXr(page, conn);
    expect(await quest.isPresenting()).toBe(true);
    let eyes: EyeProbe[] = [];
    await expect
      .poll(
        async () => {
          eyes = await probeXr(page, "head", CENTRE_POINTS);
          return eyes.map((e) => e.pixels.map((p) => near(p.rgba, e === eyes[0] ? COLORS.red : COLORS.blue)));
        },
        { timeout: 10_000 },
      )
      .toEqual([
        [true, true, true],
        [true, true, true],
      ]);
    // the eye cameras of three.js's XR camera: left draws layers 0 and 1, right 0 and 2, side by side
    const [left, right] = eyes;
    expect(left?.layers).toBe(0b011);
    expect(right?.layers).toBe(0b101);
    expect(left?.viewport[0]).toBe(0);
    expect(right?.viewport[0]).toBeGreaterThan(0);
  });

  test("a mono XR view shows the left image of a stereo window", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, { debug: "1" });
    await setStereo(page, false);
    sender = await CameraSender.open(page.context());
    await sender.connect(conn, [HEAD]);
    await waitForFrames(page, "head");
    await enterXr(page, conn);
    expect(await quest.isPresenting()).toBe(true);
    await expect
      .poll(
        async () => {
          const eyes = await probeXr(page, "head", CENTRE_POINTS);
          // IWER's mono view: the left eye fills the canvas, the right one has no viewport
          return eyes.map((e) => e.pixels.map((p) => (p.rgba === null ? null : near(p.rgba, COLORS.red))));
        },
        { timeout: 10_000 },
      )
      .toEqual([
        [true, true, true],
        [null, null, null],
      ]);
  });

  test("convergence shifts the eyes' images apart by the expected number of texels and is stored", async ({ page, server, quest }) => {
    const conn = await openApp(page, server, { debug: "1" });
    await setStereo(page, true);
    sender = await CameraSender.open(page.context());
    const edges: SenderWindow = { ...HEAD, pattern: { kind: "stereo-edges", edge: 0.5 } };
    await sender.connect(conn, [edges]);
    await waitForFrames(page, "head");
    const row = Array.from({ length: 101 }, (_, i) => [i / 100, 0.5] as const);
    /** where (fraction of the window width) the colour changes from `from` to `to` */
    const edgeAt = (pixels: Probe[], to: Rgb): number => {
      const i = pixels.findIndex((p) => near(p.rgba, to, 60));
      return i < 0 ? Number.NaN : i / 100;
    };
    await expect.poll(async () => edgeAt(await probeDesktop(page, "head", row), COLORS.yellow), { timeout: 10_000 }).toBeCloseTo(0.5, 1);
    const atZero = edgeAt(await probeDesktop(page, "head", row), COLORS.yellow);
    // +5.0 % with the menu's stepper (the desktop copy of the menu)
    const plus10 = page.getByTestId("menu.camera-convergence-head-p10");
    for (let i = 0; i < 5; i++) await plus10.click();
    await expect(page.getByTestId("menu.camera-convergence-head-value")).toHaveText("+5.0 %");
    const d = 0.05;
    const texels = edges.width;
    const leftDesktop = edgeAt(await probeDesktop(page, "head", row), COLORS.yellow);
    // the left image's content moves left by d / 2 of the image width: 8 texels of 320
    expect(Math.abs((leftDesktop - atZero) * (1 - d) * texels + 8)).toBeLessThanOrEqual(2);
    // in XR the right image moves the other way
    await enterXr(page, conn);
    expect(await quest.isPresenting()).toBe(true);
    let eyes: EyeProbe[] = [];
    await expect
      .poll(
        async () => {
          eyes = await probeXr(page, "head", row);
          return eyes.map((e, i) => Number.isFinite(edgeAt(e.pixels, i === 0 ? COLORS.yellow : COLORS.cyan)));
        },
        { timeout: 10_000 },
      )
      .toEqual([true, true]);
    const left = edgeAt(eyes[0]?.pixels ?? [], COLORS.yellow);
    const right = edgeAt(eyes[1]?.pixels ?? [], COLORS.cyan);
    expect(Math.abs((left - 0.5) * (1 - d) * texels + 8)).toBeLessThanOrEqual(2.5);
    expect(Math.abs((right - 0.5) * (1 - d) * texels - 8)).toBeLessThanOrEqual(2.5);
    // stored per server and window name: after a reload the window comes back with its convergence
    await page.reload();
    const again = await server.connection(1);
    await sender.connect(again, [edges]);
    await expect(page.getByTestId("menu.camera-convergence-head-value")).toHaveText("+5.0 %", { timeout: 10_000 });
  });

  test("hide and show a window from the menu", async ({ page, server }) => {
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    await sender.connect(conn, [WRIST]);
    await waitForFrames(page, "wrist");
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    const show = page.getByTestId("menu.camera-show-wrist");
    await expect(show).toHaveAttribute("aria-pressed", "true");
    await show.click();
    await expect(show).toHaveAttribute("aria-pressed", "false");
    expect((await cameraInfo(page)).windows[0]?.visible).toBe(false);
    // nothing is drawn where the picture was
    const hidden = await probeDesktop(page, "wrist", QUADRANT_POINTS);
    expect(hidden.some((p, i) => near(p.rgba, QUADRANT_COLORS[i] as Rgb))).toBe(false);
    await show.click();
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
  });

  test("arrange mode moves and scales a window, the layout survives a reload and resets", async ({ page, server, quest }) => {
    // ahead and to the left of the headset, beside the menu (WebXR (-1, 1.6, -1.5))
    const side: SenderWindow = { ...WRIST, placement: facing([1.5, 1, 1.6], 0.4) };
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    await sender.connect(conn, [side]);
    await waitForFrames(page, "wrist");
    await enterXr(page, conn);
    // open the menu and switch on "Arrange windows" with the controller ray
    await quest.setButton("left", 7, 1);
    await settledInput(conn);
    await quest.setButton("left", 7, 0);
    await settledInput(conn);
    await clickItem(quest, conn, "menu", "camera-arrange");
    await expect.poll(async () => (await cameraInfo(page)).arrange.arranging).toBe(true);
    const centre = await page.evaluate(() =>
      (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera.picturePoint("wrist", 0.5, 0.5),
    );
    await quest.aimAt("right", [-0.3, 1.0, -0.1], centre);
    await settledInput(conn);
    expect((await cameraInfo(page)).arrange.hover).toBe("wrist");
    // grab, move the controller 0.1 m up, scale up with the thumbstick, release
    await quest.setButton("right", 0, 1);
    await settledInput(conn);
    expect((await cameraInfo(page)).arrange.held).toBe("wrist");
    await quest.aimAt("right", [-0.3, 1.1, -0.1], [centre[0], centre[1] + 0.1, centre[2]]);
    await settledInput(conn);
    await quest.setThumbstick("right", 0, -1);
    await settledInput(conn);
    await page.waitForTimeout(300);
    await quest.setThumbstick("right", 0, 0);
    await settledInput(conn);
    await quest.setButton("right", 0, 0);
    await settledInput(conn);
    const placed = (await cameraInfo(page)).windows[0];
    expect(placed?.moved).toBe(true);
    expect(placed?.pose.pos[2]).toBeCloseTo(1.7, 2);
    expect(placed?.pose.pos[0]).toBeCloseTo(1.5, 2);
    expect(placed?.scale).toBeGreaterThan(1.1);
    expect(placed?.width).toBeCloseTo(0.4 * (placed?.scale ?? 0), 5);
    expect((await cameraInfo(page)).arrange.held).toBeNull();
    // the layout is stored per server and window name: after a reload the window comes back where it was put
    await page.reload();
    const again = await server.connection(1);
    await sender.connect(again, [side]);
    await expect.poll(async () => (await cameraInfo(page)).windows[0]?.moved).toBe(true);
    const restored = (await cameraInfo(page)).windows[0];
    expect(restored?.pose.pos[2]).toBeCloseTo(placed?.pose.pos[2] ?? 0, 6);
    expect(restored?.scale).toBeCloseTo(placed?.scale ?? 0, 6);
    // "Reset layout" puts it back at the server's placement
    await page.getByTestId("menu.camera-reset-layout").click();
    await expect.poll(async () => (await cameraInfo(page)).windows[0]?.pose.pos).toEqual([1.5, 1, 1.6]);
    expect((await cameraInfo(page)).windows[0]?.scale).toBe(1);
  });

  test("a window without frames for a second is dimmed and says no signal", async ({ page, server }) => {
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    const peer = await sender.connect(conn, [WRIST]);
    await waitForFrames(page, "wrist");
    await expect(page.getByTestId("status-line-video")).toHaveText("Video: ok · 1 window");
    expect((await cameraInfo(page)).windows[0]).toMatchObject({ signal: "ok", dimmed: false, label: false });
    await peer.stop("wrist");
    await expect.poll(async () => (await cameraInfo(page)).windows[0]?.signal, { timeout: 5000 }).toBe("lost");
    expect((await cameraInfo(page)).windows[0]).toMatchObject({ dimmed: true, label: true });
    await expect(page.getByTestId("status-line-video")).toHaveText("Video: ok · 1 of 1 without signal");
    // the picture is drawn darker (the factor applies in linear colour: 0.3 is about half as bright in sRGB)
    const dim = await probeDesktop(page, "wrist", [[0.75, 0.75]]);
    expect(dim[0]?.rgba?.[0] ?? 255).toBeLessThan(COLORS.yellow[0] * 0.65);
    await peer.resume("wrist");
    await expect.poll(async () => (await cameraInfo(page)).windows[0]?.signal, { timeout: 5000 }).toBe("ok");
    await expect(page.getByTestId("status-line-video")).toHaveText("Video: ok · 1 window");
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
  });

  test("a window added later is renegotiated while the first keeps playing, and one can be removed", async ({ page, server }) => {
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    const peer = await sender.connect(conn, [WRIST]);
    const before = await waitForFrames(page, "wrist");
    const head: SenderWindow = { ...HEAD, placement: facing([-0.2, 0.6, 0.3], 0.4) };
    await peer.add([head]);
    expect(conn.of("rtc_offer")).toHaveLength(0);
    expect(conn.of("rtc_answer")).toHaveLength(2);
    await waitForFrames(page, "head");
    const info = await cameraInfo(page);
    expect(info.windows.map((w) => [w.name, w.trackId])).toEqual([
      ["wrist", "0"],
      ["head", "1"],
    ]);
    // the first window kept its track and player: its frame count never restarted
    expect(info.windows[0]?.frames).toBeGreaterThan(before.frames);
    expect(info.videoElements).toBe(2);
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    await expectColors(page, "head", CENTRE_POINTS, [COLORS.red, COLORS.red, COLORS.red]);
    // removing the first window renegotiates again; the second keeps playing
    const headFrames = (await cameraInfo(page)).windows[1]?.frames ?? 0;
    await peer.remove("wrist");
    await expect.poll(async () => (await cameraInfo(page)).windows.map((w) => w.name)).toEqual(["head"]);
    await expect.poll(async () => (await cameraInfo(page)).windows[0]?.frames ?? 0).toBeGreaterThan(headFrames + 5);
    expect((await cameraInfo(page)).videoElements).toBe(1);
    expect(peer.errors).toEqual([]);
  });

  test("three windows play at once", async ({ page, server }) => {
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    const windows: SenderWindow[] = [
      { ...WRIST, name: "left_wrist", placement: facing([-0.2, 0.45, 0.3], 0.4) },
      { ...WRIST, name: "right_wrist", pattern: { kind: "solid", color: COLORS.cyan }, placement: facing([-0.2, -0.45, 0.3], 0.4) },
      { ...HEAD, placement: facing([-0.2, 0, 0.3], 0.4) },
    ];
    await sender.connect(conn, windows);
    for (const w of windows) await waitForFrames(page, w.name);
    await expectColors(page, "left_wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    await expectColors(page, "right_wrist", CENTRE_POINTS, [COLORS.cyan, COLORS.cyan, COLORS.cyan]);
    await expectColors(page, "head", CENTRE_POINTS, [COLORS.red, COLORS.red, COLORS.red]);
    await expect(page.getByTestId("status-line-video")).toHaveText("Video: ok · 3 windows");
  });

  test("a reconnect closes the video and negotiates afresh", async ({ page, server }) => {
    const conn = await openApp(page, server, { debug: "1" });
    sender = await CameraSender.open(page.context());
    const first = await sender.connect(conn, [WRIST]);
    await waitForFrames(page, "wrist");
    conn.closeWith(1012, "restart");
    // the connection is gone: windows and their players go with it
    await expect.poll(async () => (await cameraInfo(page)).windows).toEqual([]);
    await expect(page.getByTestId("video")).toHaveText("-");
    expect((await cameraInfo(page)).videoElements).toBe(0);
    await first.close();
    const again = await server.connection(1, 15_000);
    await expect(page.getByTestId("connection")).toHaveText("connected");
    await sender.connect(again, [WRIST]);
    await expect(page.getByTestId("video")).toHaveText("ok", { timeout: 15_000 });
    await waitForFrames(page, "wrist");
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    expect((await cameraInfo(page)).answers).toBe(2);
    expect(again.of("rtc_answer")).toHaveLength(1);
  });
});

