// End to end against the real Python server: camera windows with video from the real aiortc sender
// (VideoStreamerManager -> VideoFeed -> PeerSession), negotiated over the real WebSocket. WebRTC needs a
// non-loopback interface (aioice gathers no loopback candidates); without one these tests are skipped.

import { chromium } from "@playwright/test";

import type { Backend } from "../helpers/backend";
import { poll } from "../helpers/backend";
import { near } from "../helpers/camera-sender";
import { lookQuat } from "../helpers/quest";
import type { Quest } from "../helpers/quest";
import {
  CENTRE_POINTS,
  PY_COLORS,
  QUADRANT_COLORS,
  QUADRANT_POINTS,
  cameraInfo,
  expectColors,
  inboundVideo,
  picturePoint,
  probeXr,
  recordPeerConnections,
  waitForFrames,
  windowInfo,
} from "../helpers/real-camera";
import type { EyeProbe } from "../helpers/real-camera";
import { enterXrReal, expect, openReal, startBackend, stopBackend, test } from "../helpers/real";

interface VideoStats {
  feeds: Record<string, { frames_encoded: number; subscribers: number; stereo: boolean }>;
  peers: Record<string, { offers: number; tracks: Record<string, { codec: string | null; packets_sent: number }> }>;
}

function skipWithoutLan(backend: Backend): void {
  test.skip(
    backend.lanAddresses.length === 0,
    "WebRTC needs a non-loopback IPv4 interface (aioice gathers no loopback candidates); this machine has none",
  );
}

async function videoStats(backend: Backend): Promise<VideoStats> {
  return backend.request<VideoStats>("video_stats");
}

/** Points the emulated headset at the centre of a window. */
async function lookAtWindow(page: Parameters<typeof picturePoint>[0], quest: Quest, name: string): Promise<void> {
  const head: [number, number, number] = [0, 1.6, 0];
  await quest.setHeadsetPose(head, lookQuat(head, await picturePoint(page, name)));
}

test.describe("camera windows from the Python server", () => {
  test.beforeEach(async ({ page }) => {
    await recordPeerConnections(page);
  });

  test("a mono window shows the quadrant pattern, over H.264", async ({ page, backend }) => {
    skipWithoutLan(backend);
    const warnings: string[] = [];
    page.on("console", (m) => {
      if (m.text().includes("rcs_webxr: video")) warnings.push(m.text());
    });
    await backend.request("video_add", { name: "wrist", kind: "mono", width: 640, height: 360 });
    await openReal(page, backend);
    await expect(page.getByTestId("video")).toHaveText("ok", { timeout: 20_000 });
    const info = await waitForFrames(page, "wrist");
    expect(info).toMatchObject({ hasTrack: true, playing: true, stereo: false, videoSize: [640, 360], signal: "ok" });
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    const [inbound] = await inboundVideo(page);
    expect(inbound?.mimeType).toBe("video/H264");
    expect(inbound?.connectionState).toBe("connected");
    expect(inbound?.remoteCandidateType).toBe("host");
    const stats = await videoStats(backend);
    const peer = Object.values(stats.peers)[0];
    expect(peer?.tracks.wrist?.codec).toBe("h264");
    expect(peer?.tracks.wrist?.packets_sent).toBeGreaterThan(0);
    expect(warnings).toEqual([]);
    await expect(page.getByTestId("status-line-video")).toHaveText("Video: ok · 1 window");
  });

  test("a stereo pair: the desktop shows the left image, in XR the left eye sees red and the right eye blue", async ({ page, backend, quest }) => {
    skipWithoutLan(backend);
    await backend.request("video_add", { name: "head", kind: "stereo", width: 640, height: 360 });
    await openReal(page, backend);
    await page.evaluate(() => {
      (window as unknown as { __iwer: { stereoEnabled: boolean } }).__iwer.stereoEnabled = true;
    });
    const info = await waitForFrames(page, "head");
    expect(info).toMatchObject({ stereo: true, videoSize: [1280, 360] });
    await expectColors(page, "head", CENTRE_POINTS, [PY_COLORS.red, PY_COLORS.red, PY_COLORS.red]);
    await enterXrReal(page, backend);
    await lookAtWindow(page, quest, "head");
    await backend.settledInput();
    let eyes: EyeProbe[] = [];
    await expect
      .poll(
        async () => {
          eyes = await probeXr(page, "head", CENTRE_POINTS);
          return eyes.map((e, i) => e.pixels.map((p) => near(p.rgba, i === 0 ? PY_COLORS.red : PY_COLORS.blue)));
        },
        { timeout: 10_000, message: "per-eye colours of the stereo window" },
      )
      .toEqual([
        [true, true, true],
        [true, true, true],
      ]);
    expect(eyes[0]?.viewport[0]).toBe(0);
    expect(eyes[1]?.viewport[0]).toBeGreaterThan(0);
  });

  test("the default stereo size of a 1280x720 camera (896x504 per eye, H.264 level 3.1) decodes in Chromium", async ({ page, backend }) => {
    skipWithoutLan(backend);
    // a ZED-like 1280x720 per eye; the manager scales it to its default maximum stereo width of 896 per eye
    await backend.request("video_add", { name: "head", kind: "stereo", width: 1280, height: 720 });
    await openReal(page, backend);
    const info = await waitForFrames(page, "head", 10);
    expect(info.videoSize).toEqual([1792, 504]);
    await expectColors(page, "head", CENTRE_POINTS, [PY_COLORS.red, PY_COLORS.red, PY_COLORS.red]);
    const [inbound] = await inboundVideo(page);
    expect(inbound?.mimeType).toBe("video/H264");
    expect(inbound?.frameWidth).toBe(1792);
    // what Chromium answered: Constrained Baseline level 3.1, which the stream now stays within
    expect(inbound?.fmtp).toContain("profile-level-id=42e01f");
    // the negotiated H.264 parameters, for the record (see the findings on profile-level-id)
    test.info().annotations.push({ type: "h264-fmtp", description: String(inbound?.fmtp) });
    test.info().annotations.push({ type: "decoder", description: String(inbound?.decoder) });
  });

  test("a window added later is offered again; the first keeps playing", async ({ page, backend }) => {
    skipWithoutLan(backend);
    await backend.request("video_add", { name: "wrist", kind: "mono", width: 320, height: 240 });
    await openReal(page, backend);
    const before = await waitForFrames(page, "wrist");
    await backend.request("video_add", { name: "head", kind: "stereo", width: 320, height: 240 });
    await waitForFrames(page, "head");
    // the pair arrives as two streams (QuestOperator's <name>_camera_left/_right): the left eye's window is
    // offered first and again as stereo when the right eye's stream joins, unless both changes fall into one
    // offer (changes while an offer waits for its answer are collected)
    await expect.poll(async () => (await windowInfo(page, "head"))?.stereo).toBe(true);
    const offers = Object.values((await videoStats(backend)).peers)[0]?.offers ?? 0;
    expect([2, 3]).toContain(offers);
    const after = await waitForFrames(page, "wrist", before.frames + 10);
    expect(after.trackId).toBe(before.trackId);
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    await expect.poll(async () => (await cameraInfo(page)).answers).toBe(offers);
    // and removed again: the window disappears, the other keeps playing
    await backend.request("video_remove", { name: "head" });
    await expect.poll(async () => (await cameraInfo(page)).windows.map((w) => w.name)).toEqual(["wrist"]);
    await waitForFrames(page, "wrist", after.frames + 10);
  });

  test("after a reconnect the video comes back on a new peer connection", async ({ page, backend }) => {
    skipWithoutLan(backend);
    await backend.request("video_add", { name: "wrist", kind: "mono", width: 320, height: 240 });
    await openReal(page, backend);
    await waitForFrames(page, "wrist");
    const first = Object.keys((await videoStats(backend)).peers);
    await backend.request("drop_operator", { mode: "abort" });
    await expect(page.getByTestId("close")).toHaveText(/^1006/);
    await expect(page.getByTestId("connection")).toHaveText("connected", { timeout: 5000 });
    await poll(async () => {
      const peers = Object.keys((await videoStats(backend)).peers);
      return peers.length === 1 && peers[0] !== first[0] ? peers : undefined;
    });
    await waitForFrames(page, "wrist");
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    expect((await inboundVideo(page))[0]?.connectionState).toBe("connected");
    expect(await page.evaluate(() => (window as unknown as { __pcs: RTCPeerConnection[] }).__pcs.length)).toBe(2);
    // the old connection's video element and peer are gone, on both sides
    expect((await cameraInfo(page)).videoElements).toBe(1);
    expect(await page.evaluate(() => (window as unknown as { __pcs: RTCPeerConnection[] }).__pcs[0]?.connectionState)).toBe("closed");
  });

  test("a camera that stops updating shows no signal, and recovers", async ({ page, backend }) => {
    skipWithoutLan(backend);
    await backend.request("video_add", { name: "wrist", kind: "mono", width: 320, height: 240 });
    await openReal(page, backend);
    await waitForFrames(page, "wrist");
    await expect.poll(async () => (await windowInfo(page, "wrist"))?.signal).toBe("ok");
    await backend.request("video_pause", { name: "wrist" });
    await expect.poll(async () => (await windowInfo(page, "wrist"))?.signal, { timeout: 5000 }).toBe("lost");
    await expect(page.getByTestId("status-line-video")).toHaveText("Video: ok · 1 of 1 without signal");
    await backend.request("video_resume", { name: "wrist" });
    await expect.poll(async () => (await windowInfo(page, "wrist"))?.signal, { timeout: 5000 }).toBe("ok");
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
  });

  test("with mDNS host candidates, as the Quest browser hides its local addresses", async ({ backend }, testInfo) => {
    skipWithoutLan(backend);
    // a browser without --disable-features=WebRtcHideLocalIpsWithMdns: its own candidates are <uuid>.local names
    const browser = await chromium.launch({ args: ["--autoplay-policy=no-user-gesture-required"] });
    try {
      const page = await browser.newPage();
      await recordPeerConnections(page);
      await backend.request("video_add", { name: "wrist", kind: "mono", width: 320, height: 240 });
      await openReal(page, backend);
      await waitForFrames(page, "wrist");
      await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
      const [inbound] = await inboundVideo(page);
      testInfo.annotations.push({ type: "mdns-pair", description: `${String(inbound?.localCandidateType)} -> ${String(inbound?.remoteCandidateType)}` });
      expect(inbound?.connectionState).toBe("connected");
    } finally {
      await browser.close();
    }
  });
});

test.describe("over HTTPS with the server's self-signed certificate", () => {
  test.use({ backendOptions: { tls: true, host: "lan" }, ignoreHTTPSErrors: true });

  test("page, wss:// WebSocket, XR input and WebRTC video", async ({ page, backend, quest }) => {
    skipWithoutLan(backend);
    await recordPeerConnections(page);
    expect(backend.url).toMatch(/^https:\/\/\d+\.\d+\.\d+\.\d+:\d+\/$/);
    await backend.request("video_add", { name: "wrist", kind: "mono", width: 320, height: 240 });
    await openReal(page, backend);
    // a LAN address over HTTPS is a secure context (WebXR needs one), unlike plain HTTP on it
    expect(await page.evaluate(() => window.isSecureContext)).toBe(true);
    expect(await page.evaluate(() => location.protocol)).toBe("https:");
    await waitForFrames(page, "wrist");
    await expectColors(page, "wrist", QUADRANT_POINTS, QUADRANT_COLORS);
    expect((await inboundVideo(page))[0]?.mimeType).toBe("video/H264");
    await enterXrReal(page, backend);
    await quest.setButton("right", 0, 0.5);
    const input = await backend.settledInput((m) => m.right.index_trigger === 0.5);
    expect(input.right.index_trigger).toBe(0.5);
  });
});

test.describe("plain HTTP on the LAN address", () => {
  test("is not a secure context, so the page gets no WebXR", async ({ page }, testInfo) => {
    // the reason the server serves HTTPS by default (and needs --no-tls only behind adb reverse on localhost)
    const http = await startBackend({ host: "lan" }, testInfo, "http-backend");
    try {
      await page.goto(`${http.url}?debug=1`);
      await expect(page.getByTestId("connection")).toHaveText("connected");
      expect(await page.evaluate(() => window.isSecureContext)).toBe(false);
    } finally {
      await stopBackend(http, testInfo, "http-backend");
    }
  });
});
