// Camera windows against the real Python server: the app's camera debug hook (`?debug=1`, see
// src/render/camera-debug.ts) and the statistics of the app's own RTCPeerConnection.

import type { Page } from "@playwright/test";

import { expect } from "./fixtures";
import { near } from "./camera-sender";
import type { Rgb } from "./camera-sender";

export interface WindowInfo {
  name: string;
  stereo: boolean;
  trackId: string | null;
  hasTrack: boolean;
  frames: number;
  videoSize: [number, number] | null;
  playing: boolean;
  signal: string;
  dimmed: boolean;
}

export interface CameraInfo {
  link: string;
  answers: number;
  tracks: number;
  windows: WindowInfo[];
  videoElements: number;
}

export interface Probe {
  at: [number, number] | null;
  rgba: [number, number, number, number] | null;
}

export interface EyeProbe {
  viewport: [number, number, number, number];
  layers: number;
  pixels: Probe[];
}

interface CameraHook {
  info(): CameraInfo;
  picturePoint(name: string, u: number, v: number): [number, number, number];
  probeXr(name: string, points: readonly (readonly [number, number])[]): Promise<EyeProbe[] | null>;
  lookAt(name: string, distance?: number): void;
  probeDesktop(name: string, points: readonly (readonly [number, number])[]): Probe[];
}

/** The Python test patterns (BGR on the Python side) as the page should draw them, RGB. */
export const PY_COLORS = {
  red: [255, 0, 0],
  green: [0, 255, 0],
  blue: [0, 0, 255],
  white: [255, 255, 255],
} as const satisfies Record<string, Rgb>;

export const QUADRANT_POINTS = [
  [0.25, 0.25],
  [0.75, 0.25],
  [0.25, 0.75],
  [0.75, 0.75],
] as const;
export const QUADRANT_COLORS: Rgb[] = [PY_COLORS.red, PY_COLORS.green, PY_COLORS.blue, PY_COLORS.white];
export const CENTRE_POINTS = [
  [0.5, 0.5],
  [0.3, 0.3],
  [0.7, 0.7],
] as const;

export async function cameraInfo(page: Page): Promise<CameraInfo> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera.info());
}

export async function windowInfo(page: Page, name: string): Promise<WindowInfo | undefined> {
  return (await cameraInfo(page)).windows.find((w) => w.name === name);
}

export async function waitForFrames(page: Page, name: string, frames = 5, timeout = 20_000): Promise<WindowInfo> {
  let last: WindowInfo | undefined;
  await expect
    .poll(
      async () => {
        last = await windowInfo(page, name);
        return last?.frames ?? 0;
      },
      { timeout, message: `frames of window ${name}` },
    )
    .toBeGreaterThanOrEqual(frames);
  return last as WindowInfo;
}

export async function probeDesktop(page: Page, name: string, points: readonly (readonly [number, number])[]): Promise<Probe[]> {
  return page.evaluate(
    ([n, pts]) => {
      const cam = (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera;
      cam.lookAt(n);
      return cam.probeDesktop(n, pts);
    },
    [name, points] as const,
  );
}

/** Waits until the window's picture in the desktop viewer shows `expected` at `points`. */
export async function expectColors(page: Page, name: string, points: readonly (readonly [number, number])[], expected: readonly Rgb[]): Promise<void> {
  let probes: Probe[] = [];
  await expect
    .poll(
      async () => {
        probes = await probeDesktop(page, name, points);
        return probes.every((p, i) => near(p.rgba, expected[i] as Rgb));
      },
      { timeout: 10_000, message: `colours of window ${name}` },
    )
    .toBe(true);
}

export async function probeXr(page: Page, name: string, points: readonly (readonly [number, number])[]): Promise<EyeProbe[]> {
  const eyes = await page.evaluate(
    ([n, pts]) => (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera.probeXr(n, pts),
    [name, points] as const,
  );
  if (eyes === null) throw new Error(`no window ${name}`);
  return eyes;
}

export async function picturePoint(page: Page, name: string): Promise<[number, number, number]> {
  return page.evaluate((n) => (window as unknown as { rcsWebxr: { camera: CameraHook } }).rcsWebxr.camera.picturePoint(n, 0.5, 0.5), name);
}

/** Records every RTCPeerConnection the page creates (as `window.__pcs`), for `getStats`. Call before `goto`. */
export async function recordPeerConnections(page: Page): Promise<void> {
  await page.addInitScript(() => {
    const Original = window.RTCPeerConnection;
    const all: RTCPeerConnection[] = [];
    (window as unknown as { __pcs: RTCPeerConnection[] }).__pcs = all;
    window.RTCPeerConnection = class extends Original {
      constructor(config?: RTCConfiguration) {
        super(config);
        all.push(this);
      }
    };
  });
}

export interface InboundVideo {
  mid: string | null;
  mimeType: string | null;
  fmtp: string | null;
  frameWidth: number | null;
  frameHeight: number | null;
  framesDecoded: number;
  decoder: string | null;
  connectionState: string;
  localCandidateType: string | null;
  remoteCandidateType: string | null;
  remoteAddress: string | null;
}

/** The inbound video streams of the newest peer connection of the page, from `getStats()`. */
export async function inboundVideo(page: Page): Promise<InboundVideo[]> {
  return page.evaluate(async () => {
    const pcs = (window as unknown as { __pcs: RTCPeerConnection[] }).__pcs;
    const pc = pcs.at(-1);
    if (pc === undefined) return [];
    const stats = await pc.getStats();
    const out: InboundVideo[] = [];
    let local: string | null = null;
    let remote: string | null = null;
    let remoteAddress: string | null = null;
    stats.forEach((s: Record<string, unknown>) => {
      if (s.type === "candidate-pair" && s.nominated === true && s.state === "succeeded") {
        const l = stats.get(s.localCandidateId as string) as Record<string, unknown> | undefined;
        const r = stats.get(s.remoteCandidateId as string) as Record<string, unknown> | undefined;
        local = (l?.candidateType as string | undefined) ?? null;
        remote = (r?.candidateType as string | undefined) ?? null;
        remoteAddress = (r?.address as string | undefined) ?? null;
      }
    });
    stats.forEach((s: Record<string, unknown>) => {
      if (s.type !== "inbound-rtp" || s.kind !== "video") return;
      const codec = s.codecId === undefined ? undefined : (stats.get(s.codecId as string) as Record<string, unknown> | undefined);
      out.push({
        mid: (s.mid as string | undefined) ?? null,
        mimeType: (codec?.mimeType as string | undefined) ?? null,
        fmtp: (codec?.sdpFmtpLine as string | undefined) ?? null,
        frameWidth: (s.frameWidth as number | undefined) ?? null,
        frameHeight: (s.frameHeight as number | undefined) ?? null,
        framesDecoded: (s.framesDecoded as number | undefined) ?? 0,
        decoder: (s.decoderImplementation as string | undefined) ?? null,
        connectionState: pc.connectionState,
        localCandidateType: local,
        remoteCandidateType: remote,
        remoteAddress,
      });
    });
    return out;
  });
}
