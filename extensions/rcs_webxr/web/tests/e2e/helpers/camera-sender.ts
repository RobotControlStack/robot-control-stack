// The server's side of the camera windows for end-to-end tests, over real WebRTC and without native Node
// modules: a second page in the same browser plays the "server peer". It creates an RTCPeerConnection with
// one send-only video transceiver per window, fed by `canvas.captureStream()` of a test pattern, and makes
// the offers. The test relays the signalling between that page and the app through the mock WebSocket
// server, in the order the Python server uses: `rtc_offer` (all candidates in the SDP, as aiortc does), the
// end-of-candidates marker, then `video_windows` with each window's `track_id` set to its transceiver's mid.
// The app's `rtc_answer` and trickled `rtc_candidate`s go back to the sender page.

import type { BrowserContext, Page } from "@playwright/test";

import type { ToServerMessage, VideoWindow, WindowPlacement } from "../../../src/protocol/codec";
import { waitUntil } from "./mock-server";
import type { MockConnection } from "./mock-server";

export type Rgb = readonly [number, number, number];

/** Colours of the test patterns (flat colours: H.264 is lossy, tests compare with a tolerance). */
export const COLORS = {
  red: [220, 30, 30],
  green: [30, 200, 30],
  blue: [30, 30, 220],
  yellow: [230, 220, 30],
  cyan: [30, 210, 220],
  white: [235, 235, 235],
} as const satisfies Record<string, Rgb>;

/**
 * - `quadrants`: red top left, green top right, blue bottom left, yellow bottom right (a mono window)
 * - `stereo`: the left image solid red, the right image solid blue (one side-by-side picture)
 * - `stereo-edges`: each eye's image split at `edge` (fraction of its width): left image red | yellow, right
 *   image blue | cyan, so a horizontal shift of either image can be measured
 */
export type Pattern = { kind: "quadrants" } | { kind: "stereo" } | { kind: "stereo-edges"; edge: number } | { kind: "solid"; color: Rgb };

export interface SenderWindow {
  readonly name: string;
  /** one eye's image, px */
  readonly width: number;
  readonly height: number;
  readonly stereo: boolean;
  readonly pattern: Pattern;
  readonly placement: WindowPlacement;
}

interface PageSender {
  create(id: number): void;
  addWindow(id: number, w: SenderWindow): void;
  offer(id: number): Promise<{ sdp: string; mids: Record<string, string | null> }>;
  answer(id: number, sdp: string): Promise<void>;
  candidate(id: number, c: { candidate: string; sdpMid: string | null; sdpMLineIndex: number | null } | null): Promise<void>;
  stop(id: number, name: string): Promise<void>;
  resume(id: number, name: string): Promise<void>;
  remove(id: number, name: string): void;
  close(id: number): void;
  codecs(id: number): Promise<string[]>;
  state(id: number): string;
}

declare global {
  interface Window {
    __sender: PageSender;
  }
}

/** Installed into the sender page. Runs in the browser. */
function installSender(): void {
  interface Entry {
    spec: SenderWindow;
    canvas: HTMLCanvasElement;
    track: MediaStreamTrack;
    transceiver: RTCRtpTransceiver;
    timer: number;
  }
  const peers = new Map<number, { pc: RTCPeerConnection; windows: Map<string, Entry> }>();
  const css = (c: readonly number[]): string => `rgb(${c.join(",")})`;
  const colors = {
    red: [220, 30, 30],
    green: [30, 200, 30],
    blue: [30, 30, 220],
    yellow: [230, 220, 30],
    cyan: [30, 210, 220],
  };
  const draw = (ctx: CanvasRenderingContext2D, w: SenderWindow): void => {
    const W = w.stereo ? 2 * w.width : w.width;
    const H = w.height;
    const p = w.pattern;
    if (p.kind === "solid") {
      ctx.fillStyle = css(p.color);
      ctx.fillRect(0, 0, W, H);
    } else if (p.kind === "quadrants") {
      const hw = W / 2;
      const hh = H / 2;
      ctx.fillStyle = css(colors.red);
      ctx.fillRect(0, 0, hw, hh);
      ctx.fillStyle = css(colors.green);
      ctx.fillRect(hw, 0, W - hw, hh);
      ctx.fillStyle = css(colors.blue);
      ctx.fillRect(0, hh, hw, H - hh);
      ctx.fillStyle = css(colors.yellow);
      ctx.fillRect(hw, hh, W - hw, H - hh);
    } else if (p.kind === "stereo") {
      ctx.fillStyle = css(colors.red);
      ctx.fillRect(0, 0, w.width, H);
      ctx.fillStyle = css(colors.blue);
      ctx.fillRect(w.width, 0, w.width, H);
    } else {
      const e = Math.round(p.edge * w.width);
      ctx.fillStyle = css(colors.red);
      ctx.fillRect(0, 0, e, H);
      ctx.fillStyle = css(colors.yellow);
      ctx.fillRect(e, 0, w.width - e, H);
      ctx.fillStyle = css(colors.blue);
      ctx.fillRect(w.width, 0, e, H);
      ctx.fillStyle = css(colors.cyan);
      ctx.fillRect(w.width + e, 0, w.width - e, H);
    }
  };
  const peer = (id: number) => {
    const p = peers.get(id);
    if (p === undefined) throw new Error(`no sender peer ${String(id)}`);
    return p;
  };
  const entry = (id: number, name: string): Entry => {
    const e = peer(id).windows.get(name);
    if (e === undefined) throw new Error(`no sender window ${name}`);
    return e;
  };
  const startDrawing = (e: Entry): number => {
    const ctx = e.canvas.getContext("2d");
    if (ctx === null) throw new Error("no 2d context");
    draw(ctx, e.spec);
    // redraw continuously: a canvas stream only carries frames when the canvas is painted
    return window.setInterval(() => {
      draw(ctx, e.spec);
    }, 33);
  };
  window.__sender = {
    create(id) {
      const pc = new RTCPeerConnection({ iceServers: [] });
      peers.set(id, { pc, windows: new Map() });
    },
    addWindow(id, spec) {
      const { pc, windows } = peer(id);
      const canvas = document.createElement("canvas");
      canvas.width = spec.stereo ? 2 * spec.width : spec.width;
      canvas.height = spec.height;
      document.body.append(canvas);
      const stream = canvas.captureStream(30);
      const track = stream.getVideoTracks()[0];
      if (track === undefined) throw new Error("no canvas track");
      const transceiver = pc.addTransceiver(track, { direction: "sendonly", streams: [stream] });
      // H.264 first, as the Python server sends it
      const caps = RTCRtpSender.getCapabilities("video");
      if (caps !== null) {
        const h264 = caps.codecs.filter((c) => c.mimeType === "video/H264" && (c.sdpFmtpLine ?? "").includes("packetization-mode=1"));
        const rest = caps.codecs.filter((c) => !h264.includes(c));
        transceiver.setCodecPreferences([...h264, ...rest]);
      }
      const e: Entry = { spec, canvas, track, transceiver, timer: 0 };
      e.timer = startDrawing(e);
      windows.set(spec.name, e);
    },
    async offer(id) {
      const { pc, windows } = peer(id);
      await pc.setLocalDescription(await pc.createOffer());
      if (pc.iceGatheringState !== "complete") {
        await new Promise<void>((resolve) => {
          const done = () => {
            if (pc.iceGatheringState === "complete") resolve();
          };
          pc.addEventListener("icegatheringstatechange", done);
          setTimeout(resolve, 3000);
        });
      }
      const mids: Record<string, string | null> = {};
      for (const [name, e] of windows) mids[name] = e.transceiver.mid;
      return { sdp: pc.localDescription?.sdp ?? "", mids };
    },
    async answer(id, sdp) {
      await peer(id).pc.setRemoteDescription({ type: "answer", sdp });
    },
    async candidate(id, c) {
      if (c === null) await peer(id).pc.addIceCandidate();
      else await peer(id).pc.addIceCandidate(c);
    },
    async stop(id, name) {
      const e = entry(id, name);
      window.clearInterval(e.timer);
      await e.transceiver.sender.replaceTrack(null);
    },
    async resume(id, name) {
      const e = entry(id, name);
      e.timer = startDrawing(e);
      await e.transceiver.sender.replaceTrack(e.track);
    },
    remove(id, name) {
      const p = peer(id);
      const e = entry(id, name);
      window.clearInterval(e.timer);
      e.transceiver.stop();
      e.track.stop();
      e.canvas.remove();
      p.windows.delete(name);
    },
    close(id) {
      const p = peers.get(id);
      if (p === undefined) return;
      for (const e of p.windows.values()) {
        window.clearInterval(e.timer);
        e.track.stop();
      }
      p.pc.close();
      peers.delete(id);
    },
    async codecs(id) {
      const stats = await peer(id).pc.getStats();
      const out: string[] = [];
      stats.forEach((s: { type: string; codecId?: string }) => {
        if (s.type !== "outbound-rtp" || s.codecId === undefined) return;
        const codec = stats.get(s.codecId) as { mimeType?: string } | undefined;
        if (codec?.mimeType !== undefined) out.push(codec.mimeType);
      });
      return out;
    },
    state(id) {
      return peer(id).pc.connectionState;
    },
  };
}

/** One sender peer connection, paired with one app connection of the mock server. */
export class SenderPeer {
  readonly windows: SenderWindow[];
  /** answers applied so far */
  answers = 0;
  /** candidates the app trickled (the end marker included) */
  readonly candidates: ToServerMessage[] = [];
  #mids: Record<string, string | null> = {};
  readonly #errors: string[] = [];
  readonly #off: () => void;

  constructor(
    readonly page: Page,
    readonly id: number,
    readonly conn: MockConnection,
    windows: readonly SenderWindow[],
  ) {
    this.windows = [...windows];
    let chain: Promise<void> = Promise.resolve();
    this.#off = conn.onMessage((msg) => {
      if (msg.type !== "rtc_answer" && msg.type !== "rtc_candidate") return;
      // apply in order, like a real server
      chain = chain.then(async () => {
        try {
          if (msg.type === "rtc_answer") {
            await page.evaluate(([i, sdp]) => window.__sender.answer(i, sdp), [id, msg.sdp] as const);
            this.answers += 1;
          } else {
            this.candidates.push(msg);
            const c = msg.candidate === "" ? null : { candidate: msg.candidate, sdpMid: msg.sdp_mid, sdpMLineIndex: msg.sdp_mline_index };
            await page.evaluate(([i, cand]) => window.__sender.candidate(i, cand), [id, c] as const);
          }
        } catch (err) {
          this.#errors.push(String(err));
        }
      });
    });
  }

  /** Errors of relayed answers and candidates (should stay empty). */
  get errors(): readonly string[] {
    return this.#errors;
  }

  /** The `video_windows` entries for the current windows. */
  videoWindows(withTrackIds = true): VideoWindow[] {
    return this.windows.map((w) => ({
      name: w.name,
      width: w.width,
      height: w.height,
      stereo: w.stereo,
      track_id: withTrackIds ? (this.#mids[w.name] ?? null) : null,
      placement: w.placement,
    }));
  }

  /**
   * Makes an offer for the current windows and sends it, the end-of-candidates marker and `video_windows`
   * (or the list first, with `windowsFirst`), then waits for the answer.
   */
  async offer(options: { windowsFirst?: boolean } = {}): Promise<void> {
    const before = this.answers;
    const { sdp, mids } = await this.page.evaluate((i) => window.__sender.offer(i), this.id);
    this.#mids = mids;
    if (options.windowsFirst === true) this.conn.send({ type: "video_windows", windows: this.videoWindows() });
    this.conn.send({ type: "rtc_offer", sdp });
    this.conn.send({ type: "rtc_candidate", candidate: "", sdp_mid: null, sdp_mline_index: null });
    if (options.windowsFirst !== true) this.conn.send({ type: "video_windows", windows: this.videoWindows() });
    await waitUntil(() => (this.answers > before ? true : undefined), 10_000, "the app's rtc_answer");
  }

  /** Adds windows and renegotiates. */
  async add(windows: readonly SenderWindow[], options: { windowsFirst?: boolean } = {}): Promise<void> {
    for (const w of windows) {
      await this.page.evaluate(([i, spec]) => {
        window.__sender.addWindow(i, spec);
      }, [this.id, w] as const);
      this.windows.push(w);
    }
    await this.offer(options);
  }

  /** Removes a window and renegotiates. */
  async remove(name: string): Promise<void> {
    await this.page.evaluate(([i, n]) => {
      window.__sender.remove(i, n);
    }, [this.id, name] as const);
    const index = this.windows.findIndex((w) => w.name === name);
    if (index >= 0) this.windows.splice(index, 1);
    await this.offer();
  }

  /** Stops sending a window's frames (the sender stopped). */
  async stop(name: string): Promise<void> {
    await this.page.evaluate(([i, n]) => window.__sender.stop(i, n), [this.id, name] as const);
  }

  async resume(name: string): Promise<void> {
    await this.page.evaluate(([i, n]) => window.__sender.resume(i, n), [this.id, name] as const);
  }

  /** The codecs the sender encodes with, e.g. ["video/H264"]. */
  async codecs(): Promise<string[]> {
    return this.page.evaluate((i) => window.__sender.codecs(i), this.id);
  }

  async connectionState(): Promise<string> {
    return this.page.evaluate((i) => window.__sender.state(i), this.id);
  }

  async close(): Promise<void> {
    this.#off();
    await this.page.evaluate((i) => {
      window.__sender.close(i);
    }, this.id);
  }
}

/** The sender page. */
export class CameraSender {
  #next = 0;

  private constructor(readonly page: Page) {}

  static async open(context: BrowserContext): Promise<CameraSender> {
    const page = await context.newPage();
    await page.setContent("<!doctype html><title>camera sender</title><body></body>");
    await page.evaluate(installSender);
    return new CameraSender(page);
  }

  /** A new peer for the app connection `conn`: adds the windows, offers and waits for the answer. */
  async connect(conn: MockConnection, windows: readonly SenderWindow[], options: { windowsFirst?: boolean } = {}): Promise<SenderPeer> {
    const id = this.#next++;
    await this.page.evaluate((i) => {
      window.__sender.create(i);
    }, id);
    for (const w of windows) {
      await this.page.evaluate(([i, spec]) => {
        window.__sender.addWindow(i, spec);
      }, [id, w] as const);
    }
    const peer = new SenderPeer(this.page, id, conn, windows);
    await peer.offer(options);
    return peer;
  }

  async close(): Promise<void> {
    await this.page.close();
  }
}

/** A window facing the operator at -x: picture centre `pos` in the robot frame, `width` m wide. */
export function facing(pos: readonly [number, number, number], width = 0.4): WindowPlacement {
  return { pos, rot: [0, 0, 0, 1], width };
}

/** Whether `rgba` is within `tolerance` of `rgb` in every channel. */
export function near(rgba: readonly number[] | null, rgb: Rgb, tolerance = 45): boolean {
  if (rgba === null) return false;
  return rgb.every((c, i) => Math.abs((rgba[i] ?? -1000) - c) <= tolerance);
}
