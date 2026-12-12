// The camera windows as the app shows them: the server's `video_windows`, the video track of each (by mid,
// src/camera/track-map.ts) and where each window is. Pure; src/render/camera-view.ts draws the list.
//
// Placement: the operator's own layout (src/camera/layout-store.ts: pose, scale, shown, convergence, per
// window name and server) takes precedence over the server's default `placement` (robot frame). Where the
// server gives several windows the same position (no layout of its own), the browser lays those windows out
// in its default row (src/camera/geometry.ts) instead of stacking them.

import type { VideoWindow } from "../protocol/codec";
import { Emitter } from "../util/emitter";
import { defaultRow, samePosition } from "./geometry";
import type { WindowPose } from "./geometry";
import { LayoutStore, SCALE_LIMITS } from "./layout-store";
import { clampConvergence } from "./stereo";
import type { SignalState } from "./frame-watch";
import { WindowTracks } from "./track-map";

export interface CameraWindow<T> {
  readonly name: string;
  /** pixels of one eye's image */
  readonly imageWidth: number;
  readonly imageHeight: number;
  /** the track carries left | right side by side */
  readonly stereo: boolean;
  /** SDP mid of its transceiver; null while not negotiated */
  readonly trackId: string | null;
  /** its video track; null until it arrived */
  readonly track: T | null;
  /** where it is, in the robot frame */
  readonly pose: WindowPose;
  /** the pose comes from the operator's layout, not from the server */
  readonly moved: boolean;
  /** picture width, m (the server's width times `scale`) */
  readonly width: number;
  /** the operator's factor on the server's width */
  readonly scale: number;
  /** picture height / width (of one eye's image) */
  readonly aspect: number;
  /** shown (the operator can hide windows) */
  readonly visible: boolean;
  /** stereo windows: horizontal disparity offset, tenths of a percent of the image width */
  readonly convergence: number;
  /** whether its video delivers frames (src/camera/frame-watch.ts) */
  readonly signal: SignalState;
}

/** How many windows there are and how many of them show no picture (waiting or no signal). */
export interface CameraSummary {
  readonly windows: number;
  readonly noSignal: number;
}

export type CameraWindowsEvents = {
  /** the list or a window changed */
  change: null;
};

/** The placements of the server's windows; windows whose position another window already has get the default row. */
export function serverPlacements(windows: readonly VideoWindow[]): { pose: WindowPose; width: number }[] {
  const row = defaultRow(windows);
  const taken: WindowPose["pos"][] = [];
  return windows.map((w, i) => {
    const p = w.placement;
    const collides = taken.some((pos) => samePosition(pos, p.pos));
    taken.push(p.pos);
    const fallback = row[i];
    if (collides && fallback !== undefined) return { pose: { pos: fallback.pos, rot: fallback.rot }, width: p.width };
    return { pose: { pos: p.pos, rot: p.rot }, width: p.width };
  });
}

export class CameraWindows<T> {
  readonly events = new Emitter<CameraWindowsEvents>();
  readonly tracks = new WindowTracks<T>();
  readonly layouts: LayoutStore;
  /** poses and scales of windows being dragged (not stored yet) */
  readonly #dragged = new Map<string, { pose?: WindowPose; scale?: number }>();
  readonly #signals = new Map<string, SignalState>();
  #list: readonly CameraWindow<T>[] = [];

  /** `layouts`: where the operator's layout is kept (default: nowhere, it holds for the page only). */
  constructor(layouts: LayoutStore = new LayoutStore(null, "")) {
    this.layouts = layouts;
    this.tracks.events.on("change", () => {
      this.#rebuild();
    });
  }

  /** Every window, in the server's order; the same array until something changes. */
  get list(): readonly CameraWindow<T>[] {
    return this.#list;
  }

  get(name: string): CameraWindow<T> | null {
    return this.#list.find((w) => w.name === name) ?? null;
  }

  /** Windows and those without a picture, for the status line. */
  get summary(): CameraSummary {
    return { windows: this.#list.length, noSignal: this.#list.filter((w) => w.signal !== "ok").length };
  }

  /** The renderer saw the signal of window `name` change. */
  setSignal(name: string, signal: SignalState): void {
    if ((this.#signals.get(name) ?? "waiting") === signal) return;
    this.#signals.set(name, signal);
    this.#rebuild();
  }

  /** Shows or hides a window (stored). */
  setVisible(name: string, visible: boolean): void {
    if (this.get(name)?.visible === visible) return;
    this.layouts.update(name, { visible });
    this.#rebuild();
  }

  /** Changes a stereo window's convergence by `delta` (clamped; stored). Returns the new value. */
  stepConvergence(name: string, delta: number): number {
    const current = this.layouts.get(name).convergence;
    const next = clampConvergence(current + delta);
    if (next !== current) {
      this.layouts.update(name, { convergence: next });
      this.#rebuild();
    }
    return next;
  }

  /**
   * Moves a window to `pose` (robot frame) and/or scales it (clamped). `store` false while it is dragged:
   * the page shows it at once, the layout is stored when the drag ends (`store` true).
   */
  place(name: string, change: { pose?: WindowPose; scale?: number }, store = true): void {
    const scale = change.scale === undefined ? undefined : clampScale(change.scale);
    const patch = { ...(change.pose === undefined ? {} : { pose: change.pose }), ...(scale === undefined ? {} : { scale }) };
    if (store) this.layouts.update(name, patch);
    else this.#dragged.set(name, { ...(this.#dragged.get(name) ?? {}), ...patch });
    if (store) this.#dragged.delete(name);
    this.#rebuild();
  }

  /** "Reset layout": every window back to the server's placement and size. */
  resetLayout(): void {
    this.#dragged.clear();
    this.layouts.resetPlacements();
    this.#rebuild();
  }

  #rebuild(): void {
    const windows = this.tracks.windows;
    // a window without a track has no signal to report; forget states of windows that are gone
    for (const name of [...this.#signals.keys()]) if (this.tracks.trackOf(name) === null) this.#signals.delete(name);
    const placements = serverPlacements(windows);
    this.#list = windows.map((w, i) => {
      const placement = placements[i] ?? { pose: { pos: w.placement.pos, rot: w.placement.rot }, width: w.placement.width };
      const layout = this.layouts.get(w.name);
      const dragged = this.#dragged.get(w.name);
      const pose = dragged?.pose ?? layout.pose;
      const scale = dragged?.scale ?? layout.scale;
      return {
        name: w.name,
        imageWidth: w.width,
        imageHeight: w.height,
        stereo: w.stereo,
        trackId: w.track_id,
        track: this.tracks.trackOf(w.name),
        pose: pose ?? placement.pose,
        moved: pose !== null,
        width: placement.width * scale,
        scale,
        aspect: w.height / w.width,
        visible: layout.visible,
        convergence: w.stereo ? layout.convergence : 0,
        signal: this.tracks.trackOf(w.name) === null ? "waiting" : (this.#signals.get(w.name) ?? "waiting"),
      };
    });
    this.events.emit("change", null);
  }
}

function clampScale(scale: number): number {
  if (!Number.isFinite(scale)) return 1;
  return Math.max(SCALE_LIMITS.min, Math.min(SCALE_LIMITS.max, scale));
}
