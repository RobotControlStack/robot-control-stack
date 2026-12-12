// The camera windows as the app shows them: the server's `video_windows`, the video track of each (by mid,
// src/camera/track-map.ts) and where each window is. Pure; src/render/camera-view.ts draws the list.
//
// Placement: the server's default `placement` (robot frame). Where the server gives several windows the same
// position (no layout of its own), the browser lays those windows out in its default row
// (src/camera/geometry.ts) instead of stacking them.

import type { VideoWindow } from "../protocol/codec";
import { Emitter } from "../util/emitter";
import { defaultRow, samePosition } from "./geometry";
import type { WindowPose } from "./geometry";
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
  /** picture width, m */
  readonly width: number;
  /** picture height / width (of one eye's image) */
  readonly aspect: number;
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
  #list: readonly CameraWindow<T>[] = [];

  constructor() {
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

  #rebuild(): void {
    const windows = this.tracks.windows;
    const placements = serverPlacements(windows);
    this.#list = windows.map((w, i) => {
      const placement = placements[i] ?? { pose: { pos: w.placement.pos, rot: w.placement.rot }, width: w.placement.width };
      return {
        name: w.name,
        imageWidth: w.width,
        imageHeight: w.height,
        stereo: w.stereo,
        trackId: w.track_id,
        track: this.tracks.trackOf(w.name),
        pose: placement.pose,
        width: placement.width,
        aspect: w.height / w.width,
      };
    });
    this.events.emit("change", null);
  }
}
