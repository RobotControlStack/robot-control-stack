// Which video track belongs to which camera window (protocol/README.md section 9): a window's `track_id` is
// the SDP `mid` of the transceiver that carries it, and the browser learns a track's mid from
// `RTCTrackEvent.transceiver.mid`. Pure, and tolerant of the order things arrive in: `video_windows` may come
// before or after the tracks (the server sends its offer first, then the list, and a renegotiation reuses
// existing tracks), and a window's `track_id` is null until it is negotiated.

import type { VideoWindow } from "../protocol/codec";
import { Emitter } from "../util/emitter";

export type TrackMapEvents = {
  /** the windows or their tracks changed */
  change: null;
};

export class WindowTracks<T> {
  readonly events = new Emitter<TrackMapEvents>();
  #windows: readonly VideoWindow[] = [];
  readonly #tracks = new Map<string, T>();

  /** The camera windows of the last `video_windows`, in the server's order. */
  get windows(): readonly VideoWindow[] {
    return this.#windows;
  }

  /** Number of tracks known by mid. */
  get trackCount(): number {
    return this.#tracks.size;
  }

  /** The complete window list from `video_windows` (replaces the previous one). */
  setWindows(windows: readonly VideoWindow[]): void {
    this.#windows = windows;
    this.events.emit("change", null);
  }

  /** A remote track of the peer connection. A track without a mid cannot be matched and is ignored. */
  addTrack(mid: string | null, track: T): void {
    if (mid === null) return;
    if (this.#tracks.get(mid) === track) return;
    this.#tracks.set(mid, track);
    this.events.emit("change", null);
  }

  /** The peer connection closed: its tracks are gone (the windows stay until the next list). */
  clearTracks(): void {
    if (this.#tracks.size === 0) return;
    this.#tracks.clear();
    this.events.emit("change", null);
  }

  /** The connection closed: forget windows and tracks. */
  clear(): void {
    if (this.#windows.length === 0 && this.#tracks.size === 0) return;
    this.#windows = [];
    this.#tracks.clear();
    this.events.emit("change", null);
  }

  /** The window named `name`, or null. */
  window(name: string): VideoWindow | null {
    return this.#windows.find((w) => w.name === name) ?? null;
  }

  /** The track of window `name`: null while the window is unknown, not negotiated or its track not here yet. */
  trackOf(name: string): T | null {
    const mid = this.window(name)?.track_id ?? null;
    return mid === null ? null : (this.#tracks.get(mid) ?? null);
  }
}
