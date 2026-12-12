import { describe, expect, it } from "vitest";

import { WindowTracks } from "../../../src/camera/track-map";
import { videoWindow } from "./fixtures";

describe("WindowTracks", () => {
  it("matches tracks to windows by mid when the list comes first", () => {
    const map = new WindowTracks<string>();
    let changes = 0;
    map.events.on("change", () => (changes += 1));
    map.setWindows([videoWindow("wrist", "0"), videoWindow("head", "1")]);
    expect(map.trackOf("wrist")).toBeNull();
    map.addTrack("1", "track-head");
    map.addTrack("0", "track-wrist");
    expect(map.trackOf("wrist")).toBe("track-wrist");
    expect(map.trackOf("head")).toBe("track-head");
    expect(map.trackCount).toBe(2);
    expect(changes).toBe(3);
  });

  it("matches tracks that arrive before the list, and windows not negotiated yet", () => {
    const map = new WindowTracks<string>();
    map.addTrack("0", "t0");
    map.addTrack(null, "no-mid");
    expect(map.trackCount).toBe(1);
    map.setWindows([videoWindow("wrist", null)]);
    expect(map.trackOf("wrist")).toBeNull();
    map.setWindows([videoWindow("wrist", "0")]);
    expect(map.trackOf("wrist")).toBe("t0");
    expect(map.trackOf("unknown")).toBeNull();
    expect(map.window("wrist")?.track_id).toBe("0");
    expect(map.window("unknown")).toBeNull();
  });

  it("reports a track again only when it changes", () => {
    const map = new WindowTracks<string>();
    let changes = 0;
    map.events.on("change", () => (changes += 1));
    map.addTrack("0", "t");
    map.addTrack("0", "t");
    map.addTrack("0", "t2");
    expect(changes).toBe(2);
  });

  it("forgets tracks when the peer connection closes and everything when the socket closes", () => {
    const map = new WindowTracks<string>();
    let changes = 0;
    map.events.on("change", () => (changes += 1));
    map.clearTracks();
    map.clear();
    expect(changes).toBe(0);
    map.setWindows([videoWindow("wrist", "0")]);
    map.addTrack("0", "t");
    map.clearTracks();
    expect(map.trackOf("wrist")).toBeNull();
    expect(map.windows).toHaveLength(1);
    map.addTrack("0", "t");
    map.clear();
    expect(map.windows).toHaveLength(0);
    expect(map.trackCount).toBe(0);
    expect(changes).toBe(5);
  });
});
