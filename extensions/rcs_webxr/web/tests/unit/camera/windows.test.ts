import { describe, expect, it } from "vitest";

import { DEFAULT_ROW } from "../../../src/camera/geometry";
import { CameraWindows, serverPlacements } from "../../../src/camera/windows";
import { videoWindow } from "./fixtures";

describe("CameraWindows", () => {
  it("lists the server's windows with their tracks and placements", () => {
    const model = new CameraWindows<string>();
    let changes = 0;
    model.events.on("change", () => (changes += 1));
    model.tracks.setWindows([
      videoWindow("wrist", "0", { placement: { pos: [0.5, 0.3, 0.8], rot: [0, 0, 0, 1], width: 0.3 } }),
      videoWindow("head", "1", { stereo: true, width: 1280, height: 720, placement: { pos: [0.5, -0.3, 0.8], rot: [0, 0, 0, 1], width: 0.5 } }),
    ]);
    model.tracks.addTrack("1", "head-track");
    const list = model.list;
    expect(list.map((w) => [w.name, w.track, w.stereo, w.width])).toEqual([
      ["wrist", null, false, 0.3],
      ["head", "head-track", true, 0.5],
    ]);
    expect(model.get("head")).toMatchObject({ imageWidth: 1280, imageHeight: 720, aspect: 720 / 1280, trackId: "1" });
    expect(model.get("head")?.pose).toEqual({ pos: [0.5, -0.3, 0.8], rot: [0, 0, 0, 1] });
    expect(model.get("missing")).toBeNull();
    expect(changes).toBe(2);
    // the same array until something changes
    expect(model.list).toBe(list);
  });

  it("lays out windows the server put on top of each other in the default row", () => {
    const same = { pos: [0.5, 0, 0.8] as const, rot: [0, 0, 0, 1] as const, width: 0.4 };
    const placements = serverPlacements([
      videoWindow("a", null, { placement: same }),
      videoWindow("b", null, { placement: same }),
      videoWindow("c", null, { placement: { ...same, pos: [0.5, 1, 0.8] } }),
    ]);
    expect(placements[0]?.pose.pos).toEqual([0.5, 0, 0.8]);
    expect(placements[1]?.pose.pos[0]).toBe(DEFAULT_ROW.x);
    expect(placements[1]?.pose.pos[2]).toBe(DEFAULT_ROW.z);
    expect(placements[1]?.width).toBe(0.4);
    expect(placements[2]?.pose.pos).toEqual([0.5, 1, 0.8]);
  });
});
