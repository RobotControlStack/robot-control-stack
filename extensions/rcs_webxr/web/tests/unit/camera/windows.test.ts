import { describe, expect, it } from "vitest";

import { DEFAULT_ROW } from "../../../src/camera/geometry";
import { LayoutStore } from "../../../src/camera/layout-store";
import { CameraWindows, serverPlacements } from "../../../src/camera/windows";
import { MemoryStore } from "../xr/anchors-fake";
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

  it("applies the stored layout of a window when it appears", () => {
    const storage = new MemoryStore();
    const layouts = new LayoutStore(storage, "pc");
    layouts.update("head", { convergence: 20, visible: false, scale: 2, pose: { pos: [1, 2, 3], rot: [0, 0, 0, 1] } });
    layouts.update("wrist", { convergence: 20 });
    const model = new CameraWindows<string>(new LayoutStore(storage, "pc"));
    model.tracks.setWindows([videoWindow("head", "0", { stereo: true }), videoWindow("wrist", "1")]);
    expect(model.get("head")).toMatchObject({ convergence: 20, visible: false, scale: 2, width: 0.8, moved: true, pose: { pos: [1, 2, 3] } });
    // convergence only applies to stereo windows
    expect(model.get("wrist")).toMatchObject({ convergence: 0, visible: true, scale: 1, moved: false });
    // both fixtures have the same server position: the second one goes to the default row
    expect(model.get("wrist")?.pose.pos).not.toEqual([0.9, 0, 0.9]);
  });

  it("changes convergence and visibility and stores them", () => {
    const storage = new MemoryStore();
    const model = new CameraWindows<string>(new LayoutStore(storage, "pc"));
    model.tracks.setWindows([videoWindow("head", "0", { stereo: true })]);
    let changes = 0;
    model.events.on("change", () => (changes += 1));
    expect(model.stepConvergence("head", 10)).toBe(10);
    expect(model.stepConvergence("head", 200)).toBe(100);
    expect(model.stepConvergence("head", 1)).toBe(100);
    model.setVisible("head", false);
    model.setVisible("head", false);
    expect(changes).toBe(3);
    expect(new LayoutStore(storage, "pc").get("head")).toMatchObject({ convergence: 100, visible: false });
  });

  it("moves and scales a window, storing the result only when asked", () => {
    const storage = new MemoryStore();
    const model = new CameraWindows<string>(new LayoutStore(storage, "pc"));
    model.tracks.setWindows([videoWindow("wrist", "0")]);
    const pose = { pos: [0.3, 0.2, 1.1] as const, rot: [0, 0, 0, 1] as const };
    model.place("wrist", { pose, scale: 9 }, false);
    expect(model.get("wrist")).toMatchObject({ pose, scale: 4, moved: true });
    expect(new LayoutStore(storage, "pc").get("wrist").pose).toBeNull();
    model.place("wrist", { scale: 0.1 }, false);
    expect(model.get("wrist")).toMatchObject({ pose, scale: 0.25 });
    model.place("wrist", { pose, scale: Number.NaN });
    expect(new LayoutStore(storage, "pc").get("wrist")).toMatchObject({ pose, scale: 1 });
    model.place("wrist", {});
    model.resetLayout();
    expect(model.get("wrist")).toMatchObject({ moved: false, scale: 1, pose: { pos: [0.9, 0, 0.9] } });
    expect(new LayoutStore(storage, "pc").names()).toEqual([]);
  });

  it("tracks the signal of windows with a track and summarizes it", () => {
    const model = new CameraWindows<string>();
    model.tracks.setWindows([videoWindow("a", "0"), videoWindow("b", "1")]);
    expect(model.summary).toEqual({ windows: 2, noSignal: 2 });
    model.tracks.addTrack("0", "t0");
    let changes = 0;
    model.events.on("change", () => (changes += 1));
    model.setSignal("a", "waiting");
    expect(changes).toBe(0);
    model.setSignal("a", "ok");
    expect(model.get("a")?.signal).toBe("ok");
    expect(model.summary).toEqual({ windows: 2, noSignal: 1 });
    // a window without a track has no signal, whatever was reported
    model.setSignal("b", "ok");
    expect(model.get("b")?.signal).toBe("waiting");
    // the track goes away: its state is forgotten
    model.tracks.clearTracks();
    model.tracks.addTrack("0", "t0");
    expect(model.get("a")?.signal).toBe("waiting");
  });
});

