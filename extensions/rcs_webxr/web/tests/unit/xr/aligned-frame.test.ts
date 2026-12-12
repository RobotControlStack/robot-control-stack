import { describe, expect, it } from "vitest";

import type { Pose7 } from "../../../src/protocol/conventions";
import { AlignedRobotFrame, FRAME_WARNINGS } from "../../../src/xr/aligned-frame";
import type { AlignmentEvent, FrameStatus } from "../../../src/xr/aligned-frame";
import { AlignmentStore } from "../../../src/xr/alignment-store";
import { robotFrameTransform } from "../../../src/xr/frame-maths";
import { ZERO_OFFSET } from "../../../src/xr/offset";
import { IDENTITY_POSE } from "../../../src/xr/robot-frame";
import { FakeAnchorApi, MemoryStore, flush } from "./anchors-fake";

const FRAME = {};
const SPACE = {};

function closePose(actual: readonly number[], expected: readonly number[]): void {
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, 9);
  });
}

function recorder(frame: AlignedRobotFrame) {
  const poses: number[][] = [];
  const aligned: AlignmentEvent[] = [];
  const statuses: FrameStatus[] = [];
  frame.onChange((p) => poses.push([...p]));
  frame.onAligned((e) => aligned.push(e));
  frame.onStatus((s) => statuses.push(s));
  return { poses, aligned, statuses };
}

describe("AlignedRobotFrame", () => {
  it("starts at the default frame", () => {
    const frame = new AlignedRobotFrame();
    expect(frame.pose).toEqual(IDENTITY_POSE);
    expect(frame.status).toEqual({ source: "default", persistent: false, saving: false, persistence: "unknown", warning: null });
    frame.update(FRAME, SPACE);
    expect(frame.pose).toEqual(IDENTITY_POSE);
  });

  it("moves while held without alignment events, and reports the placement", () => {
    const frame = new AlignedRobotFrame();
    const r = recorder(frame);
    frame.moveTo([1, 0, 0, 0, 0, 0, 1]);
    frame.moveTo([1, 0, 0, 0, 0, 0, 1]);
    frame.moveTo([2, 0, 0, 0, 0, 0, 2]);
    expect(r.poses).toEqual([
      [1, 0, 0, 0, 0, 0, 1],
      [2, 0, 0, 0, 0, 0, 1],
    ]);
    expect(r.aligned).toEqual([]);
    frame.place([2, 1, 0, 0, 0, 0, 1]);
    expect(r.aligned).toEqual([{ method: "manual", pose: [2, 1, 0, 0, 0, 0, 1], persistent: false, final: true }]);
    expect(frame.status.source).toBe("manual");
    expect(r.statuses).toHaveLength(1);
    expect(() => {
      frame.place([Number.NaN, 0, 0, 0, 0, 0, 1]);
    }).toThrow(RangeError);
  });

  it("returns to the default frame when the session ends", () => {
    const frame = new AlignedRobotFrame();
    frame.place([2, 1, 0, 0, 0, 0, 1]);
    const r = recorder(frame);
    frame.sessionEnded();
    expect(frame.pose).toEqual(IDENTITY_POSE);
    expect(frame.status.source).toBe("default");
    expect(r.poses).toEqual([[...IDENTITY_POSE]]);
  });

  it("applies the offset on top of the placed frame and reports offset alignments", () => {
    const frame = new AlignedRobotFrame();
    frame.place([1, 0, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2]);
    const r = recorder(frame);
    const offsets: unknown[] = [];
    frame.onOffset((o) => offsets.push(o));
    frame.stepOffset("x", 1);
    frame.stepOffset("x", 1);
    // 2 mm along the placed frame's x axis, which is the reference space's y axis
    expect(frame.pose[0]).toBeCloseTo(1, 12);
    expect(frame.pose[1]).toBeCloseTo(0.002, 12);
    frame.placed.forEach((v, i) => {
      expect(v).toBeCloseTo([1, 0, 0, 0, 0, Math.SQRT1_2, Math.SQRT1_2][i] as number, 12);
    });
    expect(frame.offset.x).toBe(2);
    frame.offsetDone();
    expect(r.aligned.map((e) => [e.method, e.final])).toEqual([
      ["offset", false],
      ["offset", false],
      ["offset", true],
    ]);
    expect(offsets).toHaveLength(2);
    // a step that changes nothing (clamped) reports nothing
    frame.stepOffset("x", 0);
    expect(r.aligned).toHaveLength(3);
    frame.resetOffset();
    expect(frame.pose).toEqual(frame.placed);
    expect(r.aligned.at(-1)).toMatchObject({ method: "offset", final: true });
    frame.resetOffset();
    expect(r.aligned).toHaveLength(4);
  });

  it("folds the offset into a grabbed frame so it does not jump", () => {
    const frame = new AlignedRobotFrame();
    frame.stepOffset("z", 100);
    const shown = frame.pose;
    frame.moveTo(shown);
    expect(frame.pose).toEqual(shown);
    expect(frame.offset.z).toBe(0);
    frame.sessionEnded();
    expect(frame.offset.z).toBe(0);
  });
});

function persistentSetup() {
  const mem = new MemoryStore();
  const store = new AlignmentStore(mem, "pc:8443");
  const api = new FakeAnchorApi();
  const frame = new AlignedRobotFrame(store);
  const r = recorder(frame);
  return { mem, store, api, frame, r };
}

const PLACED: Pose7 = [1, 0.5, 0, 0, 0, Math.sin(0.3), Math.cos(0.3)];

describe("AlignedRobotFrame with anchors", () => {
  it("creates an anchor at the placed frame in the next XR frame and stores its persistent handle", async () => {
    const { store, api, frame, r } = persistentSetup();
    frame.sessionStarted(api);
    expect(frame.status.persistence).toBe("available");
    frame.place(PLACED);
    // the frame follows at once; the alignment is sent when it is stored
    closePose(frame.pose, PLACED);
    expect(frame.status).toMatchObject({ source: "manual", saving: true, persistent: false });
    expect(r.aligned).toEqual([]);
    frame.update(FRAME, SPACE);
    expect(api.created).toHaveLength(1);
    expect(api.created[0]?.current).toEqual(robotFrameTransform(frame.placed));
    await flush();
    expect(r.aligned).toHaveLength(1);
    expect(r.aligned[0]).toMatchObject({ method: "manual", persistent: true, final: true });
    expect(frame.status).toMatchObject({ source: "manual", saving: false, persistent: true });
    expect(store.load()).toMatchObject({ handle: "uuid-1", offset: ZERO_OFFSET });

    // offsets are stored with the handle
    frame.stepOffset("z", 5);
    expect(store.load().offset.z).toBe(5);
    expect(r.aligned.at(-1)).toMatchObject({ method: "offset", persistent: true });

    // placing again replaces the stored anchor and deletes the previous persistent one
    frame.place([0, 0, 0, 0, 0, 0, 1]);
    expect(api.created[0]?.deleted).toBe(true);
    frame.update(FRAME, SPACE);
    await flush();
    expect(store.load()).toMatchObject({ handle: "uuid-2", offset: ZERO_OFFSET });
    expect(api.erased).toEqual(["uuid-1"]);
    expect([...api.persistent.keys()]).toEqual(["uuid-2"]);
  });

  it("re-derives the frame from the anchor every frame, keeping the offset", async () => {
    const { api, frame } = persistentSetup();
    frame.sessionStarted(api);
    frame.place(PLACED);
    frame.update(FRAME, SPACE);
    await flush();
    frame.stepOffset("x", 10);
    const anchor = api.created[0];
    if (anchor === undefined) throw new Error("no anchor");
    // the reference space was reset: the anchor (fixed in the room) now has other coordinates in it
    const moved: Pose7 = [2, -1, 0.1, 0, 0, 0, 1];
    anchor.current = robotFrameTransform(moved);
    frame.update(FRAME, SPACE);
    closePose(frame.placed, moved);
    closePose(frame.pose, [2.01, -1, 0.1, 0, 0, 0, 1]);
  });

  it("keeps the last pose and warns while the anchor is not tracked", async () => {
    const { api, frame, r } = persistentSetup();
    frame.sessionStarted(api);
    frame.place(PLACED);
    frame.update(FRAME, SPACE);
    await flush();
    const anchor = api.created[0];
    if (anchor === undefined) throw new Error("no anchor");
    const before = frame.pose;
    anchor.current = null;
    frame.update(FRAME, SPACE);
    frame.update(FRAME, SPACE);
    expect(frame.pose).toBe(before);
    expect(frame.status.warning).toBe(FRAME_WARNINGS.trackingLost);
    const warnings = r.statuses.filter((s) => s.warning === FRAME_WARNINGS.trackingLost);
    expect(warnings).toHaveLength(1);
    anchor.current = robotFrameTransform(PLACED);
    frame.update(FRAME, SPACE);
    expect(frame.status.warning).toBeNull();
  });

  it("restores the stored frame with its offset at the next session start", async () => {
    const { store, api, frame, r } = persistentSetup();
    frame.sessionStarted(api);
    frame.place(PLACED);
    frame.update(FRAME, SPACE);
    await flush();
    frame.stepOffset("rz", 90);
    frame.sessionEnded();
    expect(frame.pose).toEqual(IDENTITY_POSE);
    expect(store.load().handle).toBe("uuid-1");

    // next session (could be a reloaded page: a new frame object on the same store)
    const next = new AlignedRobotFrame(store);
    const events: AlignmentEvent[] = [];
    next.onAligned((e) => events.push(e));
    next.sessionStarted(api);
    await flush();
    expect(events).toEqual([]);
    next.update(FRAME, SPACE);
    expect(events).toHaveLength(1);
    expect(events[0]).toMatchObject({ method: "restored", persistent: true, final: true });
    closePose(next.placed, PLACED);
    expect(next.offset.rz).toBe(90);
    expect(next.status).toMatchObject({ source: "restored", persistent: true });
    closePose(events[0]?.pose ?? [], next.pose);
    expect(r.aligned.filter((e) => e.method === "restored")).toEqual([]);
  });

  it("warns and forgets the stored frame when restoring fails", async () => {
    const { store, api, frame } = persistentSetup();
    store.update({ handle: "uuid-gone", offset: { ...ZERO_OFFSET, x: 4 } });
    frame.sessionStarted(api);
    await flush();
    frame.update(FRAME, SPACE);
    expect(frame.status.warning).toBe(FRAME_WARNINGS.restoreFailed);
    expect(frame.pose).toEqual(IDENTITY_POSE);
    expect(store.load()).toMatchObject({ handle: null, offset: ZERO_OFFSET });
  });

  it("does not restore in a session without persistence, but keeps the record", () => {
    const { store, api, frame } = persistentSetup();
    store.update({ handle: "uuid-1" });
    api.persistence = false;
    frame.sessionStarted(api);
    expect(frame.status).toMatchObject({ persistence: "unavailable", warning: FRAME_WARNINGS.restoreFailed });
    expect(store.load().handle).toBe("uuid-1");
    frame.sessionStarted(null);
    expect(frame.status.persistence).toBe("unavailable");
  });

  it("holds the frame for the session only with anchors but no persistence", async () => {
    const { store, api, frame, r } = persistentSetup();
    store.update({ handle: "uuid-old" });
    api.persistent.set("uuid-old", robotFrameTransform(PLACED));
    api.persistence = false;
    frame.sessionStarted(api);
    frame.place(PLACED);
    frame.update(FRAME, SPACE);
    await flush();
    expect(r.aligned.at(-1)).toMatchObject({ method: "manual", persistent: false });
    expect(frame.status).toMatchObject({ source: "manual", persistent: false, saving: false });
    expect(store.load().handle).toBeNull();
    // the anchor is still followed
    const anchor = api.created[0];
    if (anchor === undefined) throw new Error("no anchor");
    anchor.current = robotFrameTransform([0, 0, 1, 0, 0, 0, 1]);
    frame.update(FRAME, SPACE);
    closePose(frame.pose, [0, 0, 1, 0, 0, 0, 1]);
  });

  it("falls back to a reference-space-fixed frame when creating or persisting the anchor fails", async () => {
    for (const failure of ["create", "persist"] as const) {
      const { store, api, frame, r } = persistentSetup();
      frame.sessionStarted(api);
      frame.place(PLACED);
      frame.update(FRAME, SPACE);
      await flush();
      expect(store.load().handle).toBe("uuid-1");
      if (failure === "create") api.createFails = true;
      else api.persistFails = true;
      frame.place([0, 1, 0, 0, 0, 0, 1]);
      frame.update(FRAME, SPACE);
      await flush();
      expect(r.aligned.at(-1)).toMatchObject({ method: "manual", persistent: false });
      // the frame stays where it was placed, and the stale stored anchor is gone
      closePose(frame.pose, [0, 1, 0, 0, 0, 0, 1]);
      expect(store.load().handle).toBeNull();
      expect(api.erased).toEqual(["uuid-1"]);
    }
  });

  it("without anchors the placement is reported at once as not persistent", () => {
    const { api, frame, r } = persistentSetup();
    api.anchors = false;
    api.persistence = false;
    frame.sessionStarted(api);
    frame.place(PLACED);
    expect(r.aligned).toEqual([{ method: "manual", pose: frame.pose, persistent: false, final: true }]);
    frame.update(FRAME, SPACE);
    expect(api.created).toEqual([]);
  });

  it("discards anchor results that arrive after a new placement or the end of the session", async () => {
    const { store, api, frame } = persistentSetup();
    frame.sessionStarted(api);
    frame.place(PLACED);
    frame.update(FRAME, SPACE);
    // grabbed again before the anchor arrived
    frame.moveTo([0, 0, 0, 0, 0, 0, 1]);
    await flush();
    expect(api.created[0]?.deleted).toBe(true);
    expect(store.load().handle).toBeNull();

    // persisted only after the session ended: the handle is deleted again
    const slow = persistentSetup();
    let release = (): void => undefined;
    slow.api.persistDelay = new Promise((resolve) => {
      release = resolve;
    });
    slow.frame.sessionStarted(slow.api);
    slow.frame.place(PLACED);
    slow.frame.update(FRAME, SPACE);
    await flush();
    slow.frame.sessionEnded();
    release();
    await flush();
    expect(slow.store.load().handle).toBeNull();
    expect(slow.api.erased).toEqual(["uuid-1"]);

    // restore that completes after the session ended
    const restoring = persistentSetup();
    restoring.api.persistent.set("uuid-9", robotFrameTransform(PLACED));
    restoring.store.update({ handle: "uuid-9" });
    restoring.frame.sessionStarted(restoring.api);
    restoring.frame.sessionEnded();
    await flush();
    expect(restoring.api.restored[0]?.deleted).toBe(true);
    // and a failed restore after the session ended changes nothing
    restoring.store.update({ handle: "uuid-missing" });
    restoring.frame.sessionStarted(restoring.api);
    restoring.frame.sessionEnded();
    await flush();
    expect(restoring.store.load().handle).toBe("uuid-missing");
    expect(restoring.frame.status.warning).toBeNull();
  });
});
