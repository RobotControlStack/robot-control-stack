import { describe, expect, it } from "vitest";

import { Feedback, RECORDING_DOT, STATUS_LINE_PANEL } from "../../../src/app/feedback";
import { sameStatusLine, statusLine, statusLineSpec } from "../../../src/app/status";
import type { StatusLineInput } from "../../../src/app/status";
import { AlignedRobotFrame, FRAME_WARNINGS } from "../../../src/xr/aligned-frame";
import { FakeAnchorApi, flush } from "../xr/anchors-fake";
import { frameSample } from "../xr/sources";
import { setup } from "./setup";

const BASE: StatusLineInput = {
  connection: "connected",
  rtt: { rtt: 0.021, offset: 0 },
  inputRate: 72,
  status: { recording: false, last_command: null, text: "" },
  resetPending: false,
  frameWarning: null,
  video: "off",
  cameras: { windows: 0, noSignal: 0 },
};

describe("statusLine", () => {
  it("shows connection, recording, last command, text, round trip and input rate", () => {
    expect(statusLine(BASE)).toEqual({
      main: "Connected · not recording",
      detail: "Last: -",
      timing: "RTT 21 ms · 72 Hz",
      video: null,
      warning: null,
      recording: false,
    });
    const rec = statusLine({ ...BASE, status: { recording: true, last_command: "start", text: "episode 4" } });
    expect(rec).toMatchObject({ main: "Connected · REC", detail: "Last: started · episode 4", recording: true });
    expect(statusLine({ ...BASE, status: { recording: false, last_command: "success", text: "" } }).detail).toBe("Last: saved (success)");
    expect(statusLine({ ...BASE, status: { recording: false, last_command: "failure", text: "" } }).detail).toBe("Last: saved (failure)");
  });

  it("shows the video link and the windows without signal", () => {
    const cams = (windows: number, noSignal: number) => ({ windows, noSignal });
    expect(statusLine({ ...BASE, video: "connected", cameras: cams(2, 0) }).video).toBe("Video: ok · 2 windows");
    expect(statusLine({ ...BASE, video: "connected", cameras: cams(1, 0) }).video).toBe("Video: ok · 1 window");
    expect(statusLine({ ...BASE, video: "connected", cameras: cams(2, 1) }).video).toBe("Video: ok · 1 of 2 without signal");
    expect(statusLine({ ...BASE, video: "connected", cameras: cams(0, 0) }).video).toBe("Video: ok");
    expect(statusLine({ ...BASE, video: "failed", cameras: cams(2, 2) }).video).toBe("Video: failed");
    expect(statusLine({ ...BASE, video: "connecting", cameras: cams(1, 1) }).video).toBe("Video: connecting");
    expect(statusLine({ ...BASE, video: "off", cameras: cams(1, 1) }).video).toBe("Video: not connected");
    // disconnected: the main line says it all
    expect(statusLine({ ...BASE, connection: "waiting", video: "failed", cameras: cams(1, 1) }).video).toBeNull();
    const tone = (video: StatusLineInput["video"], noSignal: number) =>
      statusLineSpec(statusLine({ ...BASE, video, cameras: cams(2, noSignal) })).rows.flatMap((r) => r.items).find((i) => i.id === "status-video")?.tone;
    expect(tone("connected", 0)).toBe("muted");
    expect(tone("connected", 1)).toBe("warning");
    expect(tone("failed", 0)).toBe("warning");
    const a = statusLine(BASE);
    expect(sameStatusLine(a, { ...a, video: "Video: ok" })).toBe(false);
  });

  it("puts the most important problem in the warning slot", () => {
    const down = statusLine({ ...BASE, connection: "waiting", status: { recording: true, last_command: "start", text: "x" } });
    expect(down).toMatchObject({ main: "Disconnected", recording: false, detail: "Last: started" });
    expect(down.warning).toBe("disconnected, reconnecting: the robot holds");
    expect(statusLine({ ...BASE, resetPending: true, frameWarning: "lost" }).warning).toBe("Tracking reset: answer the pop-up");
    expect(statusLine({ ...BASE, frameWarning: "lost" }).warning).toBe("lost");
  });

  it("compares lines and builds the panel", () => {
    const a = statusLine(BASE);
    expect(sameStatusLine(a, { ...a })).toBe(true);
    expect(sameStatusLine(a, { ...a, warning: "w" })).toBe(false);
    expect(statusLineSpec(a).rows.flatMap((r) => r.items.map((i) => i.id))).toEqual(["status-main", "status-detail", "status-timing"]);
    const warned = statusLineSpec({ ...a, recording: true, warning: "w" });
    expect(warned.rows.flatMap((r) => r.items.map((i) => [i.id, i.tone]))).toEqual([
      ["status-main", "accent"],
      ["status-detail", "muted"],
      ["status-timing", "muted"],
      ["status-warning", "warning"],
    ]);
  });
});

describe("Feedback", () => {
  it("follows status messages and the frame warning, and places the line above the left grip", async () => {
    const frame = new AlignedRobotFrame();
    const s = setup("operator", frame);
    const feedback = new Feedback(s.app, frame);
    const lines: string[] = [];
    feedback.events.on("change", (l) => lines.push(l.main));
    const socket = s.connect();
    s.app.state.xrEntered();
    expect(feedback.line.main).toBe("Connected · not recording");
    socket.receive({ type: "status", status: { recording: true, last_command: "start", text: "" } });
    expect(feedback.line.recording).toBe(true);
    const specBefore = feedback.spec;
    socket.receive({ type: "status", status: { recording: true, last_command: "start", text: "" } });
    expect(feedback.spec).toBe(specBefore);
    expect(feedback.layout.width).toBe(520);

    expect(feedback.statusPlacement).toBeNull();
    expect(feedback.dotPlacement).toBeNull();
    feedback.onXrFrame(frameSample({ viewer: { position: [0, 1.6, 0] }, left: { grip: { position: [-0.2, 1.1, -0.3] } } }));
    const p = feedback.statusPlacement;
    expect(p?.position[1]).toBeCloseTo(1.1 + STATUS_LINE_PANEL.height, 9);
    expect(p?.position[0]).toBeCloseTo(-0.2, 9);
    const dot = feedback.dotPlacement;
    expect(dot?.position).toEqual([RECORDING_DOT.offset[0], 1.6 + RECORDING_DOT.offset[1], RECORDING_DOT.offset[2]]);

    socket.receive({ type: "status", status: { recording: false, last_command: "success", text: "" } });
    expect(feedback.dotPlacement).toBeNull();
    feedback.onXrFrame(frameSample({ viewer: null, left: { grip: { position: [0, 1, 0] } } }));
    expect(feedback.statusPlacement).toBeNull();

    // a frame warning shows in the warning slot
    const api = new FakeAnchorApi();
    api.persistence = false;
    frame.sessionStarted(api);
    frame.place([1, 0, 0, 0, 0, 0, 1]);
    frame.update({}, {});
    await flush();
    const anchor = api.created[0];
    if (anchor === undefined) throw new Error("no anchor");
    anchor.current = null;
    frame.update({}, {});
    expect(feedback.line.warning).toBe(FRAME_WARNINGS.trackingLost);

    feedback.onXrFrame(frameSample({ viewer: { position: [0, 1.6, 0] }, left: { grip: { position: [-0.2, 1.1, -0.3] } } }));
    s.app.state.xrExited();
    expect(feedback.statusPlacement).toBeNull();
    expect(lines.length).toBeGreaterThanOrEqual(3);
  });
});
