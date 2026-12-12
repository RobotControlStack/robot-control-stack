// Operator feedback in the headset (SPEC "Feedback"): the status line attached above the left controller
// and the red recording dot at the edge of the view while `status.recording` is true. Pure: it computes the
// content from the shell model and the robot frame, and where both are each XR frame; the three.js layer
// draws them and the desktop page shows the same line and dot as HTML.

import { layoutPanel } from "../panel/layout";
import type { PanelLayout, PanelSpec } from "../panel/layout";
import type { Vec3 } from "../protocol/conventions";
import { Emitter } from "../util/emitter";
import type { AlignedRobotFrame } from "../xr/aligned-frame";
import { attachAbove, headLocked } from "../xr/placement";
import type { Placement } from "../xr/placement";
import type { FrameSample } from "../xr/sample";
import type { AppController } from "./controller";
import { sameStatusLine, statusLine, statusLineSpec } from "./status";
import type { StatusLine } from "./status";

export const STATUS_LINE_PANEL = {
  id: "status-line",
  /** 520 px wide: 0.156 m */
  metersPerPixel: 0.0003,
  /** above the left grip, m */
  height: 0.1,
} as const;

export const RECORDING_DOT = {
  /** in the viewer's axes: right, up, ahead (about 20 degrees right and 15 degrees up) */
  offset: [0.3, 0.22, -0.8] as Vec3,
  /** m */
  radius: 0.01,
} as const;

export type FeedbackEvents = {
  /** the status line changed */
  change: StatusLine;
};

export class Feedback {
  readonly events = new Emitter<FeedbackEvents>();
  readonly #app: AppController;
  readonly #frame: AlignedRobotFrame;
  #line: StatusLine;
  #spec: PanelSpec;
  #layout: PanelLayout;
  #statusPlacement: Placement | null = null;
  #dotPlacement: Placement | null = null;

  constructor(app: AppController, frame: AlignedRobotFrame) {
    this.#app = app;
    this.#frame = frame;
    this.#line = this.#compute();
    this.#spec = statusLineSpec(this.#line);
    this.#layout = layoutPanel(this.#spec);
    app.events.on("change", () => {
      this.#refresh();
    });
    frame.onStatus(() => {
      this.#refresh();
    });
    app.state.events.on("change", (snapshot) => {
      if (snapshot.xr === "none") {
        this.#statusPlacement = null;
        this.#dotPlacement = null;
      }
    });
  }

  get line(): StatusLine {
    return this.#line;
  }

  /** The status line as a panel; the same objects until the line changes. */
  get spec(): PanelSpec {
    return this.#spec;
  }

  get layout(): PanelLayout {
    return this.#layout;
  }

  /** Where the status line is shown in the headset; null when not shown (no session, no left controller). */
  get statusPlacement(): Placement | null {
    return this.#statusPlacement;
  }

  /** Where the recording dot is; null when it is not shown (not recording, no session or viewer pose). */
  get dotPlacement(): Placement | null {
    return this.#line.recording ? this.#dotPlacement : null;
  }

  /** One XR frame: follows the left controller and the head. */
  onXrFrame(sample: FrameSample): void {
    const viewer = sample.viewer;
    const grip = sample.left.grip;
    this.#statusPlacement = viewer === null || grip === null ? null : attachAbove(grip, viewer, STATUS_LINE_PANEL.height);
    this.#dotPlacement = viewer === null ? null : headLocked(viewer, RECORDING_DOT.offset);
  }

  #compute(): StatusLine {
    const m = this.#app.model;
    return statusLine({ ...m, frameWarning: this.#frame.status.warning });
  }

  #refresh(): void {
    const line = this.#compute();
    if (sameStatusLine(line, this.#line)) return;
    this.#line = line;
    this.#spec = statusLineSpec(line);
    this.#layout = layoutPanel(this.#spec);
    this.events.emit("change", line);
  }
}
