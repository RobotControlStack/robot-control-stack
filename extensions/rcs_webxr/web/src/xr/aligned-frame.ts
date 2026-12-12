// The robot frame as the operator aligns it (SPEC "Frame alignment", protocol/README.md section 8.4): placed
// by hand with the frame marker, and then held fixed in the XR reference space for the rest of the session.
// The reference space differs between sessions, so a frame fixed in it does not carry over: a new session
// starts again at the default (identity) frame.

import type { Pose7 } from "../protocol/conventions";
import { Emitter } from "../util/emitter";
import { IDENTITY_POSE, checkedPose } from "./robot-frame";
import type { RobotFrame } from "./robot-frame";

export type AlignmentMethod = "manual" | "offset" | "restored";

/** The frame was set or changed in a way the server is told about (`alignment` message). */
export interface AlignmentEvent {
  readonly method: AlignmentMethod;
  /** the robot frame in the reference space, RCS axes */
  readonly pose: Pose7;
  readonly persistent: boolean;
}

/** How the current frame came about, for the menu. */
export type FrameSource = "default" | "manual" | "restored";

export interface FrameStatus {
  readonly source: FrameSource;
  /** the frame is stored in a persistent anchor */
  readonly persistent: boolean;
  /** shown in the menu and the status line, e.g. lost anchor tracking; null: none */
  readonly warning: string | null;
}

type FrameEvents = {
  change: Pose7;
  aligned: AlignmentEvent;
  status: FrameStatus;
};

export class AlignedRobotFrame implements RobotFrame {
  readonly #events = new Emitter<FrameEvents>();
  #pose: Pose7 = IDENTITY_POSE;
  #status: FrameStatus = { source: "default", persistent: false, warning: null };

  get pose(): Pose7 {
    return this.#pose;
  }

  get status(): FrameStatus {
    return this.#status;
  }

  update(): void {
    // fixed in the reference space: nothing to re-derive per frame
  }

  onChange(listener: (pose: Pose7) => void): () => void {
    return this.#events.on("change", listener);
  }

  /** Registers a listener for frame changes the server is told about. */
  onAligned(listener: (event: AlignmentEvent) => void): () => void {
    return this.#events.on("aligned", listener);
  }

  onStatus(listener: (status: FrameStatus) => void): () => void {
    return this.#events.on("status", listener);
  }

  /** Moves the frame while the marker is held (no `alignment` yet). */
  moveTo(pose: ArrayLike<number>): void {
    this.#setPose(checkedPose(pose));
  }

  /** The marker was released at `pose`: the frame is set by hand. */
  place(pose: ArrayLike<number>): void {
    this.#setPose(checkedPose(pose));
    this.#setStatus({ source: "manual", persistent: false, warning: null });
    this.#events.emit("aligned", { method: "manual", pose: this.#pose, persistent: false });
  }

  /** The XR session ended: its reference space is gone, the next session starts at the default frame. */
  sessionEnded(): void {
    this.#setPose(IDENTITY_POSE);
    this.#setStatus({ source: "default", persistent: false, warning: null });
  }

  #setPose(pose: Pose7): void {
    if (pose.every((v, i) => v === this.#pose[i])) return;
    this.#pose = pose;
    this.#events.emit("change", pose);
  }

  #setStatus(status: FrameStatus): void {
    this.#status = status;
    this.#events.emit("status", status);
  }
}
