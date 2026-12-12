// The robot frame as the operator aligns it (SPEC "Frame alignment", protocol/README.md section 8.4): placed
// by hand with the frame marker, fine-tuned with the six offset steppers (xr/offset.ts: frame = placed *
// offset), and then held fixed in the XR reference space for the rest of the session. The reference space
// differs between sessions, so a frame fixed in it does not carry over: a new session starts again at the
// default (identity) frame.

import type { Pose7 } from "../protocol/conventions";
import { Emitter } from "../util/emitter";
import { ZERO_OFFSET, applyOffset, isZeroOffset, sameOffset, stepOffset } from "./offset";
import type { FrameOffset, OffsetAxis } from "./offset";
import { IDENTITY_POSE, checkedPose } from "./robot-frame";
import type { RobotFrame } from "./robot-frame";

export type AlignmentMethod = "manual" | "offset" | "restored";

/** The frame was set or changed in a way the server is told about (`alignment` message). */
export interface AlignmentEvent {
  readonly method: AlignmentMethod;
  /** the robot frame in the reference space, RCS axes */
  readonly pose: Pose7;
  readonly persistent: boolean;
  /**
   * false while an offset stepper is held (such events may be rate limited); true for the last one of an
   * adjustment and for every other method
   */
  readonly final: boolean;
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
  offset: FrameOffset;
};

export class AlignedRobotFrame implements RobotFrame {
  readonly #events = new Emitter<FrameEvents>();
  /** the placed frame, before the offset */
  #placed: Pose7 = IDENTITY_POSE;
  #offset: FrameOffset = ZERO_OFFSET;
  #pose: Pose7 = IDENTITY_POSE;
  #status: FrameStatus = { source: "default", persistent: false, warning: null };

  /** The robot frame: the placed frame with the offset applied. */
  get pose(): Pose7 {
    return this.#pose;
  }

  /** The placed frame, before the offset. */
  get placed(): Pose7 {
    return this.#placed;
  }

  get offset(): FrameOffset {
    return this.#offset;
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

  onOffset(listener: (offset: FrameOffset) => void): () => void {
    return this.#events.on("offset", listener);
  }

  /**
   * Moves the frame while the marker is held (no `alignment` yet). The held frame is the whole frame: the
   * offset is folded into it (and reads zero from now on), so the frame does not jump when grabbed.
   */
  moveTo(pose: ArrayLike<number>): void {
    this.#set(checkedPose(pose), ZERO_OFFSET);
  }

  /** The marker was released at `pose`: the frame is set by hand, with a zero offset. */
  place(pose: ArrayLike<number>): void {
    this.#set(checkedPose(pose), ZERO_OFFSET);
    this.#setStatus({ source: "manual", persistent: false, warning: null });
    this.#aligned("manual", true);
  }

  /** One offset step (`delta` mm or degrees on `axis`) while a stepper is held. */
  stepOffset(axis: OffsetAxis, delta: number): void {
    const offset = stepOffset(this.#offset, axis, delta);
    if (sameOffset(offset, this.#offset)) return;
    this.#set(this.#placed, offset);
    this.#aligned("offset", false);
  }

  /** The stepper was released: the adjustment is complete. */
  offsetDone(): void {
    this.#aligned("offset", true);
  }

  /** "Reset offset": back to the placed frame. */
  resetOffset(): void {
    if (isZeroOffset(this.#offset)) return;
    this.#set(this.#placed, ZERO_OFFSET);
    this.#aligned("offset", true);
  }

  /** The XR session ended: its reference space is gone, the next session starts at the default frame. */
  sessionEnded(): void {
    this.#set(IDENTITY_POSE, ZERO_OFFSET);
    this.#setStatus({ source: "default", persistent: false, warning: null });
  }

  #set(placed: Pose7, offset: FrameOffset): void {
    this.#placed = placed;
    if (!sameOffset(offset, this.#offset)) {
      this.#offset = offset;
      this.#events.emit("offset", offset);
    }
    const pose = applyOffset(placed, offset);
    if (pose.every((v, i) => v === this.#pose[i])) return;
    this.#pose = pose;
    this.#events.emit("change", pose);
  }

  #aligned(method: AlignmentMethod, final: boolean): void {
    this.#events.emit("aligned", { method, pose: this.#pose, persistent: this.#status.persistent, final });
  }

  #setStatus(status: FrameStatus): void {
    this.#status = status;
    this.#events.emit("status", status);
  }
}
