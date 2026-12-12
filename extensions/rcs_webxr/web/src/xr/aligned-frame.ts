// The robot frame as the operator aligns it (SPEC "Frame alignment", protocol/README.md section 8.4).
//
// - Placed by hand with the frame marker (`moveTo` while held, `place` on release), fine-tuned with the six
//   offset steppers: frame = placed * offset (xr/offset.ts).
// - The placed frame is kept as a WebXR anchor where the session has anchors: it is created at the placed
//   pose in the next XR frame, and from then on the placed frame is re-derived from the anchor's pose every
//   frame, so it stays at the same place in the room when the reference space is reset. If the anchor is not
//   tracked in a frame, the last pose is kept and a warning is shown.
// - Where persistent anchors are available, the anchor gets a persistent handle, which is stored with the
//   offset (xr/alignment-store.ts) per server; the previous persistent anchor is deleted. At the start of the
//   next session the anchor is restored, which sends `alignment` with method `restored`.
// - Without anchors or persistence (feature not granted, private window, restore failed) the frame is fixed
//   in the reference space for this session only (`persistent: false`), and the menu says so.
//
// All anchor calls go through the `AnchorApi` adapter (xr/anchors.ts). Async results that arrive after the
// frame was placed again or the session ended are discarded.

import type { Pose7 } from "../protocol/conventions";
import { Emitter } from "../util/emitter";
import type { AlignmentStore } from "./alignment-store";
import type { AnchorApi, AnchorHandle } from "./anchors";
import { frameFromTransform, robotFrameTransform } from "./frame-maths";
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

/** Whether this session can store the frame across sessions: unknown outside a session. */
export type Persistence = "unknown" | "available" | "unavailable";

export interface FrameStatus {
  readonly source: FrameSource;
  /** the frame is stored in a persistent anchor */
  readonly persistent: boolean;
  /** a placed frame is being stored (anchor and persistent handle requested) */
  readonly saving: boolean;
  readonly persistence: Persistence;
  /** shown in the menu, e.g. lost anchor tracking; null: none */
  readonly warning: string | null;
}

export const FRAME_WARNINGS = {
  trackingLost: "Robot frame anchor not tracked: holding its last pose",
  restoreFailed: "The saved alignment could not be restored: place the frame again",
} as const;

const DEFAULT_STATUS: FrameStatus = { source: "default", persistent: false, saving: false, persistence: "unknown", warning: null };

type FrameEvents = {
  change: Pose7;
  aligned: AlignmentEvent;
  status: FrameStatus;
  offset: FrameOffset;
};

function ignore(): void {
  // a failed clean-up (e.g. deleting an anchor that is already gone) changes nothing
}

export class AlignedRobotFrame implements RobotFrame {
  readonly #events = new Emitter<FrameEvents>();
  readonly #store: AlignmentStore | null;
  /** the placed frame, before the offset */
  #placed: Pose7 = IDENTITY_POSE;
  #offset: FrameOffset = ZERO_OFFSET;
  #pose: Pose7 = IDENTITY_POSE;
  #status: FrameStatus = DEFAULT_STATUS;
  #api: AnchorApi | null = null;
  /** the anchor the placed frame is derived from */
  #anchor: AnchorHandle | null = null;
  /** the persistent handle of the stored frame */
  #handle: string | null = null;
  /** create an anchor at this placed frame in the next XR frame */
  #createAt: Pose7 | null = null;
  /** a restored anchor's offset, applied with its first pose */
  #restoredOffset: FrameOffset | null = null;
  #lost = false;
  /** bumped whenever pending anchor results become stale (new placement, session end) */
  #generation = 0;

  constructor(store: AlignmentStore | null = null) {
    this.#store = store;
  }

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
   * An XR session started; `api` is its anchor adapter (null: none). Restores the stored frame if there is
   * one and the session can.
   */
  sessionStarted(api: AnchorApi | null): void {
    this.#reset();
    this.#api = api;
    const persistence: Persistence = api?.persistence === true ? "available" : "unavailable";
    this.#setStatus({ ...DEFAULT_STATUS, persistence });
    const stored = this.#store?.load();
    const handle = stored?.handle ?? null;
    if (stored === undefined || handle === null) return;
    if (api === null || !api.persistence) {
      // stored by a session that had persistent anchors; this one cannot restore it (the record is kept)
      this.#setStatus({ ...this.#status, warning: FRAME_WARNINGS.restoreFailed });
      return;
    }
    const generation = this.#generation;
    api.restore(handle).then(
      (anchor) => {
        if (generation !== this.#generation) {
          anchor.delete();
          return;
        }
        this.#anchor = anchor;
        this.#handle = handle;
        this.#restoredOffset = stored.offset;
      },
      () => {
        if (generation !== this.#generation) return;
        this.#store?.update({ handle: null, offset: ZERO_OFFSET });
        this.#setStatus({ ...this.#status, warning: FRAME_WARNINGS.restoreFailed });
      },
    );
  }

  /** Once per XR frame, before the pose is read: creates a requested anchor and follows the anchor. */
  update(frame: object, referenceSpace: object): void {
    const api = this.#api;
    const createAt = this.#createAt;
    if (createAt !== null && api !== null) {
      this.#createAt = null;
      this.#createAnchor(api, frame, referenceSpace, createAt);
    }
    const anchor = this.#anchor;
    if (anchor === null) return;
    const t = anchor.pose(frame, referenceSpace);
    if (t === null) {
      if (!this.#lost) {
        this.#lost = true;
        this.#setStatus({ ...this.#status, warning: FRAME_WARNINGS.trackingLost });
      }
      return;
    }
    if (this.#lost) {
      this.#lost = false;
      this.#setStatus({ ...this.#status, warning: null });
    }
    const placed = frameFromTransform(t);
    const restored = this.#restoredOffset;
    if (restored !== null) {
      this.#restoredOffset = null;
      this.#set(placed, restored);
      this.#setStatus({ ...this.#status, source: "restored", persistent: true, saving: false, warning: null });
      this.#aligned("restored", true);
      return;
    }
    this.#set(placed, this.#offset);
  }

  /**
   * Moves the frame while the marker is held (no `alignment` yet). The held frame is the whole frame: the
   * offset is folded into it (and reads zero from now on), so the frame does not jump when grabbed.
   */
  moveTo(pose: ArrayLike<number>): void {
    this.#detach();
    this.#set(checkedPose(pose), ZERO_OFFSET);
  }

  /** The marker was released at `pose`: the frame is set by hand, with a zero offset, and stored. */
  place(pose: ArrayLike<number>): void {
    this.#detach();
    const placed = checkedPose(pose);
    this.#set(placed, ZERO_OFFSET);
    if (this.#api?.anchors === true) {
      this.#createAt = placed;
      this.#setStatus({ ...this.#status, source: "manual", persistent: false, saving: true, warning: null });
      return;
    }
    this.#notPersistent();
  }

  /** One offset step (`delta` mm or degrees on `axis`) while a stepper is held. */
  stepOffset(axis: OffsetAxis, delta: number): void {
    const offset = stepOffset(this.#offset, axis, delta);
    if (sameOffset(offset, this.#offset)) return;
    this.#set(this.#placed, offset);
    this.#storeOffset();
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
    this.#storeOffset();
    this.#aligned("offset", true);
  }

  /** The XR session ended: its reference space is gone, the next session starts at the default frame. */
  sessionEnded(): void {
    this.#reset();
    this.#setStatus(DEFAULT_STATUS);
  }

  #reset(): void {
    this.#generation += 1;
    this.#anchor = null;
    this.#api = null;
    this.#handle = null;
    this.#createAt = null;
    this.#restoredOffset = null;
    this.#lost = false;
    this.#set(IDENTITY_POSE, ZERO_OFFSET);
  }

  /** Stops following the current anchor (the frame is about to be placed anew). */
  #detach(): void {
    this.#generation += 1;
    this.#createAt = null;
    this.#restoredOffset = null;
    this.#lost = false;
    try {
      this.#anchor?.delete();
    } catch {
      ignore();
    }
    this.#anchor = null;
  }

  #createAnchor(api: AnchorApi, frame: object, referenceSpace: object, placed: Pose7): void {
    const generation = this.#generation;
    api.create(frame, referenceSpace, robotFrameTransform(placed)).then(
      (anchor) => {
        if (generation !== this.#generation) {
          anchor.delete();
          return;
        }
        this.#anchor = anchor;
        if (!api.persistence) {
          this.#notPersistent();
          return;
        }
        anchor.persist().then(
          (handle) => {
            if (generation !== this.#generation) {
              api.erase(handle).catch(ignore);
              return;
            }
            const previous = this.#handle;
            this.#handle = handle;
            this.#store?.update({ handle, offset: this.#offset });
            if (previous !== null && previous !== handle) api.erase(previous).catch(ignore);
            this.#setStatus({ ...this.#status, source: "manual", persistent: true, saving: false });
            this.#aligned("manual", true);
          },
          () => {
            if (generation === this.#generation) this.#notPersistent();
          },
        );
      },
      () => {
        // no anchor: the frame stays fixed in the reference space
        if (generation === this.#generation) this.#notPersistent();
      },
    );
  }

  /** The placed frame holds for this session only: forget the stored one and report it. */
  #notPersistent(): void {
    const previous = this.#handle;
    this.#handle = null;
    if (previous !== null) this.#api?.erase(previous).catch(ignore);
    this.#store?.update({ handle: null, offset: ZERO_OFFSET });
    this.#setStatus({ ...this.#status, source: "manual", persistent: false, saving: false });
    this.#aligned("manual", true);
  }

  #storeOffset(): void {
    if (this.#handle !== null) this.#store?.update({ offset: this.#offset });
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
