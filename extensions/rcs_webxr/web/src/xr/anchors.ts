// WebXR anchors behind a small adapter, so the robot frame's anchor logic is unit tested with fakes
// (tests/unit/xr/anchors-fake.ts) and the browser API is touched in one place.
//
// - `XRFrame.createAnchor(pose, space)`: an anchor that stays at the same real-world place, also when the
//   reference space is reset (WebXR Anchors module; Meta documents it for the Quest browser).
// - `XRAnchor.requestPersistentHandle()`, `XRSession.restorePersistentAnchor(uuid)`,
//   `XRSession.deletePersistentAnchor(uuid)`: persistent anchors across sessions (Quest browser; not in
//   private windows; lost when the site's data is cleared; at most 8 per site).
//
// Frames and spaces are passed through as opaque objects.

import type { ThreeTransform } from "./frame-maths";

/** One anchor. */
export interface AnchorHandle {
  /** The anchor's pose in `referenceSpace` (WebXR axes) in this frame; null while it is not tracked. */
  pose(frame: object, referenceSpace: object): ThreeTransform | null;
  /** A persistent handle (UUID) for the anchor; rejects where persistence is not possible. */
  persist(): Promise<string>;
  /** Stops tracking the anchor (a persistent handle stays valid). */
  delete(): void;
}

/** The anchor API of one XR session. */
export interface AnchorApi {
  /** the session has the `anchors` feature */
  readonly anchors: boolean;
  /** persistent handles can be requested and restored */
  readonly persistence: boolean;
  /** Creates an anchor at `pose` (WebXR axes) in `referenceSpace`; only inside a frame callback. */
  create(frame: object, referenceSpace: object, pose: ThreeTransform): Promise<AnchorHandle>;
  /** Restores a persistent anchor of an earlier session. */
  restore(handle: string): Promise<AnchorHandle>;
  /** Deletes a persistent anchor. */
  erase(handle: string): Promise<void>;
}
