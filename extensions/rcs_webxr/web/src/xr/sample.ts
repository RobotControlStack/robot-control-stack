// Reads what the app needs from one XRFrame: the controllers' input sources and grip poses and the viewer
// pose, all relative to the reference space. Structural types, so tests pass plain objects.

import type { PoseLike } from "./frame-maths";
import { selectControllers } from "./gamepad";
import type { HandName, InputSourceLike } from "./gamepad";

export interface XrInputSourceLike extends InputSourceLike {
  readonly gripSpace?: object | null | undefined;
  readonly targetRaySpace?: object | null | undefined;
}

export interface XrFrameLike {
  readonly session: { readonly inputSources: Iterable<XrInputSourceLike> };
  getPose(space: object, baseSpace: object): PoseLike | null | undefined;
  getViewerPose(referenceSpace: object): PoseLike | null | undefined;
}

export interface HandSample {
  /** the controller's input source; null if there is none for this hand */
  readonly source: XrInputSourceLike | null;
  /** grip pose relative to the reference space; null if the source, its grip space or the pose is missing */
  readonly grip: PoseLike | null;
  /** target-ray (pointing) pose relative to the reference space; null if missing */
  readonly ray: PoseLike | null;
}

export interface FrameSample {
  /** XRFrame time passed to the frame callback, ms on the performance.now() clock */
  readonly time: number;
  /** all input sources of the session (for the gamepads) */
  readonly sources: readonly XrInputSourceLike[];
  readonly left: HandSample;
  readonly right: HandSample;
  /** viewer pose relative to the reference space; null if not available */
  readonly viewer: PoseLike | null;
}

function safePose(read: () => PoseLike | null | undefined): PoseLike | null {
  try {
    return read() ?? null;
  } catch {
    // getPose throws for spaces of a source that went away mid-frame; that is "no pose"
    return null;
  }
}

function spacePose(frame: XrFrameLike, referenceSpace: object, space: object | null | undefined): PoseLike | null {
  if (space === null || space === undefined) return null;
  return safePose(() => frame.getPose(space, referenceSpace));
}

function hand(frame: XrFrameLike, referenceSpace: object, source: XrInputSourceLike | null): HandSample {
  if (source === null) return { source, grip: null, ray: null };
  return {
    source,
    grip: spacePose(frame, referenceSpace, source.gripSpace),
    ray: spacePose(frame, referenceSpace, source.targetRaySpace),
  };
}

/** Samples one XR frame. */
export function sampleFrame(frame: XrFrameLike, referenceSpace: object, time: number): FrameSample {
  const sources = Array.from(frame.session.inputSources);
  const controllers: Record<HandName, XrInputSourceLike | null> = selectControllers(sources);
  return {
    time,
    sources,
    left: hand(frame, referenceSpace, controllers.left),
    right: hand(frame, referenceSpace, controllers.right),
    viewer: safePose(() => frame.getViewerPose(referenceSpace)),
  };
}
