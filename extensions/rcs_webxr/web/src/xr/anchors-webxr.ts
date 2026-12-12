// The anchor adapter (anchors.ts) on the WebXR Device API of one session. Feature detection: anchors need
// the granted `anchors` feature (`XRSession.enabledFeatures`, or `XRFrame.createAnchor` where the browser
// does not report enabled features); persistence needs `XRSession.restorePersistentAnchor`, and each anchor's
// `requestPersistentHandle` is checked when it is called (the `XRAnchor` interface object is not always
// exposed, e.g. by the emulator).

import type { ThreeTransform } from "./frame-maths";
import type { AnchorApi, AnchorHandle } from "./anchors";

export interface XrGlobals {
  readonly XRRigidTransform?: new (position: DOMPointInit, orientation: DOMPointInit) => object;
  readonly XRFrame?: { readonly prototype: object };
}

function hasMethod(obj: object | undefined, name: string): boolean {
  return obj !== undefined && typeof (obj as Record<string, unknown>)[name] === "function";
}

class WebxrAnchor implements AnchorHandle {
  readonly #anchor: XRAnchor;

  constructor(anchor: XRAnchor) {
    this.#anchor = anchor;
  }

  pose(frame: object, referenceSpace: object): ThreeTransform | null {
    try {
      // the spec returns null for a space that cannot be located; the typings say undefined
      const pose = (frame as XRFrame).getPose(this.#anchor.anchorSpace, referenceSpace as XRSpace) as XRPose | null | undefined;
      if (pose === undefined || pose === null) return null;
      const { position: p, orientation: q } = pose.transform;
      return { position: [p.x, p.y, p.z], quaternion: [q.x, q.y, q.z, q.w] };
    } catch {
      // a deleted anchor or a frame outside its callback: not tracked
      return null;
    }
  }

  async persist(): Promise<string> {
    const request = this.#anchor.requestPersistentHandle;
    if (request === undefined) throw new Error("persistent anchors are not supported");
    return request.call(this.#anchor);
  }

  delete(): void {
    this.#anchor.delete();
  }
}

/** The anchor adapter of `session`. `globals` is the window (injectable for tests). */
export function webxrAnchorApi(session: XRSession, globals: XrGlobals = globalThis as XrGlobals): AnchorApi {
  const enabled = session.enabledFeatures;
  const anchors =
    globals.XRRigidTransform !== undefined &&
    (enabled !== undefined ? enabled.includes("anchors") : hasMethod(globals.XRFrame?.prototype, "createAnchor"));
  const persistence = anchors && typeof session.restorePersistentAnchor === "function";
  return {
    anchors,
    persistence,
    async create(frame, referenceSpace, pose) {
      const f = frame as XRFrame;
      const Rigid = globals.XRRigidTransform;
      if (!anchors || Rigid === undefined || f.createAnchor === undefined) throw new Error("anchors are not available");
      const [x, y, z] = pose.position;
      const [qx, qy, qz, qw] = pose.quaternion;
      const transform = new Rigid({ x, y, z }, { x: qx, y: qy, z: qz, w: qw }) as XRRigidTransform;
      const anchor = await f.createAnchor(transform, referenceSpace as XRSpace);
      return new WebxrAnchor(anchor);
    },
    async restore(handle) {
      if (!persistence || session.restorePersistentAnchor === undefined) throw new Error("persistent anchors are not available");
      return new WebxrAnchor(await session.restorePersistentAnchor(handle));
    },
    async erase(handle) {
      if (session.deletePersistentAnchor === undefined) throw new Error("persistent anchors are not available");
      await session.deletePersistentAnchor(handle);
    },
  };
}
