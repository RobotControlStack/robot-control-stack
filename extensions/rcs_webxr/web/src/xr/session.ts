// WebXR glue: requests the immersive-ar session through three.js's WebXRManager and reports its lifecycle,
// visibility, reference-space resets and frames. No decisions are made here.

import type { WebGLRenderer } from "three";

export interface XrSessionHooks {
  /** the session started and its reference space is ready */
  readonly onEntered: (session: XRSession, referenceSpace: XRReferenceSpace) => void;
  readonly onExited: () => void;
  readonly onVisibility: (state: XRVisibilityState) => void;
  /** the reference space fired `reset` */
  readonly onReset: () => void;
  /** one XR frame; `time` is the XRFrame time (ms, performance.now() clock) */
  readonly onFrame: (time: number, frame: XRFrame, referenceSpace: XRReferenceSpace) => void;
}

export const SESSION_INIT: XRSessionInit = {
  requiredFeatures: ["local-floor"],
  optionalFeatures: ["anchors"],
};

export class XrSessionManager {
  readonly #renderer: WebGLRenderer;
  readonly #hooks: XrSessionHooks;
  #session: XRSession | null = null;

  constructor(renderer: WebGLRenderer, hooks: XrSessionHooks) {
    this.#renderer = renderer;
    this.#hooks = hooks;
  }

  get active(): boolean {
    return this.#session !== null;
  }

  async enter(): Promise<void> {
    const xr = navigator.xr;
    if (this.#session !== null || xr === undefined) return;
    const session = await xr.requestSession("immersive-ar", SESSION_INIT);
    this.#session = session;
    session.addEventListener("end", () => {
      this.#renderer.setAnimationLoop(null);
      this.#session = null;
      this.#hooks.onExited();
    });
    session.addEventListener("visibilitychange", () => {
      this.#hooks.onVisibility(session.visibilityState);
    });
    try {
      await this.#renderer.xr.setSession(session);
    } catch (err) {
      await session.end().catch(() => undefined);
      throw err;
    }
    const referenceSpace = this.#renderer.xr.getReferenceSpace();
    /* c8 ignore next 4 */
    if (referenceSpace === null) {
      await session.end();
      throw new Error("no reference space after setSession");
    }
    referenceSpace.addEventListener("reset", () => {
      this.#hooks.onReset();
    });
    this.#hooks.onEntered(session, referenceSpace);
    this.#renderer.setAnimationLoop((time, frame) => {
      // three.js types `frame` as always present, but around the end of a session the loop runs once more
      // on the window's requestAnimationFrame without an XRFrame
      const xrFrame = frame as XRFrame | undefined;
      if (xrFrame !== undefined) this.#hooks.onFrame(time, xrFrame, referenceSpace);
    });
  }

  async exit(): Promise<void> {
    await this.#session?.end();
  }
}
