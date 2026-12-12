// Texture coordinates of camera-window pictures (SPEC "Rendering", "Stereo comfort"). Pure.
//
// A stereo window's track carries the left and the right image side by side (left image in the left half).
// The window is drawn as two coincident quads: the left one on three.js layer 1, which only the left-eye
// camera of the XR session draws, the right one on layer 2 (right eye). Each quad's texture coordinates
// select its half of the picture. The desktop viewer (and a mono XR view) draws layer 1 as well and so shows
// the left image.
//
// Texture coordinates are those of three.js: u from the left edge, v from the bottom edge (the video texture
// is flipped on upload, so v = 1 is the top row of the picture).

/** Which image a quad shows: the whole picture of a mono window, or one eye of a stereo window. */
export type PictureEye = "mono" | "left" | "right";

/** three.js layers of the eye quads (WebXRManager enables layer 1 for the left eye, 2 for the right). */
export const EYE_LAYER = { left: 1, right: 2 } as const;

/** A rectangle of texture coordinates. */
export interface UvRect {
  readonly u0: number;
  readonly u1: number;
  readonly v0: number;
  readonly v1: number;
}

/** The part of the texture a quad shows. */
export function pictureUv(eye: PictureEye): UvRect {
  switch (eye) {
    case "mono":
      return { u0: 0, u1: 1, v0: 0, v1: 1 };
    case "left":
      return { u0: 0, u1: 0.5, v0: 0, v1: 1 };
    case "right":
      return { u0: 0.5, u1: 1, v0: 0, v1: 1 };
  }
}

/**
 * Writes `rect` into the uv attribute array of a `PlaneGeometry(w, h, 1, 1)`, whose vertices are top left,
 * top right, bottom left, bottom right. Returns whether a value changed (so the attribute needs an upload).
 */
export function writePlaneUvs(uv: { length: number; [index: number]: number }, rect: UvRect): boolean {
  const values = [rect.u0, rect.v1, rect.u1, rect.v1, rect.u0, rect.v0, rect.u1, rect.v0];
  if (uv.length !== values.length) throw new RangeError(`a plane has 4 uv pairs, got ${String(uv.length / 2)}`);
  let changed = false;
  for (let i = 0; i < values.length; i++) {
    const v = values[i] as number;
    if (uv[i] !== v) {
      uv[i] = v;
      changed = true;
    }
  }
  return changed;
}
