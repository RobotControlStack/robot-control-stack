// Texture coordinates of camera-window pictures (SPEC "Rendering", "Stereo comfort"). Pure.
//
// A stereo window's track carries the left and the right image side by side (left image in the left half).
// The window is drawn as two coincident quads: the left one on three.js layer 1, which only the left-eye
// camera of the XR session draws, the right one on layer 2 (right eye). Each quad's texture coordinates
// select its half of the picture. The desktop viewer (and a mono XR view) draws layer 1 as well and so shows
// the left image.
//
// Convergence (per stereo window): a horizontal disparity offset that moves the perceived depth of the
// picture relative to the window surface. The value `c` is an integer in tenths of a percent of one eye's
// image width, within +-MAX (10 %), default 0. The two images are shifted in opposite directions by half the
// disparity D = |c| / 1000 each: positive values move the left image's content left and the right image's
// content right (more uncrossed disparity: the picture recedes behind the window), negative values the other
// way (it comes forward). To shift without showing stretched edges, each eye shows a crop of its image that is
// D narrower: [D, 1] or [0, 1 - D] of the image width, and, so the picture keeps its aspect ratio, the middle
// 1 - D of its height. Mono windows ignore convergence. The desktop viewer shows the left eye's crop.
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

/** Convergence range and stepper steps, in tenths of a percent of the image width. */
export const CONVERGENCE = {
  max: 100,
  steps: [-10, -1, 1, 10],
  default: 0,
} as const;

/** A convergence value clamped to the range and rounded to a whole step. */
export function clampConvergence(value: number): number {
  if (!Number.isFinite(value)) return CONVERGENCE.default;
  return Math.max(-CONVERGENCE.max, Math.min(CONVERGENCE.max, Math.round(value))) + 0;
}

/** Readout of a convergence value, e.g. "+1.5 %", "0 %", "-0.3 %". */
export function convergenceText(value: number): string {
  if (value === 0) return "0 %";
  return `${value > 0 ? "+" : "-"}${(Math.abs(value) / 10).toFixed(1)} %`;
}

/**
 * The crop of one eye's image (u from its left edge, v from its bottom edge, 0..1) for a convergence value;
 * the whole image for 0.
 */
export function eyeCrop(eye: "left" | "right", convergence: number): UvRect {
  const c = clampConvergence(convergence);
  const d = Math.abs(c) / 1000;
  // positive: the left eye sees the right part of its image (content moves left), the right eye the left part
  const takeRight = (eye === "left") === c > 0;
  const u0 = c === 0 ? 0 : takeRight ? d : 0;
  return { u0, u1: u0 + 1 - d, v0: d / 2, v1: 1 - d / 2 };
}

/** The part of the texture a quad shows, for a stereo window's `convergence`. */
export function pictureUv(eye: PictureEye, convergence = 0): UvRect {
  if (eye === "mono") return { u0: 0, u1: 1, v0: 0, v1: 1 };
  const crop = eyeCrop(eye, convergence);
  const base = eye === "left" ? 0 : 0.5;
  return { u0: base + crop.u0 / 2, u1: base + crop.u1 / 2, v0: crop.v0, v1: crop.v1 };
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
    // compared as float32, the precision of the attribute
    const v = Math.fround(values[i] as number);
    if (Math.fround(uv[i] ?? NaN) !== v) {
      uv[i] = v;
      changed = true;
    }
  }
  return changed;
}
