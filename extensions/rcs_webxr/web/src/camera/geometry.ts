// Where camera windows are (SPEC "Camera windows and stereo", protocol/README.md WindowPlacement). Pure.
//
// A window's placement is a pose in the aligned robot frame (RCS axes) and the width of its picture in metres.
// With the identity orientation the picture lies in the frame's y-z plane and faces -x: image right is -y,
// image up is +z, so an operator standing at -x and looking along +x sees it upright. The window is drawn as
// a child of the robot-frame node, so it is fixed in the room and moves with the frame when it is re-aligned.
//
// three.js planes lie in their local x-y plane and face +z. The fixed rotation `PLANE_BASIS` maps plane axes
// onto placement axes (plane x -> -y, plane y -> +z, plane z -> -x); it is the WebXR-to-RCS basis change.

import { WEBXR_TO_RCS, quatConjugate, quatFromMatrix, quatMultiply, quatNormalize, quatRotate } from "../protocol/conventions";
import type { Pose7, Quat, Vec3 } from "../protocol/conventions";
import { robotFrameTransform } from "../xr/frame-maths";
import type { ThreeTransform } from "../xr/frame-maths";
import type { Placement } from "../xr/placement";

/** Rotation from a three.js plane's axes to placement axes (RCS). */
export const PLANE_BASIS: Quat = quatFromMatrix(WEBXR_TO_RCS);

/** A window's pose in the robot frame (RCS axes): the centre of its picture and its orientation. */
export interface WindowPose {
  readonly pos: Vec3;
  readonly rot: Quat;
}

/** The frame around the picture, as a fraction of the picture width. */
export const BORDER = 0.015;
/** Height of the title bar above the picture, as a fraction of the picture width. */
export const TITLE_HEIGHT = 0.09;

/**
 * Height of a window's picture for a picture `width` m wide, from the image size of one eye (a stereo window
 * shows one eye's picture at a time).
 */
export function pictureHeight(width: number, imageWidth: number, imageHeight: number): number {
  return (width * imageHeight) / imageWidth;
}

/**
 * The outline of a whole window (picture, border and title bar) in units of the picture width, relative to
 * the picture centre: x to the right, y up.
 */
export interface WindowBounds {
  readonly left: number;
  readonly right: number;
  readonly bottom: number;
  readonly top: number;
}

/** The outline of a window whose picture has `aspect` = height / width. */
export function windowBounds(aspect: number): WindowBounds {
  return {
    left: -0.5 - BORDER,
    right: 0.5 + BORDER,
    bottom: -aspect / 2 - BORDER,
    top: aspect / 2 + BORDER + TITLE_HEIGHT,
  };
}

/** The three.js transform of a window's node under the robot-frame node (whose children use RCS axes). */
export function windowLocalTransform(pose: WindowPose): ThreeTransform {
  return { position: pose.pos, quaternion: quatNormalize(quatMultiply(pose.rot, PLANE_BASIS)) };
}

function compose(a: ThreeTransform, b: ThreeTransform): Placement {
  const p = quatRotate(a.quaternion, b.position);
  return {
    position: [a.position[0] + p[0], a.position[1] + p[1], a.position[2] + p[2]],
    quaternion: quatNormalize(quatMultiply(a.quaternion, b.quaternion)),
  };
}

/**
 * Where a window is in the XR reference space (WebXR axes) for the robot frame `frameRcs`: its picture
 * centre and an orientation whose +z is the picture's front normal (as `Placement` of the UI panels).
 */
export function windowWorld(frameRcs: Pose7, pose: WindowPose): Placement {
  return compose(robotFrameTransform(frameRcs), windowLocalTransform(pose));
}

/** The inverse of `windowWorld`: the robot-frame pose of a window placed at `world`. */
export function windowFromWorld(frameRcs: Pose7, world: Placement): WindowPose {
  const root = robotFrameTransform(frameRcs);
  const inv = quatConjugate(root.quaternion);
  const d: Vec3 = [
    world.position[0] - root.position[0],
    world.position[1] - root.position[1],
    world.position[2] - root.position[2],
  ];
  const pos = quatRotate(inv, d);
  const rot = quatNormalize(quatMultiply(quatMultiply(inv, world.quaternion), quatConjugate(PLANE_BASIS)));
  return { pos, rot };
}

// ---------------------------------------------------------------------------------------------------------
// default layout
// ---------------------------------------------------------------------------------------------------------

/** The browser's default row (used when the server's placements collide): as seen from an operator at -x. */
export const DEFAULT_ROW = {
  /** m in front of the robot base */
  x: 0.9,
  /** m above the robot base */
  z: 0.9,
  /** picture widths, m */
  monoWidth: 0.4,
  stereoWidth: 0.5,
  /** m between windows */
  gap: 0.05,
} as const;

export interface DefaultPlacement extends WindowPose {
  /** picture width, m */
  readonly width: number;
}

/**
 * A row of windows above and in front of the robot, centred on its x axis, the first window on the operator's
 * left (+y), every picture facing the operator at -x.
 */
export function defaultRow(windows: readonly { readonly stereo: boolean }[]): DefaultPlacement[] {
  const widths = windows.map((w) => (w.stereo ? DEFAULT_ROW.stereoWidth : DEFAULT_ROW.monoWidth));
  const total = widths.reduce((a, b) => a + b, 0) + DEFAULT_ROW.gap * Math.max(0, widths.length - 1);
  let left = total / 2;
  return widths.map((width) => {
    const centre = left - width / 2;
    left -= width + DEFAULT_ROW.gap;
    return { pos: [DEFAULT_ROW.x, centre, DEFAULT_ROW.z], rot: [0, 0, 0, 1], width };
  });
}

/** Whether two positions are within 1 mm of each other. */
export function samePosition(a: Vec3, b: Vec3): boolean {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < 1e-3;
}
