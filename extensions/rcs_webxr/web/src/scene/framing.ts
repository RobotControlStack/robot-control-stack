// Where the desktop viewer's camera starts for a scene: MuJoCo's default free camera (simulate / viewer),
// looking at `mjModel.stat.center` from `1.5 * extent` away, azimuth 90 degrees, elevation -45 degrees. All
// in RCS world coordinates; the view converts them with the robot-frame node.

import type { Vec3 } from "../protocol/conventions";

export interface CameraFrame {
  /** camera position, RCS world frame, m */
  readonly eye: Vec3;
  /** point the camera looks at (orbit centre), RCS world frame, m */
  readonly target: Vec3;
  /** clip planes, m */
  readonly near: number;
  readonly far: number;
}

export const DEFAULT_AZIMUTH_DEG = 90;
export const DEFAULT_ELEVATION_DEG = -45;
export const DISTANCE_PER_EXTENT = 1.5;

/** MuJoCo's camera forward vector for azimuth and elevation (degrees). */
export function forwardVector(azimuthDeg: number, elevationDeg: number): Vec3 {
  const az = (azimuthDeg * Math.PI) / 180;
  const el = (elevationDeg * Math.PI) / 180;
  return [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
}

/** The initial camera for a model with `center` and `extent` (mjModel.stat). */
export function frameScene(
  center: readonly [number, number, number],
  extent: number,
  azimuthDeg = DEFAULT_AZIMUTH_DEG,
  elevationDeg = DEFAULT_ELEVATION_DEG,
): CameraFrame {
  const size = Number.isFinite(extent) && extent > 0 ? extent : 1;
  const distance = DISTANCE_PER_EXTENT * size;
  const f = forwardVector(azimuthDeg, elevationDeg);
  return {
    eye: [center[0] - distance * f[0], center[1] - distance * f[1], center[2] - distance * f[2]],
    target: [center[0], center[1], center[2]],
    near: Math.max(0.001, size / 1000),
    far: Math.max(100, 50 * size),
  };
}
