// Robot-frame alignment as the end-to-end tests drive it: the frame through the `?debug=1` hook, pose
// comparisons in RCS axes, putting a controller's grip at a given pose, and grabbing and placing the marker.

import { Matrix4, Quaternion, Vector3 } from "three";
import type { Page } from "@playwright/test";

import type { Alignment } from "../../../src/protocol/codec";
import { clickButton, expect, settledInput } from "./fixtures";
import type { MockConnection } from "./mock-server";
import type { Hand, Q4, Quest, V3 } from "./quest";

const TOLERANCE = 1e-4;

export interface FrameInfo {
  pose: number[];
  status: { source: string; persistent: boolean; warning: string | null };
  marker: string;
}

export async function frameInfo(page: Page): Promise<FrameInfo> {
  return page.evaluate(() => (window as unknown as { rcsWebxr: { ui: { frame(): FrameInfo } } }).rcsWebxr.ui.frame());
}

export function expectVec(actual: readonly number[], expected: readonly number[], tolerance = TOLERANCE): void {
  expect(actual).toHaveLength(expected.length);
  actual.forEach((v, i) => {
    expect(Math.abs(v - (expected[i] as number)), `component ${String(i)}: ${String(v)} vs ${String(expected[i])}`).toBeLessThan(
      tolerance,
    );
  });
}

/** Compares poses [x, y, z, qx, qy, qz, qw]; q and -q are the same rotation. */
export function expectPose(actual: readonly number[], expected: readonly number[], tolerance = TOLERANCE): void {
  const dot = actual.slice(3).reduce((s, v, i) => s + v * (expected[3 + i] as number), 0);
  expectVec(actual, dot < 0 ? [...expected.slice(0, 3), ...expected.slice(3).map((v) => -v)] : expected, tolerance);
}

/** A pose matrix (WebXR axes) as an RCS-axes 7-tuple: x = -z, y = -x, z = y for positions and quaternion vectors. */
export function rcsPose(m: Matrix4): number[] {
  const p = new Vector3();
  const q = new Quaternion();
  m.decompose(p, q, new Vector3());
  return [-p.z, -p.x, p.y, -q.z, -q.x, q.y, q.w];
}

export function matrix(position: V3, quaternion: Q4 = [0, 0, 0, 1]): Matrix4 {
  return new Matrix4().compose(new Vector3(...position), new Quaternion(...quaternion), new Vector3(1, 1, 1));
}

export function yawQuat(deg: number): Q4 {
  const a = (deg * Math.PI) / 180;
  return [0, Math.sin(a / 2), 0, Math.cos(a / 2)];
}

/** Puts the controller so that its grip pose is `grip` (WebXR axes). */
export async function setGrip(quest: Quest, hand: Hand, grip: Matrix4): Promise<void> {
  const offset = new Matrix4().fromArray(await quest.gripOffset(hand));
  const controller = grip.clone().multiply(offset.invert());
  const p = new Vector3();
  const q = new Quaternion();
  controller.decompose(p, q, new Vector3());
  await quest.setControllerPose(hand, [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]);
}

/** Opens the menu with the menu button and turns "Align by hand" on (through the HTML copy of the menu). */
export async function startAligning(page: Page, quest: Quest, conn: MockConnection): Promise<void> {
  await quest.setButton("left", 7, 1);
  await conn.waitForSession("menu_opened");
  await quest.setButton("left", 7, 0);
  await clickButton(page, "menu.align-by-hand");
  await expect(page.getByTestId("menu.align-by-hand")).toHaveAttribute("aria-pressed", "true");
}

/** Grabs the marker with the right controller's grip at `from`, moves the grip to `to`, releases. */
export async function grabAndPlace(page: Page, quest: Quest, conn: MockConnection, from: Matrix4, to: Matrix4): Promise<Alignment> {
  await setGrip(quest, "right", from);
  await settledInput(conn);
  expect((await frameInfo(page)).marker).toBe("hover");
  await quest.setButton("right", 0, 1);
  await settledInput(conn);
  expect((await frameInfo(page)).marker).toBe("held");
  await setGrip(quest, "right", to);
  await settledInput(conn);
  const count = conn.of("alignment").length;
  await quest.setButton("right", 0, 0);
  await expect.poll(() => conn.of("alignment").length).toBe(count + 1);
  return conn.of("alignment")[count] as Alignment;
}

export async function closeMenu(quest: Quest, conn: MockConnection): Promise<void> {
  const closed = conn.nextSession("menu_closed");
  await quest.setButton("left", 7, 1);
  await closed;
  await quest.setButton("left", 7, 0);
}

export function alignmentPose(a: Alignment): number[] {
  return [...a.alignment.robot_pose.pos, ...a.alignment.robot_pose.rot];
}

