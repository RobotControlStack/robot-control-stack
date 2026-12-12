// three.js objects of the in-headset UI: one textured plane per panel, a ray and a cursor per controller,
// the status line and the recording dot. Thin: it copies what src/xr/xr-ui.ts and src/app/feedback.ts
// computed into the scene graph once per XR frame.

import * as THREE from "three";

import { RECORDING_DOT, STATUS_LINE_PANEL } from "../app/feedback";
import type { Feedback } from "../app/feedback";
import type { HandName } from "../xr/gamepad";
import type { XrUi } from "../xr/xr-ui";
import { PanelMesh } from "./panel-canvas";

const RAY_COLOR = 0x4aa3ff;

class RayObject {
  readonly line: THREE.Line;
  readonly cursor: THREE.Mesh;

  constructor(hand: HandName) {
    const geometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, -1)]);
    const material = new THREE.LineBasicMaterial({ color: RAY_COLOR, transparent: true, opacity: 0.8, depthTest: false });
    this.line = new THREE.Line(geometry, material);
    this.line.name = `ui-ray-${hand}`;
    this.line.renderOrder = 11;
    this.line.visible = false;
    this.cursor = new THREE.Mesh(
      new THREE.SphereGeometry(0.008, 12, 8),
      new THREE.MeshBasicMaterial({ color: 0xffffff, depthTest: false }),
    );
    this.cursor.name = `ui-cursor-${hand}`;
    this.cursor.renderOrder = 12;
    this.cursor.visible = false;
  }
}

const AXIS = new THREE.Vector3(0, 0, -1);

export class XrUiView {
  readonly group = new THREE.Group();
  readonly #ui: XrUi;
  readonly #panels = new Map<string, PanelMesh>();
  readonly #rays: Record<HandName, RayObject> = { left: new RayObject("left"), right: new RayObject("right") };

  constructor(ui: XrUi, metersPerPixel: (id: string) => number) {
    this.#ui = ui;
    this.group.name = "xr-ui";
    for (const id of ui.panelIds) {
      const mesh = new PanelMesh(`panel-${id}`, metersPerPixel(id));
      this.#panels.set(id, mesh);
      this.group.add(mesh.mesh);
    }
    for (const r of Object.values(this.#rays)) this.group.add(r.line, r.cursor);
  }

  /** Copies the UI state into the scene graph; call once per XR frame after `XrUi.update`. */
  sync(): void {
    for (const [id, mesh] of this.#panels) {
      const view = this.#ui.panel(id);
      mesh.mesh.visible = view.visible;
      if (!view.visible || view.placement === null) continue;
      mesh.update(view.layout, view);
      mesh.mesh.position.set(...view.placement.position);
      mesh.mesh.quaternion.set(...view.placement.quaternion);
    }
    for (const hand of ["left", "right"] as const) {
      const r = this.#ui.ray(hand);
      const obj = this.#rays[hand];
      obj.line.visible = r.visible;
      if (r.visible) {
        obj.line.position.set(...r.origin);
        obj.line.quaternion.setFromUnitVectors(AXIS, new THREE.Vector3(...r.direction));
        obj.line.scale.set(1, 1, r.length);
      }
      const cursor = this.#ui.cursor(hand);
      obj.cursor.visible = cursor !== null;
      if (cursor !== null) obj.cursor.position.set(...cursor);
    }
  }

  /** Hides everything (outside XR). */
  hide(): void {
    for (const mesh of this.#panels.values()) mesh.mesh.visible = false;
    for (const r of Object.values(this.#rays)) {
      r.line.visible = false;
      r.cursor.visible = false;
    }
  }

  /** Canvas redraws per panel (diagnostics). */
  draws(id: string): number {
    return this.#panels.get(id)?.draws ?? 0;
  }
}

/** The status line above the left controller and the head-locked recording dot. */
export class FeedbackView {
  readonly group = new THREE.Group();
  readonly statusMesh: PanelMesh;
  readonly dot: THREE.Mesh;

  constructor() {
    this.group.name = "feedback";
    this.statusMesh = new PanelMesh("status-line", STATUS_LINE_PANEL.metersPerPixel);
    this.dot = new THREE.Mesh(
      new THREE.SphereGeometry(RECORDING_DOT.radius, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xff2020, depthTest: false }),
    );
    this.dot.name = "recording-dot";
    this.dot.renderOrder = 13;
    this.dot.visible = false;
    this.group.add(this.statusMesh.mesh, this.dot);
  }

  /** Copies the feedback state into the scene graph; once per XR frame. */
  sync(feedback: Feedback): void {
    const status = feedback.statusPlacement;
    this.statusMesh.mesh.visible = status !== null;
    if (status !== null) {
      this.statusMesh.update(feedback.layout, NO_POINTER);
      this.statusMesh.mesh.position.set(...status.position);
      this.statusMesh.mesh.quaternion.set(...status.quaternion);
    }
    const dot = feedback.dotPlacement;
    this.dot.visible = dot !== null;
    if (dot !== null) this.dot.position.set(...dot.position);
  }

  hide(): void {
    this.statusMesh.mesh.visible = false;
    this.dot.visible = false;
  }
}

const NO_POINTER = { hover: new Set<string>(), pressed: new Set<string>() };
