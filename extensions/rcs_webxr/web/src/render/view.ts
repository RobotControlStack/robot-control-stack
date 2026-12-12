// three.js rendering: a transparent renderer (so passthrough shows behind it in immersive-ar), a desktop
// camera, and the robot-frame node with its coordinate-axis marker. Thin: the maths is in xr/frame-maths.ts.

import * as THREE from "three";

import type { Pose7 } from "../protocol/conventions";
import { robotFrameTransform } from "../xr/frame-maths";

/** Length of each marker axis, m. */
const AXIS_LENGTH = 0.15;
const AXIS_THICKNESS = 0.008;

/**
 * Axis marker in RCS axes: red x (forward), green y (left), blue z (up). It is a child of the robot-frame
 * node, whose transform converts RCS axes to WebXR axes.
 */
function createAxisMarker(): THREE.Group {
  const group = new THREE.Group();
  group.name = "robot-frame-marker";
  const axes: [THREE.Vector3, number][] = [
    [new THREE.Vector3(1, 0, 0), 0xff2020],
    [new THREE.Vector3(0, 1, 0), 0x20d020],
    [new THREE.Vector3(0, 0, 1), 0x2060ff],
  ];
  for (const [dir, color] of axes) {
    const size = dir.clone().multiplyScalar(AXIS_LENGTH - AXIS_THICKNESS);
    const geometry = new THREE.BoxGeometry(
      Math.max(size.x, AXIS_THICKNESS),
      Math.max(size.y, AXIS_THICKNESS),
      Math.max(size.z, AXIS_THICKNESS),
    );
    const mesh = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({ color }));
    mesh.position.copy(dir.clone().multiplyScalar(AXIS_LENGTH / 2));
    group.add(mesh);
  }
  const origin = new THREE.Mesh(
    new THREE.SphereGeometry(AXIS_THICKNESS * 1.5, 12, 8),
    new THREE.MeshBasicMaterial({ color: 0xffffff }),
  );
  group.add(origin);
  return group;
}

export class View {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  /** node at the robot frame; its children are in RCS axes */
  readonly robotRoot = new THREE.Group();
  readonly #container: HTMLElement;
  #renderRequested = false;
  /** called right before every render, e.g. to apply the newest body poses */
  beforeRender: (() => void) | null = null;

  constructor(container: HTMLElement) {
    this.#container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    // fully transparent clear: in immersive-ar the passthrough shows through
    this.renderer.setClearColor(0x000000, 0);
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.xr.enabled = true;
    this.renderer.xr.setReferenceSpaceType("local-floor");
    container.append(this.renderer.domElement);

    this.camera = new THREE.PerspectiveCamera(50, 1, 0.01, 100);
    this.camera.position.set(0.6, 0.5, 0.6);
    this.camera.lookAt(0, 0, 0);

    this.robotRoot.name = "robot-frame";
    this.robotRoot.add(createAxisMarker());
    this.scene.add(this.robotRoot);
    // no lights here: the marker is unlit, and the MuJoCo scene brings its own lights

    new ResizeObserver(() => {
      this.resize();
    }).observe(container);
    this.resize();
  }

  /** Places the robot-frame node at `frameRcs` (pose in the reference space, RCS axes). */
  setRobotFrame(frameRcs: Pose7): void {
    const t = robotFrameTransform(frameRcs);
    this.robotRoot.position.set(...t.position);
    this.robotRoot.quaternion.set(...t.quaternion);
  }

  resize(): void {
    if (this.renderer.xr.isPresenting) return;
    const width = Math.max(1, this.#container.clientWidth);
    const height = Math.max(1, this.#container.clientHeight);
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.render();
  }

  render(): void {
    this.beforeRender?.();
    this.renderer.render(this.scene, this.camera);
  }

  /** Renders once on the next animation frame (outside XR; in XR every frame is rendered anyway). */
  requestRender(): void {
    if (this.#renderRequested || this.renderer.xr.isPresenting) return;
    this.#renderRequested = true;
    requestAnimationFrame(() => {
      this.#renderRequested = false;
      if (!this.renderer.xr.isPresenting) this.render();
    });
  }
}
