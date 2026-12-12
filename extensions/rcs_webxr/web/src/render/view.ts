// three.js rendering: a transparent renderer (so passthrough shows behind it in immersive-ar), the desktop
// viewer's orbit camera, and the robot-frame node with its coordinate-axis marker, under which the MuJoCo
// scene hangs in RCS axes. Thin: the maths is in xr/frame-maths.ts and scene/framing.ts.
//
// Outside XR it renders on demand (camera moved, state frame, scene change, resize), not in a loop: the
// scene only changes when something arrives. In XR the session's frame loop renders every frame.

import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

import type { Pose7 } from "../protocol/conventions";
import type { MarkerState } from "../xr/grab";
import { frameScene } from "../scene/framing";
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
  origin.name = "robot-frame-marker-origin";
  group.add(origin);
  return group;
}

/** Marker look per grab state: scale and origin colour. */
const MARKER_LOOK: Readonly<Record<MarkerState, { scale: number; color: number }>> = {
  idle: { scale: 1, color: 0xffffff },
  hover: { scale: 1.3, color: 0xffd040 },
  held: { scale: 1.3, color: 0x4aa3ff },
};

export class View {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  /** node at the robot frame; its children are in RCS axes */
  readonly robotRoot = new THREE.Group();
  /** orbit controls of the desktop viewer (disabled in XR) */
  readonly controls: OrbitControls;
  /** the stats line drawn over the view */
  readonly stats: HTMLElement;
  readonly #container: HTMLElement;
  readonly #marker: THREE.Group;
  #markerState: MarkerState = "idle";
  #renderRequested = false;
  #renders = 0;
  /** called right before every render, e.g. to apply the newest body poses */
  beforeRender: (() => void) | null = null;
  /** called right after every render (diagnostics read the drawn pixels here) */
  afterRender: (() => void) | null = null;

  constructor(container: HTMLElement) {
    this.#container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    // fully transparent clear: in immersive-ar the passthrough shows through
    this.renderer.setClearColor(0x000000, 0);
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.xr.enabled = true;
    this.renderer.xr.setReferenceSpaceType("local-floor");
    container.append(this.renderer.domElement);

    this.camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
    // layer 1 is the left eye's (stereo camera windows): the desktop viewer shows the left image. In XR,
    // three.js derives the eye cameras from this camera's layers and removes layer 1 from the right eye.
    this.camera.layers.enable(1);
    this.camera.position.set(0.6, 0.5, 0.6);
    this.camera.lookAt(0, 0, 0);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.addEventListener("change", () => {
      this.requestRender();
    });

    this.stats = container.ownerDocument.createElement("div");
    this.stats.className = "stats";
    this.stats.dataset.testid = "stats";
    container.append(this.stats);

    this.robotRoot.name = "robot-frame";
    this.#marker = createAxisMarker();
    this.robotRoot.add(this.#marker);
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

  /** Highlights the marker while it can be grabbed or is held ("Align by hand"). */
  setMarkerState(state: MarkerState): void {
    if (state === this.#markerState) return;
    this.#markerState = state;
    const look = MARKER_LOOK[state];
    this.#marker.scale.setScalar(look.scale);
    const origin = this.#marker.getObjectByName("robot-frame-marker-origin") as THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>;
    origin.material.color.setHex(look.color);
  }

  get markerState(): MarkerState {
    return this.#markerState;
  }

  /**
   * Points the desktop camera at a model (`center`, `extent` in RCS world coordinates, mjModel.stat) the
   * way MuJoCo's viewer starts. The robot-frame node converts RCS axes, so RCS +z is up on screen.
   */
  frame(center: readonly [number, number, number], extent: number): void {
    const f = frameScene(center, extent);
    this.robotRoot.updateMatrixWorld(true);
    const eye = this.robotRoot.localToWorld(new THREE.Vector3(...f.eye));
    const target = this.robotRoot.localToWorld(new THREE.Vector3(...f.target));
    this.camera.near = f.near;
    this.camera.far = f.far;
    this.camera.position.copy(eye);
    this.camera.up.set(0, 1, 0);
    this.camera.updateProjectionMatrix();
    this.controls.target.copy(target);
    this.controls.update();
    this.requestRender();
  }

  setStats(text: string): void {
    if (this.stats.textContent !== text) this.stats.textContent = text;
  }

  /** XR started or ended: the orbit controls only act on the desktop camera. */
  setXr(presenting: boolean): void {
    this.controls.enabled = !presenting;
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
    this.#renders += 1;
    this.afterRender?.();
  }

  /** Number of renders so far (diagnostics). */
  get renders(): number {
    return this.#renders;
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
