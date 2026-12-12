// three.js objects of the camera windows: per window a node under the robot-frame node (so windows are fixed
// in the room and follow a re-aligned frame), with the picture, a thin frame and a title bar, and a hidden
// <video> element that plays the window's WebRTC track into a texture. Thin: what is shown where comes from
// src/camera/windows.ts, new-frame detection from src/camera/frame-watch.ts.
//
// - One <video> per track (muted, playsInline, autoplay), kept in a hidden container in the page: browsers
//   decode and present video only for elements in the document. If autoplay is refused, playback is retried
//   on the next user gesture (`retryPlay`).
// - The texture is a THREE.VideoTexture (sRGB, linear filtering, no mipmaps). It is uploaded only when the
//   video has a new frame: three.js does that from `requestVideoFrameCallback`; `poll` adds the decoded-frame
//   counter as a fallback for browsers in which video frame callbacks do not fire (e.g. during an immersive
//   session).
// - A stereo window is two coincident quads sharing one material and texture: the left one on layer 1 (drawn
//   only by the left-eye camera of an XR session, and by the desktop camera, which enables layer 1), the
//   right one on layer 2 (right eye), each with the texture coordinates of its half (src/camera/stereo.ts).
// - A window without frames for a second ("no signal"), or still waiting for its first, is dimmed and says so
//   in its title bar and on the picture.
// - Nothing is allocated per frame: `poll` only compares counters; texture coordinates change only on `sync`.
// - Textures, geometries, materials and video elements are disposed when a window disappears or its track
//   changes.

import * as THREE from "three";

import { FrameWatch, signalNote, signalState } from "../camera/frame-watch";
import type { SignalState } from "../camera/frame-watch";
import { BORDER, TITLE_HEIGHT, windowLocalTransform } from "../camera/geometry";
import { EYE_LAYER, pictureUv, writePlaneUvs } from "../camera/stereo";
import type { PictureEye } from "../camera/stereo";
import type { CameraWindow, CameraWindows } from "../camera/windows";

/** Title bar canvas, px: wide enough for legible names. */
const TITLE_CANVAS = { width: 1024, height: Math.round((1024 * TITLE_HEIGHT) / (1 + 2 * BORDER)) };
const COLORS = {
  frame: 0x1a1c22,
  /** "Arrange windows": pointed at, held */
  hover: 0xffd040,
  held: 0x4aa3ff,
  title: "rgba(26, 28, 34, 0.95)",
  text: "#f0f0f0",
  warning: "#ffb020",
  noPicture: 0x30343c,
};
/** brightness of a picture without signal */
const DIM = 0.3;
/** the "no signal" label on the picture, px and picture widths */
const LABEL_CANVAS = { width: 512, height: 96 };
const LABEL_SIZE = { width: 0.6, height: 0.1125 };
const Z_LABEL = 0.004;
/** z offsets (in picture widths) that keep the window's layers apart without z-fighting */
const Z_FRAME = -0.004;
const Z_TITLE = 0.002;

/** A <video> element playing one track, with its frame counters. */
class TrackPlayer {
  readonly video: HTMLVideoElement;
  readonly texture: THREE.VideoTexture;
  readonly track: MediaStreamTrack;
  readonly hasFrameCallbacks: boolean;
  callbacks = 0;
  #rvfc = 0;
  playing = false;
  autoplayBlocked = false;

  constructor(track: MediaStreamTrack, container: HTMLElement) {
    this.track = track;
    const video = container.ownerDocument.createElement("video");
    video.muted = true;
    video.playsInline = true;
    video.autoplay = true;
    video.srcObject = new MediaStream([track]);
    container.append(video);
    this.video = video;
    this.texture = new THREE.VideoTexture(video);
    this.texture.colorSpace = THREE.SRGBColorSpace;
    this.texture.generateMipmaps = false;
    this.texture.minFilter = THREE.LinearFilter;
    this.texture.magFilter = THREE.LinearFilter;
    this.hasFrameCallbacks = typeof video.requestVideoFrameCallback === "function";
    if (this.hasFrameCallbacks) {
      const count = (): void => {
        this.callbacks += 1;
        this.#rvfc = video.requestVideoFrameCallback(count);
      };
      this.#rvfc = video.requestVideoFrameCallback(count);
    }
    this.play();
  }

  /** Starts playback; a refused autoplay is remembered and retried by `play()` on a user gesture. */
  play(): void {
    this.video.play().then(
      () => {
        this.playing = true;
        this.autoplayBlocked = false;
      },
      (err: unknown) => {
        this.playing = false;
        this.autoplayBlocked = err instanceof DOMException && err.name === "NotAllowedError";
      },
    );
  }

  /** The decoded-frame counter (fallback when video frame callbacks do not fire). */
  decoded(): number | null {
    const v = this.video;
    return typeof v.getVideoPlaybackQuality === "function" ? v.getVideoPlaybackQuality().totalVideoFrames : null;
  }

  dispose(): void {
    if (this.#rvfc !== 0) this.video.cancelVideoFrameCallback(this.#rvfc);
    this.texture.dispose();
    this.video.pause();
    this.video.srcObject = null;
    this.video.remove();
  }
}

function drawTitle(ctx: CanvasRenderingContext2D, name: string, note: string | null): void {
  const { width, height } = TITLE_CANVAS;
  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = COLORS.title;
  ctx.fillRect(0, 0, width, height);
  ctx.textBaseline = "middle";
  ctx.font = `bold ${String(Math.round(height * 0.62))}px system-ui, sans-serif`;
  let right = width - 16;
  if (note !== null) {
    ctx.fillStyle = COLORS.warning;
    ctx.textAlign = "right";
    ctx.fillText(note, right, height / 2);
    right -= ctx.measureText(note).width + 24;
  }
  ctx.fillStyle = COLORS.text;
  ctx.textAlign = "left";
  let text = name;
  while (text.length > 1 && ctx.measureText(text).width > right - 16) text = text.slice(0, -1);
  ctx.fillText(text === name ? name : `${text}…`, 16, height / 2);
}

/** The three.js objects of one window. */
export class CameraWindowObject {
  readonly name: string;
  readonly group = new THREE.Group();
  /** the picture quads: one for a mono window, left and right eye for a stereo window */
  readonly pictures: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>[];
  readonly #eyes: PictureEye[];
  readonly #pictureMaterial: THREE.MeshBasicMaterial;
  readonly frame: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  readonly title: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  readonly watch = new FrameWatch();
  /** "no signal" / "waiting for video" on the picture */
  readonly label: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  readonly #labelCanvas: HTMLCanvasElement;
  readonly #labelTexture: THREE.CanvasTexture;
  #labelText = "";
  /** when the current track arrived (poll clock), null until the first poll with it */
  #attachedAt: number | null = null;
  #signal: SignalState = "waiting";
  readonly #titleCanvas: HTMLCanvasElement;
  readonly #titleTexture: THREE.CanvasTexture;
  #titleKey = "";
  #player: TrackPlayer | null = null;
  #aspect = 0;
  #stereo: boolean;

  constructor(win: CameraWindow<MediaStreamTrack>) {
    this.name = win.name;
    this.#stereo = win.stereo;
    this.group.name = `camera-window-${win.name}`;
    this.#pictureMaterial = new THREE.MeshBasicMaterial({ color: COLORS.noPicture, toneMapped: false });
    this.#eyes = win.stereo ? ["left", "right"] : ["mono"];
    this.pictures = this.#eyes.map((eye) => {
      const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), this.#pictureMaterial);
      mesh.name = eye === "mono" ? "camera-picture" : `camera-picture-${eye}`;
      if (eye !== "mono") mesh.layers.set(EYE_LAYER[eye]);
      return mesh;
    });
    this.frame = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ color: COLORS.frame, toneMapped: false }));
    this.frame.name = "camera-frame";
    this.frame.position.z = Z_FRAME;
    this.#titleCanvas = document.createElement("canvas");
    this.#titleCanvas.width = TITLE_CANVAS.width;
    this.#titleCanvas.height = TITLE_CANVAS.height;
    this.#titleTexture = new THREE.CanvasTexture(this.#titleCanvas);
    this.#titleTexture.colorSpace = THREE.SRGBColorSpace;
    this.title = new THREE.Mesh(
      new THREE.PlaneGeometry(1 + 2 * BORDER, TITLE_HEIGHT),
      new THREE.MeshBasicMaterial({ map: this.#titleTexture, toneMapped: false, transparent: true }),
    );
    this.title.name = "camera-title";
    this.#labelCanvas = document.createElement("canvas");
    this.#labelCanvas.width = LABEL_CANVAS.width;
    this.#labelCanvas.height = LABEL_CANVAS.height;
    this.#labelTexture = new THREE.CanvasTexture(this.#labelCanvas);
    this.#labelTexture.colorSpace = THREE.SRGBColorSpace;
    this.label = new THREE.Mesh(
      new THREE.PlaneGeometry(LABEL_SIZE.width, LABEL_SIZE.height),
      new THREE.MeshBasicMaterial({ map: this.#labelTexture, toneMapped: false, transparent: true }),
    );
    this.label.name = "camera-signal-label";
    this.label.position.z = Z_LABEL;
    this.group.add(this.frame, ...this.pictures, this.title, this.label);
  }

  /** Height / width of the picture. */
  get aspect(): number {
    return this.#aspect;
  }

  get stereo(): boolean {
    return this.#stereo;
  }

  get player(): TrackPlayer | null {
    return this.#player;
  }

  /** Copies the window's state into the objects. */
  sync(win: CameraWindow<MediaStreamTrack>, container: HTMLElement): void {
    const t = windowLocalTransform(win.pose);
    this.group.position.set(...t.position);
    this.group.quaternion.set(...t.quaternion);
    this.group.scale.setScalar(win.width);
    this.group.visible = win.visible;
    this.pictures.forEach((mesh, i) => {
      this.#setUv(mesh, this.#eyes[i] ?? "mono", win.convergence);
    });
    // a stereo window shows one eye's picture: the side-by-side track is twice as wide as the picture
    if (win.aspect !== this.#aspect) {
      this.#aspect = win.aspect;
      for (const mesh of this.pictures) mesh.scale.set(1, win.aspect, 1);
      this.frame.scale.set(1 + 2 * BORDER, win.aspect + 2 * BORDER + TITLE_HEIGHT, 1);
      this.frame.position.y = TITLE_HEIGHT / 2;
      this.title.position.set(0, win.aspect / 2 + BORDER + TITLE_HEIGHT / 2, Z_TITLE);
    }
    if (win.track !== (this.#player?.track ?? null)) this.#setTrack(win.track, container);
    const note = signalNote(win.signal);
    this.#setTitle(win.name, note);
    this.#setLabel(note);
    // dim the picture while it has no signal (only once there is a picture to dim)
    const material = this.#pictureMaterial;
    if (material.map !== null) {
      const brightness = win.signal === "ok" ? 1 : DIM;
      if (material.color.r !== brightness) material.color.setScalar(brightness);
    }
  }

  /** Checks for a new video frame; returns true if the texture got one. */
  poll(now: number): boolean {
    const player = this.#player;
    if (player === null) return false;
    this.#attachedAt ??= now;
    const video = player.video;
    // the decoded counter only where frame callbacks are missing or have stalled
    const stalled = !player.hasFrameCallbacks || this.watch.callbacksStalled(now);
    const fresh = this.watch.update(
      now,
      player.hasFrameCallbacks ? player.callbacks : null,
      stalled ? player.decoded() : null,
      video.videoWidth,
      video.videoHeight,
    );
    if (!fresh) return false;
    player.texture.needsUpdate = true;
    const material = this.#pictureMaterial;
    if (material.map !== player.texture) {
      material.map = player.texture;
      material.color.setScalar(this.#signal === "ok" ? 1 : DIM);
      material.needsUpdate = true;
    }
    return true;
  }

  /** The signal at `now` (after `poll`). */
  signalAt(now: number): SignalState {
    this.#signal = signalState(this.#player === null ? null : this.#attachedAt, this.watch.lastFrameAt, now);
    return this.#signal;
  }

  /** Highlights the frame while the window can be grabbed or is held ("Arrange windows"). */
  setHighlight(state: "idle" | "hover" | "held"): void {
    const color = state === "held" ? COLORS.held : state === "hover" ? COLORS.hover : COLORS.frame;
    if (this.frame.material.color.getHex() !== color) this.frame.material.color.setHex(color);
  }

  /** Starts playback again after a refused autoplay (call from a user gesture). */
  retryPlay(): void {
    if (this.#player !== null && !this.#player.playing) this.#player.play();
  }

  #setTrack(track: MediaStreamTrack | null, container: HTMLElement): void {
    this.#player?.dispose();
    this.#player = track === null ? null : new TrackPlayer(track, container);
    this.watch.reset();
    this.#attachedAt = null;
    const material = this.#pictureMaterial;
    material.map = null;
    material.color.setHex(COLORS.noPicture);
    material.needsUpdate = true;
  }

  #setUv(mesh: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>, eye: PictureEye, convergence: number): void {
    const uv = mesh.geometry.getAttribute("uv") as THREE.BufferAttribute;
    if (writePlaneUvs(uv.array, pictureUv(eye, convergence))) uv.needsUpdate = true;
  }

  #setLabel(text: string | null): void {
    this.label.visible = text !== null;
    if (text === null || text === this.#labelText) return;
    this.#labelText = text;
    const ctx = this.#labelCanvas.getContext("2d");
    if (ctx !== null) {
      const { width, height } = LABEL_CANVAS;
      ctx.clearRect(0, 0, width, height);
      ctx.fillStyle = "rgba(0, 0, 0, 0.6)";
      ctx.beginPath();
      ctx.roundRect(0, 0, width, height, 16);
      ctx.fill();
      ctx.fillStyle = COLORS.warning;
      ctx.font = `bold ${String(Math.round(height * 0.5))}px system-ui, sans-serif`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(text, width / 2, height / 2);
    }
    this.#labelTexture.needsUpdate = true;
  }

  #setTitle(name: string, note: string | null): void {
    const key = `${name}|${note ?? ""}`;
    if (key === this.#titleKey) return;
    this.#titleKey = key;
    const ctx = this.#titleCanvas.getContext("2d");
    if (ctx !== null) drawTitle(ctx, name, note);
    this.#titleTexture.needsUpdate = true;
  }

  dispose(): void {
    this.#player?.dispose();
    this.#player = null;
    this.group.removeFromParent();
    for (const mesh of [...this.pictures, this.frame, this.title]) {
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
    this.#titleTexture.dispose();
    this.label.geometry.dispose();
    this.label.material.dispose();
    this.#labelTexture.dispose();
  }
}

/** All camera windows. */
export class CameraView {
  readonly #parent: THREE.Object3D;
  readonly #model: CameraWindows<MediaStreamTrack>;
  readonly #container: HTMLElement;
  readonly #objects = new Map<string, CameraWindowObject>();

  /** `parent`: the robot-frame node; `page`: where the hidden <video> elements go. */
  constructor(parent: THREE.Object3D, page: HTMLElement, model: CameraWindows<MediaStreamTrack>) {
    this.#parent = parent;
    this.#model = model;
    const container = page.ownerDocument.createElement("div");
    container.className = "camera-videos";
    container.dataset.testid = "camera-videos";
    page.append(container);
    this.#container = container;
    model.events.on("change", () => {
      this.sync();
    });
  }

  get objects(): ReadonlyMap<string, CameraWindowObject> {
    return this.#objects;
  }

  /** Reconciles the objects with the model's windows. */
  sync(): void {
    const windows = this.#model.list;
    const names = new Set(windows.map((w) => w.name));
    for (const [name, obj] of this.#objects) {
      if (!names.has(name)) {
        obj.dispose();
        this.#objects.delete(name);
      }
    }
    for (const win of windows) {
      let obj = this.#objects.get(win.name);
      if (obj !== undefined && obj.stereo !== win.stereo) {
        obj.dispose();
        obj = undefined;
      }
      if (obj === undefined) {
        obj = new CameraWindowObject(win);
        this.#objects.set(win.name, obj);
        this.#parent.add(obj.group);
      }
      obj.sync(win, this.#container);
    }
  }

  /** Checks every window for a new video frame (`now` in s); returns true if any texture got one. */
  poll(now: number): boolean {
    let fresh = false;
    for (const obj of this.#objects.values()) {
      if (obj.poll(now)) fresh = true;
      const signal = obj.signalAt(now);
      if (this.#model.get(obj.name)?.signal !== signal && this.#model.get(obj.name)?.track != null) {
        // the model change re-syncs this window (dimming, labels); render it
        this.#model.setSignal(obj.name, signal);
        fresh = true;
      }
    }
    return fresh;
  }

  /** Whether any window plays a track (the desktop viewer then renders when frames arrive). */
  get playing(): boolean {
    for (const obj of this.#objects.values()) if (obj.player !== null) return true;
    return false;
  }

  /** Highlights the window pointed at and the one held in "Arrange windows". */
  setHighlight(hover: string | null, held: string | null): void {
    for (const [name, obj] of this.#objects) obj.setHighlight(name === held ? "held" : name === hover ? "hover" : "idle");
  }

  /** Retries refused autoplay; call from a user gesture. */
  retryPlay(): void {
    for (const obj of this.#objects.values()) obj.retryPlay();
  }
}
