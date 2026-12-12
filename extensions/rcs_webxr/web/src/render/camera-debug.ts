// Diagnostics of the camera windows for the end-to-end tests, installed only with `?debug=1` as
// `window.rcsWebxr.camera`: the windows' state, and the colours actually drawn at points of a window's
// picture, read back from the framebuffer right after a render. In the desktop viewer that is the view's own
// render; in an XR session it is the next XR frame, read per eye at the eye's viewport with the eye camera
// three.js used, so per-eye visibility comes from the real layer assignment of the XR cameras.

import * as THREE from "three";

import type { VideoSignalling } from "../camera/signalling";
import type { CameraWindows } from "../camera/windows";
import type { CameraView, CameraWindowObject } from "./camera-view";
import type { View } from "./view";

/** A point of a window's picture: u from its left edge, v from its top edge, both 0..1. */
export type PicturePoint = readonly [number, number];

export interface ProbedPixel {
  /** framebuffer pixel, origin bottom left; null if the point is outside the viewport */
  readonly at: readonly [number, number] | null;
  /** RGBA 0..255; null if outside */
  readonly rgba: readonly [number, number, number, number] | null;
}

const point = new THREE.Vector3();

function pictureWorld(obj: CameraWindowObject, u: number, v: number): THREE.Vector3 {
  obj.group.updateWorldMatrix(true, true);
  // the picture mesh is 1 x aspect in the window's node (scaled to the picture width)
  const aspect = obj.aspect;
  return obj.group.localToWorld(point.set(u - 0.5, (0.5 - v) * aspect, 0));
}

function readPixels(
  gl: WebGL2RenderingContext | WebGLRenderingContext,
  obj: CameraWindowObject,
  camera: THREE.Camera,
  viewport: { x: number; y: number; z: number; w: number },
  points: readonly PicturePoint[],
): ProbedPixel[] {
  const buf = new Uint8Array(4);
  return points.map(([u, v]) => {
    const p = pictureWorld(obj, u, v).project(camera);
    if (Math.abs(p.x) > 1 || Math.abs(p.y) > 1 || p.z < -1 || p.z > 1) return { at: null, rgba: null };
    const x = Math.floor(viewport.x + ((p.x + 1) / 2) * viewport.z);
    const y = Math.floor(viewport.y + ((p.y + 1) / 2) * viewport.w);
    gl.readPixels(x, y, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, buf);
    return { at: [x, y], rgba: [buf[0] ?? 0, buf[1] ?? 0, buf[2] ?? 0, buf[3] ?? 0] };
  });
}

export interface ArrangeInfo {
  readonly arranging: boolean;
  readonly hover: string | null;
  readonly held: string | null;
}

export function createCameraDebug(
  view: View,
  cameraView: CameraView,
  windows: CameraWindows<MediaStreamTrack>,
  signalling: VideoSignalling<MediaStreamTrack>,
  arrange: () => ArrangeInfo,
) {
  const object = (name: string): CameraWindowObject => {
    const obj = cameraView.objects.get(name);
    if (obj === undefined) throw new RangeError(`no camera window ${name}`);
    return obj;
  };
  let pending: { name: string; points: readonly PicturePoint[]; resolve: (r: unknown) => void } | null = null;
  view.afterRender = () => {
    const req = pending;
    if (req === null || !view.renderer.xr.isPresenting) return;
    pending = null;
    const gl = view.renderer.getContext();
    const cameras = view.renderer.xr.getCamera().cameras;
    const obj = cameraView.objects.get(req.name);
    if (obj === undefined) {
      req.resolve(null);
      return;
    }
    req.resolve(
      cameras.map((cam) => {
        const vp = cam.viewport;
        return {
          viewport: [vp.x, vp.y, vp.z, vp.w],
          layers: cam.layers.mask,
          pixels: vp.z > 0 ? readPixels(gl, obj, cam, vp, req.points) : req.points.map(() => ({ at: null, rgba: null })),
        };
      }),
    );
  };
  return {
    info() {
      return {
        link: signalling.state,
        arrange: arrange(),
        answers: signalling.answers,
        tracks: windows.tracks.trackCount,
        windows: windows.list.map((w) => {
          const obj = cameraView.objects.get(w.name);
          const player = obj?.player ?? null;
          obj?.group.updateWorldMatrix(true, false);
          return {
            name: w.name,
            stereo: w.stereo,
            trackId: w.trackId,
            hasTrack: w.track !== null,
            pose: { pos: [...w.pose.pos], rot: [...w.pose.rot] },
            width: w.width,
            scale: w.scale,
            moved: w.moved,
            convergence: w.convergence,
            signal: w.signal,
            dimmed: obj === undefined ? false : obj.pictures[0]?.material.color.r !== 1,
            label: obj?.label.visible === true,
            frames: obj?.watch.frames ?? 0,
            videoSize: player === null ? null : [player.video.videoWidth, player.video.videoHeight],
            playing: player?.playing ?? false,
            autoplayBlocked: player?.autoplayBlocked ?? false,
            visible: obj?.group.visible ?? false,
            worldPosition: obj === undefined ? null : obj.group.getWorldPosition(new THREE.Vector3()).toArray(),
            pictureLayers: obj === undefined ? [] : obj.group.children.filter((c) => c.name.startsWith("camera-picture")).map((c) => c.layers.mask),
          };
        }),
        videoElements: document.querySelectorAll(".camera-videos video").length,
        textures: view.renderer.info.memory.textures,
      };
    },
    /** World point (three.js world, the XR reference space in AR) of a point of a window's picture. */
    picturePoint(name: string, u: number, v: number): [number, number, number] {
      return pictureWorld(object(name), u, v).toArray();
    },
    /** Points the desktop camera straight at a window's picture from `distance` m in front of it. */
    lookAt(name: string, distance = 0.8) {
      const obj = object(name);
      obj.group.updateWorldMatrix(true, true);
      const centre = obj.group.getWorldPosition(new THREE.Vector3());
      const normal = new THREE.Vector3(0, 0, 1).applyQuaternion(obj.group.getWorldQuaternion(new THREE.Quaternion()));
      view.camera.position.copy(centre).addScaledVector(normal, distance);
      view.camera.up.set(0, 1, 0);
      view.controls.target.copy(centre);
      view.controls.update();
      view.render();
    },
    /** Renders the desktop view and returns the colours drawn at points of a window's picture. */
    probeDesktop(name: string, points: readonly PicturePoint[]): ProbedPixel[] {
      const obj = object(name);
      view.render();
      const gl = view.renderer.getContext();
      const size = view.renderer.getDrawingBufferSize(new THREE.Vector2());
      return readPixels(gl, obj, view.camera, { x: 0, y: 0, z: size.x, w: size.y }, points);
    },
    /**
     * In an XR session: the colours drawn at points of a window's picture in the next XR frame, per eye
     * camera (its viewport and layer mask as three.js set them).
     */
    probeXr(name: string, points: readonly PicturePoint[]): Promise<unknown> {
      return new Promise((resolve) => {
        pending = { name, points, resolve };
      });
    },
  };
}

export type CameraDebug = ReturnType<typeof createCameraDebug>;
