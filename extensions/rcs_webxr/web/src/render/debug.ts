// Diagnostics for the end-to-end tests, installed only with `?debug=1`: read-only views of the scene graph
// and renderer counters on `window.rcsWebxr.scene`.

import * as THREE from "three";

import type { SceneController } from "../scene/controller";
import type { View } from "./view";

export interface PoseInfo {
  readonly pos: [number, number, number];
  /** xyzw */
  readonly rot: [number, number, number, number];
}

export interface ObjectPoses {
  /** relative to the scene root, i.e. in the RCS (MuJoCo) world frame */
  readonly rcs: PoseInfo;
  /** in three.js world coordinates (the XR reference space in AR) */
  readonly world: PoseInfo;
}

const m = new THREE.Matrix4();
const p = new THREE.Vector3();
const q = new THREE.Quaternion();
const s = new THREE.Vector3();

function pose(matrix: THREE.Matrix4): PoseInfo {
  matrix.decompose(p, q, s);
  return { pos: [p.x, p.y, p.z], rot: [q.x, q.y, q.z, q.w] };
}

function poses(root: THREE.Object3D, obj: THREE.Object3D): ObjectPoses {
  root.updateWorldMatrix(true, true);
  const world = pose(obj.matrixWorld);
  m.copy(root.matrixWorld).invert().multiply(obj.matrixWorld);
  return { rcs: pose(m), world };
}

export function createSceneDebug(view: View, scene: SceneController) {
  const shown = (): NonNullable<SceneController["scene"]> => {
    const built = scene.scene;
    if (built === null) throw new Error("no scene");
    return built;
  };
  return {
    info() {
      const built = scene.scene;
      const info = view.renderer.info;
      view.robotRoot.updateWorldMatrix(true, false);
      return {
        status: scene.status,
        sceneId: built?.manifest.scene_id ?? null,
        bodies: built?.bodies.length ?? 0,
        geoms: built?.geoms.length ?? 0,
        lights: built?.lights.length ?? 0,
        triangles: built?.triangles ?? 0,
        floorsVisible: built?.floors.map((f) => f.visible) ?? [],
        appliedSeq: scene.state.appliedSeq,
        statesReceived: scene.state.received,
        statesIgnored: scene.state.ignored,
        cachedAssets: scene.cache.ids(),
        cacheBytes: scene.cache.bytes,
        renders: view.renders,
        memory: { geometries: info.memory.geometries, textures: info.memory.textures },
        render: { calls: info.render.calls, triangles: info.render.triangles },
        rootInRobotFrame: built !== null && built.root.parent === view.robotRoot,
        robotRoot: pose(view.robotRoot.matrixWorld),
        markerPresent: view.robotRoot.getObjectByName("robot-frame-marker") !== undefined,
        camera: { position: view.camera.position.toArray(), target: view.controls.target.toArray() },
      };
    },
    geomPose(index: number): ObjectPoses {
      const built = shown();
      const geom = built.geoms[index];
      if (geom === undefined) throw new RangeError(`no geom ${String(index)}`);
      return poses(built.root, geom);
    },
    bodyPose(index: number): ObjectPoses {
      const built = shown();
      const body = built.bodies[index];
      if (body === undefined) throw new RangeError(`no body ${String(index)}`);
      return poses(built.root, body);
    },
    /** Renders at once and returns what the renderer drew. */
    renderNow() {
      view.render();
      const info = view.renderer.info;
      return { calls: info.render.calls, triangles: info.render.triangles };
    },
  };
}

export type SceneDebug = ReturnType<typeof createSceneDebug>;
