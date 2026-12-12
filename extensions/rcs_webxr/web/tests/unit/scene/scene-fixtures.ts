// Small hand-written scenes for the scene unit tests: one geom of every type, a shared mesh, materials,
// textures and lights. The end-to-end tests use real exporter output instead (tests/fixtures).

import type {
  BodySpec,
  GeomSpec,
  LightSpec,
  MaterialSpec,
  MeshAsset,
  SceneManifest,
  StateFrame,
  TextureAsset,
} from "../../../src/protocol/codec";
import type { DecodedImage } from "../../../src/scene/builder";

/** A 64-character hex id for tests (not a real hash). */
export function fakeId(n: number): string {
  return n.toString(16).padStart(64, "0");
}

export const MESH_ID = fakeId(1);
export const BARE_MESH_ID = fakeId(2);
export const TEXTURE_ID = fakeId(3);
export const ALPHA_TEXTURE_ID = fakeId(4);

const IDENTITY = [0, 0, 0, 1] as const;
/** +90 degrees about z, xyzw */
export const ROT_Z90 = [0, 0, Math.SQRT1_2, Math.SQRT1_2] as const;

export function body(name: string, parent: number, pos: BodySpec["pos"] = [0, 0, 0], rot: BodySpec["rot"] = IDENTITY): BodySpec {
  return { name, parent, pos, rot };
}

export function geom(partial: Partial<GeomSpec> & Pick<GeomSpec, "type" | "size">): GeomSpec {
  return {
    name: partial.type,
    body: 1,
    pos: [0, 0, 0],
    rot: IDENTITY,
    rgba: [0.5, 0.5, 0.5, 1],
    material: null,
    mesh: null,
    group: 1,
    ...partial,
  };
}

export function material(partial: Partial<MaterialSpec> = {}): MaterialSpec {
  return {
    name: "mat",
    rgba: [1, 1, 1, 1],
    specular: 0.5,
    shininess: 0.5,
    reflectance: 0,
    emission: 0,
    texture: null,
    texrepeat: [1, 1],
    texuniform: false,
    ...partial,
  };
}

export function light(partial: Partial<LightSpec> = {}): LightSpec {
  return {
    name: "light",
    body: 0,
    type: "directional",
    pos: [0, 0, 3],
    dir: [0, 0, -1],
    diffuse: [0.7, 0.7, 0.7],
    ambient: [0.1, 0.1, 0.1],
    specular: [0.3, 0.3, 0.3],
    attenuation: [1, 0, 0],
    cutoff: 45,
    exponent: 10,
    castshadow: false,
    active: true,
    ...partial,
  };
}

/** A tetrahedron with normals and UVs. */
export function meshAsset(id = MESH_ID, withAttributes = true): MeshAsset {
  const vertices = new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]);
  const faces = new Uint32Array([0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3]);
  const normals = new Float32Array([-1, -1, -1, 1, 0, 0, 0, 1, 0, 0, 0, 1].map((v) => v / (v === -1 ? Math.sqrt(3) : 1)));
  const uvs = new Float32Array([0, 0, 1, 0, 0, 1, 1, 1]);
  return {
    kind: "mesh",
    vertices,
    faces,
    normals: withAttributes ? normals : null,
    uvs: withAttributes ? uvs : null,
    id,
  };
}

export function textureAsset(id = TEXTURE_ID, format: TextureAsset["format"] = "jpeg"): TextureAsset {
  const data = format === "png" ? new Uint8Array([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]) : new Uint8Array([0xff, 0xd8, 0xff]);
  return { kind: "texture", format, width: 4, height: 2, data, id };
}

/** A decoded image that records whether it was closed. */
export class FakeImage implements DecodedImage {
  readonly source = { width: 4, height: 2 };
  readonly width = 4;
  readonly height = 2;
  closed = 0;
  constructor(readonly hasAlpha = false) {}
  close(): void {
    this.closed += 1;
  }
}

/**
 * World body, a base body at (1, 0, 0) rotated 90 degrees about z, and a link body at (1, 0, 0.5); every geom
 * type, two geoms sharing a mesh, a mesh without normals, textured and transparent materials, three lights.
 */
export function sceneManifest(sceneId = 7): SceneManifest {
  return {
    scene_id: sceneId,
    name: "test",
    center: [0.5, 0, 0.3],
    extent: 1.2,
    bodies: [body("world", -1), body("base", 0, [1, 0, 0], ROT_Z90), body("link", 1, [1, 0, 0.5])],
    geoms: [
      geom({ name: "floor", type: "plane", body: 0, size: [0, 0, 0.1], material: 2 }),
      geom({ name: "table", type: "plane", body: 0, size: [0.5, 0.25, 0], pos: [0, 0, 0.4] }),
      geom({ name: "box", type: "box", size: [0.1, 0.2, 0.3], pos: [0.1, 0, 0], material: 0 }),
      geom({ name: "sphere", type: "sphere", size: [0.05, 0, 0], rgba: [1, 0, 0, 0.5] }),
      geom({ name: "capsule", type: "capsule", size: [0.05, 0.1, 0], rot: ROT_Z90 }),
      geom({ name: "cylinder", type: "cylinder", size: [0.04, 0.2, 0], pos: [0, 0.1, 0] }),
      geom({ name: "ellipsoid", type: "ellipsoid", size: [0.1, 0.2, 0.3] }),
      geom({ name: "mesh_a", type: "mesh", size: [0, 0, 0], mesh: MESH_ID, material: 1 }),
      geom({ name: "mesh_b", type: "mesh", body: 2, size: [0, 0, 0], mesh: MESH_ID, pos: [0, 0, 0.1], material: 1 }),
      geom({ name: "bare", type: "mesh", body: 2, size: [0, 0, 0], mesh: BARE_MESH_ID, material: 3 }),
    ],
    materials: [
      material({ name: "red", rgba: [1, 0, 0, 1], specular: 0.2, shininess: 0.25, emission: 0.5 }),
      material({ name: "photo", texture: TEXTURE_ID, texrepeat: [2, 3] }),
      material({ name: "grid", texture: TEXTURE_ID, texrepeat: [4, 4], texuniform: true }),
      material({ name: "glass", texture: ALPHA_TEXTURE_ID }),
    ],
    lights: [
      light({ name: "sun" }),
      light({ name: "spot", type: "spot", body: 2, pos: [0, 0, 1], dir: [1, 0, 0], attenuation: [1, 0, 0.5], cutoff: 30 }),
      light({ name: "bulb", type: "point", body: 1, attenuation: [1, 0.2, 0], ambient: [0.2, 0, 0] }),
      light({ name: "off", type: "point", active: false, ambient: [1, 1, 1] }),
    ],
    assets: [MESH_ID, BARE_MESH_ID, TEXTURE_ID, ALPHA_TEXTURE_ID],
  };
}

export function sceneMeshes(): Map<string, MeshAsset> {
  return new Map([
    [MESH_ID, meshAsset(MESH_ID)],
    [BARE_MESH_ID, meshAsset(BARE_MESH_ID, false)],
  ]);
}

export function sceneImages(): Map<string, FakeImage> {
  return new Map([
    [TEXTURE_ID, new FakeImage(false)],
    [ALPHA_TEXTURE_ID, new FakeImage(true)],
  ]);
}

/** A state frame for `manifest` with every body at its initial pose, then `rows` overridden. */
export function stateFrame(
  manifest: SceneManifest,
  rows: Record<number, readonly number[]> = {},
  seq = 0,
  sceneId = manifest.scene_id,
): StateFrame {
  const poses = new Float32Array(7 * manifest.bodies.length);
  manifest.bodies.forEach((b, i) => {
    poses.set([...b.pos, ...b.rot], 7 * i);
    const row = rows[i];
    if (row !== undefined) poses.set(row, 7 * i);
  });
  return { scene_id: sceneId, seq, sim_time: seq / 60, poses };
}
