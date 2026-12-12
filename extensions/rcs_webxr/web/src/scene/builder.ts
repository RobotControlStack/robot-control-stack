// Builds the three.js scene graph of a MuJoCo scene from its manifest and assets (protocol/README.md
// section 6; the per-type rules are those of the module docstring of rcs_webxr/scene.py).
//
// Everything below the returned root is in MuJoCo's world frame (RCS axes: x forward, y left, z up). The
// caller adds the root under the robot-frame node, whose transform converts RCS axes to three.js axes once.
// One group per body sits directly under the root (flat, not nested): state frames carry world poses, so
// the browser never reproduces the kinematic tree. Geoms are children of their body group with their local
// pose; lights likewise.
//
// Pure apart from three.js object construction: no DOM and no WebGL, so it runs in the unit tests. Texture
// images are decoded beforehand (texture-decode.ts) and passed in.

import * as THREE from "three";

import type { GeomSpec, LightSpec, MaterialSpec, MeshAsset, SceneManifest } from "../protocol/codec";

/** A decoded texture image. */
export interface DecodedImage {
  /** what three.js uploads: an ImageBitmap in the browser, any object with a size in tests */
  readonly source: object;
  readonly width: number;
  readonly height: number;
  /** whether the image has an alpha channel (the exporter sends PNG only then); the material blends */
  readonly hasAlpha?: boolean;
  /** releases the image (ImageBitmap.close) */
  close?(): void;
}

export interface BuildOptions {
  /**
   * Half size (m) of the finite plane drawn for an infinite MuJoCo plane (size 0 in x or y). Default
   * `max(INFINITE_PLANE_MIN_HALF_SIZE, 10 * manifest.extent)`.
   */
  readonly infinitePlaneHalfSize?: number;
  /** intensity of the hemisphere fill light that keeps unlit scenes visible; default FILL_LIGHT_INTENSITY */
  readonly fillLightIntensity?: number;
}

/** Smallest half size of the plane drawn for an infinite MuJoCo plane, m. */
export const INFINITE_PLANE_MIN_HALF_SIZE = 5;
/**
 * three.js (r155+) uses physical light units: a light of intensity 1 gives 1/pi of what MuJoCo's (OpenGL
 * fixed-function style) light of the same colour gives with a Lambert/Phong material. Lights are scaled by pi
 * so that MuJoCo's colours keep their meaning.
 */
export const LIGHT_SCALE = Math.PI;
/** Default intensity of the hemisphere fill light (about 30% of a MuJoCo light of colour 1). */
export const FILL_LIGHT_INTENSITY = 1.0;
/** MuJoCo's defaults for a geom without material (mjsMaterial defaults). */
export const DEFAULT_SPECULAR = 0.5;
export const DEFAULT_SHININESS = 0.5;
/** OpenGL specular exponent of shininess 1 (MuJoCo maps shininess 0..1 to an exponent 0..128). */
export const MAX_SHININESS_EXPONENT = 128;

/** Tessellation of the primitives: modest, the Quest renders in a browser. */
export const SEGMENTS = {
  sphere: [24, 16],
  capsule: { cap: 6, radial: 16 },
  cylinder: 24,
} as const;

/** Names of geoms on the world body that count as the floor even if they are not planes. */
const FLOOR_NAME = /floor|ground/i;

/** The three.js objects of one built scene, indexable like the manifest. */
export interface BuiltScene {
  readonly manifest: SceneManifest;
  /** the scene content in RCS axes; add it under the robot-frame node */
  readonly root: THREE.Group;
  /** one group per manifest body, same index; their pose is the body's world pose */
  readonly bodies: readonly THREE.Group[];
  /** one mesh per manifest geom, same index; its pose is the geom's pose in the body frame */
  readonly geoms: readonly THREE.Mesh[];
  /** geoms that count as the world floor (see `isFloorGeom`); hidden in AR by default */
  readonly floors: readonly THREE.Mesh[];
  /** lights built from the manifest (one per active manifest light) */
  readonly lights: readonly THREE.Light[];
  /** triangles of all geoms (a shared mesh counts once per geom that uses it) */
  readonly triangles: number;
  /** distinct geometries, materials and textures owned by this scene (released by `dispose`) */
  readonly resources: { readonly geometries: number; readonly materials: number; readonly textures: number };
  /** Shows or hides the floor geoms: hidden while `inXr` unless `showFloorInXr`. */
  setXrMode(inXr: boolean, showFloorInXr?: boolean): void;
  /** Removes the root from its parent and releases geometries, materials, textures and images. */
  dispose(): void;
}

// ---------------------------------------------------------------------------------------------------------
// geometry
// ---------------------------------------------------------------------------------------------------------

/** Half size used for a plane axis: MuJoCo's size, or `infinite` when it is 0 (infinite plane). */
function planeHalf(size: number, infinite: number): number {
  return size > 0 ? size : infinite;
}

/** BufferGeometry of a mesh asset: attributes are views on the asset's arrays (no copy). */
export function meshGeometry(asset: MeshAsset): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(asset.vertices, 3));
  geometry.setIndex(new THREE.BufferAttribute(asset.faces, 1));
  if (asset.normals !== null) geometry.setAttribute("normal", new THREE.BufferAttribute(asset.normals, 3));
  else geometry.computeVertexNormals();
  if (asset.uvs !== null) geometry.setAttribute("uv", new THREE.BufferAttribute(asset.uvs, 2));
  geometry.computeBoundingSphere();
  geometry.name = `mesh:${asset.id.slice(0, 12)}`;
  return geometry;
}

/**
 * The geometry of a primitive geom in the geom frame (exporter docstring): planes in the xy plane facing +z,
 * capsule and cylinder axes along z (three.js builds them along y; the +90 degree rotation about x is baked
 * into the geometry so that the mesh's pose is exactly the geom's pose), the ellipsoid as a unit sphere (the
 * mesh is scaled, see `buildScene`).
 */
export function primitiveGeometry(geom: GeomSpec, infinitePlaneHalf: number): THREE.BufferGeometry {
  const [s0, s1] = geom.size;
  switch (geom.type) {
    case "plane":
      return new THREE.PlaneGeometry(2 * planeHalf(s0, infinitePlaneHalf), 2 * planeHalf(s1, infinitePlaneHalf));
    case "box":
      return new THREE.BoxGeometry(2 * s0, 2 * s1, 2 * geom.size[2]);
    case "sphere":
      return new THREE.SphereGeometry(s0, SEGMENTS.sphere[0], SEGMENTS.sphere[1]);
    case "ellipsoid":
      return new THREE.SphereGeometry(1, SEGMENTS.sphere[0], SEGMENTS.sphere[1]);
    case "capsule":
      return new THREE.CapsuleGeometry(s0, 2 * s1, SEGMENTS.capsule.cap, SEGMENTS.capsule.radial).rotateX(Math.PI / 2);
    case "cylinder":
      return new THREE.CylinderGeometry(s0, s0, 2 * s1, SEGMENTS.cylinder).rotateX(Math.PI / 2);
    case "mesh":
      throw new RangeError("mesh geoms use the mesh asset, not a primitive");
  }
}

/** Multiplies the texture coordinates of `geometry` by (`u`, `v`) in place. */
function scaleUvs(geometry: THREE.BufferGeometry, u: number, v: number): void {
  const uv = geometry.getAttribute("uv") as THREE.BufferAttribute | undefined;
  if (uv === undefined) return;
  for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * u, uv.getY(i) * v);
  uv.needsUpdate = true;
}

/** Number of triangles drawn for `geometry`. */
export function triangleCount(geometry: THREE.BufferGeometry): number {
  const index = geometry.getIndex();
  return Math.floor((index !== null ? index.count : geometry.getAttribute("position").count) / 3);
}

/**
 * Whether a geom counts as the world floor: a plane (MuJoCo allows planes only on static bodies, and they
 * are drawn as large finite planes), or a geom on the world body whose name contains "floor" or "ground".
 * In AR the real floor is visible through passthrough, and a drawn floor would hide it.
 */
export function isFloorGeom(geom: GeomSpec): boolean {
  return geom.type === "plane" || (geom.body === 0 && FLOOR_NAME.test(geom.name));
}

// ---------------------------------------------------------------------------------------------------------
// materials and textures
// ---------------------------------------------------------------------------------------------------------

/** The parts of a material the builder needs; a geom without material uses `geomMaterialSpec`. */
export type MaterialLike = Pick<MaterialSpec, "rgba" | "specular" | "shininess" | "emission" | "texture" | "texrepeat">;

/** The material MuJoCo uses for a geom without one: its rgba with the default specular and shininess. */
export function geomMaterialSpec(rgba: GeomSpec["rgba"]): MaterialLike {
  return { rgba, specular: DEFAULT_SPECULAR, shininess: DEFAULT_SHININESS, emission: 0, texture: null, texrepeat: [1, 1] };
}

/**
 * A three.js texture for a decoded image. The image is decoded with its rows flipped (texture-decode.ts:
 * `imageOrientation: "flipY"`), because the exporter's UVs have their origin at the bottom-left of the image
 * (OpenGL convention, v' = 1 - v); ImageBitmaps ignore `texture.flipY`, so it is false here. Colours are
 * sRGB; MuJoCo repeats textures, so both wrap modes repeat.
 */
export function createTexture(image: DecodedImage, repeat: readonly [number, number] = [1, 1]): THREE.Texture {
  const texture = new THREE.Texture(image.source);
  texture.flipY = false;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(repeat[0], repeat[1]);
  texture.anisotropy = 4;
  texture.needsUpdate = true;
  return texture;
}

/**
 * A Phong material for a MuJoCo material. Phong rather than MeshStandardMaterial because MuJoCo's own
 * renderer uses the OpenGL fixed-function (Blinn-)Phong model, so specular, shininess and emission map one
 * to one, and because Phong is cheaper per fragment on the Quest's mobile GPU. Reflectance needs an
 * environment map or a mirror pass and is not drawn.
 *
 * - colour: `rgba` as sRGB; the texture (if any) is modulated by it, as in MuJoCo;
 * - alpha < 1: transparent, without depth writes (so that what lies behind stays visible); a PNG texture
 *   (exported only when it has an alpha channel) also makes the material transparent;
 * - specular: grey of that value; shininess: exponent `128 * shininess` as in MuJoCo;
 * - emission: MuJoCo adds `emission * colour` (times the texture); here emissive colour = rgb, intensity =
 *   emission, and the texture as emissive map.
 */
export function createMaterial(
  spec: MaterialLike,
  map: THREE.Texture | null = null,
  mapHasAlpha = false,
): THREE.MeshPhongMaterial {
  const [r, g, b, a] = spec.rgba;
  const material = new THREE.MeshPhongMaterial();
  material.color.setRGB(r, g, b, THREE.SRGBColorSpace);
  material.opacity = a;
  material.transparent = a < 1 || mapHasAlpha;
  material.depthWrite = a >= 1;
  material.specular.setRGB(spec.specular, spec.specular, spec.specular, THREE.SRGBColorSpace);
  material.shininess = spec.shininess * MAX_SHININESS_EXPONENT;
  if (spec.emission > 0) {
    material.emissive.setRGB(r, g, b, THREE.SRGBColorSpace);
    material.emissiveIntensity = spec.emission;
    if (map !== null) material.emissiveMap = map;
  }
  if (map !== null) material.map = map;
  return material;
}

// ---------------------------------------------------------------------------------------------------------
// lights
// ---------------------------------------------------------------------------------------------------------

/** three.js `decay` for MuJoCo's attenuation (constant, linear, quadratic): 0 none, 1 linear, 2 quadratic. */
export function lightDecay(attenuation: LightSpec["attenuation"]): number {
  if (attenuation[2] > 0) return 2;
  if (attenuation[1] > 0) return 1;
  return 0;
}

/** Spot cone half angle (rad) for MuJoCo's cutoff in degrees; three.js allows at most pi/2. */
export function spotAngle(cutoff: number): number {
  return (Math.min(cutoff, 90) * Math.PI) / 180;
}

/** Spot penumbra for MuJoCo's spot exponent (0: hard edge; larger exponents concentrate the beam). */
export function spotPenumbra(exponent: number): number {
  return Math.min(1, exponent / 32);
}

/**
 * A three.js light for a MuJoCo light, in the frame of its body (the caller adds it to the body group).
 * Directional and spot lights get a target at `pos + dir`, which is returned as well and must be added to
 * the same group. Shadows are not drawn (performance budget of the Quest).
 */
export function createLight(spec: LightSpec): { light: THREE.Light; target: THREE.Object3D | null } {
  const color = new THREE.Color(spec.diffuse[0], spec.diffuse[1], spec.diffuse[2]);
  let light: THREE.DirectionalLight | THREE.SpotLight | THREE.PointLight;
  switch (spec.type) {
    case "directional":
      light = new THREE.DirectionalLight(color, LIGHT_SCALE);
      break;
    case "spot":
      light = new THREE.SpotLight(
        color,
        LIGHT_SCALE,
        0,
        spotAngle(spec.cutoff),
        spotPenumbra(spec.exponent),
        lightDecay(spec.attenuation),
      );
      break;
    case "point":
      light = new THREE.PointLight(color, LIGHT_SCALE, 0, lightDecay(spec.attenuation));
      break;
  }
  light.name = spec.name;
  light.position.set(spec.pos[0], spec.pos[1], spec.pos[2]);
  light.castShadow = false;
  if (light instanceof THREE.PointLight) return { light, target: null };
  const target = light.target;
  target.name = `${spec.name}:target`;
  target.position.set(spec.pos[0] + spec.dir[0], spec.pos[1] + spec.dir[1], spec.pos[2] + spec.dir[2]);
  return { light, target };
}

/** Sum of the ambient colours of the active lights (MuJoCo adds them up). */
export function ambientColor(lights: readonly LightSpec[]): THREE.Color {
  const c = new THREE.Color(0, 0, 0);
  for (const l of lights) if (l.active) c.add(new THREE.Color(l.ambient[0], l.ambient[1], l.ambient[2]));
  return c;
}

// ---------------------------------------------------------------------------------------------------------
// the scene
// ---------------------------------------------------------------------------------------------------------

function missing(kind: string, id: string): Error {
  return new RangeError(`${kind} asset ${id} is not available`);
}

/**
 * Builds the scene. `meshes` must hold every mesh asset and `images` every texture image of the manifest
 * (throws RangeError otherwise; the transfer checks this before). Bodies start at `BodySpec.pos`/`rot`.
 */
export function buildScene(
  manifest: SceneManifest,
  meshes: ReadonlyMap<string, MeshAsset>,
  images: ReadonlyMap<string, DecodedImage>,
  options: BuildOptions = {},
): BuiltScene {
  const infiniteHalf = options.infinitePlaneHalfSize ?? Math.max(INFINITE_PLANE_MIN_HALF_SIZE, 10 * manifest.extent);
  const geometries = new Set<THREE.BufferGeometry>();
  const materials = new Set<THREE.Material>();
  const textures = new Set<THREE.Texture>();
  const usedImages = new Set<DecodedImage>();

  const root = new THREE.Group();
  root.name = `mujoco-scene:${manifest.name}`;
  root.userData.sceneId = manifest.scene_id;

  const bodies = manifest.bodies.map((spec, i) => {
    const group = new THREE.Group();
    group.name = spec.name;
    group.userData.bodyIndex = i;
    group.position.set(spec.pos[0], spec.pos[1], spec.pos[2]);
    group.quaternion.set(spec.rot[0], spec.rot[1], spec.rot[2], spec.rot[3]);
    root.add(group);
    return group;
  });
  const body = (index: number): THREE.Group => {
    const group = bodies[index];
    if (group === undefined) throw new RangeError(`body index ${String(index)} out of range`);
    return group;
  };

  // one texture per (texture asset, texrepeat); clones share the image (and the GPU upload)
  const textureCache = new Map<string, THREE.Texture>();
  const textureFor = (id: string, repeat: readonly [number, number]): THREE.Texture => {
    const key = `${id}:${String(repeat[0])}:${String(repeat[1])}`;
    let texture = textureCache.get(key);
    if (texture === undefined) {
      const image = images.get(id);
      if (image === undefined) throw missing("texture", id);
      usedImages.add(image);
      texture = createTexture(image, repeat);
      texture.name = `texture:${id.slice(0, 12)}`;
      textureCache.set(key, texture);
      textures.add(texture);
    }
    return texture;
  };
  const textureHasAlpha = (id: string | null): boolean => id !== null && images.get(id)?.hasAlpha === true;

  const manifestMaterials: (THREE.MeshPhongMaterial | undefined)[] = [];
  const rgbaMaterials = new Map<string, THREE.MeshPhongMaterial>();
  const materialFor = (geom: GeomSpec): THREE.MeshPhongMaterial => {
    if (geom.material !== null) {
      let material = manifestMaterials[geom.material];
      if (material === undefined) {
        const spec = manifest.materials[geom.material];
        if (spec === undefined) throw new RangeError(`material index ${String(geom.material)} out of range`);
        const map = spec.texture === null ? null : textureFor(spec.texture, spec.texrepeat);
        material = createMaterial(spec, map, textureHasAlpha(spec.texture));
        material.name = spec.name;
        manifestMaterials[geom.material] = material;
        materials.add(material);
      }
      return material;
    }
    const key = `rgba:${geom.rgba.join(",")}`;
    let material = rgbaMaterials.get(key);
    if (material === undefined) {
      material = createMaterial(geomMaterialSpec(geom.rgba));
      material.name = key;
      rgbaMaterials.set(key, material);
      materials.add(material);
    }
    return material;
  };

  const meshGeometries = new Map<string, THREE.BufferGeometry>();
  const geometryFor = (geom: GeomSpec): THREE.BufferGeometry => {
    if (geom.type === "mesh") {
      const id = geom.mesh;
      if (id === null) throw new RangeError(`mesh geom ${geom.name} has no mesh id`);
      let geometry = meshGeometries.get(id);
      if (geometry === undefined) {
        const asset = meshes.get(id);
        if (asset === undefined) throw missing("mesh", id);
        geometry = meshGeometry(asset);
        meshGeometries.set(id, geometry);
        geometries.add(geometry);
      }
      return geometry;
    }
    const geometry = primitiveGeometry(geom, infiniteHalf);
    // texuniform: the texture repeats per metre instead of once per object (MuJoCo); for planes, whose UVs
    // span the plane once, that means scaling the UVs by the plane's size
    const spec = geom.material === null ? undefined : manifest.materials[geom.material];
    if (geom.type === "plane" && spec?.texture != null && spec.texuniform) {
      scaleUvs(geometry, 2 * planeHalf(geom.size[0], infiniteHalf), 2 * planeHalf(geom.size[1], infiniteHalf));
    }
    geometries.add(geometry);
    return geometry;
  };

  let triangles = 0;
  const floors: THREE.Mesh[] = [];
  const geoms = manifest.geoms.map((spec, i) => {
    const mesh = new THREE.Mesh(geometryFor(spec), materialFor(spec));
    mesh.name = spec.name;
    mesh.userData.geomIndex = i;
    mesh.position.set(spec.pos[0], spec.pos[1], spec.pos[2]);
    mesh.quaternion.set(spec.rot[0], spec.rot[1], spec.rot[2], spec.rot[3]);
    if (spec.type === "ellipsoid") mesh.scale.set(spec.size[0], spec.size[1], spec.size[2]);
    body(spec.body).add(mesh);
    triangles += triangleCount(mesh.geometry);
    if (isFloorGeom(spec)) floors.push(mesh);
    return mesh;
  });

  const lights: THREE.Light[] = [];
  for (const spec of manifest.lights) {
    if (!spec.active) continue;
    const { light, target } = createLight(spec);
    const group = body(spec.body);
    group.add(light);
    if (target !== null) group.add(target);
    lights.push(light);
  }
  const ambient = new THREE.AmbientLight(ambientColor(manifest.lights), LIGHT_SCALE);
  ambient.name = "ambient";
  root.add(ambient);
  // fill light so that scenes without lights are visible (e.g. in passthrough); its "sky" is RCS +z
  const fill = new THREE.HemisphereLight(0xffffff, 0x444444, options.fillLightIntensity ?? FILL_LIGHT_INTENSITY);
  fill.name = "fill";
  fill.position.set(0, 0, 1);
  root.add(fill);

  let disposed = false;
  return {
    manifest,
    root,
    bodies,
    geoms,
    floors,
    lights,
    triangles,
    resources: { geometries: geometries.size, materials: materials.size, textures: textures.size },
    setXrMode(inXr: boolean, showFloorInXr = false): void {
      const visible = !inXr || showFloorInXr;
      for (const floor of floors) floor.visible = visible;
    },
    dispose(): void {
      if (disposed) return;
      disposed = true;
      root.removeFromParent();
      for (const g of geometries) g.dispose();
      for (const m of materials) m.dispose();
      for (const t of textures) t.dispose();
      for (const image of usedImages) image.close?.();
      for (const image of images.values()) if (!usedImages.has(image)) image.close?.();
    },
  };
}
