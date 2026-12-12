import * as THREE from "three";
import { describe, expect, it, vi } from "vitest";

import {
  DEFAULT_SHININESS,
  DEFAULT_SPECULAR,
  FILL_LIGHT_INTENSITY,
  INFINITE_PLANE_MIN_HALF_SIZE,
  LIGHT_SCALE,
  MAX_SHININESS_EXPONENT,
  SEGMENTS,
  buildScene,
  createMaterial,
  createTexture,
  geomMaterialSpec,
  isFloorGeom,
  lightDecay,
  meshGeometry,
  primitiveGeometry,
  spotAngle,
  spotPenumbra,
  triangleCount,
} from "../../../src/scene/builder";
import type { BuiltScene } from "../../../src/scene/builder";
import { DECODE_OPTIONS, decodeTexture } from "../../../src/scene/texture-decode";
import type { CreateImageBitmap } from "../../../src/scene/texture-decode";
import {
  ALPHA_TEXTURE_ID,
  FakeImage,
  MESH_ID,
  TEXTURE_ID,
  geom,
  material,
  meshAsset,
  sceneImages,
  sceneManifest,
  sceneMeshes,
  textureAsset,
} from "./scene-fixtures";

function build(): { scene: BuiltScene; images: Map<string, FakeImage> } {
  const images = sceneImages();
  return { scene: buildScene(sceneManifest(), sceneMeshes(), images), images };
}

function geomByName(scene: BuiltScene, name: string): THREE.Mesh {
  const mesh = scene.geoms.find((g) => g.name === name);
  if (mesh === undefined) throw new Error(`no geom ${name}`);
  return mesh;
}

/** The constructor parameters three.js keeps on its primitive geometries. */
function paramsOf(g: THREE.BufferGeometry): Record<string, unknown> {
  return (g as unknown as { parameters: Record<string, unknown> }).parameters;
}

function bbox(geometry: THREE.BufferGeometry): THREE.Box3 {
  geometry.computeBoundingBox();
  return geometry.boundingBox ?? new THREE.Box3();
}

function expectVec(v: THREE.Vector3, expected: readonly number[], digits = 6): void {
  expect(v.x).toBeCloseTo(expected[0] ?? NaN, digits);
  expect(v.y).toBeCloseTo(expected[1] ?? NaN, digits);
  expect(v.z).toBeCloseTo(expected[2] ?? NaN, digits);
}

/** World position of `obj` relative to the scene root (i.e. in RCS world coordinates). */
function rcsPosition(scene: BuiltScene, obj: THREE.Object3D): THREE.Vector3 {
  scene.root.updateMatrixWorld(true);
  const p = obj.getWorldPosition(new THREE.Vector3());
  return scene.root.worldToLocal(p);
}

describe("primitive geometry", () => {
  it("builds planes in the xy plane facing +z, infinite planes as large finite ones", () => {
    const plane = primitiveGeometry(geom({ type: "plane", size: [0.5, 0.25, 0] }), 30);
    expect(plane).toBeInstanceOf(THREE.PlaneGeometry);
    const box = bbox(plane);
    expectVec(box.min, [-0.5, -0.25, 0]);
    expectVec(box.max, [0.5, 0.25, 0]);
    expect(plane.getAttribute("normal").getZ(0)).toBe(1);
    const infinite = primitiveGeometry(geom({ type: "plane", size: [0, 2, 0] }), 30);
    expectVec(bbox(infinite).max, [30, 2, 0]);
  });

  it("builds boxes with full sizes", () => {
    const g = primitiveGeometry(geom({ type: "box", size: [0.1, 0.2, 0.3] }), 1);
    expect(paramsOf(g)).toMatchObject({ width: 0.2, height: 0.4, depth: 0.6 });
  });

  it("builds spheres and unit spheres for ellipsoids", () => {
    const s = primitiveGeometry(geom({ type: "sphere", size: [0.05, 0, 0] }), 1);
    expect(paramsOf(s)).toMatchObject({ radius: 0.05, widthSegments: SEGMENTS.sphere[0], heightSegments: SEGMENTS.sphere[1] });
    const e = primitiveGeometry(geom({ type: "ellipsoid", size: [0.1, 0.2, 0.3] }), 1);
    expect(paramsOf(e).radius).toBe(1);
  });

  it("builds capsules and cylinders along z (three.js builds them along y)", () => {
    const capsule = primitiveGeometry(geom({ type: "capsule", size: [0.05, 0.1, 0] }), 1);
    expect(paramsOf(capsule)).toMatchObject({ radius: 0.05, height: 0.2 });
    const cb = bbox(capsule);
    expectVec(cb.max, [0.05, 0.05, 0.15], 3);
    expectVec(cb.min, [-0.05, -0.05, -0.15], 3);
    const cylinder = primitiveGeometry(geom({ type: "cylinder", size: [0.04, 0.2, 0] }), 1);
    expect(paramsOf(cylinder)).toMatchObject({ radiusTop: 0.04, radiusBottom: 0.04, height: 0.4 });
    const yb = bbox(cylinder);
    expect(yb.max.z).toBeCloseTo(0.2, 6);
    expect(yb.min.z).toBeCloseTo(-0.2, 6);
    expect(yb.max.x).toBeCloseTo(0.04, 3);
    // the +90 degree rotation about x maps three's +y onto +z (not -z): the top cap's normal points up
    const normals = cylinder.getAttribute("normal");
    const positions = cylinder.getAttribute("position");
    for (let i = 0; i < positions.count; i++) {
      if (positions.getZ(i) > 0.19 && Math.abs(normals.getZ(i)) > 0.99) expect(normals.getZ(i)).toBeCloseTo(1, 6);
    }
  });

  it("refuses to build a mesh geom as a primitive", () => {
    expect(() => primitiveGeometry(geom({ type: "mesh", size: [0, 0, 0] }), 1)).toThrow(RangeError);
  });
});

describe("mesh geometry", () => {
  it("uses the asset's arrays without copying", () => {
    const asset = meshAsset();
    const g = meshGeometry(asset);
    expect(g.getAttribute("position").array).toBe(asset.vertices);
    expect(g.getIndex()?.array).toBe(asset.faces);
    expect(g.getAttribute("normal").array).toBe(asset.normals);
    expect(g.getAttribute("uv").array).toBe(asset.uvs);
    expect(g.getAttribute("uv").itemSize).toBe(2);
    expect(triangleCount(g)).toBe(4);
    expect(g.boundingSphere).not.toBeNull();
  });

  it("computes vertex normals when the asset has none", () => {
    const asset = meshAsset(MESH_ID, false);
    const g = meshGeometry(asset);
    const normals = g.getAttribute("normal");
    expect(normals.count).toBe(4);
    const n = new THREE.Vector3().fromBufferAttribute(normals, 1);
    expect(n.length()).toBeCloseTo(1, 6);
    expect(g.getAttribute("uv")).toBeUndefined();
  });

  it("counts triangles of non-indexed geometry", () => {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(18), 3));
    expect(triangleCount(g)).toBe(2);
  });
});

describe("buildScene", () => {
  it("creates one flat group per body at its initial world pose", () => {
    const { scene } = build();
    expect(scene.bodies.map((b) => b.name)).toEqual(["world", "base", "link"]);
    for (const b of scene.bodies) expect(b.parent).toBe(scene.root);
    expectVec(scene.bodies[1]?.position ?? new THREE.Vector3(), [1, 0, 0]);
    expect(scene.bodies[1]?.quaternion.z).toBeCloseTo(Math.SQRT1_2, 6);
    expect(scene.bodies[2]?.userData.bodyIndex).toBe(2);
    expect(scene.root.userData.sceneId).toBe(7);
  });

  it("attaches geoms to their body with their local pose", () => {
    const { scene } = build();
    expect(scene.geoms).toHaveLength(10);
    const box = geomByName(scene, "box");
    expect(box.parent).toBe(scene.bodies[1]);
    expectVec(box.position, [0.1, 0, 0]);
    // body at (1, 0, 0) rotated 90 degrees about z: the local x offset becomes +y in the world
    expectVec(rcsPosition(scene, box), [1, 0.1, 0]);
    const meshB = geomByName(scene, "mesh_b");
    expect(meshB.parent).toBe(scene.bodies[2]);
    expectVec(rcsPosition(scene, meshB), [1, 0, 0.6]);
    expect(geomByName(scene, "capsule").quaternion.z).toBeCloseTo(Math.SQRT1_2, 6);
    expect(geomByName(scene, "floor").parent).toBe(scene.bodies[0]);
    expect(box.userData.geomIndex).toBe(2);
  });

  it("scales ellipsoids and keeps other geoms unscaled", () => {
    const { scene } = build();
    expectVec(geomByName(scene, "ellipsoid").scale, [0.1, 0.2, 0.3]);
    expectVec(geomByName(scene, "sphere").scale, [1, 1, 1]);
  });

  it("shares one geometry per mesh asset and counts triangles per geom", () => {
    const { scene } = build();
    expect(geomByName(scene, "mesh_a").geometry).toBe(geomByName(scene, "mesh_b").geometry);
    const expected = scene.geoms.reduce((sum, g) => sum + triangleCount(g.geometry), 0);
    expect(scene.triangles).toBe(expected);
    // 7 primitives + 2 distinct meshes
    expect(scene.resources.geometries).toBe(9);
  });

  it("sizes infinite planes from the model extent or the option", () => {
    const { scene } = build();
    const half = Math.max(INFINITE_PLANE_MIN_HALF_SIZE, 12);
    expect(bbox(geomByName(scene, "floor").geometry).max.x).toBeCloseTo(half, 6);
    const custom = buildScene(sceneManifest(), sceneMeshes(), sceneImages(), { infinitePlaneHalfSize: 3 });
    expect(bbox(geomByName(custom, "floor").geometry).max.x).toBeCloseTo(3, 6);
  });

  it("repeats a texuniform texture per metre on planes", () => {
    const custom = buildScene(sceneManifest(), sceneMeshes(), sceneImages(), { infinitePlaneHalfSize: 3 });
    const uv = geomByName(custom, "floor").geometry.getAttribute("uv");
    let maxU = 0;
    for (let i = 0; i < uv.count; i++) maxU = Math.max(maxU, uv.getX(i));
    expect(maxU).toBeCloseTo(6, 6);
    // a plane without texture keeps its 0..1 coordinates
    const tableUv = geomByName(custom, "table").geometry.getAttribute("uv");
    let tableMax = 0;
    for (let i = 0; i < tableUv.count; i++) tableMax = Math.max(tableMax, tableUv.getX(i));
    expect(tableMax).toBe(1);
  });

  it("maps materials and shares them by index", () => {
    const { scene } = build();
    const red = geomByName(scene, "box").material as THREE.MeshPhongMaterial;
    expect(red).toBeInstanceOf(THREE.MeshPhongMaterial);
    expect(red.name).toBe("red");
    expect(red.color.getHexString(THREE.SRGBColorSpace)).toBe("ff0000");
    expect(red.shininess).toBeCloseTo(0.25 * MAX_SHININESS_EXPONENT);
    expect(red.emissiveIntensity).toBe(0.5);
    expect(red.emissive.getHexString(THREE.SRGBColorSpace)).toBe("ff0000");
    expect(geomByName(scene, "mesh_a").material).toBe(geomByName(scene, "mesh_b").material);
    // geoms without material share one material per rgba, with MuJoCo's default specular and shininess
    const grey = geomByName(scene, "capsule").material as THREE.MeshPhongMaterial;
    expect(geomByName(scene, "cylinder").material).toBe(grey);
    expect(grey.shininess).toBeCloseTo(DEFAULT_SHININESS * MAX_SHININESS_EXPONENT);
    expect(grey.specular.getHexString(THREE.SRGBColorSpace)).toBe(new THREE.Color().setRGB(DEFAULT_SPECULAR, DEFAULT_SPECULAR, DEFAULT_SPECULAR, THREE.SRGBColorSpace).getHexString(THREE.SRGBColorSpace));
    const translucent = geomByName(scene, "sphere").material as THREE.MeshPhongMaterial;
    expect(translucent.transparent).toBe(true);
    expect(translucent.opacity).toBe(0.5);
    expect(translucent.depthWrite).toBe(false);
    expect(grey.transparent).toBe(false);
    expect(grey.depthWrite).toBe(true);
    // red, photo, grid, glass, two rgba materials (grey, translucent red)
    expect(scene.resources.materials).toBe(6);
  });

  it("textures materials with one texture per repeat, sharing the image", () => {
    const { scene, images } = build();
    const photo = geomByName(scene, "mesh_a").material as THREE.MeshPhongMaterial;
    const grid = geomByName(scene, "floor").material as THREE.MeshPhongMaterial;
    expect(photo.map).not.toBeNull();
    expect(photo.map?.image).toBe(images.get(TEXTURE_ID)?.source);
    expect(grid.map?.image).toBe(images.get(TEXTURE_ID)?.source);
    expect(photo.map).not.toBe(grid.map);
    expect([photo.map?.repeat.x, photo.map?.repeat.y]).toEqual([2, 3]);
    expect([grid.map?.repeat.x, grid.map?.repeat.y]).toEqual([4, 4]);
    expect(photo.transparent).toBe(false);
    const glass = geomByName(scene, "bare").material as THREE.MeshPhongMaterial;
    expect(glass.map?.image).toBe(images.get(ALPHA_TEXTURE_ID)?.source);
    expect(glass.transparent).toBe(true);
    expect(scene.resources.textures).toBe(3);
  });

  it("builds the active lights on their bodies plus ambient and fill light", () => {
    const { scene } = build();
    expect(scene.lights.map((l) => l.name)).toEqual(["sun", "spot", "bulb"]);
    const sun = scene.lights[0] as THREE.DirectionalLight;
    expect(sun).toBeInstanceOf(THREE.DirectionalLight);
    expect(sun.parent).toBe(scene.bodies[0]);
    expect(sun.target.parent).toBe(scene.bodies[0]);
    expectVec(sun.target.position, [0, 0, 2]);
    expect(sun.intensity).toBe(LIGHT_SCALE);
    const spot = scene.lights[1] as THREE.SpotLight;
    expect(spot.parent).toBe(scene.bodies[2]);
    expectVec(spot.target.position, [1, 0, 1]);
    expect(spot.angle).toBeCloseTo(Math.PI / 6);
    expect(spot.decay).toBe(2);
    const bulb = scene.lights[2] as THREE.PointLight;
    expect(bulb).toBeInstanceOf(THREE.PointLight);
    expect(bulb.decay).toBe(1);
    expect(bulb.parent).toBe(scene.bodies[1]);
    const ambient = scene.root.getObjectByName("ambient") as THREE.AmbientLight;
    // the inactive light's ambient does not count
    expect(ambient.color.r).toBeCloseTo(0.1 + 0.1 + 0.2, 6);
    expect(ambient.color.g).toBeCloseTo(0.2, 6);
    const fill = scene.root.getObjectByName("fill") as THREE.HemisphereLight;
    expect(fill.intensity).toBe(FILL_LIGHT_INTENSITY);
    expectVec(fill.position, [0, 0, 1]);
  });

  it("hides floor geoms in AR unless asked to show them", () => {
    const { scene } = build();
    expect(scene.floors.map((f) => f.name)).toEqual(["floor", "table"]);
    scene.setXrMode(true);
    expect(scene.floors.every((f) => !f.visible)).toBe(true);
    expect(geomByName(scene, "box").visible).toBe(true);
    scene.setXrMode(true, true);
    expect(scene.floors.every((f) => f.visible)).toBe(true);
    scene.setXrMode(true);
    scene.setXrMode(false);
    expect(scene.floors.every((f) => f.visible)).toBe(true);
  });

  it("disposes geometries, materials, textures and images and detaches the root", () => {
    const parent = new THREE.Group();
    const { scene, images } = build();
    parent.add(scene.root);
    const disposed = { geometry: 0, material: 0, texture: 0 };
    const seen = new Set<object>();
    scene.root.traverse((o) => {
      if (o instanceof THREE.Mesh) {
        const g = o.geometry as THREE.BufferGeometry;
        const m = o.material as THREE.MeshPhongMaterial;
        if (!seen.has(g)) {
          seen.add(g);
          g.addEventListener("dispose", () => (disposed.geometry += 1));
        }
        if (!seen.has(m)) {
          seen.add(m);
          m.addEventListener("dispose", () => (disposed.material += 1));
          if (m.map !== null && !seen.has(m.map)) {
            seen.add(m.map);
            m.map.addEventListener("dispose", () => (disposed.texture += 1));
          }
        }
      }
    });
    scene.dispose();
    expect(scene.root.parent).toBeNull();
    expect(disposed).toEqual({ geometry: 9, material: 6, texture: 3 });
    expect([...images.values()].map((i) => i.closed)).toEqual([1, 1]);
    scene.dispose();
    expect([...images.values()].map((i) => i.closed)).toEqual([1, 1]);
  });

  it("closes images that no material used", () => {
    const images = sceneImages();
    const extra = new FakeImage();
    images.set("f".repeat(64), extra);
    buildScene(sceneManifest(), sceneMeshes(), images).dispose();
    expect(extra.closed).toBe(1);
  });

  it("throws for missing assets and bad indices", () => {
    const meshes = sceneMeshes();
    meshes.delete(MESH_ID);
    expect(() => buildScene(sceneManifest(), meshes, sceneImages())).toThrow(/mesh asset .* is not available/);
    const images = sceneImages();
    images.delete(TEXTURE_ID);
    expect(() => buildScene(sceneManifest(), sceneMeshes(), images)).toThrow(/texture asset/);
    const m = sceneManifest();
    expect(() => buildScene({ ...m, geoms: [geom({ type: "box", size: [1, 1, 1], body: 9 })] }, new Map(), new Map())).toThrow(
      /body index 9/,
    );
    expect(() =>
      buildScene({ ...m, geoms: [geom({ type: "box", size: [1, 1, 1], material: 9 })] }, new Map(), new Map()),
    ).toThrow(/material index 9/);
    expect(() => buildScene({ ...m, geoms: [geom({ type: "mesh", size: [0, 0, 0] })] }, new Map(), new Map())).toThrow(/no mesh id/);
  });
});

describe("materials, textures and lights", () => {
  it("creates sRGB repeating textures that do not flip (the bitmap is decoded flipped)", () => {
    const t = createTexture(new FakeImage(), [2, 5]);
    expect(t.flipY).toBe(false);
    expect(t.colorSpace).toBe(THREE.SRGBColorSpace);
    expect(t.wrapS).toBe(THREE.RepeatWrapping);
    expect(t.wrapT).toBe(THREE.RepeatWrapping);
    expect([t.repeat.x, t.repeat.y]).toEqual([2, 5]);
    expect(createTexture(new FakeImage()).repeat.x).toBe(1);
  });

  it("uses the emissive map only with emission", () => {
    const map = createTexture(new FakeImage());
    const plain = createMaterial(material({ texture: TEXTURE_ID }), map);
    expect(plain.emissiveMap).toBeNull();
    expect(plain.map).toBe(map);
    const glowing = createMaterial(material({ emission: 2, rgba: [0, 1, 0, 1] }), map);
    expect(glowing.emissiveMap).toBe(map);
    expect(glowing.emissiveIntensity).toBe(2);
    expect(createMaterial(geomMaterialSpec([0.2, 0.3, 0.4, 1])).map).toBeNull();
  });

  it("maps attenuation and spot parameters", () => {
    expect(lightDecay([1, 0, 0])).toBe(0);
    expect(lightDecay([1, 0.1, 0])).toBe(1);
    expect(lightDecay([1, 0.1, 0.1])).toBe(2);
    expect(spotAngle(45)).toBeCloseTo(Math.PI / 4);
    expect(spotAngle(180)).toBeCloseTo(Math.PI / 2);
    expect(spotPenumbra(0)).toBe(0);
    expect(spotPenumbra(16)).toBe(0.5);
    expect(spotPenumbra(100)).toBe(1);
  });

  it("counts planes and world-body geoms named floor or ground as floor", () => {
    expect(isFloorGeom(geom({ type: "plane", size: [1, 1, 0], body: 3 }))).toBe(true);
    expect(isFloorGeom(geom({ type: "box", size: [1, 1, 0.01], body: 0, name: "Ground_box" }))).toBe(true);
    expect(isFloorGeom(geom({ type: "box", size: [1, 1, 0.01], body: 0, name: "table" }))).toBe(false);
    expect(isFloorGeom(geom({ type: "box", size: [1, 1, 0.01], body: 2, name: "floor" }))).toBe(false);
  });
});

describe("decodeTexture", () => {
  it("decodes the bytes with flipped rows and reports alpha for PNG", async () => {
    const close = vi.fn();
    const create = vi.fn<CreateImageBitmap>((blob) =>
      Promise.resolve({ width: 4, height: 2, close, blob } as unknown as ImageBitmap),
    );
    const png = await decodeTexture(textureAsset(ALPHA_TEXTURE_ID, "png"), create);
    expect(png.hasAlpha).toBe(true);
    expect([png.width, png.height]).toEqual([4, 2]);
    const [blob, options] = create.mock.calls[0] ?? [];
    expect(blob?.type).toBe("image/png");
    expect(blob?.size).toBe(8);
    expect(options).toBe(DECODE_OPTIONS);
    expect(DECODE_OPTIONS.imageOrientation).toBe("flipY");
    png.close?.();
    expect(close).toHaveBeenCalledOnce();
    const jpeg = await decodeTexture(textureAsset(), create);
    expect(jpeg.hasAlpha).toBe(false);
    expect(create.mock.calls[1]?.[0].type).toBe("image/jpeg");
  });

  it("uses the global createImageBitmap by default", async () => {
    const fake = vi.fn(() => Promise.resolve({ width: 1, height: 1, close: () => undefined } as unknown as ImageBitmap));
    vi.stubGlobal("createImageBitmap", fake);
    try {
      const image = await decodeTexture(textureAsset());
      expect(image.width).toBe(1);
      expect(fake).toHaveBeenCalledOnce();
    } finally {
      vi.unstubAllGlobals();
    }
  });
});
