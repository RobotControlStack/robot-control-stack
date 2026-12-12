"""Generates the scene fixtures of the browser end-to-end tests with the real Python exporter.

For a MuJoCo model it writes, into ``<out>/<name>/``:

* ``transfer.frames``: the scene transfer as the server sends it (``scene_begin``, one ``asset`` frame per id in
  ``manifest.assets``, ``scene_end``), encoded with ``rcs_webxr.protocol.encode``. Container format: per frame
  one byte kind (0 = text, 1 = binary), a little-endian uint32 length, then the frame bytes.
* ``state-initial.bin`` and ``state-moved.bin``: one encoded ``state`` frame each, for the model at ``qpos0`` and
  with all hinge and slide joints moved.
* ``expected.json``: ground truth from MuJoCo itself (``mjData.geom_xpos``/``geom_xmat``): the world pose of
  selected geoms in both configurations, plus counts the browser must reproduce.

Scenes:

* ``small``: a small MJCF with one geom of every type, a textured mesh and three lights (committed output).
* ``fr3-duo``: the two-arm FR3 scene of the teleop example (``rcs.envs.configs.EmptyWorldFR3Duo``, geom groups
  1 and 2) exported without mesh simplification (``simplify=False``), about 38 MB; generated on demand by the
  Playwright global setup, not committed.
* ``fr3-duo-simplified``: the same scene with mesh simplification at the exporter's default triangle budget.
  ``expected.json`` also holds the budget and the rendered triangle count the exporter reports.

Simplified meshes are cached on disk. The generator keeps that cache under the ignored ``generated/mesh_cache``
next to this file (``RCS_WEBXR_MESH_CACHE``, unless it is set already), so generating fixtures never writes to
the home directory.

Run with the worktree's virtualenv (rcs-core, mujoco and rcs_webxr installed)::

    .venv/bin/python extensions/rcs_webxr/web/tests/fixtures/generate_scene_fixtures.py small --out DIR
    .venv/bin/python extensions/rcs_webxr/web/tests/fixtures/generate_scene_fixtures.py fr3-duo fr3-duo-simplified
"""

from __future__ import annotations

import argparse
import json
import os
import struct
import tempfile
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from PIL import Image
from rcs_webxr import protocol
from rcs_webxr.scene import export_scene, pack_state
from rcs_webxr.types import MeshAsset, SceneManifest, TextureAsset

SMALL_SCENE_ID = 7
FR3_SCENE_ID = 11
FR3_SIMPLIFIED_SCENE_ID = 12
SCENES = ("small", "fr3-duo", "fr3-duo-simplified")
#: environment variable of the exporter's mesh cache directory (rcs_webxr.mesh_simplify.CACHE_ENV_VAR)
MESH_CACHE_ENV = "RCS_WEBXR_MESH_CACHE"
#: the mesh cache of generated fixtures: inside the ignored ``generated`` directory, never in the home directory
DEFAULT_MESH_CACHE = Path(__file__).resolve().parent / "generated" / "mesh_cache"
#: geoms of the FR3 scene whose poses are checked (evenly spaced over all geoms)
FR3_CHECKED_GEOMS = 40

# A tetrahedron with texture coordinates: a textured mesh with explicit UVs.
SMALL_XML = """
<mujoco model="small">
  <compiler texturedir="{texdir}"/>
  <asset>
    <texture name="quadrants" type="2d" file="quadrants.png"/>
    <texture name="checker" type="2d" builtin="checker" width="64" height="64" rgb1="0.9 0.9 0.9" rgb2="0.3 0.3 0.3"/>
    <material name="photo" texture="quadrants" specular="0.2"/>
    <material name="grid" texture="checker" texrepeat="4 4" texuniform="true"/>
    <material name="red" rgba="0.9 0.1 0.1 1" specular="0.5" shininess="0.6"/>
    <material name="glass" rgba="0.2 0.4 0.9 0.5"/>
    <mesh name="tetra" vertex="0 0 0  0.12 0 0  0 0.12 0  0 0 0.12"
          face="0 2 1  0 1 3  0 3 2  1 2 3"
          texcoord="0 0  1 0  0 1  1 1"/>
  </asset>
  <worldbody>
    <light name="sun" directional="true" pos="0 0 3" dir="0 0.3 -1" diffuse="0.6 0.6 0.6" ambient="0.1 0.1 0.1"/>
    <light name="spot" pos="0.6 -0.6 1.2" dir="-0.5 0.5 -1" cutoff="40" exponent="8" diffuse="0.5 0.5 0.4"/>
    <geom name="floor" type="plane" size="0 0 0.05" material="grid" group="1"/>
    <body name="base" pos="0 0 0.1">
      <geom name="base_box" type="box" size="0.15 0.1 0.05" material="red" group="1"/>
      <body name="arm" pos="0 0 0.1">
        <joint name="shoulder" type="hinge" axis="0 1 0"/>
        <geom name="arm_capsule" type="capsule" fromto="0 0 0 0 0 0.3" size="0.03" rgba="0.8 0.8 0.2 1" group="1"/>
        <light name="lamp" pos="0 0 0.35" attenuation="1 0.5 0" diffuse="0.3 0.3 0.3" mode="fixed"/>
        <body name="forearm" pos="0 0 0.3">
          <joint name="elbow" type="hinge" axis="1 0 0"/>
          <geom name="forearm_cylinder" type="cylinder" size="0.025 0.1" pos="0 0.1 0" euler="90 0 0"
                rgba="0.2 0.8 0.2 1" group="1"/>
          <geom name="hand_sphere" type="sphere" size="0.04" pos="0 0.22 0" material="glass" group="1"/>
          <geom name="hand_ellipsoid" type="ellipsoid" size="0.02 0.05 0.03" pos="0.06 0.2 0" euler="0 30 0"
                rgba="0.9 0.5 0.1 1" group="1"/>
          <geom name="tool_mesh" type="mesh" mesh="tetra" pos="-0.05 0.2 0.02" euler="20 0 45" material="photo"
                group="2"/>
        </body>
      </body>
    </body>
    <body name="crate" pos="0.4 0.3 0.1" euler="0 0 25">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <geom name="crate_mesh" type="mesh" mesh="tetra" material="photo" group="1"/>
      <geom name="hidden_group" type="sphere" size="0.05" group="4"/>
    </body>
  </worldbody>
</mujoco>
"""


def write_quadrants_png(path: Path) -> None:
    """A 64x64 image with four coloured quadrants (red top-left), so a flipped texture shows."""
    pixels = np.zeros((64, 64, 3), dtype=np.uint8)
    pixels[:32, :32] = (230, 40, 40)
    pixels[:32, 32:] = (40, 200, 40)
    pixels[32:, :32] = (40, 60, 230)
    pixels[32:, 32:] = (240, 220, 40)
    Image.fromarray(pixels, mode="RGB").save(path)


def small_model() -> mujoco.MjModel:
    with tempfile.TemporaryDirectory() as tmp:
        write_quadrants_png(Path(tmp) / "quadrants.png")
        return mujoco.MjModel.from_xml_string(SMALL_XML.format(texdir=tmp))


def fr3_model() -> mujoco.MjModel:
    from rcs.envs.configs import EmptyWorldFR3Duo
    from rcs.sim.composer import ModelComposer

    scene = EmptyWorldFR3Duo()
    cfg = scene.config()
    cfg.headless = True
    cfg.camera_cfgs = {}
    composer = scene.create_model(cfg)
    assert isinstance(composer, ModelComposer)
    return composer.spec.compile()


def moved_data(model: mujoco.MjModel, seed: int) -> mujoco.MjData:
    """Data with every hinge and slide joint moved to a random value within its range (or +-1)."""
    data = mujoco.MjData(model)
    rng = np.random.default_rng(seed)
    for j in range(model.njnt):
        if int(model.jnt_type[j]) not in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
            continue
        lo, hi = model.jnt_range[j] if model.jnt_limited[j] else (-1.0, 1.0)
        data.qpos[model.jnt_qposadr[j]] = rng.uniform(lo + 0.25 * (hi - lo), hi - 0.25 * (hi - lo))
    mujoco.mj_forward(model, data)
    return data


def geom_world(data: mujoco.MjData, geom_id: int) -> dict[str, list[float]]:
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, data.geom_xmat[geom_id])
    return {"pos": [float(v) for v in data.geom_xpos[geom_id]], "rot": [float(v) for v in (*quat[1:], quat[0])]}


def match_geoms(model: mujoco.MjModel, manifest: SceneManifest, groups: list[int]) -> list[int]:
    """MuJoCo geom id of each manifest geom (the exporter keeps model order among the exported geoms)."""
    candidates = [g for g in range(model.ngeom) if int(model.geom_group[g]) in groups]
    ids: list[int] = []
    it = iter(candidates)
    for spec in manifest.geoms:
        for g in it:
            if int(model.geom_bodyid[g]) == spec.body and np.allclose(model.geom_pos[g], spec.pos, atol=1e-6):
                ids.append(g)
                break
        else:
            msg = f"no MuJoCo geom for manifest geom {spec.name!r}"
            raise RuntimeError(msg)
    return ids


def write_frames(path: Path, frames: list[str | bytes]) -> None:
    with path.open("wb") as f:
        for frame in frames:
            data = frame.encode("utf-8") if isinstance(frame, str) else frame
            f.write(struct.pack("<BI", 0 if isinstance(frame, str) else 1, len(data)))
            f.write(data)


def mesh_cache_dir() -> Path:
    """The mesh cache directory: ``$RCS_WEBXR_MESH_CACHE`` (set to the fixtures' own cache if unset)."""
    os.environ.setdefault(MESH_CACHE_ENV, str(DEFAULT_MESH_CACHE))
    return Path(os.environ[MESH_CACHE_ENV])


def generate(name: str, out: Path, models: dict[str, mujoco.MjModel] | None = None) -> dict[str, Any]:
    """Writes the fixture ``name`` into ``out / name``; ``models`` caches compiled models between scenes."""
    models = {} if models is None else models
    simplify = False
    if name == "small":
        model, groups, scene_id, checked = small_model(), [0, 1, 2], SMALL_SCENE_ID, None
    elif name in ("fr3-duo", "fr3-duo-simplified"):
        if "fr3" not in models:
            models["fr3"] = fr3_model()
        model, groups, checked = models["fr3"], [1, 2], FR3_CHECKED_GEOMS
        simplify = name == "fr3-duo-simplified"
        scene_id = FR3_SIMPLIFIED_SCENE_ID if simplify else FR3_SCENE_ID
    else:
        msg = f"unknown scene {name}"
        raise ValueError(msg)
    if simplify:
        # the exporter's default triangle budget, with the cache in the fixtures' directory
        export = export_scene(model, visible_geom_groups=groups, scene_id=scene_id, mesh_cache_dir=mesh_cache_dir())
    else:
        export = export_scene(model, visible_geom_groups=groups, scene_id=scene_id, simplify=False, max_triangles=None)
    manifest = export.manifest
    initial = mujoco.MjData(model)
    mujoco.mj_forward(model, initial)
    moved = moved_data(model, seed=5)

    frames: list[str | bytes] = [protocol.encode(protocol.SceneBegin(manifest=manifest))]
    frames += [protocol.encode(protocol.Asset(asset=a)) for a in export.assets]
    frames.append(protocol.encode(protocol.SceneEnd(scene_id=scene_id)))
    target = out / name
    target.mkdir(parents=True, exist_ok=True)
    write_frames(target / "transfer.frames", frames)
    for label, data in (("initial", initial), ("moved", moved)):
        frame = pack_state(manifest, data, seq=1 if label == "initial" else 2)
        encoded = protocol.encode(protocol.State(frame=frame))
        assert isinstance(encoded, bytes)
        (target / f"state-{label}.bin").write_bytes(encoded)

    model_ids = match_geoms(model, manifest, groups)
    indices = list(range(len(manifest.geoms)))
    if checked is not None and len(indices) > checked:
        indices = sorted({round(i * (len(indices) - 1) / (checked - 1)) for i in range(checked)})
    meshes = {a.id: a for a in export.assets if isinstance(a, MeshAsset)}
    moved_bodies = [
        b
        for b in range(model.nbody)
        if np.linalg.norm(moved.xpos[b] - initial.xpos[b]) > 0.01
        or abs(abs(float(np.dot(moved.xquat[b], initial.xquat[b]))) - 1) > 1e-4
    ]
    expected: dict[str, Any] = {
        "scene_id": scene_id,
        "name": manifest.name,
        "bodies": len(manifest.bodies),
        "geoms": len(manifest.geoms),
        "materials": len(manifest.materials),
        "lights": sum(1 for light in manifest.lights if light.active),
        "meshes": len(meshes),
        "textures": sum(1 for a in export.assets if isinstance(a, TextureAsset)),
        "assets": list(manifest.assets),
        "mesh_geom_triangles": sum(
            int(meshes[g.mesh].faces.shape[0]) for g in manifest.geoms if g.type == "mesh" and g.mesh is not None
        ),
        "primitive_geoms": sum(1 for g in manifest.geoms if g.type != "mesh"),
        "report_triangles": export.report.triangles,
        "simplified": simplify,
        "max_triangles": export.report.max_triangles,
        "rendered_triangles": export.report.rendered_triangles,
        "rendered_triangles_before": export.report.rendered_triangles_before,
        "budget_met": export.report.budget_met,
        "moved_bodies": moved_bodies,
        "checked_geoms": [
            {
                "index": i,
                "name": manifest.geoms[i].name,
                "type": manifest.geoms[i].type,
                "body": manifest.geoms[i].body,
                "initial": geom_world(initial, model_ids[i]),
                "moved": geom_world(moved, model_ids[i]),
            }
            for i in indices
        ],
    }
    (target / "expected.json").write_text(json.dumps(expected, indent=1) + "\n")
    return expected


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("scenes", nargs="+", choices=SCENES, metavar="scene", help=f"one of {', '.join(SCENES)}")
    parser.add_argument("--out", type=Path, default=Path(__file__).parent)
    args = parser.parse_args()
    models: dict[str, mujoco.MjModel] = {}
    for scene in args.scenes:
        expected = generate(scene, args.out, models)
        print(
            f"{scene}: {expected['bodies']} bodies, {expected['geoms']} geoms, {len(expected['assets'])} assets, "
            f"{expected['rendered_triangles']} rendered triangles (budget {expected['max_triangles']}) "
            f"-> {args.out / scene}"
        )


if __name__ == "__main__":
    main()
