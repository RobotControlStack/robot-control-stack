"""Mesh simplification to a triangle budget in :func:`rcs_webxr.scene.export_scene` (synthetic scenes)."""

import hashlib
import logging
import platform
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
from rcs_webxr import protocol
from rcs_webxr.mesh_simplify import CACHE_ENV_VAR
from rcs_webxr.scene import DEFAULT_MAX_TRIANGLES, AssetReport, export_scene, pack_state
from rcs_webxr.types import MeshAsset
from scene_reconstruction import check_scene_geometry
from test_mesh_simplify import box, check_valid, icosphere, torus
from test_scene import moved_data
from test_scene_meshes import fmt, mesh_xml, write_assets

#: digest of the scene of test_scene_meshes.py as exported before simplification existed (Linux x86_64)
MESHES_DIGEST = "25d808b073ec80757432d1ca33796e5a103feb259941a7db600137814c8a494d"


def digest(export) -> str:
    """SHA-256 over the encoded scene_begin message and all asset frames."""
    begin = protocol.encode(protocol.SceneBegin(manifest=export.manifest))
    assert isinstance(begin, str)
    h = hashlib.sha256(begin.encode())
    for a in export.assets:
        frame = protocol.encode(protocol.Asset(asset=a))
        assert isinstance(frame, bytes)
        h.update(frame)
    return h.hexdigest()


def rendered_from_manifest(export) -> int:
    meshes = {a.id: a for a in export.assets if isinstance(a, MeshAsset)}
    return sum(len(meshes[g.mesh].faces) for g in export.manifest.geoms if g.mesh)


def textured_sphere_obj(n_lat: int = 24, n_lon: int = 48, radius: float = 0.05) -> str:
    """UV sphere with texture coordinates as an OBJ file (2 * n_lon * (n_lat - 1) faces)."""
    lines, faces = [], []
    for i in range(n_lat + 1):
        for j in range(n_lon + 1):
            theta, phi = np.pi * i / n_lat, 2 * np.pi * j / n_lon
            x, y, z = np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)
            lines += [
                f"v {radius * x:.9g} {radius * y:.9g} {radius * z:.9g}",
                f"vt {j / n_lon:.9g} {1 - i / n_lat:.9g}",
            ]
    idx = lambda i, j: i * (n_lon + 1) + j + 1  # noqa: E731
    for i in range(n_lat):
        for j in range(n_lon):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            if i > 0:
                faces.append(f"f {a}/{a} {b}/{b} {d}/{d}")
            if i < n_lat - 1:
                faces.append(f"f {b}/{b} {c}/{c} {d}/{d}")
    return "\n".join(lines + faces) + "\n"


def budget_xml(tmp_path: Path) -> str:
    (tmp_path / "textured.obj").write_text(textured_sphere_obj())
    sv, sf = icosphere(4, radius=0.08)  # 5120 faces
    tv, tf = torus(64, 32)  # 4096 faces
    bv, bf = box(20)  # 4800 faces
    return f"""
<mujoco model="budget">
  <compiler meshdir="{tmp_path}" texturedir="{tmp_path}"/>
  <asset>
    <mesh name="sphere" vertex="{fmt(sv)}" face="{fmt(sf)}"/>
    <mesh name="torus" vertex="{fmt(tv)}" face="{fmt(tf)}"/>
    <mesh name="torus_copy" vertex="{fmt(tv)}" face="{fmt(tf)}"/>
    <mesh name="box" vertex="{fmt(bv)}" face="{fmt(bf)}"/>
    <mesh name="tet" vertex="0 0 0 0.1 0 0 0 0.1 0 0 0 0.1"/>
    <mesh name="textured" file="textured.obj"/>
    <texture name="checker" type="2d" builtin="checker" width="32" height="32" rgb1="1 1 1" rgb2="0 0 0"/>
    <material name="checker" texture="checker"/>
  </asset>
  <worldbody>
    <body name="a" pos="0.2 0.1 0.3" euler="20 -30 40">
      <joint type="hinge" axis="1 0 0"/>
      <geom name="sphere1" type="mesh" mesh="sphere"/>
      <geom name="sphere2" type="mesh" mesh="sphere" pos="0.3 0 0"/>
      <geom name="sphere3" type="mesh" mesh="sphere" pos="0 0.3 0" euler="0 90 0"/>
      <geom name="torus" type="mesh" mesh="torus" pos="0.1 0.2 -0.1" euler="30 40 50"/>
      <body name="b" pos="0.1 0 0" euler="0 0 60">
        <joint type="ball"/>
        <geom name="torus_copy" type="mesh" mesh="torus_copy"/>
        <geom name="box" type="mesh" mesh="box" pos="0 0 0.3"/>
        <geom name="tet" type="mesh" mesh="tet"/>
        <geom name="textured" type="mesh" mesh="textured" material="checker" pos="0 -0.2 0"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""


@pytest.fixture()
def model(tmp_path: Path) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(budget_xml(tmp_path))


@pytest.fixture(autouse=True)
def cache_dir(tmp_path: Path, monkeypatch) -> Path:
    path = tmp_path / "mesh_cache"
    monkeypatch.setenv(CACHE_ENV_VAR, str(path))  # nothing in this module writes to the home directory
    return path


def mesh_reports(export) -> dict[str, AssetReport]:
    return {a.name: a for a in export.report.assets if a.kind == "mesh"}


def test_default_budget_and_small_scenes_are_untouched(model, cache_dir):
    assert 150_000 <= DEFAULT_MAX_TRIANGLES <= 250_000
    plain = export_scene(model, max_triangles=None)
    report = plain.report
    # torus and torus_copy are one asset with two geoms, the sphere has three
    assert report.rendered_triangles == report.triangles + 2 * 5120 + 4096
    default = export_scene(model)  # under the default budget: identical, nothing simplified
    assert digest(default) == digest(plain) and not any(a.simplified for a in default.report.assets)
    assert default.report.budget_met and default.report.triangle_ratio == 1.0 and not cache_dir.exists()


def test_simplify_false_reproduces_the_previous_output(tmp_path, model, cache_dir):
    write_assets(tmp_path)
    meshes = mujoco.MjModel.from_xml_string(mesh_xml(tmp_path))
    variants: list[dict[str, Any]] = [{"simplify": False}, {}, {"max_triangles": 10, "simplify": False}]
    for kwargs in [*variants, {"max_triangles": None}]:
        export = export_scene(meshes, **kwargs)
        if platform.system() == "Linux" and platform.machine() == "x86_64":
            assert digest(export) == MESHES_DIGEST, kwargs
    unsimplified = export_scene(model, max_triangles=1000, simplify=False)
    assert digest(unsimplified) == digest(export_scene(model, max_triangles=None))
    assert not unsimplified.report.budget_met and unsimplified.report.over_budget
    assert not cache_dir.exists()


def test_budget_is_met_on_rendered_triangles(model, caplog):
    budget = 12_000
    with caplog.at_level(logging.INFO, logger="rcs_webxr.scene"):
        export = export_scene(model, max_triangles=budget)
    report = export.report
    print("\n" + report.summary())
    assert report.budget_met and not report.over_budget
    assert budget * 0.9 <= report.rendered_triangles <= budget
    assert report.rendered_triangles == rendered_from_manifest(export)
    assert report.rendered_triangles_before == export_scene(model, max_triangles=None).report.rendered_triangles
    assert report.triangle_ratio == pytest.approx(report.rendered_triangles / report.rendered_triangles_before)
    assert report.triangles < report.triangles_before
    assert report.simplify_seconds > 0 and report.simplify_cache_misses > 0 and report.simplify_cache_hits == 0
    assert report.warnings == () and "simplified 3 meshes" in caplog.text
    reports = mesh_reports(export)
    for name in ("sphere", "torus", "box"):
        r = reports[name]
        assert r.original_triangles is not None and r.original_bytes is not None
        assert r.simplified and r.original_triangles > r.triangles and r.original_bytes > r.bytes
        assert r.error_max is not None and r.error_mean is not None and r.error_max >= r.error_mean
        assert r.original_vertices is not None
    assert reports["sphere"].instances == 3 and reports["torus"].instances == 2
    assert report.max_simplify_error == max(r.error_max for r in reports.values() if r.error_max is not None)
    # never simplified: the small tetrahedron and the textured mesh (counted against the budget first)
    assert not reports["tet"].simplified and not reports["textured"].simplified
    textured = next(a for a in export.assets if isinstance(a, MeshAsset) and a.uvs is not None)
    assert len(textured.faces) == 2 * 48 * 23
    for a in export.assets:
        if isinstance(a, MeshAsset) and a.uvs is None and len(a.faces) > 4:
            check_valid(a)
    text = report.summary()
    assert "rendered triangles" in text and "(from 5120 triangles" in text and "budget 12000, met" in text


def test_allocation_follows_instances_and_size(model):
    reports = mesh_reports(export_scene(model, max_triangles=12_000))
    sphere, torus_r = reports["sphere"], reports["torus"]
    # proportional to triangles x instances x size: per original triangle, the sphere (3 geoms, 0.28 m
    # bounding box diagonal) keeps more than the torus (2 geoms, 0.27 m)
    assert sphere.original_triangles is not None and torus_r.original_triangles is not None
    assert sphere.triangles / sphere.original_triangles > torus_r.triangles / torus_r.original_triangles


def test_deduplication_and_determinism(model, tmp_path):
    first = export_scene(model, max_triangles=12_000)
    geoms = {g.name: g for g in first.manifest.geoms}
    assert geoms["torus"].mesh == geoms["torus_copy"].mesh  # identical input meshes: one simplified asset
    assert geoms["sphere1"].mesh == geoms["sphere2"].mesh == geoms["sphere3"].mesh
    assert len(first.manifest.assets) == len(set(first.manifest.assets)) == len(first.assets)
    assert list(first.manifest.assets) == [a.id for a in first.assets]
    assert {g.mesh for g in first.manifest.geoms if g.mesh} <= set(first.manifest.assets)
    uncached = export_scene(model, max_triangles=12_000, mesh_cache=False)
    other_dir = export_scene(model, max_triangles=12_000, mesh_cache_dir=tmp_path / "other")
    assert digest(first) == digest(uncached) == digest(other_dir)
    assert uncached.report.simplify_cache_hits == uncached.report.simplify_cache_misses == 0
    for a in first.assets:
        back = protocol.decode(protocol.encode(protocol.Asset(asset=a)), direction="to_browser")
        assert isinstance(back, protocol.Asset) and back.asset == a


def test_cache_makes_the_second_export_cheap(model, cache_dir):
    first = export_scene(model, max_triangles=12_000)
    files = sorted(cache_dir.glob("*.npz"))
    assert files and first.report.simplify_cache_misses == len(files)
    second = export_scene(model, max_triangles=12_000)
    assert second.report.simplify_cache_misses == 0 and second.report.simplify_cache_hits > 0
    assert digest(second) == digest(first)
    files[0].write_bytes(b"corrupt")
    third = export_scene(model, max_triangles=12_000)
    assert third.report.simplify_cache_misses == 1 and digest(third) == digest(first)


def test_geometry_matches_mujoco_after_simplification(model):
    data = moved_data(model, seed=4)
    export = export_scene(model, max_triangles=12_000)
    frame = pack_state(export.manifest, data, seq=0)
    assets = {a.id: a for a in export.assets}
    checked = check_scene_geometry(model, data, export.manifest, frame, assets, atol=2e-5, simplified_tolerance=2e-3)
    assert checked == len(export.manifest.geoms) == 8


def test_floor_and_unreachable_budget_warn(model, caplog):
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.scene"):
        export = export_scene(model, max_triangles=3000, min_triangles_per_mesh=1000)
    report = export.report
    assert not report.budget_met and report.over_budget
    reports = mesh_reports(export)
    # every simplified mesh is at about the floor; textured (2208) and small meshes are kept
    for name in ("sphere", "torus", "box"):
        assert 950 <= reports[name].triangles <= 1050
    assert report.rendered_triangles == pytest.approx(4 + 2208 + 6 * 1000, abs=6 * 50)
    (warning,) = report.warnings
    assert "more than the budget of 3000" in warning and "after simplification" in warning
    assert "textured or small meshes: 2212" in warning and "floor of 1000" in warning
    assert warning in caplog.text
    small_floor = export_scene(model, max_triangles=4000, min_triangles_per_mesh=200).report
    assert small_floor.rendered_triangles > 4000  # textured mesh alone is 2208 rendered, sphere floor 3 x 200
    assert mesh_reports(export_scene(model, max_triangles=6000, min_triangles_per_mesh=5000))["box"].simplified is False


def test_max_simplify_error_limits_simplification(model):
    loose = mesh_reports(export_scene(model, max_triangles=8000))
    tight_export = export_scene(model, max_triangles=8000, max_simplify_error=1e-4)
    tight = mesh_reports(tight_export)
    for r in tight.values():
        assert r.error_max is None or r.error_max <= 1e-4
    assert tight["sphere"].triangles > loose["sphere"].triangles  # backed off or not simplified at all
    assert tight["box"].simplified  # flat sides simplify without error
    assert not tight_export.report.budget_met and "max_simplify_error=0.0001" in tight_export.report.warnings[0]


def test_invalid_arguments(model):
    with pytest.raises(ValueError, match="min_triangles_per_mesh"):
        export_scene(model, min_triangles_per_mesh=0)
