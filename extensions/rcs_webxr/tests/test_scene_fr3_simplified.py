"""Simplified export of the FR3 duo scene of the teleop example, checked against MuJoCo's original meshes.

The full scene at the default budget takes about 20-30 s without a warm cache, so it only runs with
``RCS_WEBXR_TEST_FULL_FR3=1``. The default run covers the grippers and wrist cameras of both arms (closed meshes,
finger parts with four instances) with a proportionally smaller budget.
"""

import os
import platform
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
from rcs_webxr.scene import DEFAULT_MAX_TRIANGLES, export_scene, pack_state
from rcs_webxr.types import MeshAsset
from scene_reconstruction import check_scene_geometry
from test_scene import moved_data
from test_scene_fr3 import fr3_model  # noqa: F401 - fixture
from test_scene_simplify import digest, rendered_from_manifest

#: digest of the FR3 duo export (groups 1 and 2, no budget) before simplification existed (Linux x86_64)
FR3_DIGEST = "8624c29df409cd16c583dc99e7205cb1a1296fc48717a4349319069f96def21c"
#: sampled surface distance allowed between a simplified mesh and MuJoCo's original (metres)
SURFACE_TOLERANCE = 2.5e-3

full = pytest.mark.skipif(
    os.environ.get("RCS_WEBXR_TEST_FULL_FR3") != "1", reason="full FR3 simplification: set RCS_WEBXR_TEST_FULL_FR3=1"
)


def body_names(model) -> list[str]:
    return [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(model.nbody)]


def check_export(model, export, budget: int) -> None:
    report = export.report
    print("\n" + report.summary())
    assert report.budget_met and report.rendered_triangles <= budget and not report.warnings
    assert report.rendered_triangles == rendered_from_manifest(export)
    simplified = [a for a in report.assets if a.simplified]
    assert simplified and all(a.error_max is not None and a.error_max <= 2e-3 for a in simplified)
    simplified_ids = {a.id for a in simplified}
    for asset in export.assets:
        if isinstance(asset, MeshAsset):
            assert np.isfinite(asset.vertices).all() and asset.normals is not None
            np.testing.assert_allclose(np.linalg.norm(asset.normals, axis=1), 1.0, atol=1e-5)
            if asset.id in simplified_ids:  # (MuJoCo's own meshes may contain zero-area faces)
                p = asset.vertices.astype(np.float64)[asset.faces.astype(np.int64)]
                assert (np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1) > 0).all()
    data = moved_data(model, seed=3)
    frame = pack_state(export.manifest, data, seq=0)
    assets = {a.id: a for a in export.assets}
    checked = check_scene_geometry(
        model, data, export.manifest, frame, assets, atol=2e-5, simplified_tolerance=SURFACE_TOLERANCE
    )
    assert checked == len(export.manifest.geoms)


def test_fr3_simplify_false_reproduces_the_previous_output(fr3_model):  # noqa: F811
    variants: list[dict[str, Any]] = [{"simplify": False}, {"max_triangles": None}]
    for kwargs in variants:
        export = export_scene(fr3_model, visible_geom_groups=[1, 2], **kwargs)
        assert export.report.rendered_triangles == 1_098_862 and export.report.triangles == 636_078
        if platform.system() == "Linux" and platform.machine() == "x86_64":
            assert digest(export) == FR3_DIGEST


def test_fr3_grippers_simplified_to_budget(fr3_model, tmp_path: Path):  # noqa: F811
    hidden = [n for n in body_names(fr3_model) if n.startswith(("robot", "duo_mount", "head"))]
    budget = 75_000
    start = time.perf_counter()
    export = export_scene(
        fr3_model,
        visible_geom_groups=[1, 2],
        no_rendered_objects=hidden,
        max_triangles=budget,
        mesh_cache_dir=tmp_path,
    )
    cold = time.perf_counter() - start
    assert export.report.rendered_triangles_before > 2 * budget
    check_export(fr3_model, export, budget)
    start = time.perf_counter()
    again = export_scene(
        fr3_model,
        visible_geom_groups=[1, 2],
        no_rendered_objects=hidden,
        max_triangles=budget,
        mesh_cache_dir=tmp_path,
    )
    print(f"cold export {cold:.2f} s, cached export {time.perf_counter() - start:.2f} s")
    assert again.report.simplify_cache_misses == 0 and digest(again) == digest(export)


@full
def test_fr3_duo_default_budget(fr3_model, tmp_path: Path):  # noqa: F811
    start = time.perf_counter()
    export = export_scene(fr3_model, visible_geom_groups=[1, 2], mesh_cache_dir=tmp_path)
    cold = time.perf_counter() - start
    assert export.report.rendered_triangles_before == 1_098_862
    check_export(fr3_model, export, DEFAULT_MAX_TRIANGLES)
    start = time.perf_counter()
    again = export_scene(fr3_model, visible_geom_groups=[1, 2], mesh_cache_dir=tmp_path)
    print(f"cold export {cold:.2f} s, cached export {time.perf_counter() - start:.2f} s")
    assert again.report.simplify_cache_misses == 0 and digest(again) == digest(export)
