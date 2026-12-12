"""Unit tests of :mod:`rcs_webxr.mesh_simplify` on synthetic meshes generated here."""

import logging
import os
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
from rcs_webxr import mesh_simplify as ms
from rcs_webxr.mesh_simplify import (
    NORMAL_COS_THRESHOLD,
    BudgetItem,
    MeshCache,
    SimplifyParams,
    allocate_triangles,
    shade_mesh,
    simplify_mesh,
    surface_error,
    weld_positions,
)
from rcs_webxr.types import MeshAsset

# ---------------------------------------------------------------------------------------------------------------
# synthetic meshes (outward, counter-clockwise faces); also used by test_scene_simplify.py
# ---------------------------------------------------------------------------------------------------------------


def icosphere(subdivisions: int = 5, radius: float = 0.1) -> tuple[np.ndarray, np.ndarray]:
    """Subdivided icosahedron: ``20 * 4**subdivisions`` faces."""
    t = (1.0 + 5.0**0.5) / 2.0
    corners = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t)]
    corners += [(0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    faces = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2)]
    faces += [(10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11)]
    faces += [(6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [np.array(p, dtype=np.float64) / np.linalg.norm(p) for p in corners]
    for _ in range(subdivisions):
        mids: dict[tuple[int, int], int] = {}

        def mid(a: int, b: int, mids: dict[tuple[int, int], int] = mids) -> int:
            key = (min(a, b), max(a, b))
            if key not in mids:
                m = v[a] + v[b]
                v.append(m / np.linalg.norm(m))
                mids[key] = len(v) - 1
            return mids[key]

        new = []
        for a, b, c in faces:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            new += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        faces = new
    return np.array(v) * radius, np.array(faces, dtype=np.int64)


def torus(n_major: int = 128, n_minor: int = 64, major: float = 0.1, minor: float = 0.03):
    """Torus around z: ``2 * n_major * n_minor`` faces."""
    u = 2 * np.pi * np.arange(n_major) / n_major
    w = 2 * np.pi * np.arange(n_minor) / n_minor
    uu, ww = np.meshgrid(u, w, indexing="ij")
    r = major + minor * np.cos(ww)
    verts = np.stack([r * np.cos(uu), r * np.sin(uu), minor * np.sin(ww)], axis=-1).reshape(-1, 3)
    i, j = np.meshgrid(np.arange(n_major), np.arange(n_minor), indexing="ij")
    a = i * n_minor + j
    b = ((i + 1) % n_major) * n_minor + j
    c = ((i + 1) % n_major) * n_minor + (j + 1) % n_minor
    d = i * n_minor + (j + 1) % n_minor
    faces = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])
    return verts, faces


def box(n: int = 40, half: tuple[float, float, float] = (0.1, 0.05, 0.02)):
    """Box with each side split into ``n x n`` squares: ``12 * n * n`` faces, edge vertices shared."""
    verts, faces = [], []
    g = np.linspace(-1.0, 1.0, n + 1)
    offset = 0
    for axis in range(3):
        for sign in (1.0, -1.0):
            u_axis, v_axis = (axis + 1) % 3, (axis + 2) % 3
            uu, vv = np.meshgrid(g, g, indexing="ij")
            p = np.zeros((n + 1, n + 1, 3))
            p[..., axis] = sign
            p[..., u_axis] = uu
            p[..., v_axis] = vv * sign  # mirrors the -axis side so that it faces outward too
            verts.append(p.reshape(-1, 3))
            i, j = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
            a = offset + i * (n + 1) + j
            b, c, d = a + (n + 1), a + (n + 1) + 1, a + 1
            faces += [np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)]
            offset += (n + 1) ** 2
    v = np.concatenate(verts) * np.asarray(half)
    uniq, inverse = np.unique(np.round(v, 12), axis=0, return_inverse=True)
    return uniq, inverse.reshape(-1)[np.concatenate(faces)]


def face_normals(a: MeshAsset) -> np.ndarray:
    p = a.vertices.astype(np.float64)[a.faces.astype(np.int64)]
    n = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    return n / np.linalg.norm(n, axis=1, keepdims=True)


def outward_reference(kind: str, points: np.ndarray) -> np.ndarray:
    """Outward direction of the synthetic surface at ``points`` (for the winding checks)."""
    if kind == "torus":
        ring = points.copy()
        ring[:, 2] = 0
        ring *= 0.1 / np.linalg.norm(ring, axis=1, keepdims=True)
        return points - ring
    return points  # sphere and box are centred at the origin


SHAPES: dict[str, Callable[[], tuple[np.ndarray, np.ndarray]]] = {"sphere": icosphere, "torus": torus, "box": box}


@pytest.fixture(scope="module")
def shapes() -> dict[str, MeshAsset]:
    return {name: shade_mesh(*make()) for name, make in SHAPES.items()}


def check_valid(a: MeshAsset) -> None:
    """Index range, no NaN, no zero-area face, unit normals within the shading rule's cone of the face normal."""
    assert a.vertices.dtype == np.float32 and a.faces.dtype == np.uint32 and a.uvs is None
    assert int(a.faces.max()) < len(a.vertices) and np.isfinite(a.vertices).all()
    assert len(np.unique(a.faces.astype(np.int64))) == len(a.vertices)  # no unreferenced vertex
    p = a.vertices.astype(np.float64)[a.faces.astype(np.int64)]
    area2 = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1)
    assert (area2 > 0).all()
    f = np.sort(a.faces.astype(np.int64), axis=1)
    assert (f[:, 0] != f[:, 1]).all() and (f[:, 1] != f[:, 2]).all()
    assert a.normals is not None and np.isfinite(a.normals).all()
    np.testing.assert_allclose(np.linalg.norm(a.normals, axis=1), 1.0, atol=1e-5)
    cos = np.einsum("fkc,fc->fk", np.asarray(a.normals)[a.faces.astype(np.int64)], face_normals(a))
    assert (cos >= NORMAL_COS_THRESHOLD - 1e-5).all()


def check_outward(kind: str, a: MeshAsset) -> None:
    centroids = a.vertices.astype(np.float64)[a.faces.astype(np.int64)].mean(axis=1)
    assert (np.einsum("fc,fc->f", face_normals(a), outward_reference(kind, centroids)) > 0).all()


def bbox_drift(a: np.ndarray, b: np.ndarray) -> float:
    """Largest bounding box corner difference relative to the extent of ``b``."""
    extent = float(np.linalg.norm(b.max(axis=0) - b.min(axis=0)))
    return float(max(np.abs(a.min(axis=0) - b.min(axis=0)).max(), np.abs(a.max(axis=0) - b.max(axis=0)).max()) / extent)


# ---------------------------------------------------------------------------------------------------------------
# simplification
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("kind", list(SHAPES))
@pytest.mark.parametrize("target", [600, 2000, 5000])
def test_targets_validity_winding_and_error(shapes, kind, target):
    original = shapes[kind]
    result = simplify_mesh(original, target)
    a = result.asset
    assert result.original_triangles == len(original.faces) and result.target == target
    assert abs(len(a.faces) - target) <= 0.05 * target, (kind, len(a.faces))
    check_valid(a)
    check_outward(kind, a)
    assert bbox_drift(a.vertices, original.vertices) < 0.02
    extent = float(np.linalg.norm(np.ptp(original.vertices, axis=0)))
    assert 0 < result.error_max < 0.02 * extent
    assert 0 < result.error_mean < result.error_max
    # the reported error agrees with an independent measurement with other samples
    again = surface_error(a.vertices, a.faces, *weld_positions(original), samples=3000)
    assert again[0] == pytest.approx(result.error_max, rel=0.5)


def test_sphere_error_matches_geometry(shapes):
    result = simplify_mesh(shapes["sphere"], 1000)
    radii = np.linalg.norm(result.asset.vertices.astype(np.float64), axis=1)
    # vertices move off the sphere by at most the error (plus the fine mesh's own sagitta, < 0.02 mm)
    assert np.abs(radii - 0.1).max() <= result.error_max + 2e-5
    # smooth shading: one normal per vertex, close to radial
    radial = result.asset.vertices / radii[:, None]
    assert (np.einsum("vc,vc->v", np.asarray(result.asset.normals), radial) > 0.97).all()
    assert len(result.asset.vertices) == len(np.unique(result.asset.vertices, axis=0))  # nothing split


def test_box_keeps_flat_sides_and_sharp_edges(shapes):
    result = simplify_mesh(shapes["box"], 600)
    a = result.asset
    assert result.error_max < 1e-6  # planar sides: QEM removes the interior vertices exactly
    assert {tuple(np.round(n).astype(int)) for n in np.asarray(a.normals)} == {
        (1, 0, 0),
        (-1, 0, 0),
        (0, 1, 0),
        (0, -1, 0),
        (0, 0, 1),
        (0, 0, -1),
    }
    np.testing.assert_allclose(a.vertices.min(axis=0), (-0.1, -0.05, -0.02), atol=1e-7)
    np.testing.assert_allclose(a.vertices.max(axis=0), (0.1, 0.05, 0.02), atol=1e-7)


def test_simplification_is_deterministic(shapes):
    first = simplify_mesh(shapes["torus"], 1500)
    second = simplify_mesh(shade_mesh(*torus()), 1500)  # rebuilt input, same content
    assert first.asset.id == second.asset.id
    assert (first.error_max, first.error_mean) == (second.error_max, second.error_mean)
    code = (
        "from test_mesh_simplify import torus; from rcs_webxr.mesh_simplify import shade_mesh, simplify_mesh; "
        "print(simplify_mesh(shade_mesh(*torus()), 1500).asset.id)"
    )
    out = subprocess.run(
        [sys.executable, "-c", code], cwd=Path(__file__).parent, capture_output=True, text=True, check=True
    )
    assert out.stdout.strip() == first.asset.id


def test_textured_meshes_are_refused(shapes):
    a = shapes["sphere"]
    textured = MeshAsset(
        vertices=a.vertices, faces=a.faces, normals=a.normals, uvs=np.zeros((len(a.vertices), 2), np.float32)
    )
    with pytest.raises(ValueError, match="textured"):
        simplify_mesh(textured, 100)
    with pytest.raises(ValueError, match="target"):
        simplify_mesh(a, 0)


def test_target_above_the_count_only_cleans(shapes):
    a = shapes["box"]
    result = simplify_mesh(a, len(a.faces) + 10)
    assert len(result.asset.faces) == len(a.faces) and result.error_max < 1e-9


def test_weld_and_clean_drop_degenerate_and_duplicate_faces():
    verts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [2, 0, 0], [0, 0, 0], [5, 5, 5]], dtype=np.float32)
    faces = np.array([[0, 1, 2], [1, 3, 2], [0, 1, 4], [2, 1, 0], [0, 5, 1], [1, 3, 2]], dtype=np.uint32)
    asset = MeshAsset(vertices=verts, faces=faces, normals=None, uvs=None)
    wv, wf = weld_positions(asset)
    assert len(wv) == 6 and len(wf) == 5  # (0, 5, 1) collapses: vertex 5 is vertex 0
    cv, cf = ms._clean(wv, wf)
    # (0, 1, 4) has zero area (collinear), (2, 1, 0) and the second (1, 3, 2) repeat a vertex set
    assert len(cf) == 2 and len(cv) == 4
    np.testing.assert_array_equal(cf, [[0, 1, 2], [1, 3, 2]])


def test_shading_rule_flat_and_smooth():
    # a roof: two faces meeting at 90 degrees (flat, split) next to a nearly flat pair (smooth, shared)
    verts = np.array([[0, 0, 0], [1, 0, 1], [2, 0, 0], [0, 1, 0], [1, 1, 1], [2, 1, 0]], dtype=np.float64)
    faces = np.array([[0, 4, 1], [0, 3, 4], [1, 5, 2], [1, 4, 5]])
    a = shade_mesh(verts, faces)
    assert len(a.vertices) == 8  # the ridge vertices are split
    flat = shade_mesh(verts * (1, 1, 0.05), faces)
    assert len(flat.vertices) == 6  # 3 degrees: smooth
    check_valid(a)
    check_valid(flat)


# ---------------------------------------------------------------------------------------------------------------
# error measurement
# ---------------------------------------------------------------------------------------------------------------


def test_point_triangle_distance_regions():
    a, b, c = np.array([0.0, 0, 0]), np.array([1.0, 0, 0]), np.array([0.0, 1, 0])
    points = np.array(
        [[0.2, 0.2, 0.5], [-1, -1, 0], [2, -1, 0], [-1, 2, 0], [0.5, -1, 0], [-1, 0.5, 0], [1, 1, 0], [0.1, 0.1, 0]]
    )
    expected = [0.5, 2**0.5, 2**0.5, 2**0.5, 1.0, 1.0, 0.5**0.5, 0.0]
    n = len(points)
    got = ms._point_triangle_distance(points, np.tile(a, (n, 1)), np.tile(b, (n, 1)), np.tile(c, (n, 1)))
    np.testing.assert_allclose(got, expected, atol=1e-12)
    degenerate = ms._point_triangle_distance(points[:1], a[None], a[None], a[None])
    np.testing.assert_allclose(degenerate, [np.linalg.norm(points[0])])


def test_distance_field_is_exact(shapes):
    rng = np.random.default_rng(5)
    for kind in ("torus", "box"):
        v, f = weld_positions(shapes[kind])
        points = np.concatenate([rng.normal(scale=0.06, size=(300, 3)), rng.normal(scale=1.0, size=(5, 3))])
        got = ms._DistanceField(v, f).distances(points)
        t = v[f]
        brute = np.array(
            [
                ms._point_triangle_distance(np.broadcast_to(p, t[:, 0].shape), t[:, 0], t[:, 1], t[:, 2]).min()
                for p in points
            ]
        )
        np.testing.assert_allclose(got, brute, rtol=1e-12, atol=1e-15)


def test_surface_error_of_concentric_spheres():
    inner, faces = icosphere(4, radius=0.1)
    outer = inner * 1.01
    error_max, error_mean = surface_error(outer, faces, inner, faces)
    assert error_max == pytest.approx(0.001, rel=0.01)
    assert error_mean == pytest.approx(0.001, rel=0.05)


# ---------------------------------------------------------------------------------------------------------------
# cache
# ---------------------------------------------------------------------------------------------------------------


def test_cache_hit_miss_and_key(shapes, tmp_path):
    cache = MeshCache(tmp_path / "c")
    first = simplify_mesh(shapes["sphere"], 800, cache=cache)
    assert not first.cached and (cache.hits, cache.misses) == (0, 1)
    files = list((tmp_path / "c").glob("*.npz"))
    assert len(files) == 1 and not list((tmp_path / "c").glob("*.tmp"))
    second = simplify_mesh(shapes["sphere"], 800, cache=MeshCache(tmp_path / "c"))
    assert second.cached and second.asset == first.asset
    assert (second.error_max, second.error_mean, second.target) == (first.error_max, first.error_mean, 800)
    base = MeshCache.key(shapes["sphere"].id, 800, SimplifyParams())
    assert files[0].stem == base
    assert MeshCache.key(shapes["sphere"].id, 801, SimplifyParams()) != base
    assert MeshCache.key(shapes["torus"].id, 800, SimplifyParams()) != base
    assert MeshCache.key(shapes["sphere"].id, 800, SimplifyParams(aggressiveness=3.0)) != base
    assert ms.simplifier_version().startswith("fast-simplification==")


@pytest.mark.parametrize("damage", ["garbage", "truncated", "wrong_content"])
def test_corrupt_cache_entries_are_rebuilt(shapes, tmp_path, caplog, damage):
    cache = MeshCache(tmp_path)
    good = simplify_mesh(shapes["sphere"], 800, cache=cache)
    path = cache.path(MeshCache.key(shapes["sphere"].id, 800, SimplifyParams()))
    if damage == "garbage":
        path.write_bytes(b"not a zip file")
    elif damage == "truncated":
        path.write_bytes(path.read_bytes()[:100])
    else:  # a readable entry whose arrays do not hash to the stored id
        with np.load(path) as data:
            arrays = dict(data)
        arrays["vertices"] = arrays["vertices"] * 2
        with path.open("wb") as fh:
            np.savez(fh, **arrays)
    fresh = MeshCache(tmp_path)
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.mesh_simplify"):
        rebuilt = simplify_mesh(shapes["sphere"], 800, cache=fresh)
    assert "corrupt mesh cache entry" in caplog.text
    assert not rebuilt.cached and rebuilt.asset == good.asset and fresh.misses == 1
    assert simplify_mesh(shapes["sphere"], 800, cache=MeshCache(tmp_path)).cached  # rewritten


def test_unwritable_cache_only_warns(shapes, tmp_path, caplog):
    blocker = tmp_path / "file"
    blocker.write_text("")
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.mesh_simplify"):
        result = simplify_mesh(shapes["box"], 600, cache=MeshCache(blocker / "sub"))
    assert len(result.asset.faces) <= 630 and "could not write mesh cache entry" in caplog.text


def test_cache_directory_default_and_env(monkeypatch, tmp_path):
    monkeypatch.delenv(ms.CACHE_ENV_VAR, raising=False)
    assert MeshCache().directory == Path("~/.rcs/webxr/mesh_cache").expanduser()
    monkeypatch.setenv(ms.CACHE_ENV_VAR, str(tmp_path / "env"))
    assert MeshCache().directory == tmp_path / "env"
    assert MeshCache(tmp_path / "arg").directory == tmp_path / "arg"
    monkeypatch.setenv(ms.CACHE_ENV_VAR, "")
    assert ms.default_cache_dir() == Path(os.path.expanduser("~/.rcs/webxr/mesh_cache"))


# ---------------------------------------------------------------------------------------------------------------
# budget allocation
# ---------------------------------------------------------------------------------------------------------------


def rendered(items, targets) -> int:
    return sum(it.instances * targets[it.id] for it in items)


def test_allocation_is_proportional_to_triangles_instances_and_size():
    items = [
        BudgetItem("a", 10_000, weight=1 * 0.1, instances=1),
        BudgetItem("b", 10_000, weight=2 * 0.1, instances=2),  # twice as often
        BudgetItem("c", 10_000, weight=1 * 0.2, instances=1),  # twice as large
        BudgetItem("d", 20_000, weight=1 * 0.1, instances=1),  # twice the triangles
    ]
    targets = allocate_triangles(items, 15_000, 100)
    assert targets["b"] == pytest.approx(2 * targets["a"], abs=2)
    assert targets["c"] == pytest.approx(2 * targets["a"], abs=2)
    assert targets["d"] == pytest.approx(2 * targets["a"], abs=2)
    assert 15_000 - 6 <= rendered(items, targets) <= 15_000


def test_allocation_keeps_small_and_textured_meshes_and_caps_at_original():
    items = [
        BudgetItem("small", 900, weight=1.0, instances=3),
        BudgetItem("textured", 5000, weight=1.0, simplifiable=False),
        BudgetItem("big", 50_000, weight=1.0),
        BudgetItem("tiny_weight", 2_000, weight=1e-6),
        BudgetItem("important", 2_000, weight=1e6),  # its share is above its count: capped, rest re-shared
    ]
    targets = allocate_triangles(items, 20_000, 1000)
    assert targets["small"] == 900 and targets["textured"] == 5000 and targets["important"] == 2000
    assert targets["tiny_weight"] == 1000  # floor
    assert targets["big"] == 20_000 - 2700 - 5000 - 2000 - 1000
    assert rendered(items, targets) == 20_000


def test_allocation_iterates_when_floors_bind():
    # first pass: equal weights give each of the five small meshes ~1/20 of the budget, below the floor of 2000;
    # they are fixed at the floor and the big mesh gets the rest
    items = [BudgetItem(f"s{i}", 3000, weight=0.01) for i in range(5)] + [BudgetItem("big", 100_000, weight=1.0)]
    targets = allocate_triangles(items, 30_000, 2000)
    assert all(targets[f"s{i}"] == 2000 for i in range(5))
    assert targets["big"] == 20_000


def test_allocation_impossible_budget_gives_floors():
    items = [BudgetItem("fixed", 5000, weight=1.0, simplifiable=False), BudgetItem("a", 8000, weight=1.0, instances=2)]
    targets = allocate_triangles(items, 1000, 1500)
    assert targets == {"fixed": 5000, "a": 1500}
