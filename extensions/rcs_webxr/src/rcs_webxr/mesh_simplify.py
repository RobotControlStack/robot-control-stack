"""Simplification of exported meshes to a triangle budget (used by :func:`rcs_webxr.scene.export_scene`).

**Algorithm.** Quadric error metric edge collapse from the ``fast-simplification`` package (MIT, Sven Forstmann's
Fast-Quadric-Mesh-Simplification). The library works on positions only. A :class:`~rcs_webxr.types.MeshAsset`
is therefore first welded by position (the exporter splits vertices where normals differ, which would otherwise
open cracks along sharp edges), decimated to a target triangle count, and cleaned: faces with a repeated vertex,
zero area or a duplicate vertex set are dropped and unreferenced vertices removed. Winding is kept (the library
rejects collapses that flip a face). Normals are then recomputed with the exporter's rule: the smooth vertex
normal (mean of the adjacent face normals weighted by the corner angles, which unlike area weighting does not
depend on how a flat side is triangulated) unless its cosine to the face normal is below
:data:`NORMAL_COS_THRESHOLD`, in which case the face normal is used (flat shading at sharp edges); corners with
the same position and normal are welded, so every output vertex has one normal. Output vertices are in order of
first use by the faces. The result is a pure function of the input asset's content, the target and
:class:`SimplifyParams`, so identical meshes give identical simplified assets (and ids).

**Textured meshes** (assets with UVs) are not simplified: the library does not carry attributes through
collapses, and welding by position would merge UV seams. The budget allocation counts them as fixed.

**Error.** :func:`surface_error` measures a symmetric, Hausdorff-like distance between the simplified and the
original surface by sampling: points (all or a subsample of the vertices plus area-weighted random points with a
fixed seed) on one surface, exact point-to-triangle distance to the other, both directions. The distance query
uses uniform grids of growing cell size in which triangles are registered by surface samples.

**Cache.** :class:`MeshCache` stores simplified meshes as ``.npz`` files keyed by the SHA-256 of the original
asset id (a content hash), the target triangle count, the library and its version, :data:`ALGORITHM_VERSION`
and :class:`SimplifyParams`. Writes are atomic (temporary file plus rename); unreadable or inconsistent entries
are ignored and rebuilt. The directory defaults to ``~/.rcs/webxr/mesh_cache`` and can be set with the
``RCS_WEBXR_MESH_CACHE`` environment variable or per call.
"""

from __future__ import annotations

import hashlib
import importlib.metadata
import json
import logging
import os
import tempfile
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
from rcs_webxr.types import MeshAsset

__all__ = [
    "ALGORITHM_VERSION",
    "CACHE_ENV_VAR",
    "DEFAULT_CACHE_DIR",
    "NORMAL_COS_THRESHOLD",
    "BudgetItem",
    "MeshCache",
    "SimplifiedMesh",
    "SimplifyParams",
    "allocate_triangles",
    "default_cache_dir",
    "release_memory",
    "shade_mesh",
    "simplifier_version",
    "simplify_mesh",
    "surface_error",
    "weld_positions",
]

logger = logging.getLogger(__name__)

#: Version of the post-processing, shading and error measurement in this module; part of the cache key.
ALGORITHM_VERSION = 1
#: Below this cosine between vertex and face normal the face normal is used (as MuJoCo's renderer does).
NORMAL_COS_THRESHOLD = 0.8
#: Environment variable that overrides the cache directory.
CACHE_ENV_VAR = "RCS_WEBXR_MESH_CACHE"
#: Default cache directory.
DEFAULT_CACHE_DIR = Path("~/.rcs/webxr/mesh_cache")
_LIBRARY = "fast-simplification"
#: A decimation that ends at most this factor above its target counts as reaching it.
_REACHED = 1.05
#: Faces whose doubled area is below this fraction of the squared mesh extent count as degenerate.
_DEGENERATE_AREA = 1e-12


@dataclass(frozen=True, slots=True)
class SimplifyParams:
    """Parameters of the simplification and the error measurement (all part of the cache key)."""

    #: growth of the collapse error threshold per iteration (the library's ``agg``): lower keeps the shape better
    #: but may end further above the target. 2 is about 10x more accurate than the library's default of 7 on the
    #: FR3 meshes (sampled error) at the same speed.
    aggressiveness: float = 2.0
    #: tried in order when the library stops more than 5% above the target with the value before (it runs a
    #: fixed number of iterations, and a low ``aggressiveness`` can run out of them on fine, smooth meshes); the
    #: first result within 5% is used, else the result with ``aggressiveness``
    fallback_aggressiveness: tuple[float, ...] = (4.0, 7.0)
    #: forbid collapses of edges on open borders: the FR3 visual meshes are open (one part per colour), without
    #: this their borders retract by centimetres
    preserve_border: bool = True
    #: random surface samples per direction for :func:`surface_error`
    error_samples: int = 2000


@dataclass(frozen=True, slots=True)
class SimplifiedMesh:
    """Result of :func:`simplify_mesh`."""

    asset: MeshAsset
    original_id: str
    original_triangles: int
    target: int
    #: Hausdorff-like distance to the original surface (metres, sampled, both directions)
    error_max: float
    #: mean of the sampled distances in both directions (metres)
    error_mean: float
    #: whether the result came from the cache
    cached: bool = False


def simplifier_version() -> str:
    """``<library>==<version>`` of the decimation library."""
    return f"{_LIBRARY}=={importlib.metadata.version(_LIBRARY)}"


def default_cache_dir() -> Path:
    """``$RCS_WEBXR_MESH_CACHE`` if set (and not empty), else ``~/.rcs/webxr/mesh_cache``."""
    return Path(os.environ.get(CACHE_ENV_VAR) or DEFAULT_CACHE_DIR).expanduser()


# ---------------------------------------------------------------------------------------------------------------
# geometry
# ---------------------------------------------------------------------------------------------------------------


def _extent(vertices: np.ndarray) -> float:
    return float(np.linalg.norm(vertices.max(axis=0) - vertices.min(axis=0))) if len(vertices) else 0.0


def weld_positions(asset: MeshAsset) -> tuple[np.ndarray, np.ndarray]:
    """Vertices (float64, unique positions in sorted order) and faces (int64) of ``asset`` welded by position.

    Faces that collapse to a repeated vertex are dropped.
    """
    verts, inverse = np.unique(asset.vertices, axis=0, return_inverse=True)
    faces = inverse.reshape(-1)[asset.faces.astype(np.int64)]
    keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    return verts.astype(np.float64), faces[keep]


def _clean(verts: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """float32 vertices in order of first use and faces without repeated indices, zero area or duplicates."""
    verts32 = np.asarray(verts, dtype=np.float32)
    faces = np.asarray(faces, dtype=np.int64).reshape(-1, 3)
    distinct = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    faces = faces[distinct]
    p = verts32.astype(np.float64)[faces]
    area2 = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1)
    faces = faces[area2 > _DEGENERATE_AREA * max(_extent(verts32), 1e-9) ** 2]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    faces = faces[np.sort(first)]
    used, first_use = np.unique(faces.reshape(-1), return_index=True)
    order = used[np.argsort(first_use, kind="stable")]
    remap = np.full(len(verts32), -1, dtype=np.int64)
    remap[order] = np.arange(len(order))
    return verts32[order], remap[faces]


def shade_mesh(verts: np.ndarray, faces: np.ndarray, cos_threshold: float = NORMAL_COS_THRESHOLD) -> MeshAsset:
    """A :class:`MeshAsset` with recomputed normals for a welded triangle mesh (see the module docstring).

    ``verts`` are converted to float32 first; faces must have non-zero area.
    """
    verts32 = np.asarray(verts, dtype=np.float32)
    faces = np.asarray(faces, dtype=np.int64)
    p = verts32.astype(np.float64)[faces]
    cross = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    face_normal = cross / np.linalg.norm(cross, axis=1, keepdims=True)
    # corner angles: at a box edge both sides weigh the same however they are triangulated
    e1, e2 = p[:, [1, 2, 0]] - p, p[:, [2, 0, 1]] - p  # (F, 3, 3): edges leaving each corner
    cos_corner = np.einsum("fkc,fkc->fk", e1, e2) / (np.linalg.norm(e1, axis=2) * np.linalg.norm(e2, axis=2))
    weighted = np.arccos(np.clip(cos_corner, -1.0, 1.0))[:, :, None] * face_normal[:, None, :]  # (F, 3, 3)
    vertex_normal = np.stack(
        [np.bincount(faces.reshape(-1), weighted[:, :, k].reshape(-1), minlength=len(verts32)) for k in range(3)],
        axis=1,
    )
    length = np.linalg.norm(vertex_normal, axis=1, keepdims=True)
    vertex_normal = np.divide(vertex_normal, length, out=np.zeros_like(vertex_normal), where=length > 1e-300)
    normals = vertex_normal[faces]  # (F, 3, 3)
    flat = np.einsum("fkc,fc->fk", normals, face_normal) < cos_threshold
    normals = np.where(flat[:, :, None], face_normal[:, None, :], normals)
    normals32 = normals.reshape(-1, 3).astype(np.float32) + np.float32(0.0)  # + 0 turns -0.0 into 0.0
    corners = faces.reshape(-1)
    keys = np.ascontiguousarray(
        np.concatenate(
            [corners.astype("<u4").view(np.uint8).reshape(-1, 4), normals32.view(np.uint8).reshape(-1, 12)], axis=1
        )
    )
    _, first, inverse = np.unique(
        keys.view(np.dtype((np.void, 16))).reshape(-1), return_index=True, return_inverse=True
    )
    order = np.argsort(first, kind="stable")
    rank = np.empty_like(order)
    rank[order] = np.arange(len(order))
    sources = first[order]
    return MeshAsset(
        vertices=np.ascontiguousarray(verts32[corners[sources]]),
        faces=np.ascontiguousarray(rank[inverse.reshape(-1)].reshape(-1, 3), dtype=np.uint32),
        normals=np.ascontiguousarray(normals32[sources]),
        uvs=None,
    )


def _decimate(
    verts: np.ndarray, faces: np.ndarray, target: int, aggressiveness: float, preserve_border: bool
) -> tuple[np.ndarray, np.ndarray]:
    import fast_simplification

    out_verts, out_faces = fast_simplification.simplify(
        np.ascontiguousarray(verts, dtype=np.float64),
        np.ascontiguousarray(faces, dtype=np.int64),
        target_count=max(1, target),
        agg=aggressiveness,
        preserve_border=preserve_border,
    )
    return out_verts, out_faces


# ---------------------------------------------------------------------------------------------------------------
# error measurement
# ---------------------------------------------------------------------------------------------------------------


def _dot(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.einsum("ij,ij->i", a, b)


def _point_triangle_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray) -> np.ndarray:
    """Distance of each point ``p[i]`` to the triangle ``(a[i], b[i], c[i])`` (Ericson, closest point)."""
    ab, ac, ap, bp, cp = b - a, c - a, p - a, p - b, p - c
    d1, d2, d3, d4, d5, d6 = _dot(ab, ap), _dot(ac, ap), _dot(ab, bp), _dot(ac, bp), _dot(ab, cp), _dot(ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        denom = va + vb + vc
        closest = a + ab * (vb / denom)[:, None] + ac * (vc / denom)[:, None]  # inside the face
        rules = (  # applied in reverse order of precedence
            ((va <= 0) & (d4 >= d3) & (d5 >= d6), lambda: b + (c - b) * ((d4 - d3) / (d4 - d3 + d5 - d6))[:, None]),
            ((vb <= 0) & (d2 >= 0) & (d6 <= 0), lambda: a + ac * (d2 / (d2 - d6))[:, None]),
            ((d6 >= 0) & (d5 <= d6), lambda: c),
            ((vc <= 0) & (d1 >= 0) & (d3 <= 0), lambda: a + ab * (d1 / (d1 - d3))[:, None]),
            ((d3 >= 0) & (d4 <= d3), lambda: b),
            ((d1 <= 0) & (d2 <= 0), lambda: a),
        )
        for mask, point in rules:
            closest = np.where(mask[:, None], point(), closest)
    dist = np.linalg.norm(p - closest, axis=1)
    bad = ~np.isfinite(dist)
    if bad.any():  # degenerate triangles: nearest corner (an upper bound)
        corners = np.stack([a[bad], b[bad], c[bad]], axis=1)
        dist[bad] = np.linalg.norm(corners - p[bad][:, None, :], axis=2).min(axis=1)
    return dist


def _barycentric_lattice(n: int) -> np.ndarray:
    i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
    keep = i + j <= n
    return np.stack([i[keep], j[keep]], axis=1) / n


class _TriangleGrid:
    """Triangles of a mesh registered in every grid cell they touch.

    Small triangles are registered in all cells overlapped by their bounding box. Triangles whose box spans more
    than :attr:`_BOX_CELLS` cells are registered in the cells of surface samples spaced at most half a cell apart,
    dilated by one cell: every point of a triangle is within half a cell of a sample, so its cell is registered.
    """

    _BOX_CELLS = 27

    def __init__(self, tri: np.ndarray, lo: np.ndarray, hi: np.ndarray, cell: float) -> None:
        self.tri, self.cell = tri, cell
        self.box_lo, self.box_hi = tri.min(axis=1), tri.max(axis=1)
        self.origin = lo - 2 * cell
        self.dims = np.floor((hi - self.origin) / cell).astype(np.int64) + 3
        nt = len(tri)
        lo_ijk, hi_ijk = self._cell_of(tri.min(axis=1)), self._cell_of(tri.max(axis=1))
        span = hi_ijk - lo_ijk + 1
        count = span.prod(axis=1)
        small = np.flatnonzero(count <= self._BOX_CELLS)
        n = count[small]
        k = np.arange(int(n.sum())) - np.repeat(np.cumsum(n) - n, n)
        sel = np.repeat(small, n)
        sy, sz = span[sel, 1], span[sel, 2]
        ijk = lo_ijk[sel] + np.stack([k // (sy * sz), (k // sz) % sy, k % sz], axis=1)
        combined = [self._key(ijk) * nt + sel]
        large = np.flatnonzero(count > self._BOX_CELLS)
        if len(large):
            longest = np.linalg.norm(tri[large][:, [1, 2, 0]] - tri[large], axis=2).max(axis=1)
            subdiv = np.ceil(2.0 * longest / cell).astype(np.int64)
            r = np.arange(-1, 2)
            dilate = np.stack(np.meshgrid(r, r, r, indexing="ij"), axis=-1).reshape(1, -1, 3)
            for m in np.unique(subdiv):
                group = large[subdiv == m]
                uv = _barycentric_lattice(int(m))  # (S, 2)
                t = tri[group]
                pts = (
                    t[:, None, 0]
                    + uv[None, :, :1] * (t[:, None, 1] - t[:, None, 0])
                    + uv[None, :, 1:] * (t[:, None, 2] - t[:, None, 0])
                )
                cells = np.unique(self._key(self._cell_of(pts.reshape(-1, 3))) * nt + np.repeat(group, len(uv)))
                base = np.stack(np.unravel_index(cells // nt, tuple(self.dims)), axis=1)
                ijk = (base[:, None, :] + dilate).reshape(-1, 3)
                combined.append(self._key(ijk) * nt + np.repeat(cells % nt, dilate.shape[1]))
        pairs = np.unique(np.concatenate(combined))
        self.keys, self.tris = pairs // nt, pairs % nt

    def _cell_of(self, p: np.ndarray) -> np.ndarray:
        return np.floor((p - self.origin) / self.cell).astype(np.int64)

    def _key(self, ijk: np.ndarray) -> np.ndarray:
        return (ijk[:, 0] * self.dims[1] + ijk[:, 1]) * self.dims[2] + ijk[:, 2]

    def _candidates(self, idx: np.ndarray, ijk: np.ndarray) -> np.ndarray:
        """``query * F + triangle`` for the triangles registered in cell ``ijk[i]`` of query ``idx[i]``."""
        inside = np.all((ijk >= 0) & (ijk < self.dims), axis=1)
        idx, key = idx[inside], self._key(ijk[inside])
        start, stop = np.searchsorted(self.keys, key, "left"), np.searchsorted(self.keys, key, "right")
        count = stop - start
        offset = np.arange(int(count.sum())) - np.repeat(np.cumsum(count) - count, count)
        return np.repeat(idx, count) * len(self.tri) + self.tris[np.repeat(start, count) + offset]

    def search(self, points: np.ndarray, active: np.ndarray, best: np.ndarray, rings: int) -> np.ndarray:
        """Updates ``best`` for ``points[active]`` from the cells within ``rings`` of theirs; returns the points
        whose nearest triangle may lie further away."""
        r = np.arange(-rings, rings + 1)
        offsets = np.stack(np.meshgrid(r, r, r, indexing="ij"), axis=-1).reshape(-1, 3)
        for chunk in np.array_split(active, -(-len(active) // 1024)):
            base = self._cell_of(points[chunk])
            # a triangle is registered in many neighbouring cells: evaluate each (point, triangle) pair once
            pairs = np.sort(np.concatenate([self._candidates(chunk, base + off) for off in offsets]))
            if not len(pairs):
                continue
            pairs = pairs[np.r_[True, pairs[1:] != pairs[:-1]]]
            query, tri = pairs // len(self.tri), pairs % len(self.tri)  # sorted by query
            q = points[query]
            # prune with cheap bounds: distance to the triangle's box (lower) and to its first corner (upper)
            lower = np.linalg.norm(np.maximum(np.maximum(self.box_lo[tri] - q, q - self.box_hi[tri]), 0.0), axis=1)
            starts = np.flatnonzero(np.r_[True, query[1:] != query[:-1]])
            upper = np.minimum.reduceat(np.linalg.norm(q - self.tri[tri, 0], axis=1), starts)
            keep = lower <= np.repeat(upper, np.diff(np.r_[starts, len(query)]))
            query, tri, q = query[keep], tri[keep], q[keep]
            t = self.tri[tri]
            dist = _point_triangle_distance(q, t[:, 0], t[:, 1], t[:, 2])
            starts = np.flatnonzero(np.r_[True, query[1:] != query[:-1]])
            idx = query[starts]
            best[idx] = np.minimum(best[idx], np.minimum.reduceat(dist, starts))
        # every triangle point within ``rings`` cells (Chebyshev) of p lies in a searched cell
        return active[best[active] > rings * self.cell]


class _DistanceField:
    """Exact distance from points to a triangle mesh, accelerated by grids of growing cell size."""

    _RINGS = 1
    _GROWTH = 4.0

    def __init__(self, verts: np.ndarray, faces: np.ndarray) -> None:
        self.tri = verts[faces]  # (F, 3, 3)
        self.lo, self.hi = verts.min(axis=0), verts.max(axis=0)
        self.diag = max(float(np.linalg.norm(self.hi - self.lo)), 1e-9)
        area = 0.5 * np.linalg.norm(np.cross(self.tri[:, 1] - self.tri[:, 0], self.tri[:, 2] - self.tri[:, 0]), axis=1)
        self.first_cell = float(np.clip(2.0 * np.sqrt(area.sum() / len(faces)), self.diag / 200, self.diag / 20))
        self.levels: list[_TriangleGrid] = []

    def distances(self, points: np.ndarray) -> np.ndarray:
        best = np.full(len(points), np.inf)
        active = np.arange(len(points))
        cell, level = self.first_cell, 0
        while len(active) and cell < 4.0 * self.diag:
            if level == len(self.levels):
                self.levels.append(_TriangleGrid(self.tri, self.lo, self.hi, cell))
            active = self.levels[level].search(points, active, best, self._RINGS)
            cell, level = cell * self._GROWTH, level + 1
        for i in active:  # far outside the mesh's bounding box: brute force
            p = np.broadcast_to(points[i], (len(self.tri), 3))
            best[i] = _point_triangle_distance(p, self.tri[:, 0], self.tri[:, 1], self.tri[:, 2]).min()
        return best


def _surface_samples(verts: np.ndarray, faces: np.ndarray, count: int, rng: np.random.Generator) -> np.ndarray:
    t = verts[faces]
    area = 0.5 * np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
    cum = np.cumsum(area)
    pick = np.minimum(np.searchsorted(cum, rng.random(count) * cum[-1], "right"), len(faces) - 1)
    r1, r2 = np.sqrt(rng.random(count))[:, None], rng.random(count)[:, None]
    t = t[pick]
    return (1 - r1) * t[:, 0] + r1 * (1 - r2) * t[:, 1] + r1 * r2 * t[:, 2]


def _one_sided(src_v: np.ndarray, src_f: np.ndarray, dst: _DistanceField, samples: int, seed: int):
    rng = np.random.default_rng(seed)
    random_points = _surface_samples(src_v, src_f, samples, rng)
    stride = max(1, len(src_v) // samples)
    random_dist = dst.distances(random_points)
    vertex_dist = dst.distances(src_v[::stride])
    return max(float(random_dist.max()), float(vertex_dist.max())), float(random_dist.mean())


def surface_error(
    verts_a: np.ndarray,
    faces_a: np.ndarray,
    verts_b: np.ndarray,
    faces_b: np.ndarray,
    *,
    samples: int = 2000,
    _field_b: _DistanceField | None = None,
) -> tuple[float, float]:
    """Sampled symmetric surface distance between two triangle meshes: ``(max, mean)`` in their length unit.

    Query points per direction: ``samples`` area-weighted random points (fixed seed) and up to ``samples``
    vertices (an even subsample); distances to the other surface are exact.
    """
    a_v, b_v = np.asarray(verts_a, dtype=np.float64), np.asarray(verts_b, dtype=np.float64)
    a_f, b_f = np.asarray(faces_a, dtype=np.int64), np.asarray(faces_b, dtype=np.int64)
    field_b = _DistanceField(b_v, b_f) if _field_b is None else _field_b
    max_ab, mean_ab = _one_sided(a_v, a_f, field_b, samples, seed=1)
    max_ba, mean_ba = _one_sided(b_v, b_f, _DistanceField(a_v, a_f), samples, seed=2)
    return max(max_ab, max_ba), 0.5 * (mean_ab + mean_ba)


# ---------------------------------------------------------------------------------------------------------------
# simplification and cache
# ---------------------------------------------------------------------------------------------------------------


class MeshCache:
    """On-disk cache of :class:`SimplifiedMesh` results (see the module docstring)."""

    def __init__(self, directory: str | os.PathLike[str] | None = None) -> None:
        self.directory = default_cache_dir() if directory is None else Path(directory).expanduser()
        self.hits = 0
        self.misses = 0

    @staticmethod
    def key(original_id: str, target: int, params: SimplifyParams) -> str:
        description = {
            "mesh": original_id,
            "target": int(target),
            "library": simplifier_version(),
            "algorithm": ALGORITHM_VERSION,
            "normal_cos_threshold": NORMAL_COS_THRESHOLD,
            "params": asdict(params),
        }
        return hashlib.sha256(json.dumps(description, sort_keys=True).encode()).hexdigest()

    def path(self, key: str) -> Path:
        return self.directory / f"{key}.npz"

    def load(self, key: str) -> SimplifiedMesh | None:
        path = self.path(key)
        if not path.is_file():
            self.misses += 1
            return None
        try:
            with np.load(path, allow_pickle=False) as data:
                meta = json.loads(str(data["meta"]))
                asset = MeshAsset(vertices=data["vertices"], faces=data["faces"], normals=data["normals"], uvs=None)
            if asset.id != meta["id"]:
                msg = f"content hash {asset.id} does not match {meta['id']}"
                raise ValueError(msg)
            result = SimplifiedMesh(
                asset=asset,
                original_id=str(meta["original_id"]),
                original_triangles=int(meta["original_triangles"]),
                target=int(meta["target"]),
                error_max=float(meta["error_max"]),
                error_mean=float(meta["error_mean"]),
                cached=True,
            )
        except Exception as exc:  # any unreadable entry is rebuilt
            logger.warning("ignoring corrupt mesh cache entry %s: %s", path, exc)
            self.misses += 1
            return None
        self.hits += 1
        return result

    def store(self, key: str, result: SimplifiedMesh) -> None:
        meta = {
            "id": result.asset.id,
            "original_id": result.original_id,
            "original_triangles": result.original_triangles,
            "target": result.target,
            "error_max": result.error_max,
            "error_mean": result.error_mean,
        }
        tmp_name = None
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(dir=self.directory, suffix=".tmp", delete=False) as tmp:
                tmp_name = tmp.name
                np.savez(
                    tmp,
                    vertices=result.asset.vertices,
                    faces=result.asset.faces,
                    normals=np.asarray(result.asset.normals),
                    meta=np.array(json.dumps(meta)),
                )
                tmp.flush()
                os.fsync(tmp.fileno())
            os.replace(tmp_name, self.path(key))
        except OSError as exc:
            logger.warning("could not write mesh cache entry %s: %s", self.path(key), exc)
            if tmp_name is not None:
                Path(tmp_name).unlink(missing_ok=True)


@lru_cache(maxsize=1)
def _original(asset: MeshAsset) -> tuple[np.ndarray, np.ndarray, _DistanceField]:
    """Welded original and its distance field, kept for the retries of one mesh (see :func:`release_memory`)."""
    verts, faces = weld_positions(asset)
    return verts, faces, _DistanceField(verts, faces)


def release_memory() -> None:
    """Drops the distance field kept for retries of the last simplified mesh."""
    _original.cache_clear()


def simplify_mesh(
    asset: MeshAsset, target: int, params: SimplifyParams | None = None, cache: MeshCache | None = None
) -> SimplifiedMesh:
    """Simplifies ``asset`` to about ``target`` triangles (see the module docstring); textured meshes are refused.

    The library may end a few triangles off the target; cleaning can only remove more.
    """
    if asset.uvs is not None:
        msg = "textured meshes are not simplified"
        raise ValueError(msg)
    if target < 1:
        msg = f"target must be at least 1, got {target}"
        raise ValueError(msg)
    params = params or SimplifyParams()
    key = MeshCache.key(asset.id, target, params) if cache is not None else ""
    if cache is not None and (hit := cache.load(key)) is not None:
        return hit
    verts, faces, _ = _original(asset)
    clean_v, clean_f = _clean(verts, faces)
    if target < len(faces):
        attempts = []
        for agg in (params.aggressiveness, *params.fallback_aggressiveness):
            attempts.append(_clean(*_decimate(verts, faces, target, agg, params.preserve_border)))
            if len(attempts[-1][1]) <= _REACHED * target:
                break
        clean_v, clean_f = attempts[-1] if len(attempts[-1][1]) <= _REACHED * target else attempts[0]
    if not len(clean_f):  # pragma: no cover - only for meshes without any area
        msg = "simplification left no faces"
        raise ValueError(msg)
    simplified = shade_mesh(clean_v, clean_f)
    orig_v, orig_f, orig_field = _original(asset)
    error_max, error_mean = surface_error(
        clean_v, clean_f, orig_v, orig_f, samples=params.error_samples, _field_b=orig_field
    )
    result = SimplifiedMesh(
        asset=simplified,
        original_id=asset.id,
        original_triangles=len(asset.faces),
        target=target,
        error_max=error_max,
        error_mean=error_mean,
    )
    if cache is not None:
        cache.store(key, result)
    return result


# ---------------------------------------------------------------------------------------------------------------
# budget allocation
# ---------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class BudgetItem:
    """One distinct mesh asset in :func:`allocate_triangles`."""

    id: str
    triangles: int
    #: visual importance: instance count times bounding box diagonal
    weight: float
    #: False for meshes that must keep their triangles (textured meshes)
    simplifiable: bool = True
    #: number of geoms drawing the mesh: each of its triangles costs this much of the budget
    instances: int = 1


def allocate_triangles(items: Sequence[BudgetItem], budget: int, min_triangles: int) -> dict[str, int]:
    """Target triangle count per item so that the rendered total ``sum(instances * target)`` fits ``budget``.

    Items that are not simplifiable or have at most ``min_triangles`` triangles keep their count and are paid
    first. The rest get targets in proportion to ``triangles * weight``, scaled so that the rendered total uses
    what is left, capped at their own count and never below ``min_triangles`` (water filling: clamped items are
    fixed and the rest re-shared until nothing clamps). If the fixed items and floors alone exceed the budget,
    every adjustable item gets the floor and the total stays above the budget.
    """
    targets = {it.id: it.triangles for it in items if not it.simplifiable or it.triangles <= min_triangles}
    active = [it for it in items if it.id not in targets]
    remaining = budget - sum(it.instances * targets[it.id] for it in items if it.id in targets)
    while active:
        score = np.array([it.triangles * max(it.weight, 1e-12) for it in active], dtype=np.float64)
        cost = np.array([it.instances for it in active], dtype=np.float64)
        share = max(remaining, 0) * score / float(np.dot(score, cost))
        high = [it for it, s in zip(active, share, strict=True) if s >= it.triangles]
        low = [it for it, s in zip(active, share, strict=True) if s < min_triangles]
        fixed = [(it, it.triangles) for it in high] if high else [(it, min_triangles) for it in low]
        if not fixed:
            for it, s in zip(active, share, strict=True):
                targets[it.id] = int(s)
            break
        for it, count in fixed:
            targets[it.id] = count
            remaining -= it.instances * count
        done = {it.id for it, _ in fixed}
        active = [it for it in active if it.id not in done]
    return targets
