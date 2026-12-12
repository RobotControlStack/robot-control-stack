"""Test helper: rebuilds world-space geometry from an exported scene the way the browser does.

The browser places every body at its pose from the newest state frame, attaches each geom with its local pose,
builds primitives from ``GeomSpec.size`` as documented in :mod:`rcs_webxr.scene` (three.js capsules and
cylinders lie along y and are rotated by +90 degrees about x) and meshes from the asset arrays. The functions
here do the same with numpy so that tests can compare the result with MuJoCo's own ``geom_xpos``/``geom_xmat``,
``mju_rayGeom`` and mesh vertices.
"""

import mujoco
import numpy as np
from rcs_webxr.types import GeomSpec, MeshAsset, SceneManifest, StateFrame

#: rotation the browser applies to three.js capsules and cylinders (axis y) to align them with the geom's z
ROT_Y_TO_Z = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])


def quat_xyzw_to_mat(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def body_world_pose(frame: StateFrame, body: int) -> tuple[np.ndarray, np.ndarray]:
    row = frame.poses[body].astype(np.float64)
    return row[:3], quat_xyzw_to_mat(row[3:])


def geom_world_pose(manifest: SceneManifest, frame: StateFrame, geom: GeomSpec) -> tuple[np.ndarray, np.ndarray]:
    """World position and rotation matrix of a geom: body pose from the state frame composed with the local pose."""
    del manifest  # the body index is enough; kept for symmetry with the browser's scene graph
    bpos, brot = body_world_pose(frame, geom.body)
    return bpos + brot @ np.asarray(geom.pos), brot @ quat_xyzw_to_mat(geom.rot)


def primitive_inside(geom: GeomSpec, p: np.ndarray) -> bool:
    """Whether the point ``p`` (geom frame) is inside the primitive the browser builds for ``geom``."""
    s = geom.size
    if geom.type == "box":  # BoxGeometry(2sx, 2sy, 2sz)
        return bool(np.all(np.abs(p) <= np.asarray(s)))
    if geom.type == "sphere":  # SphereGeometry(r)
        return bool(np.linalg.norm(p) <= s[0])
    if geom.type == "ellipsoid":  # unit sphere scaled by (rx, ry, rz)
        return bool(np.linalg.norm(p / np.asarray(s)) <= 1.0)
    if geom.type in ("capsule", "cylinder"):
        q = ROT_Y_TO_Z.T @ p  # into the three.js geometry's frame, axis y
        radial = np.hypot(q[0], q[2])
        if geom.type == "cylinder":  # CylinderGeometry(r, r, 2h)
            return bool(radial <= s[0] and abs(q[1]) <= s[1])
        axial = max(abs(q[1]) - s[1], 0.0)  # CapsuleGeometry(r, 2h)
        return bool(np.hypot(radial, axial) <= s[0])
    msg = f"no closed primitive for {geom.type}"
    raise ValueError(msg)


def ray_distance(geom: GeomSpec, pos: np.ndarray, rot: np.ndarray, start: np.ndarray, direction: np.ndarray) -> float:
    """Distance along the unit ``direction`` from ``start`` (outside) to the primitive's surface, by bisection.

    The ray must hit the primitive's centre (``pos``), which is inside every closed primitive.
    """
    lo, hi = 0.0, float(np.dot(pos - start, direction))
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        local = rot.T @ (start + mid * direction - pos)
        if primitive_inside(geom, local):
            hi = mid
        else:
            lo = mid
    return hi


def mujoco_ray_distance(model, data, geom_id: int, start: np.ndarray, direction: np.ndarray) -> float:
    return float(
        mujoco.mju_rayGeom(
            data.geom_xpos[geom_id],
            data.geom_xmat[geom_id],
            model.geom_size[geom_id],
            start,
            direction,
            int(model.geom_type[geom_id]),
        )
    )


def mesh_world_corners(asset: MeshAsset, pos: np.ndarray, rot: np.ndarray) -> np.ndarray:
    """World positions of the triangle corners, (F, 3, 3)."""
    verts = asset.vertices.astype(np.float64) @ rot.T + pos
    return verts[asset.faces.astype(np.int64)]


def mujoco_mesh_world_corners(model, data, geom_id: int) -> np.ndarray:
    """World positions of MuJoCo's own triangle corners of a mesh geom, (F, 3, 3)."""
    mesh = int(model.geom_dataid[geom_id])
    va, vn = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    fa, fn = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
    verts = model.mesh_vert[va : va + vn].astype(np.float64)
    rot = data.geom_xmat[geom_id].reshape(3, 3)
    return (verts @ rot.T + data.geom_xpos[geom_id])[model.mesh_face[fa : fa + fn]]


def check_plane(model, data, geom_id: int, geom: GeomSpec, pos: np.ndarray, rot: np.ndarray) -> None:
    """The browser's plane (PlaneGeometry(2sx, 2sy) in the xy plane, front +z; 0 means a large plane) is hit by
    the same downward rays as MuJoCo's plane, at the same distance."""
    infinite = geom.size[0] == 0 or geom.size[1] == 0
    half = np.array([1e3, 1e3]) if infinite else np.asarray(geom.size[:2])
    normal = rot[:, 2]
    for fx, fy in ((0.0, 0.0), (0.9, 0.5), (-0.95, -0.9), (1.1, 0.0), (0.0, -1.2), (30.0, 20.0)):
        local = np.array([fx, fy, 0.0]) * (np.append(half, 1.0) if not infinite else np.array([1.0, 1.0, 0.0]))
        inside = abs(local[0]) <= half[0] and abs(local[1]) <= half[1]
        start = pos + rot @ local + 0.7 * normal
        expected = mujoco_ray_distance(model, data, geom_id, start, -normal)
        assert (expected >= 0) == inside, (geom.name, fx, fy, expected)
        if inside:
            assert abs(expected - 0.7) < 1e-9


def geom_ids_by_name(model) -> dict[str, int]:
    return {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g): g for g in range(model.ngeom)}


def check_simplified_mesh(corners: np.ndarray, original: np.ndarray, *, max_distance: float, name: str = "") -> None:
    """Asserts that a simplified mesh (world triangle corners, (F, 3, 3)) still matches the original's (world
    corners): bounding box drift below 2% of the original's extent and a sampled surface distance (both
    directions) below ``max_distance``."""
    from rcs_webxr.mesh_simplify import surface_error

    a, b = corners.reshape(-1, 3), original.reshape(-1, 3)
    extent = float(np.linalg.norm(b.max(axis=0) - b.min(axis=0)))
    drift = max(np.abs(a.min(axis=0) - b.min(axis=0)).max(), np.abs(a.max(axis=0) - b.max(axis=0)).max())
    assert drift < 0.02 * extent, (name, drift, extent)
    faces_a = np.arange(len(a)).reshape(-1, 3)
    faces_b = np.arange(len(b)).reshape(-1, 3)
    distance, _ = surface_error(a, faces_a, b, faces_b, samples=500)
    assert distance < max_distance, (name, distance)


def check_scene_geometry(
    model,
    data,
    manifest: SceneManifest,
    frame: StateFrame,
    assets: dict,
    *,
    atol: float = 1e-5,
    simplified_tolerance: float | None = None,
) -> int:
    """Asserts that every exported geom sits where MuJoCo has it and has MuJoCo's shape; returns the count.

    Exported geoms are matched to MuJoCo geoms in order (the exporter keeps the model's geom order). Mesh corners
    are compared one to one, except for meshes whose triangle count differs from MuJoCo's when
    ``simplified_tolerance`` is given: those are compared with :func:`check_simplified_mesh` (bounding box and
    sampled surface distance below ``simplified_tolerance`` metres).
    """
    rng = np.random.default_rng(0)
    exported = iter(manifest.geoms)
    checked = 0
    geom = next(exported, None)
    for g in range(model.ngeom):
        if geom is None:
            break
        if int(model.geom_bodyid[g]) != geom.body or int(model.geom_group[g]) != geom.group:
            continue
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g)
        if name is not None and name != geom.name:
            continue
        pos, rot = geom_world_pose(manifest, frame, geom)
        np.testing.assert_allclose(pos, data.geom_xpos[g], atol=atol, err_msg=geom.name)
        np.testing.assert_allclose(rot, data.geom_xmat[g].reshape(3, 3), atol=atol, err_msg=geom.name)
        if geom.type == "mesh":
            corners = mesh_world_corners(assets[geom.mesh], pos, rot)
            original = mujoco_mesh_world_corners(model, data, g)
            if simplified_tolerance is not None and corners.shape != original.shape:
                check_simplified_mesh(corners, original, max_distance=simplified_tolerance, name=geom.name)
            else:
                np.testing.assert_allclose(corners, original, atol=atol, err_msg=geom.name)
        elif geom.type == "plane":
            check_plane(model, data, g, geom, pos, rot)
        else:
            for sample in rng.normal(size=(64, 3)):
                direction = sample / np.linalg.norm(sample)
                start = pos - 10.0 * direction
                expected = mujoco_ray_distance(model, data, g, start, direction)
                actual = ray_distance(geom, pos, rot, start, direction)
                assert abs(actual - expected) < atol, (geom.name, geom.type, actual, expected)
        checked += 1
        geom = next(exported, None)
    assert geom is None, f"exported geom {geom} has no MuJoCo counterpart"
    return checked
