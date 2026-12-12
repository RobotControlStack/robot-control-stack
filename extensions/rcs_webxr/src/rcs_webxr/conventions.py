"""Frame conventions of the WebXR teleop app and conversions between them.

Two frames meet in this extension:

* The **WebXR frame**, in which the browser reports controller and head poses: right-handed, metres,
  x right, y up, z back (towards the viewer), quaternions in xyzw order.
* The **RCS frame**, used everywhere on the wire and in Python: right-handed, metres, x forward, y left,
  z up, quaternions in xyzw order. MuJoCo uses the same axes, so scene data needs no conversion.

Both frames are right-handed, so the change of basis is a proper rotation (``det = +1``)::

    x_rcs = -z_webxr      (forward = -back)
    y_rcs = -x_webxr      (left    = -right)
    z_rcs =  y_webxr      (up      =  up)

A pose is converted by applying the basis change on both sides, ``T_rcs = C @ T_webxr @ C^-1``, so a
position or free vector is rotated by ``WEBXR_TO_RCS`` and a quaternion keeps its ``w`` and has its vector
part rotated by ``WEBXR_TO_RCS``. The identity orientation maps to the identity orientation: an object that
faces WebXR forward (-z) faces RCS forward (+x) after conversion.

Poses are handled as 7-vectors ``[x, y, z, qx, qy, qz, qw]``. All functions accept array-likes and return
new ``float64`` numpy arrays; quaternions in poses are expected to be unit length. The module has no
dependency on the browser; ``web/src/protocol/conventions.ts`` implements the same functions and is tested
against the reference vectors that :func:`reference_vectors` generates.

**Aligned robot frame.** The browser keeps the pose of the robot frame relative to its XR reference space,
expressed in RCS axes (``frame_rcs``; see the ``alignment`` message). A controller pose that WebXR reports
in the reference space is sent to Python as ``webxr_pose_in_frame(frame_rcs, pose_webxr)``, and its linear
and angular velocity as ``webxr_vector_in_frame(frame_rcs, v_webxr)``.
"""

from typing import Any

import numpy as np

#: Rotation that maps WebXR coordinates to RCS coordinates: ``p_rcs = WEBXR_TO_RCS @ p_webxr``.
WEBXR_TO_RCS: np.ndarray = np.array(
    [
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ]
)
WEBXR_TO_RCS.flags.writeable = False

#: Rotation that maps RCS coordinates to WebXR coordinates (the transpose of ``WEBXR_TO_RCS``).
RCS_TO_WEBXR: np.ndarray = WEBXR_TO_RCS.T.copy()
RCS_TO_WEBXR.flags.writeable = False

#: Seed of the reference vector generator.
REFERENCE_SEED = 20261212


def _vec(value: Any, length: int, name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=np.float64)
    if arr.ndim == 0 or arr.shape[-1] != length:
        msg = f"{name} must have last dimension {length}, got shape {arr.shape}"
        raise ValueError(msg)
    return arr


# ---------------------------------------------------------------------------------------------------------------
# basis change between WebXR and RCS
# ---------------------------------------------------------------------------------------------------------------


def position_webxr_to_rcs(p: Any) -> np.ndarray:
    """Converts a position (or a batch of positions, shape ``(..., 3)``) from WebXR to RCS axes."""
    return _vec(p, 3, "position") @ WEBXR_TO_RCS.T


def position_rcs_to_webxr(p: Any) -> np.ndarray:
    """Converts a position (or a batch, shape ``(..., 3)``) from RCS to WebXR axes."""
    return _vec(p, 3, "position") @ RCS_TO_WEBXR.T


def vector_webxr_to_rcs(v: Any) -> np.ndarray:
    """Converts a free vector (velocity, angular velocity, direction) from WebXR to RCS axes."""
    return position_webxr_to_rcs(v)


def vector_rcs_to_webxr(v: Any) -> np.ndarray:
    """Converts a free vector (velocity, angular velocity, direction) from RCS to WebXR axes."""
    return position_rcs_to_webxr(v)


def quat_webxr_to_rcs(q: Any) -> np.ndarray:
    """Converts an xyzw quaternion (or a batch, shape ``(..., 4)``) from WebXR to RCS axes.

    The vector part is rotated by ``WEBXR_TO_RCS`` and ``w`` is kept, which is the conjugation
    ``q_c * q * q_c^-1`` with the quaternion ``q_c`` of the basis change. The sign of ``q`` is preserved.
    """
    arr = _vec(q, 4, "quaternion")
    out = np.empty_like(arr)
    out[..., :3] = arr[..., :3] @ WEBXR_TO_RCS.T
    out[..., 3] = arr[..., 3]
    return out


def quat_rcs_to_webxr(q: Any) -> np.ndarray:
    """Converts an xyzw quaternion (or a batch) from RCS to WebXR axes; inverse of :func:`quat_webxr_to_rcs`."""
    arr = _vec(q, 4, "quaternion")
    out = np.empty_like(arr)
    out[..., :3] = arr[..., :3] @ RCS_TO_WEBXR.T
    out[..., 3] = arr[..., 3]
    return out


def pose_webxr_to_rcs(pose: Any) -> np.ndarray:
    """Converts a pose 7-vector ``[x, y, z, qx, qy, qz, qw]`` (or a batch) from WebXR to RCS axes."""
    arr = _vec(pose, 7, "pose")
    return np.concatenate([position_webxr_to_rcs(arr[..., :3]), quat_webxr_to_rcs(arr[..., 3:])], axis=-1)


def pose_rcs_to_webxr(pose: Any) -> np.ndarray:
    """Converts a pose 7-vector (or a batch) from RCS to WebXR axes."""
    arr = _vec(pose, 7, "pose")
    return np.concatenate([position_rcs_to_webxr(arr[..., :3]), quat_rcs_to_webxr(arr[..., 3:])], axis=-1)


# ---------------------------------------------------------------------------------------------------------------
# quaternion maths (xyzw, Hamilton convention, active rotations)
# ---------------------------------------------------------------------------------------------------------------


def quat_multiply(a: Any, b: Any) -> np.ndarray:
    """Hamilton product ``a * b`` of two xyzw quaternions; rotating by the result applies ``b`` first."""
    ax, ay, az, aw = _vec(a, 4, "a")
    bx, by, bz, bw = _vec(b, 4, "b")
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def quat_conjugate(q: Any) -> np.ndarray:
    """Conjugate ``[-x, -y, -z, w]``; the inverse of a unit quaternion."""
    arr = _vec(q, 4, "quaternion")
    return np.array([-arr[0], -arr[1], -arr[2], arr[3]])


def quat_normalize(q: Any) -> np.ndarray:
    """Returns ``q`` scaled to unit length; raises ``ValueError`` for a zero or non-finite quaternion."""
    arr = _vec(q, 4, "quaternion")
    norm = float(np.linalg.norm(arr))
    if not np.isfinite(norm) or norm == 0.0:
        msg = f"cannot normalize quaternion {arr.tolist()}"
        raise ValueError(msg)
    return arr / norm


def quat_rotate(q: Any, v: Any) -> np.ndarray:
    """Rotates the vector ``v`` by the unit quaternion ``q``."""
    arr = _vec(q, 4, "quaternion")
    vec = _vec(v, 3, "vector")
    u = arr[:3]
    w = arr[3]
    t = 2.0 * np.cross(u, vec)
    return vec + w * t + np.cross(u, t)


def quat_to_matrix(q: Any) -> np.ndarray:
    """3x3 rotation matrix of the unit quaternion ``q``."""
    x, y, z, w = _vec(q, 4, "quaternion")
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def quat_from_matrix(m: Any) -> np.ndarray:
    """Unit xyzw quaternion of a 3x3 rotation matrix, with ``w >= 0``."""
    r = np.asarray(m, dtype=np.float64)
    if r.shape != (3, 3):
        msg = f"rotation matrix must have shape (3, 3), got {r.shape}"
        raise ValueError(msg)
    trace = r[0, 0] + r[1, 1] + r[2, 2]
    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = [(r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s]
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        q = [0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s]
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        q = [(r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        q = [(r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s, (r[1, 0] - r[0, 1]) / s]
    out = quat_normalize(q)
    return -out if out[3] < 0 else out


# ---------------------------------------------------------------------------------------------------------------
# poses as 7-vectors [x, y, z, qx, qy, qz, qw]
# ---------------------------------------------------------------------------------------------------------------


def pose_compose(a: Any, b: Any) -> np.ndarray:
    """Composition ``a * b``: the pose ``b`` given relative to frame ``a``, expressed in ``a``'s parent."""
    pa = _vec(a, 7, "a")
    pb = _vec(b, 7, "b")
    pos = pa[:3] + quat_rotate(pa[3:], pb[:3])
    rot = quat_multiply(pa[3:], pb[3:])
    return np.concatenate([pos, rot])


def pose_inverse(a: Any) -> np.ndarray:
    """Inverse pose ``a^-1`` (unit quaternion expected)."""
    pa = _vec(a, 7, "pose")
    rot = quat_conjugate(pa[3:])
    pos = -quat_rotate(rot, pa[:3])
    return np.concatenate([pos, rot])


def pose_relative(frame: Any, pose: Any) -> np.ndarray:
    """Expresses ``pose`` (given in the same parent as ``frame``) relative to ``frame``: ``frame^-1 * pose``."""
    return pose_compose(pose_inverse(frame), pose)


def vector_in_frame(frame: Any, v: Any) -> np.ndarray:
    """Expresses the free vector ``v`` (given in ``frame``'s parent) in the axes of ``frame``."""
    f = _vec(frame, 7, "frame")
    return quat_rotate(quat_conjugate(f[3:]), v)


def pose_to_matrix(pose: Any) -> np.ndarray:
    """4x4 homogeneous transform of a pose 7-vector."""
    p = _vec(pose, 7, "pose")
    m = np.eye(4)
    m[:3, :3] = quat_to_matrix(p[3:])
    m[:3, 3] = p[:3]
    return m


def pose_from_matrix(m: Any) -> np.ndarray:
    """Pose 7-vector of a 4x4 homogeneous transform (quaternion with ``w >= 0``)."""
    arr = np.asarray(m, dtype=np.float64)
    if arr.shape != (4, 4):
        msg = f"transform must have shape (4, 4), got {arr.shape}"
        raise ValueError(msg)
    return np.concatenate([arr[:3, 3], quat_from_matrix(arr[:3, :3])])


def webxr_pose_in_frame(frame_rcs: Any, pose_webxr: Any) -> np.ndarray:
    """Expresses a WebXR pose in the aligned robot frame, in RCS axes.

    ``frame_rcs`` is the pose of the robot frame relative to the XR reference space, in RCS axes;
    ``pose_webxr`` is a pose relative to the same reference space as WebXR reports it.
    """
    return pose_relative(frame_rcs, pose_webxr_to_rcs(pose_webxr))


def webxr_vector_in_frame(frame_rcs: Any, v_webxr: Any) -> np.ndarray:
    """Expresses a WebXR free vector (e.g. a controller velocity) in the axes of the aligned robot frame."""
    return vector_in_frame(frame_rcs, vector_webxr_to_rcs(v_webxr))


# ---------------------------------------------------------------------------------------------------------------
# reference vectors shared with the TypeScript implementation
# ---------------------------------------------------------------------------------------------------------------


def _out(values: Any) -> list[float]:
    # rounding to 12 decimals keeps the file stable against last-bit differences of the floating point
    # backends; adding 0.0 turns -0.0 into 0.0
    return [round(float(x), 12) + 0.0 for x in np.asarray(values).ravel()]


def _inp(values: Any) -> np.ndarray:
    # inputs are rounded to 6 decimals and then used exactly as written to the file
    return np.round(np.asarray(values, dtype=np.float64), 6) + 0.0


def _edge_quaternions() -> list[np.ndarray]:
    h = float(np.sqrt(0.5))
    quats = [
        [0.0, 0.0, 0.0, 1.0],  # identity
        [0.0, 0.0, 0.0, -1.0],  # identity, negative sign
        [1.0, 0.0, 0.0, 0.0],  # 180 deg about x
        [0.0, 1.0, 0.0, 0.0],  # 180 deg about y
        [0.0, 0.0, 1.0, 0.0],  # 180 deg about z
        [h, 0.0, 0.0, h],  # 90 deg about x
        [0.0, h, 0.0, h],  # 90 deg about y
        [0.0, 0.0, h, h],  # 90 deg about z
        [0.0, 0.0, -h, h],  # -90 deg about z
        [0.5, 0.5, 0.5, 0.5],  # 120 deg about (1, 1, 1)
        [-0.5, 0.5, -0.5, -0.5],  # negative w
        [1e-6, 0.0, 0.0, 1.0],  # tiny rotation (not exactly unit after rounding)
    ]
    return [np.asarray(q, dtype=np.float64) for q in quats]


def _random_quaternions(rng: np.random.Generator, count: int) -> list[np.ndarray]:
    out = []
    for _ in range(count):
        q = quat_normalize(rng.standard_normal(4))
        out.append(_inp(q))
    return out


def _random_pose(rng: np.random.Generator) -> np.ndarray:
    pos = rng.uniform(-2.0, 2.0, 3)
    rot = quat_normalize(rng.standard_normal(4))
    return _inp(np.concatenate([pos, rot]))


def reference_vectors(seed: int = REFERENCE_SEED) -> dict[str, Any]:
    """Deterministic reference vectors for the conversions, written to ``protocol/fixtures/conventions.json``.

    Inputs are rounded to 6 decimals, results to 12 decimals. Implementations must reproduce the results
    within 1e-6.
    """
    rng = np.random.default_rng(seed)
    edge_positions = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -1.0],
        [-1.5, 2.25, -0.125],
    ]
    positions = [_inp(p) for p in edge_positions] + [_inp(rng.uniform(-3.0, 3.0, 3)) for _ in range(10)]
    quats = [_inp(q) for q in _edge_quaternions()] + _random_quaternions(rng, 10)
    poses = [_inp(np.concatenate([p, q])) for p, q in zip(positions[:8], quats[:8], strict=True)]
    poses += [_random_pose(rng) for _ in range(6)]
    pairs = [(_random_pose(rng), _random_pose(rng)) for _ in range(8)]
    identity = _inp([0, 0, 0, 0, 0, 0, 1])
    pairs.append((identity, _random_pose(rng)))
    pairs.append((poses[2], poses[2]))  # a pose relative to itself is the identity

    return {
        "description": (
            "Reference vectors for the WebXR <-> RCS frame conventions of rcs_webxr. Generated by "
            "protocol/generate.py from rcs_webxr.conventions; do not edit. Poses are [x, y, z, qx, qy, qz, qw]. "
            "Implementations must match every result within 1e-6."
        ),
        "seed": seed,
        "tolerance": 1e-6,
        "webxr_to_rcs": [_out(row) for row in WEBXR_TO_RCS],
        "positions": [{"webxr": _out(p), "rcs": _out(position_webxr_to_rcs(p))} for p in positions],
        "quaternions": [{"webxr": _out(q), "rcs": _out(quat_webxr_to_rcs(q))} for q in quats],
        "poses": [{"webxr": _out(p), "rcs": _out(pose_webxr_to_rcs(p))} for p in poses],
        "quat_multiply": [
            {"a": _out(a[3:]), "b": _out(b[3:]), "result": _out(quat_multiply(a[3:], b[3:]))} for a, b in pairs
        ],
        "quat_rotate": [
            {"quat": _out(q), "vector": _out(p), "result": _out(quat_rotate(q, p))}
            for q, p in zip(quats, positions, strict=False)
        ],
        "pose_compose": [{"a": _out(a), "b": _out(b), "result": _out(pose_compose(a, b))} for a, b in pairs],
        "pose_inverse": [{"pose": _out(p), "result": _out(pose_inverse(p))} for p in poses],
        "pose_relative": [{"frame": _out(a), "pose": _out(b), "result": _out(pose_relative(a, b))} for a, b in pairs],
        "webxr_pose_in_frame": [
            {"frame_rcs": _out(a), "pose_webxr": _out(b), "result": _out(webxr_pose_in_frame(a, b))} for a, b in pairs
        ],
        "webxr_vector_in_frame": [
            {"frame_rcs": _out(a), "vector_webxr": _out(b[:3]), "result": _out(webxr_vector_in_frame(a, b[:3]))}
            for a, b in pairs
        ],
    }
