import json

import numpy as np
import pytest
from rcs_webxr import conventions as cv

from rcs import common

RNG_SEED = 7


def _random_quat(rng: np.random.Generator) -> np.ndarray:
    return cv.quat_normalize(rng.standard_normal(4))


def _random_pose(rng: np.random.Generator) -> np.ndarray:
    return np.concatenate([rng.uniform(-2, 2, 3), _random_quat(rng)])


def _rcs_pose(pose: np.ndarray) -> common.Pose:
    return common.Pose(quaternion=np.asarray(pose[3:]), translation=np.asarray(pose[:3]))


def _same_rotation(a: np.ndarray, b: np.ndarray) -> bool:
    # q and -q are the same rotation
    return bool(np.allclose(a, b, atol=1e-9) or np.allclose(a, -b, atol=1e-9))


def test_basis_change_is_a_proper_rotation():
    m = cv.WEBXR_TO_RCS
    np.testing.assert_allclose(m @ m.T, np.eye(3))
    assert np.linalg.det(m) == pytest.approx(1.0)
    np.testing.assert_array_equal(cv.RCS_TO_WEBXR, m.T)
    assert not m.flags.writeable


@pytest.mark.parametrize(
    ("webxr", "rcs"),
    [
        ([0, 0, -1], [1, 0, 0]),  # webxr forward is rcs forward (+x)
        ([-1, 0, 0], [0, 1, 0]),  # webxr left is rcs left (+y)
        ([0, 1, 0], [0, 0, 1]),  # up stays up
        ([1, 2, 3], [-3, -1, 2]),
    ],
)
def test_axes(webxr, rcs):
    np.testing.assert_allclose(cv.position_webxr_to_rcs(webxr), rcs)
    np.testing.assert_allclose(cv.vector_webxr_to_rcs(webxr), rcs)
    np.testing.assert_allclose(cv.position_rcs_to_webxr(rcs), webxr)
    np.testing.assert_allclose(cv.vector_rcs_to_webxr(rcs), webxr)


def test_batch_conversion():
    pts = np.arange(12, dtype=float).reshape(4, 3)
    out = cv.position_webxr_to_rcs(pts)
    assert out.shape == (4, 3)
    for p, o in zip(pts, out, strict=True):
        np.testing.assert_allclose(cv.position_webxr_to_rcs(p), o)
    quats = np.stack([_random_quat(np.random.default_rng(i)) for i in range(5)])
    np.testing.assert_allclose(cv.quat_rcs_to_webxr(cv.quat_webxr_to_rcs(quats)), quats)
    poses = np.stack([_random_pose(np.random.default_rng(i)) for i in range(5)])
    np.testing.assert_allclose(cv.pose_rcs_to_webxr(cv.pose_webxr_to_rcs(poses)), poses)


def test_identity_orientation_is_preserved():
    np.testing.assert_array_equal(cv.quat_webxr_to_rcs([0, 0, 0, 1]), [0, 0, 0, 1])
    np.testing.assert_array_equal(cv.quat_webxr_to_rcs([0, 0, 0, -1]), [0, 0, 0, -1])


def test_quaternion_conversion_is_basis_change_of_rotation_matrix():
    rng = np.random.default_rng(RNG_SEED)
    for _ in range(50):
        q = _random_quat(rng)
        r_webxr = cv.quat_to_matrix(q)
        r_rcs = cv.quat_to_matrix(cv.quat_webxr_to_rcs(q))
        np.testing.assert_allclose(r_rcs, cv.WEBXR_TO_RCS @ r_webxr @ cv.WEBXR_TO_RCS.T, atol=1e-12)


def test_rotated_vector_commutes_with_conversion():
    rng = np.random.default_rng(RNG_SEED)
    for _ in range(50):
        q = _random_quat(rng)
        v = rng.standard_normal(3)
        lhs = cv.vector_webxr_to_rcs(cv.quat_rotate(q, v))
        rhs = cv.quat_rotate(cv.quat_webxr_to_rcs(q), cv.vector_webxr_to_rcs(v))
        np.testing.assert_allclose(lhs, rhs, atol=1e-12)


def test_round_trips():
    rng = np.random.default_rng(RNG_SEED)
    for _ in range(50):
        p = rng.standard_normal(3)
        q = _random_quat(rng)
        pose = _random_pose(rng)
        np.testing.assert_allclose(cv.position_rcs_to_webxr(cv.position_webxr_to_rcs(p)), p, atol=1e-15)
        np.testing.assert_allclose(cv.quat_rcs_to_webxr(cv.quat_webxr_to_rcs(q)), q, atol=1e-15)
        np.testing.assert_allclose(cv.pose_webxr_to_rcs(cv.pose_rcs_to_webxr(pose)), pose, atol=1e-15)
        np.testing.assert_allclose(cv.pose_compose(pose, cv.pose_inverse(pose)), [0, 0, 0, 0, 0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(cv.pose_from_matrix(cv.pose_to_matrix(pose))[:3], pose[:3], atol=1e-12)
        assert _same_rotation(cv.pose_from_matrix(cv.pose_to_matrix(pose))[3:], pose[3:])


def test_quaternion_maths_matches_rcs_pose():
    rng = np.random.default_rng(RNG_SEED)
    for _ in range(50):
        a = _random_quat(rng)
        b = _random_quat(rng)
        v = rng.standard_normal(3)
        pa = common.Pose(quaternion=a)
        pb = common.Pose(quaternion=b)
        assert _same_rotation(cv.quat_multiply(a, b), (pa * pb).rotation_q())
        np.testing.assert_allclose(cv.quat_to_matrix(a), pa.rotation_m(), atol=1e-12)
        np.testing.assert_allclose(cv.quat_rotate(a, v), pa.rotation_m() @ v, atol=1e-12)
        assert _same_rotation(cv.quat_from_matrix(pa.rotation_m()), a)


def test_pose_maths_matches_rcs_pose():
    rng = np.random.default_rng(RNG_SEED)
    for _ in range(50):
        a = _random_pose(rng)
        b = _random_pose(rng)
        composed = _rcs_pose(a) * _rcs_pose(b)
        np.testing.assert_allclose(cv.pose_to_matrix(cv.pose_compose(a, b)), composed.pose_matrix(), atol=1e-9)
        inverse = _rcs_pose(a).inverse()
        np.testing.assert_allclose(cv.pose_to_matrix(cv.pose_inverse(a)), inverse.pose_matrix(), atol=1e-9)
        relative = _rcs_pose(a).inverse() * _rcs_pose(b)
        np.testing.assert_allclose(cv.pose_to_matrix(cv.pose_relative(a, b)), relative.pose_matrix(), atol=1e-9)


def test_pose_conversion_matches_basis_change_of_transform():
    rng = np.random.default_rng(RNG_SEED)
    c = np.eye(4)
    c[:3, :3] = cv.WEBXR_TO_RCS
    for _ in range(50):
        pose = _random_pose(rng)
        expected = c @ _rcs_pose(pose).pose_matrix() @ np.linalg.inv(c)
        np.testing.assert_allclose(cv.pose_to_matrix(cv.pose_webxr_to_rcs(pose)), expected, atol=1e-12)


def test_composition_consistency_with_conversion():
    # converting and then composing equals composing and then converting
    rng = np.random.default_rng(RNG_SEED)
    for _ in range(50):
        a = _random_pose(rng)
        b = _random_pose(rng)
        lhs = cv.pose_webxr_to_rcs(cv.pose_compose(a, b))
        rhs = cv.pose_compose(cv.pose_webxr_to_rcs(a), cv.pose_webxr_to_rcs(b))
        np.testing.assert_allclose(lhs, rhs, atol=1e-12)


def test_pose_in_aligned_frame():
    # robot frame 1 m in front of the reference space origin (webxr -z), turned 90 deg left about up
    h = np.sqrt(0.5)
    frame_rcs = np.array([1.0, 0.0, 0.0, 0.0, 0.0, h, h])
    # a controller 1 m in front and 0.5 m to the left of the origin, in webxr coordinates, identity rotation
    pose_webxr = np.array([-0.5, 1.2, -1.0, 0.0, 0.0, 0.0, 1.0])
    rel = cv.webxr_pose_in_frame(frame_rcs, pose_webxr)
    # in rcs axes the controller is at (1, 0.5, 1.2); seen from the turned frame it is 0.5 m along -x'
    np.testing.assert_allclose(rel[:3], [0.5, 0.0, 1.2], atol=1e-12)
    np.testing.assert_allclose(rel[3:], [0.0, 0.0, -h, h], atol=1e-12)
    # velocity forward in webxr (-z) is +x in rcs, which is -y in the turned frame
    np.testing.assert_allclose(cv.webxr_vector_in_frame(frame_rcs, [0, 0, -1]), [0, -1, 0], atol=1e-12)
    identity = [0, 0, 0, 0, 0, 0, 1]
    np.testing.assert_allclose(cv.webxr_pose_in_frame(identity, pose_webxr), cv.pose_webxr_to_rcs(pose_webxr))


def test_quat_from_matrix_branches():
    for q in [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1], [0.5, 0.5, 0.5, -0.5]]:
        out = cv.quat_from_matrix(cv.quat_to_matrix(q))
        assert _same_rotation(out, np.asarray(q, dtype=float))
        assert out[3] >= 0


def test_invalid_shapes_and_values():
    with pytest.raises(ValueError, match="last dimension 3"):
        cv.position_webxr_to_rcs([1, 2])
    with pytest.raises(ValueError, match="last dimension 4"):
        cv.quat_webxr_to_rcs(1.0)
    with pytest.raises(ValueError, match="last dimension 7"):
        cv.pose_compose([0] * 6, [0] * 7)
    with pytest.raises(ValueError, match="cannot normalize"):
        cv.quat_normalize([0, 0, 0, 0])
    with pytest.raises(ValueError, match="cannot normalize"):
        cv.quat_normalize([np.nan, 0, 0, 1])
    with pytest.raises(ValueError, match=r"\(3, 3\)"):
        cv.quat_from_matrix(np.eye(4))
    with pytest.raises(ValueError, match=r"\(4, 4\)"):
        cv.pose_from_matrix(np.eye(3))


def test_reference_vectors_are_deterministic_and_consistent():
    ref = cv.reference_vectors()
    assert ref == cv.reference_vectors()
    assert ref != cv.reference_vectors(seed=1)
    json.dumps(ref, allow_nan=False)
    for case in ref["poses"]:
        np.testing.assert_allclose(cv.pose_rcs_to_webxr(case["rcs"]), case["webxr"], atol=1e-9)
    for case in ref["pose_relative"]:
        expected = _rcs_pose(np.array(case["frame"])).inverse() * _rcs_pose(np.array(case["pose"]))
        np.testing.assert_allclose(
            cv.pose_to_matrix(case["result"]), expected.pose_matrix(), atol=1e-5
        )  # inputs are rounded
    sections = [k for k, v in ref.items() if isinstance(v, list) and k != "webxr_to_rcs"]
    assert all(len(ref[k]) >= 6 for k in sections)
