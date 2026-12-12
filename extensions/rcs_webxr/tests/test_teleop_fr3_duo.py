"""Scripted teleoperation of the simulated FR3 duo through the whole stack, headless.

A FakeHeadset plays the operator: it enters XR, streams controller input like the browser and scripts a
session. ``QuestOperator`` reads it through rcs_webxr's ``MetaQuest3`` and ``TeleopLoop`` steps the env of
``examples/teleop/franka.py`` (simulation branch) with ``StorageWrapper``; see ``teleop_session.py`` for the two
changes that make it deterministic (``realtime=False`` and a lockstep wrapper).

Frames. The headset delivers poses in the aligned robot frame, and ``QuestOperator`` turns controller motion
into a relative action in that frame. ``MultiRobotWrapper`` treats actions as given in the *shared base frame*
(the middle of the duo mount, ``robot_to_shared_base_frame``) and conjugates them into each robot's base frame,
and it reports the TCP in the shared base frame as well. So a controller motion of +5 cm in x moves the right TCP
by +5 cm along the shared frame's x, which is ``R^T (0.05, 0, 0)`` in the right robot's own base frame (``R`` the
rotation of ``robot_to_shared_base_frame["right"]``, a tilted and yawed mount). Both are checked.

Tolerances. The simulated arm tracks a Cartesian target through IK and joint position control; after the
settling steps the residual error is about 0.2 mm and 0.05 degrees (the same in every run: the session is
deterministic). The position tolerance of 3 mm and the angle tolerance of 1 degree leave margin for other
platforms and MuJoCo versions, and are small compared with the motions (20 to 50 mm, 30 degrees) and with the
jumps the checks guard against (centimetres). "No jump" means: no TCP
displacement larger than ``STEP_BOUND`` (2 mm) between consecutive env steps while the operator is not
commanding motion, and a total drift below ``HOLD_BOUND`` (3 mm).
"""

import math
from collections.abc import Iterator
from pathlib import Path

import numpy as np
import pyarrow.dataset as ds
import pytest
from rcs._core.common import Pose
from rcs_webxr import protocol
from rcs_webxr.server import WebXRServer, get_server
from rcs_webxr.testing import FakeHeadset
from rcs_webxr.types import StatusInfo
from rcs_webxr.xr_device.meta_quest3 import COMMAND_HAPTICS
from teleop_session import TeleopSession, start_session

POS_TOL = 0.003  # m
ANGLE_TOL = math.radians(1.0)
STEP_BOUND = 0.002  # m between two env steps while holding
HOLD_BOUND = 0.003  # m in total while holding
SETTLE = 30  # env steps (1 s of simulated time) for the arm to reach a target

HAND = (0.3, -0.2, 1.0)  # where the right controller starts, in the aligned robot frame
IDENTITY = (0.0, 0.0, 0.0, 1.0)


def quat_z(angle: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))


def rotation_angle(a: np.ndarray, b: np.ndarray) -> float:
    """Angle of the rotation between two rotation matrices."""
    cos = (np.trace(a.T @ b) - 1.0) / 2.0
    return float(math.acos(max(-1.0, min(1.0, cos))))


def rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class Operator:
    """The scripted person in the headset: moves the right controller and keeps the operator in sync."""

    def __init__(self, session: TeleopSession, headset: FakeHeadset) -> None:
        self.session = session
        self.headset = headset

    def enter(self) -> None:
        self.headset.enter_xr()
        self.headset.start_streaming(rate=100)
        self.set(pos=HAND, rot=IDENTITY, index=0.0)

    def set(
        self,
        *,
        pos: tuple[float, float, float] | None = None,
        rot: tuple[float, float, float, float] | None = None,
        index: float | None = None,
        grip: float | None = None,
        expect_index: float | None = None,
    ) -> None:
        """Changes the right controller and waits until QuestOperator has processed exactly that state.

        ``expect_index`` is the index trigger value the operator should see (the device reports 0 while it makes
        the robot hold); by default the value that was set.
        """
        fields: dict[str, object] = {}
        if pos is not None:
            fields["pos"] = pos
        if rot is not None:
            fields["rot"] = rot
        if index is not None:
            fields["index_trigger"] = index
        if grip is not None:
            fields["hand_trigger"] = grip
        self.headset.set_hand("right", send=False, **fields)
        want = self.headset.controller.right
        seen_index = want.index_trigger if expect_index is None else expect_index
        self.session.wait_operator(
            lambda d: np.allclose(d.right.pos, want.pos, atol=1e-9)
            and np.allclose(d.right.rot, want.rot, atol=1e-9)
            and d.right.index_trigger == seen_index
            and d.right.hand_trigger == want.hand_trigger
        )

    def move(
        self,
        delta: tuple[float, float, float],
        steps: int = 30,
        *,
        index: float | None = None,
        expect_index: float | None = None,
    ) -> None:
        """Moves the right controller by ``delta`` in ``steps`` increments, one env step per increment."""
        start = np.array(self.headset.controller.right.pos)
        for i in range(1, steps + 1):
            pos = start + np.asarray(delta) * i / steps
            self.set(pos=(float(pos[0]), float(pos[1]), float(pos[2])), index=index, expect_index=expect_index)
            self.session.gate.run(1)

    def rotate_z(self, angle: float, steps: int = 30) -> None:
        for i in range(1, steps + 1):
            self.set(rot=quat_z(angle * i / steps))
            self.session.gate.run(1)

    def press(self, button: str, command: str) -> StatusInfo:
        """Presses ``button`` until the headset shows ``command`` in its status line, then releases it."""
        mark = self.headset.mark()
        self.headset.set_buttons(send=False, **{button: True})
        status = self.headset.wait_for(protocol.Status, lambda m: m.status.last_command == command, since=mark)
        self.headset.set_buttons(send=False, **{button: False})
        self.session.wait_operator(lambda d: not d.buttons.pressed(button))
        return status.status


def assert_holds(session: TeleopSession, since: int, what: str) -> None:
    positions = session.tcp_positions(since)
    steps = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    drift = np.linalg.norm(positions - positions[0], axis=1)
    assert steps.max(initial=0.0) < STEP_BOUND, f"{what}: TCP jumped {steps.max() * 1000:.1f} mm in one step"
    assert drift.max(initial=0.0) < HOLD_BOUND, f"{what}: TCP drifted {drift.max() * 1000:.1f} mm"


@pytest.fixture()
def server(web_root: Path) -> WebXRServer:
    return get_server("127.0.0.1", 0, tls=False, web_root=web_root)  # stopped by conftest's reset_server()


@pytest.fixture()
def session(server: WebXRServer, tmp_path: Path) -> Iterator[TeleopSession]:
    session = start_session(server, tmp_path / "dataset")
    try:
        yield session
    finally:
        session.stop()


def test_scripted_teleop_session(session: TeleopSession, server: WebXRServer):
    gate = session.gate
    r2s = session.robot_to_shared_base_frame["right"]
    headset = FakeHeadset(server)
    op = Operator(session, headset)
    try:
        # the headset gets the scene and its updates, and the initial status
        manifest = headset.wait_for_scene()
        assert session.publisher is not None
        assert manifest == session.publisher.manifest
        headset.wait_for(protocol.State)
        assert headset.wait_for(protocol.Status).status == StatusInfo(recording=False, last_command=None, text="")
        op.enter()
        gate.run(5)

        # --- 1. hold the index trigger and move 5 cm in +x ------------------------------------------------------
        start = session.tcp()
        op.set(index=1.0)
        gate.run(2)
        assert_holds(session, len(gate.observations) - 3, "clutching")
        op.move((0.05, 0.0, 0.0))
        gate.run(SETTLE)
        moved = session.tcp()
        np.testing.assert_allclose(moved.translation() - start.translation(), [0.05, 0.0, 0.0], atol=POS_TOL)
        assert rotation_angle(moved.rotation_m(), start.rotation_m()) < ANGLE_TOL
        # the same motion in the right robot's own base frame: R^T (0.05, 0, 0)
        in_robot = (r2s.inverse() * moved).translation() - (r2s.inverse() * start).translation()
        np.testing.assert_allclose(in_robot, r2s.rotation_m().T @ [0.05, 0.0, 0.0], atol=POS_TOL)
        assert np.linalg.norm(in_robot - [0.05, 0.0, 0.0]) > 0.02  # the mount really is rotated

        # --- 2. rotate the controller 30 degrees about z: the TCP rotates 30 degrees about the shared z ---------
        before = session.tcp()
        op.rotate_z(math.radians(30))
        gate.run(SETTLE)
        rotated = session.tcp()
        relative = rotated.rotation_m() @ before.rotation_m().T
        assert rotation_angle(relative, rot_z(math.radians(30))) < ANGLE_TOL
        # MultiRobotWrapper conjugates relative actions with the full robot_to_shared_base_frame pose, so a pure
        # rotation also moves the TCP by (Rz - I) t, t being the right base's offset in the shared frame
        # (5 cm in y): about 2.6 cm here. Pinned so that a change to this behaviour is noticed.
        base = r2s.translation()
        expected_shift = rot_z(math.radians(30)) @ base - base
        np.testing.assert_allclose(rotated.translation() - before.translation(), expected_shift, atol=POS_TOL)

        # --- 3. release, move the hand away, grab again: no jump -------------------------------------------------
        held = session.tcp()
        mark = len(gate.observations) - 1
        op.set(index=0.0)
        gate.run(5)
        op.set(pos=(0.1, 0.2, 0.8), rot=quat_z(math.radians(-60)))  # free hand motion while released
        gate.run(10)
        op.set(index=1.0)
        gate.run(10)
        assert_holds(session, mark, "release and re-grab")
        np.testing.assert_allclose(session.tcp().translation(), held.translation(), atol=HOLD_BOUND)
        op.move((0.0, 0.0, 0.03), steps=15)  # and it is relative to the new grip point
        gate.run(SETTLE)
        np.testing.assert_allclose(session.tcp().translation() - held.translation(), [0.0, 0.0, 0.03], atol=POS_TOL)
        op.set(index=0.0)
        gate.run(5)

        # --- 4. the hand trigger closes the gripper ----------------------------------------------------------------
        assert session.gripper() > 0.9
        op.set(grip=1.0)
        gate.run(SETTLE)
        assert float(gate.actions[-1]["right"]["gripper"][0]) == 0.0  # hand trigger 1 -> gripper command 0
        # closed: the simulated Robotiq 2F-85 with its fingers pressed together reports a normalized width of
        # about 0.18, not 0
        assert session.gripper() < 0.25
        assert session.gripper("left") > 0.9
        op.set(grip=0.0)
        gate.run(SETTLE)
        assert session.gripper() > 0.9

        # --- 5. A starts recording, B ends it with success and resets -------------------------------------------
        assert op.press("A", "start") == StatusInfo(recording=True, last_command="start", text="")
        assert headset.haptics[-1] == COMMAND_HAPTICS["start"]
        gate.run(1)  # the step that was waiting ran the action from before A; then the loop starts recording
        recorded_steps = 12
        op.move((0.0, 0.02, 0.0), steps=recorded_steps, index=1.0)
        op.set(index=0.0)
        resets = gate.resets
        assert op.press("B", "success") == StatusInfo(recording=False, last_command="success", text="")
        assert headset.haptics[-1] == COMMAND_HAPTICS["success"]
        gate.run(1)  # recorded too; then TeleopLoop marks success, resets the env and the operator
        assert gate.resets == resets + 1
        home = session.tcp()
        np.testing.assert_allclose(home.translation(), start.translation(), atol=POS_TOL)  # homed on reset
        success_rows = recorded_steps + 1

        # --- 6. A again, Y ends the episode as a failure ----------------------------------------------------------
        op.press("A", "start")
        gate.run(1)
        gate.run(7)
        op.press("Y", "failure")
        assert headset.haptics[-1] == COMMAND_HAPTICS["failure"]
        gate.run(1)
        assert gate.resets == resets + 2
        failure_rows = 7 + 1
        gate.run(3)
        assert [s.last_command for s in headset.statuses] == [None, "start", "success", "start", "failure"]
        assert [s.recording for s in headset.statuses] == [False, True, False, True, False]
        assert [h.pulses for h in headset.haptics] == [1, 2, 1, 3]

        # --- 7. the menu opens mid-motion: the robot holds, and does not jump after it closes ------------------
        op.set(index=1.0)
        gate.run(2)
        op.move((0.03, 0.0, 0.0), steps=10)
        headset.open_menu()
        op.set(expect_index=0.0)  # the device reports the trigger released while the menu is open
        gate.run(2)  # the waiting step still carries the last target
        mark = len(gate.observations) - 1
        op.move((0.0, 0.05, 0.0), steps=10, expect_index=0.0)  # the hand keeps moving in the menu
        gate.run(5)
        assert_holds(session, mark, "menu open")
        headset.close_menu()
        op.set()  # released once, then held again: QuestOperator re-clutches where the hand is now
        gate.run(10)
        assert_holds(session, mark, "after the menu closed")
        op.set(index=0.0)
        gate.run(3)

        # --- 8. disconnect mid-motion: holds; reconnect: no jump ------------------------------------------------
        op.set(index=1.0)
        gate.run(2)
        op.move((-0.02, 0.0, 0.0), steps=10)  # no settling: the page goes away mid-motion
        headset.close()
        first = len(gate.infos)
        gate.run(SETTLE)
        # Without data QuestOperator keeps its last action (pinned by its characterization tests), unlike a menu or
        # tracking reset, where the device reports the trigger released and the robot stops where it is. So the
        # commanded target stays exactly where it was, and the arm finishes the few millimetres of tracking lag
        # towards it and stops there; it does not keep moving.
        targets = np.array([info["right"]["absolute_action"] for info in gate.infos[first:]])
        np.testing.assert_array_equal(targets, np.broadcast_to(targets[0], targets.shape))
        target = r2s * Pose(translation=targets[0][:3], quaternion=targets[0][3:])
        np.testing.assert_allclose(session.tcp().translation(), target.translation(), atol=POS_TOL)
        mark = len(gate.observations) - 10
        assert_holds(session, mark, "disconnected, after reaching the last target")
        headset = FakeHeadset(server)  # a new page: hand somewhere else, trigger still held
        op = Operator(session, headset)
        headset.enter_xr()
        headset.set_hand("right", send=False, pos=(0.4, 0.0, 1.1), index_trigger=1.0)
        headset.start_streaming(rate=100)
        op.set()
        gate.run(10)
        assert_holds(session, mark, "after reconnecting")

        # --- 9. tracking reset: holds until acknowledged, no jump afterwards -------------------------------------
        op.move((0.0, 0.0, -0.02), steps=10)  # mid-motion again
        headset.tracking_reset()
        op.set(expect_index=0.0)
        gate.run(2)  # the waiting step still carries the last target
        mark = len(gate.observations) - 1
        op.move((0.1, 0.1, 0.1), steps=10, expect_index=0.0)  # the reset moved the frame: the pose jumps
        gate.run(5)
        assert_holds(session, mark, "tracking reset pending")
        headset.acknowledge_reset("frame_ok")
        op.set()
        gate.run(10)
        assert_holds(session, mark, "after the reset was acknowledged")
        op.set(index=0.0)
        gate.run(2)
    finally:
        headset.close()

    # the recorded episodes, read back after the loop and the storage are closed
    session.stop()
    table = ds.dataset(str(session.data_dir), format="parquet").to_table(columns=["uuid", "step", "success"])
    episodes: dict[str, list[tuple[int, bool]]] = {}
    for uuid, step, success in zip(*(table.column(c).to_pylist() for c in ("uuid", "step", "success")), strict=True):
        episodes.setdefault(uuid, []).append((step, success))
    assert len(episodes) == 2
    by_length = {len(rows): sorted(rows) for rows in episodes.values()}
    assert set(by_length) == {success_rows, failure_rows}
    succeeded, failed = by_length[success_rows], by_length[failure_rows]
    assert [step for step, _ in succeeded] == list(range(success_rows))
    assert [ok for _, ok in succeeded] == [False] * (success_rows - 1) + [True]
    assert [ok for _, ok in failed] == [False] * failure_rows


def test_trigger_held_through_success_reset_does_not_jump(session: TeleopSession, server: WebXRServer):
    """B pressed while the index trigger stays held: after the env reset the robot re-clutches where it is.

    Before the fix, ``QuestOperator`` kept the remembered trigger state across ``reset_operator_state()``, so the
    first action after the reset was the controller's absolute pose instead of a delta (the TCP jumped about
    16 cm at about 1 m/s).
    """
    gate = session.gate
    headset = FakeHeadset(server)
    op = Operator(session, headset)
    try:
        headset.wait_for_scene()
        op.enter()
        # a hand position close to the frame origin, so that the absolute pose the bug used is reachable for the
        # arm and shows as a jump (a pose 1 m away would just fail IK and hide it)
        op.set(pos=(0.08, 0.06, 0.0))
        gate.run(5)
        home = session.tcp()

        op.press("A", "start")
        gate.run(1)
        op.set(index=1.0)
        gate.run(2)
        op.move((0.05, 0.0, 0.0), steps=15)
        gate.run(5)
        resets = gate.resets
        # B with the trigger still held, which stays held through the reset
        assert op.press("B", "success").last_command == "success"
        gate.run(1)  # TeleopLoop marks success, resets the env and the operator
        assert gate.resets == resets + 1
        mark = len(gate.observations) - 1  # the observation returned by the reset
        np.testing.assert_allclose(session.tcp().translation(), home.translation(), atol=POS_TOL)

        op.set(index=1.0)  # still held
        gate.run(SETTLE)
        assert_holds(session, mark, "trigger held through the reset")
        np.testing.assert_allclose(session.tcp().translation(), home.translation(), atol=HOLD_BOUND)

        # it keeps following relative motion from where the hand is now
        op.move((0.0, 0.0, 0.03), steps=15)
        gate.run(SETTLE)
        positions = session.tcp_positions(mark)
        assert np.linalg.norm(np.diff(positions, axis=0), axis=1).max() < 0.01  # no jump while following either
        np.testing.assert_allclose(session.tcp().translation() - home.translation(), [0.0, 0.0, 0.03], atol=POS_TOL)
        op.set(index=0.0)
        gate.run(2)
        assert headset.statuses[-1].last_command == "success"
    finally:
        headset.close()
