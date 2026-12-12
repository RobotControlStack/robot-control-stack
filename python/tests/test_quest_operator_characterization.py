"""Characterization tests for QuestOperator.

They drive the real ``run()`` loop in its thread with a scripted reader in place of rcs_webxr's ``MetaQuest3``, so
neither rcs_webxr nor a headset is needed. The reader hands out one packet per poll and the test waits until the
loop polls again, which means the previous packet has been fully processed; every step is therefore
deterministic.

Every test runs twice: once with SimPublisher/IRIS packet dicts and once with the same packets as typed
``ControllerData``; both must give identical results.
"""

import queue
import threading
from collections.abc import Callable, Iterator
from typing import Any

import numpy as np
import pytest
from rcs._core.common import Pose
from rcs.operator import quest
from rcs.operator.controller_data import ControllerData
from rcs.operator.quest import QuestConfig, QuestOperator

S = float(np.sqrt(0.5))
IDENTITY_Q = (0.0, 0.0, 0.0, 1.0)
ROT_Z_90 = (0.0, 0.0, S, S)
ROT_Z_180 = (0.0, 0.0, 1.0, 0.0)
ROT_X_90 = (S, 0.0, 0.0, S)
IDENTITY_TQUAT = np.array([0.0, 0.0, 0.0, *IDENTITY_Q])
TIMEOUT = 5.0


def hand(
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rot: tuple[float, float, float, float] = IDENTITY_Q,
    index: float = 0.0,
    grip: float = 0.0,
) -> dict[str, Any]:
    return {
        "pos": list(pos),
        "rot": list(rot),
        "vel": [0.0, 0.0, 0.0],
        "ang_vel": [0.0, 0.0, 0.0],
        "index_trigger": index,
        "hand_trigger": grip,
    }


def packet(
    left: dict[str, Any] | None = None,
    right: dict[str, Any] | None = None,
    A: bool = False,
    B: bool = False,
    X: bool = False,
    Y: bool = False,
) -> dict[str, Any]:
    return {
        "left": hand() if left is None else left,
        "right": hand() if right is None else right,
        "A": A,
        "B": B,
        "X": X,
        "Y": Y,
    }


class ScriptedReader:
    """Stands in for rcs_webxr's MetaQuest3: hands out scripted packets, one per poll of the operator loop."""

    def __init__(self) -> None:
        self._packets: queue.Queue[Any] = queue.Queue()
        self._polls: queue.Queue[None] = queue.Queue()
        self._disconnected = threading.Event()
        self.disconnect_calls = 0

    def get_controller_data(self) -> Any:
        if self._disconnected.is_set():
            return None
        self._polls.put(None)
        while True:
            try:
                return self._packets.get(timeout=0.01)
            except queue.Empty:
                if self._disconnected.is_set():
                    return None

    def disconnect(self) -> None:
        self.disconnect_calls += 1
        self._disconnected.set()

    def wait_for_poll(self) -> None:
        self._polls.get(timeout=TIMEOUT)

    def feed(self, data: Any) -> None:
        """Delivers one packet and returns once the loop has processed it and asks for the next one."""
        self._packets.put(data)
        self.wait_for_poll()


class Harness:
    def __init__(self, operator: QuestOperator, reader: ScriptedReader, sleeps: list[float], typed: bool) -> None:
        self.operator = operator
        self.reader = reader
        self.sleeps = sleeps
        self.typed = typed

    def feed(self, *packets: Any) -> None:
        for data in packets:
            typed = self.typed and isinstance(data, dict)
            self.reader.feed(ControllerData.from_simpub_dict(data) if typed else data)

    def action(self, controller: str) -> np.ndarray:
        return self.operator.consume_action()[controller]["tquat"]

    def gripper(self, controller: str) -> float:
        return float(self.operator.consume_action()[controller]["gripper"][0])


@pytest.fixture(params=["dict", "typed"])
def make_harness(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> Iterator[Callable[..., Harness]]:
    started: list[QuestOperator] = []
    device_names: list[str] = []
    sleeps: list[float] = []

    def fake_sleep(seconds: float) -> None:
        # the loop sleeps 0.5 s after an empty read; record it instead of waiting
        sleeps.append(seconds)
        threading.Event().wait(0.001)

    def make(**config: Any) -> Harness:
        reader = ScriptedReader()

        def fake_device(name: str) -> ScriptedReader:
            device_names.append(name)
            return reader

        monkeypatch.setattr(quest, "MetaQuest3", fake_device, raising=False)
        monkeypatch.setattr(quest, "sleep", fake_sleep)
        config.setdefault("read_frequency", 1000)
        operator = QuestOperator(QuestConfig(**config))
        assert device_names[-1] == "RCSNode"
        operator.start()
        started.append(operator)
        reader.wait_for_poll()
        return Harness(operator, reader, sleeps, typed=request.param == "typed")

    yield make

    for operator in started:
        operator.close()
        assert not operator.is_alive()


def drained(harness: Harness) -> Harness:
    """Consumes the commands queued by the constructor so a test starts from a clean slate."""
    harness.operator.consume_commands()
    return harness


@pytest.fixture()
def h(make_harness: Callable[..., Harness]) -> Harness:
    return drained(make_harness())


# --- initial state --------------------------------------------------------------------------------------------


def test_initial_state(make_harness: Callable[..., Harness]):
    harness = make_harness()
    cmds = harness.operator.consume_commands()
    assert cmds.reset_origin_to_current == {"left": True, "right": True}
    assert not cmds.record
    assert not cmds.success
    assert not cmds.failure
    assert not cmds.sync_position
    actions = harness.operator.consume_action()
    assert set(actions) == {"left", "right"}
    for controller in ("left", "right"):
        assert np.allclose(actions[controller]["tquat"], IDENTITY_TQUAT)
        assert np.allclose(actions[controller]["gripper"], [1.0])


def test_close_disconnects_reader_and_stops_thread(make_harness: Callable[..., Harness]):
    harness = make_harness()
    harness.operator.close()
    assert harness.reader.disconnect_calls == 1
    assert not harness.operator.is_alive()


# --- clutch: press, hold, release ------------------------------------------------------------------------------


def test_trigger_press_sets_offset_and_yields_identity(h: Harness):
    h.feed(packet(right=hand(pos=(0.1, 0.2, 0.3), rot=ROT_Z_90, index=1.0)))
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)
    assert np.allclose(h.action("left"), IDENTITY_TQUAT)
    assert h.operator.consume_commands().reset_origin_to_current == {}


def test_moving_without_trigger_does_nothing(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.1, 0.2, 0.3))),
        packet(right=hand(pos=(0.5, 0.5, 0.5), rot=ROT_Z_90, index=0.5)),  # 0.5 is not pressed (> 0.5 needed)
        packet(right=hand(pos=(0.6, 0.6, 0.6), rot=ROT_Z_180, index=0.5)),
    )
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)


def test_trigger_threshold_is_strictly_above_half(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), index=0.51)),
        packet(right=hand(pos=(0.1, 0.0, 0.0), index=0.51)),
    )
    assert np.allclose(h.action("right"), [0.1, 0.0, 0.0, *IDENTITY_Q])


def test_holding_and_moving_yields_relative_translation(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.1, 0.2, 0.3), index=1.0)),
        packet(right=hand(pos=(0.15, 0.1, 0.5), index=0.9)),
    )
    assert np.allclose(h.action("right"), [0.05, -0.1, 0.2, *IDENTITY_Q])
    assert np.allclose(h.action("left"), IDENTITY_TQUAT)


def test_translation_is_a_world_frame_difference_independent_of_controller_rotation(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), rot=ROT_Z_90, index=1.0)),
        packet(right=hand(pos=(0.1, 0.0, 0.0), rot=ROT_Z_90, index=1.0)),
    )
    assert np.allclose(h.action("right"), [0.1, 0.0, 0.0, *IDENTITY_Q])


def test_holding_and_rotating_yields_relative_rotation(h: Harness):
    h.feed(
        packet(left=hand(pos=(0.2, 0.0, 0.0), rot=ROT_Z_90, index=1.0)),
        packet(left=hand(pos=(0.2, 0.1, 0.0), rot=ROT_Z_180, index=1.0)),
    )
    # current * offset^-1: from 90 deg to 180 deg about z is +90 deg about z
    assert np.allclose(h.action("left"), [0.0, 0.1, 0.0, 0.0, 0.0, S, S])
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)


def test_set_frame_conjugates_the_relative_transform(h: Harness):
    # _set_frame is identity by default; a rotated frame maps the transform T to S^-1 * T * S
    h.operator._set_frame["right"] = Pose(quaternion=np.array(ROT_Z_90))
    h.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), index=1.0)),
        packet(right=hand(pos=(0.1, 0.0, 0.0), rot=ROT_X_90, index=1.0)),
    )
    assert np.allclose(h.action("right"), [0.0, -0.1, 0.0, 0.0, -S, 0.0, S])


def test_include_rotation_false_drops_rotation(make_harness: Callable[..., Harness]):
    harness = drained(make_harness(include_rotation=False))
    harness.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), rot=ROT_Z_90, index=1.0)),
        packet(right=hand(pos=(0.1, 0.2, 0.3), rot=ROT_Z_180, index=1.0)),
    )
    assert np.allclose(harness.action("right"), [0.1, 0.2, 0.3, *IDENTITY_Q])


def test_include_rotation_false_applies_after_set_frame(make_harness: Callable[..., Harness]):
    harness = drained(make_harness(include_rotation=False))
    harness.operator._set_frame["right"] = Pose(quaternion=np.array(ROT_Z_90))
    harness.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), index=1.0)),
        packet(right=hand(pos=(0.1, 0.0, 0.0), rot=ROT_X_90, index=1.0)),
    )
    assert np.allclose(harness.action("right"), [0.0, -0.1, 0.0, *IDENTITY_Q])


def test_consume_action_does_not_reset_the_action(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), index=1.0)),
        packet(right=hand(pos=(0.0, 0.0, 0.1), index=1.0)),
    )
    first = h.action("right")
    second = h.action("right")
    assert np.allclose(first, [0.0, 0.0, 0.1, *IDENTITY_Q])
    assert np.allclose(second, first)


def test_release_resets_pose_and_requests_origin_reset_for_that_controller_only(h: Harness):
    h.feed(
        packet(left=hand(index=1.0), right=hand(index=1.0)),
        packet(left=hand(pos=(0.1, 0.0, 0.0), index=1.0), right=hand(pos=(0.0, 0.2, 0.0), index=1.0)),
    )
    assert h.operator.consume_commands().reset_origin_to_current == {}

    h.feed(packet(left=hand(pos=(0.1, 0.0, 0.0), index=1.0), right=hand(pos=(0.0, 0.3, 0.0), index=0.0)))
    cmds = h.operator.consume_commands()
    assert cmds.reset_origin_to_current == {"right": True}
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)
    assert np.allclose(h.action("left"), [0.1, 0.0, 0.0, *IDENTITY_Q])

    # the origin reset is edge-triggered: no repeat while the trigger stays released
    h.feed(packet(left=hand(pos=(0.1, 0.0, 0.0), index=1.0), right=hand(pos=(0.0, 0.4, 0.0))))
    assert h.operator.consume_commands().reset_origin_to_current == {}

    h.feed(packet(left=hand(pos=(0.1, 0.0, 0.0), index=0.2), right=hand(pos=(0.0, 0.4, 0.0))))
    assert h.operator.consume_commands().reset_origin_to_current == {"left": True}
    assert np.allclose(h.action("left"), IDENTITY_TQUAT)


def test_repress_after_release_does_not_jump(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), index=1.0)),
        packet(right=hand(pos=(0.2, 0.0, 0.0), index=1.0)),
        packet(right=hand(pos=(0.3, 0.0, 0.0), index=0.0)),
        packet(right=hand(pos=(0.5, 0.5, 0.5), rot=ROT_Z_90, index=0.0)),
        packet(right=hand(pos=(0.6, 0.5, 0.5), rot=ROT_Z_90, index=1.0)),
    )
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)
    h.feed(packet(right=hand(pos=(0.6, 0.5, 0.45), rot=ROT_Z_180, index=1.0)))
    assert np.allclose(h.action("right"), [0.0, 0.0, -0.05, 0.0, 0.0, S, S])


def test_unchanged_pressed_trigger_keeps_offset(h: Harness):
    h.feed(packet(right=hand(pos=(0.1, 0.1, 0.1), index=1.0)))
    for z in (0.2, 0.3, 0.4):
        h.feed(packet(right=hand(pos=(0.1, 0.1, z), index=1.0)))
    assert np.allclose(h.action("right"), [0.0, 0.0, 0.3, *IDENTITY_Q])


# --- gripper ----------------------------------------------------------------------------------------------------


def test_hand_trigger_maps_to_gripper_one_minus_value(h: Harness):
    h.feed(packet(left=hand(grip=0.25), right=hand(grip=1.0)))
    assert h.gripper("left") == pytest.approx(0.75)
    assert h.gripper("right") == pytest.approx(0.0)
    h.feed(packet(left=hand(grip=0.0), right=hand(grip=0.4)))
    assert h.gripper("left") == pytest.approx(1.0)
    assert h.gripper("right") == pytest.approx(0.6)


def test_gripper_follows_hand_trigger_independently_of_index_trigger(h: Harness):
    h.feed(
        packet(right=hand(index=1.0, grip=0.3)),
        packet(right=hand(index=0.0, grip=0.8)),
    )
    assert h.gripper("right") == pytest.approx(0.2)


# --- buttons ----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(("button", "command"), [("A", "record"), ("B", "success"), ("Y", "failure")])
def test_button_rising_edge_sets_command_once_per_press(h: Harness, button: str, command: str):
    pressed: dict[str, Any] = {button: True}
    h.feed(packet(**pressed))
    cmds = h.operator.consume_commands()
    assert getattr(cmds, command) is True
    others = {"record", "success", "failure"} - {command}
    assert not any(getattr(cmds, other) for other in others)

    # held: no new command
    h.feed(packet(**pressed), packet(**pressed))
    assert getattr(h.operator.consume_commands(), command) is False

    # released and pressed again: one new command, even if not consumed in between
    h.feed(packet(), packet(**pressed), packet(**pressed))
    assert getattr(h.operator.consume_commands(), command) is True
    assert getattr(h.operator.consume_commands(), command) is False


def test_commands_accumulate_until_consumed(h: Harness):
    h.feed(packet(A=True), packet(B=True), packet(Y=True))
    cmds = h.operator.consume_commands()
    assert cmds.record
    assert cmds.success
    assert cmds.failure


def test_x_button_has_no_command(h: Harness):
    h.feed(packet(X=True), packet(), packet(X=True))
    cmds = h.operator.consume_commands()
    assert not cmds.record
    assert not cmds.success
    assert not cmds.failure
    assert not cmds.sync_position
    assert cmds.reset_origin_to_current == {}


def test_consume_commands_clears(h: Harness):
    h.feed(packet(right=hand(index=1.0), A=True), packet(right=hand(index=0.0), A=True))
    cmds = h.operator.consume_commands()
    assert cmds.record
    assert cmds.reset_origin_to_current == {"right": True}
    cleared = h.operator.consume_commands()
    assert not cleared.record
    assert not cleared.success
    assert not cleared.failure
    assert cleared.reset_origin_to_current == {}


# --- left/right swap --------------------------------------------------------------------------------------------


def test_switched_left_right_swaps_hands_but_not_buttons(make_harness: Callable[..., Harness]):
    harness = drained(make_harness(switched_left_right=True))
    harness.feed(
        packet(left=hand(pos=(0.0, 0.0, 0.0), index=1.0, grip=0.2), right=hand(grip=0.9), A=True),
        packet(left=hand(pos=(0.1, 0.0, 0.0), index=1.0, grip=0.2), right=hand(grip=0.9)),
    )
    # the physical left controller drives "right" and vice versa
    assert np.allclose(harness.action("right"), [0.1, 0.0, 0.0, *IDENTITY_Q])
    assert np.allclose(harness.action("left"), IDENTITY_TQUAT)
    assert harness.gripper("right") == pytest.approx(0.8)
    assert harness.gripper("left") == pytest.approx(0.1)
    assert harness.operator.consume_commands().record is True

    harness.feed(packet(left=hand(index=0.0)))
    assert harness.operator.consume_commands().reset_origin_to_current == {"right": True}


# --- missing data -----------------------------------------------------------------------------------------------


def test_none_packets_do_not_crash_or_change_state(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), index=1.0, grip=0.4), A=True),
        packet(right=hand(pos=(0.1, 0.0, 0.0), index=1.0, grip=0.4), A=True),
    )
    assert h.operator.consume_commands().record is True
    before = h.operator.consume_action()

    h.feed(None, None, None)
    assert h.operator.is_alive()
    after = h.operator.consume_action()
    for controller in ("left", "right"):
        assert np.allclose(after[controller]["tquat"], before[controller]["tquat"])
        assert np.allclose(after[controller]["gripper"], before[controller]["gripper"])
    cmds = h.operator.consume_commands()
    assert not cmds.record
    assert cmds.reset_origin_to_current == {}
    # each empty read backs off for 0.5 s
    assert h.sleeps.count(0.5) >= 3

    # the previous packet is kept across the gap: A still held is no new press, the clutch is still engaged
    h.feed(packet(right=hand(pos=(0.2, 0.0, 0.0), index=1.0, grip=0.4), A=True))
    assert h.operator.consume_commands().record is False
    assert np.allclose(h.action("right"), [0.2, 0.0, 0.0, *IDENTITY_Q])


def test_none_before_first_packet(h: Harness):
    h.feed(None)
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)
    h.feed(packet(A=True))
    assert h.operator.consume_commands().record is True


# --- reset_operator_state ---------------------------------------------------------------------------------------


def test_reset_operator_state_resets_poses_grippers_and_requests_origin_reset(h: Harness):
    h.feed(
        packet(left=hand(index=1.0, grip=0.5), right=hand(index=1.0, grip=0.9)),
        packet(left=hand(pos=(0.1, 0.0, 0.0), index=1.0, grip=0.5), right=hand(pos=(0.0, 0.1, 0.0), grip=0.9)),
    )
    h.operator.consume_commands()

    h.operator.reset_operator_state()
    actions = h.operator.consume_action()
    for controller in ("left", "right"):
        assert np.allclose(actions[controller]["tquat"], IDENTITY_TQUAT)
        assert np.allclose(actions[controller]["gripper"], [1.0])
    assert h.operator.consume_commands().reset_origin_to_current == {"left": True, "right": True}


def test_reset_operator_state_while_trigger_held_reclutches(h: Harness):
    # A trigger still held across the reset counts as a new press: the offset becomes the current pose, so the
    # first action after the reset is the identity, not the absolute controller pose.
    h.feed(
        packet(right=hand(pos=(0.3, 0.2, 0.1), index=1.0)),
        packet(right=hand(pos=(0.3, 0.2, 0.2), index=1.0)),
    )
    h.operator.reset_operator_state()
    h.feed(packet(right=hand(pos=(0.3, 0.2, 0.25), rot=ROT_Z_90, index=1.0)))
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)
    # and it keeps following relative motion from the new grip point
    h.feed(packet(right=hand(pos=(0.3, 0.2, 0.3), rot=ROT_Z_90, index=1.0)))
    assert np.allclose(h.action("right"), [0.0, 0.0, 0.05, *IDENTITY_Q])


def test_reset_operator_state_while_both_triggers_held_reclutches_both(h: Harness):
    h.feed(
        packet(left=hand(pos=(-0.2, 0.1, 0.0), index=1.0), right=hand(pos=(0.3, 0.2, 0.1), index=1.0)),
        packet(left=hand(pos=(-0.2, 0.1, 0.1), index=1.0), right=hand(pos=(0.3, 0.2, 0.2), index=1.0)),
    )
    h.operator.reset_operator_state()
    h.feed(packet(left=hand(pos=(-0.1, 0.1, 0.1), index=1.0), right=hand(pos=(0.4, 0.2, 0.2), index=1.0)))
    actions = h.operator.consume_action()
    assert np.allclose(actions["left"]["tquat"], IDENTITY_TQUAT)
    assert np.allclose(actions["right"]["tquat"], IDENTITY_TQUAT)
    h.feed(packet(left=hand(pos=(-0.1, 0.2, 0.1), index=1.0), right=hand(pos=(0.4, 0.2, 0.3), index=1.0)))
    actions = h.operator.consume_action()
    assert np.allclose(actions["left"]["tquat"], [0.0, 0.1, 0.0, *IDENTITY_Q])
    assert np.allclose(actions["right"]["tquat"], [0.0, 0.0, 0.1, *IDENTITY_Q])


def test_reset_operator_state_with_one_trigger_held_leaves_the_other_hand_idle(h: Harness):
    h.feed(
        packet(left=hand(pos=(-0.2, 0.1, 0.0)), right=hand(pos=(0.3, 0.2, 0.1), index=1.0)),
        packet(left=hand(pos=(-0.2, 0.1, 0.1)), right=hand(pos=(0.3, 0.2, 0.2), index=1.0)),
    )
    h.operator.reset_operator_state()
    h.operator.consume_commands()
    h.feed(packet(left=hand(pos=(-0.1, 0.1, 0.1)), right=hand(pos=(0.4, 0.2, 0.2), index=1.0)))
    actions = h.operator.consume_action()
    assert np.allclose(actions["left"]["tquat"], IDENTITY_TQUAT)
    assert np.allclose(actions["right"]["tquat"], IDENTITY_TQUAT)
    # the released hand does not request another origin reset on the first sample after the reset
    assert h.operator.consume_commands().reset_origin_to_current == {}
    # the left hand starts normally with a later press
    h.feed(
        packet(left=hand(pos=(0.0, 0.0, 0.0), index=1.0), right=hand(pos=(0.4, 0.2, 0.2), index=1.0)),
        packet(left=hand(pos=(0.0, 0.0, 0.1), index=1.0), right=hand(pos=(0.5, 0.2, 0.2), index=1.0)),
    )
    actions = h.operator.consume_action()
    assert np.allclose(actions["left"]["tquat"], [0.0, 0.0, 0.1, *IDENTITY_Q])
    assert np.allclose(actions["right"]["tquat"], [0.1, 0.0, 0.0, *IDENTITY_Q])


def test_reset_operator_state_while_trigger_held_then_release_and_press(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.3, 0.2, 0.1), index=1.0)),
        packet(right=hand(pos=(0.3, 0.2, 0.2), index=1.0)),
    )
    h.operator.reset_operator_state()
    h.operator.consume_commands()
    h.feed(
        packet(right=hand(pos=(0.3, 0.2, 0.25), index=1.0)),
        packet(right=hand(pos=(0.3, 0.2, 0.3), index=0.0)),
    )
    assert np.allclose(h.action("right"), IDENTITY_TQUAT)
    assert h.operator.consume_commands().reset_origin_to_current == {"right": True}
    h.feed(
        packet(right=hand(pos=(0.6, 0.0, 0.0), index=1.0)),
        packet(right=hand(pos=(0.6, 0.1, 0.0), index=1.0)),
    )
    assert np.allclose(h.action("right"), [0.0, 0.1, 0.0, *IDENTITY_Q])


@pytest.mark.parametrize("button", ["B", "Y"])
def test_reset_while_trigger_and_button_held_fires_no_extra_command(h: Harness, button: str):
    # B (success) or Y (failure) pressed with the trigger held; the env resets while both stay held
    held = {"B": button == "B", "Y": button == "Y"}
    h.feed(
        packet(right=hand(pos=(0.3, 0.2, 0.1), index=1.0)),
        packet(right=hand(pos=(0.3, 0.2, 0.2), index=1.0), B=held["B"], Y=held["Y"]),
    )
    cmds = h.operator.consume_commands()
    assert (cmds.success, cmds.failure) == (button == "B", button == "Y")
    h.operator.reset_operator_state()
    h.operator.consume_commands()
    h.feed(
        packet(right=hand(pos=(0.3, 0.2, 0.25), index=1.0), B=held["B"], Y=held["Y"]),
        packet(right=hand(pos=(0.3, 0.2, 0.3), index=1.0), B=held["B"], Y=held["Y"]),
    )
    cmds = h.operator.consume_commands()
    assert (cmds.record, cmds.success, cmds.failure) == (False, False, False)
    assert np.allclose(h.action("right"), [0.0, 0.0, 0.05, *IDENTITY_Q])


def test_reset_operator_state_after_release_then_press_is_relative(h: Harness):
    h.feed(
        packet(right=hand(pos=(0.3, 0.2, 0.1), index=1.0)),
        packet(right=hand(pos=(0.3, 0.2, 0.2), index=0.0)),
    )
    h.operator.reset_operator_state()
    h.feed(
        packet(right=hand(pos=(0.5, 0.5, 0.5), index=1.0)),
        packet(right=hand(pos=(0.5, 0.5, 0.6), index=1.0)),
    )
    assert np.allclose(h.action("right"), [0.0, 0.0, 0.1, *IDENTITY_Q])


# --- invalid packets --------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "bad",
    [
        {"left": hand(), "A": True},  # missing keys
        packet(right=hand(index=1.5)),  # trigger out of range
        packet(right={**hand(), "pos": [0.0, 0.0]}),  # wrong length
        [1, 2, 3],  # not a packet at all
    ],
)
def test_invalid_packet_is_dropped_without_stopping_the_loop(h: Harness, bad: Any):
    h.feed(
        packet(right=hand(pos=(0.0, 0.0, 0.0), index=1.0, grip=0.4)),
        packet(right=hand(pos=(0.1, 0.0, 0.0), index=1.0, grip=0.4)),
    )
    h.reader.feed(bad)  # bypasses the typed conversion of Harness.feed on purpose
    assert h.operator.is_alive()
    assert np.allclose(h.action("right"), [0.1, 0.0, 0.0, *IDENTITY_Q])
    assert h.gripper("right") == pytest.approx(0.6)
    h.feed(packet(right=hand(pos=(0.2, 0.0, 0.0), index=1.0, grip=0.4)))
    assert np.allclose(h.action("right"), [0.2, 0.0, 0.0, *IDENTITY_Q])
