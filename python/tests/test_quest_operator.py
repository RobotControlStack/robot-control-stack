import threading
from typing import Any, cast

import numpy as np
import pytest
from rcs._core.common import Pose
from rcs.operator import quest
from rcs.operator.controller_data import ControllerData
from rcs.operator.interface import TeleopCommands
from rcs.operator.quest import QuestConfig, QuestOperator


class _Config:
    switched_left_right = True
    include_rotation = True


def _hand(**overrides: Any) -> dict[str, Any]:
    hand: dict[str, Any] = {
        "pos": [0.0, 0.0, 0.0],
        "rot": [0.0, 0.0, 0.0, 1.0],
        "vel": [0.0, 0.0, 0.0],
        "ang_vel": [0.0, 0.0, 0.0],
        "index_trigger": 0.0,
        "hand_trigger": 0.0,
    }
    hand.update(overrides)
    return hand


def _packet(left: dict[str, Any] | None = None, right: dict[str, Any] | None = None, **buttons: bool) -> ControllerData:
    return ControllerData.from_simpub_dict(
        {
            "left": left or _hand(),
            "right": right or _hand(),
            "A": buttons.get("A", False),
            "B": buttons.get("B", False),
            "X": buttons.get("X", False),
            "Y": buttons.get("Y", False),
        }
    )


class _NoReader:
    def get_controller_data(self) -> None:
        return None

    def disconnect(self) -> None:
        pass


@pytest.fixture()
def unstarted_operator(monkeypatch: pytest.MonkeyPatch) -> QuestOperator:
    """A QuestOperator built by its real constructor with a fake reader; its thread is never started."""
    monkeypatch.setattr(quest, "HAS_SIMPUB", True)
    monkeypatch.setattr(quest, "MetaQuest3", lambda _name: _NoReader(), raising=False)
    operator = QuestOperator(QuestConfig())
    operator.consume_commands()
    return operator


def test_swap_controller_input_swaps_left_and_right_packets():
    operator = QuestOperator.__new__(QuestOperator)
    operator.config = cast(Any, _Config())

    input_data = ControllerData.from_simpub_dict(
        {
            "left": _hand(hand_trigger=0.1, index_trigger=0.2),
            "right": _hand(hand_trigger=0.9, index_trigger=0.8),
            "A": True,
            "B": False,
            "X": False,
            "Y": False,
        }
    )

    swapped = QuestOperator._swap_controller_input(operator, input_data)

    assert swapped.left == input_data.right
    assert swapped.right == input_data.left
    assert swapped.buttons.A is True


def test_consume_commands_swaps_both_reset_origin_keys():
    operator = QuestOperator.__new__(QuestOperator)
    operator.config = cast(Any, _Config())
    operator._cmd_lock = threading.Lock()
    operator._commands = TeleopCommands(reset_origin_to_current={"right": True, "left": False})

    cmds = QuestOperator.consume_commands(operator)

    assert cmds.reset_origin_to_current == {"right": True, "left": False}
    assert operator._commands.reset_origin_to_current == {}


def test_consume_action_swaps_gripper_with_controller():
    operator = QuestOperator.__new__(QuestOperator)
    operator.config = cast(Any, _Config())
    operator._resource_lock = threading.Lock()
    operator.controller_names = ["left", "right"]
    operator._last_controller_pose = {key: Pose() for key in operator.controller_names}
    operator._offset_pose = {key: Pose() for key in operator.controller_names}
    operator._set_frame = {key: Pose() for key in operator.controller_names}
    operator._grp_pos = {"left": 0.75, "right": 0.25}

    actions = QuestOperator.consume_action(operator)

    assert np.allclose(actions["left"]["gripper"], np.array([0.75]))
    assert np.allclose(actions["right"]["gripper"], np.array([0.25]))


def test_to_controller_data_accepts_none_typed_and_simpub_dicts():
    data = _packet(A=True)
    assert QuestOperator._to_controller_data(None) is None
    assert QuestOperator._to_controller_data(data) is data
    assert QuestOperator._to_controller_data(data.as_simpub_dict()) == data


@pytest.mark.parametrize(("raw", "error"), [([1, 2], TypeError), ("packet", TypeError), ({"left": {}}, ValueError)])
def test_to_controller_data_rejects_other_input(raw: Any, error: type[Exception]):
    with pytest.raises(error):
        QuestOperator._to_controller_data(raw)


def test_process_runs_one_iteration_without_a_thread(unstarted_operator: QuestOperator):
    operator = unstarted_operator
    operator._process(_packet(right=_hand(pos=[0.1, 0.2, 0.3], index_trigger=1.0, hand_trigger=0.25), A=True))
    operator._process(_packet(right=_hand(pos=[0.1, 0.2, 0.4], index_trigger=1.0, hand_trigger=0.25), A=True))

    actions = operator.consume_action()
    assert np.allclose(actions["right"]["tquat"], [0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0])
    assert np.allclose(actions["right"]["gripper"], [0.75])
    assert np.allclose(actions["left"]["tquat"], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    cmds = operator.consume_commands()
    assert cmds.record is True
    assert cmds.reset_origin_to_current == {}

    operator._process(_packet(right=_hand(pos=[0.1, 0.2, 0.4])))
    assert operator.consume_commands().reset_origin_to_current == {"right": True}
    assert not operator.is_alive()


def test_released_triggers_makes_the_operator_let_go(unstarted_operator: QuestOperator):
    operator = unstarted_operator
    held = _packet(left=_hand(index_trigger=1.0), right=_hand(pos=[0.0, 0.0, 0.1], index_trigger=1.0))
    operator._process(held)
    operator._process(held.released_triggers())
    assert operator.consume_commands().reset_origin_to_current == {"left": True, "right": True}
