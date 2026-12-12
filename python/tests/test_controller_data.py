import copy
import dataclasses
import math
from typing import Any

import numpy as np
import pytest
from rcs.operator.controller_data import Buttons, ControllerData, HandState, PoseData


def _exact(value: Any, kind: type) -> bool:
    """True if ``value`` is exactly of type ``kind`` (numpy scalars subclass float, so isinstance is not enough)."""
    return type(value) is kind


def _hand(**overrides: Any) -> HandState:
    values: dict[str, Any] = {
        "pos": (0.1, 0.2, 0.3),
        "rot": (0.0, 0.0, 0.0, 1.0),
        "vel": (0.0, 0.0, 0.0),
        "ang_vel": (0.0, 0.0, 0.0),
        "index_trigger": 0.0,
        "hand_trigger": 0.0,
        "tracked": True,
        "thumbstick": (0.0, 0.0),
    }
    values.update(overrides)
    return HandState(**values)


def _buttons(**overrides: Any) -> Buttons:
    values: dict[str, Any] = {"A": False, "B": False, "X": False, "Y": False}
    values.update(overrides)
    return Buttons(**values)


def _data(**overrides: Any) -> ControllerData:
    values: dict[str, Any] = {
        "left": _hand(),
        "right": _hand(pos=(0.4, 0.5, 0.6)),
        "buttons": _buttons(),
        "head": PoseData.identity(),
        "timestamp": 1.5,
        "seq": 7,
    }
    values.update(overrides)
    return ControllerData(**values)


def _simpub_hand(**overrides: Any) -> dict[str, Any]:
    hand: dict[str, Any] = {
        "pos": [0.1, 0.2, 0.3],
        "rot": [0.0, 0.0, 0.7071067811865476, 0.7071067811865476],
        "vel": [0.01, 0.02, 0.03],
        "ang_vel": [0.1, 0.0, -0.1],
        "index_trigger": 0.25,
        "hand_trigger": 0.75,
    }
    hand.update(overrides)
    return hand


def _simpub_packet() -> dict[str, Any]:
    return {
        "left": _simpub_hand(),
        "right": _simpub_hand(pos=[-0.1, -0.2, -0.3], index_trigger=1.0, hand_trigger=0.0),
        "A": True,
        "B": False,
        "X": False,
        "Y": True,
    }


# --- construction -----------------------------------------------------------------------------------------------


def test_pose_identity():
    pose = PoseData.identity()
    assert pose.pos == (0.0, 0.0, 0.0)
    assert pose.rot == (0.0, 0.0, 0.0, 1.0)


def test_hand_state_stores_tuples_of_python_floats():
    hand = _hand(pos=[1, 2, 3], rot=[0, 0, 0, 1], index_trigger=1, hand_trigger=0)
    assert hand.pos == (1.0, 2.0, 3.0)
    assert hand.rot == (0.0, 0.0, 0.0, 1.0)
    assert hand.index_trigger == 1.0
    assert hand.hand_trigger == 0.0
    for value in (*hand.pos, *hand.rot, hand.index_trigger, hand.hand_trigger):
        assert _exact(value, float)


def test_numpy_inputs_are_converted():
    hand = _hand(
        pos=np.array([0.1, 0.2, 0.3], dtype=np.float32),
        rot=np.array([0.0, 0.0, 0.0, 1.0]),
        vel=np.zeros(3),
        ang_vel=np.ones(3, dtype=np.int64),
        index_trigger=np.float32(0.5),
        hand_trigger=np.float64(0.25),
        tracked=np.bool_(True),
        thumbstick=np.array([-1.0, 1.0]),
    )
    assert isinstance(hand.pos, tuple)
    assert all(_exact(v, float) for v in (*hand.pos, *hand.rot, *hand.vel, *hand.ang_vel, *hand.thumbstick))
    assert hand.pos == pytest.approx((0.1, 0.2, 0.3))
    assert hand.ang_vel == (1.0, 1.0, 1.0)
    assert _exact(hand.index_trigger, float)
    assert hand.index_trigger == 0.5
    assert hand.tracked is True
    assert hand.thumbstick == (-1.0, 1.0)

    buttons = Buttons(A=np.bool_(True), B=np.bool_(False), X=False, Y=True)  # type: ignore[arg-type]
    assert buttons.A is True
    assert buttons.B is False

    data = _data(timestamp=np.float64(2.0), seq=np.int64(3))
    assert _exact(data.timestamp, float)
    assert _exact(data.seq, int)
    assert data.seq == 3


def test_controller_data_fields():
    data = _data()
    assert data.left.pos == (0.1, 0.2, 0.3)
    assert data.right.pos == (0.4, 0.5, 0.6)
    assert data.timestamp == 1.5
    assert data.seq == 7
    assert data.head == PoseData.identity()


def test_hand_pose_property():
    hand = _hand(pos=(1.0, 2.0, 3.0), rot=(0.0, 1.0, 0.0, 0.0))
    assert hand.pose == PoseData(pos=(1.0, 2.0, 3.0), rot=(0.0, 1.0, 0.0, 0.0))


def test_equality_and_hash():
    assert _data() == _data()
    assert hash(_data()) == hash(_data())
    assert _data() != _data(seq=8)


# --- validation -------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("pos", (0.0, 0.0)),
        ("pos", (0.0, 0.0, 0.0, 0.0)),
        ("rot", (0.0, 0.0, 1.0)),
        ("vel", ()),
        ("ang_vel", [1.0, 2.0, 3.0, 4.0]),
        ("thumbstick", (0.0,)),
        ("thumbstick", np.zeros(3)),
    ],
)
def test_wrong_vector_length_raises(field: str, value: Any):
    with pytest.raises(ValueError, match=field):
        _hand(**{field: value})


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("field", ["pos", "rot", "vel", "ang_vel"])
def test_non_finite_vector_element_raises(field: str, bad: float):
    length = 4 if field == "rot" else 3
    with pytest.raises(ValueError, match="finite"):
        _hand(**{field: [bad] + [0.0] * (length - 1)})


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("pos", "abc"),
        ("pos", 1.0),
        ("pos", None),
        ("pos", ("a", 0.0, 0.0)),
        ("pos", (True, 0.0, 0.0)),
        ("pos", {"x": 0.0, "y": 0.0, "z": 0.0}),
        ("pos", np.zeros((3, 1))),
        ("rot", [None, 0.0, 0.0, 1.0]),
    ],
)
def test_wrong_vector_type_raises(field: str, value: Any):
    with pytest.raises(TypeError, match=field):
        _hand(**{field: value})


@pytest.mark.parametrize("field", ["index_trigger", "hand_trigger"])
@pytest.mark.parametrize("value", [-0.01, 1.01, 2.0, -1.0])
def test_trigger_out_of_range_raises(field: str, value: float):
    with pytest.raises(ValueError, match=rf"{field} must be within \[0, 1\]"):
        _hand(**{field: value})


@pytest.mark.parametrize("field", ["index_trigger", "hand_trigger"])
def test_trigger_bounds_are_inclusive(field: str):
    assert getattr(_hand(**{field: 0.0}), field) == 0.0
    assert getattr(_hand(**{field: 1.0}), field) == 1.0


@pytest.mark.parametrize("field", ["index_trigger", "hand_trigger"])
@pytest.mark.parametrize("value", [math.nan, math.inf])
def test_trigger_non_finite_raises(field: str, value: float):
    with pytest.raises(ValueError, match="finite"):
        _hand(**{field: value})


@pytest.mark.parametrize("field", ["index_trigger", "hand_trigger"])
@pytest.mark.parametrize("value", [True, "0.5", None, [0.5]])
def test_trigger_wrong_type_raises(field: str, value: Any):
    with pytest.raises(TypeError, match=field):
        _hand(**{field: value})


@pytest.mark.parametrize("value", [(1.5, 0.0), (0.0, -1.5)])
def test_thumbstick_out_of_range_raises(value: tuple[float, float]):
    with pytest.raises(ValueError, match="thumbstick"):
        _hand(thumbstick=value)


@pytest.mark.parametrize("value", [1, 0, "yes", None, 1.0])
def test_tracked_must_be_bool(value: Any):
    with pytest.raises(TypeError, match="tracked must be a bool"):
        _hand(tracked=value)


@pytest.mark.parametrize("name", ["A", "B", "X", "Y"])
@pytest.mark.parametrize("value", [1, 0, "True", None])
def test_buttons_must_be_bool(name: str, value: Any):
    with pytest.raises(TypeError, match=f"{name} must be a bool"):
        _buttons(**{name: value})


def test_pose_validation():
    with pytest.raises(ValueError, match="pos"):
        PoseData(pos=(0.0, 0.0), rot=(0.0, 0.0, 0.0, 1.0))  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="rot"):
        PoseData(pos=(0.0, 0.0, 0.0), rot=(0.0, 0.0, 1.0))  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="finite"):
        PoseData(pos=(math.nan, 0.0, 0.0), rot=(0.0, 0.0, 0.0, 1.0))


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("left", {"pos": [0.0, 0.0, 0.0]}),
        ("right", None),
        ("buttons", {"A": True}),
        ("head", (0.0, 0.0, 0.0)),
    ],
)
def test_controller_data_field_types(field: str, value: Any):
    with pytest.raises(TypeError, match=field):
        _data(**{field: value})


@pytest.mark.parametrize("value", [math.nan, math.inf, "1.0", None, True])
def test_timestamp_validation(value: Any):
    with pytest.raises((TypeError, ValueError), match="timestamp"):
        _data(timestamp=value)


@pytest.mark.parametrize(("value", "error"), [(1.0, TypeError), (True, TypeError), ("1", TypeError), (-1, ValueError)])
def test_seq_validation(value: Any, error: type[Exception]):
    with pytest.raises(error, match="seq"):
        _data(seq=value)


# --- immutability and replace -----------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("obj", "field", "value"),
    [
        (PoseData.identity(), "pos", (1.0, 1.0, 1.0)),
        (_hand(), "index_trigger", 1.0),
        (_buttons(), "A", True),
        (_data(), "seq", 1),
    ],
)
def test_frozen(obj: Any, field: str, value: Any):
    with pytest.raises(dataclasses.FrozenInstanceError):
        setattr(obj, field, value)


@pytest.mark.parametrize("obj", [PoseData.identity(), _hand(), _buttons(), _data()])
def test_slots(obj: Any):
    assert not hasattr(obj, "__dict__")
    with pytest.raises((AttributeError, TypeError)):
        obj.extra = 1


def test_replace_works_and_validates():
    pose = dataclasses.replace(PoseData.identity(), pos=[1, 2, 3])  # type: ignore[arg-type]
    assert pose.pos == (1.0, 2.0, 3.0)

    hand = dataclasses.replace(_hand(), hand_trigger=0.5)
    assert hand.hand_trigger == 0.5

    buttons = dataclasses.replace(_buttons(), B=True)
    assert buttons.B is True

    data = dataclasses.replace(_data(), seq=9, right=hand)
    assert data.seq == 9
    assert data.right is hand

    with pytest.raises(ValueError, match="index_trigger"):
        dataclasses.replace(_hand(), index_trigger=1.5)


def test_copy_returns_equal_objects():
    data = _data()
    assert copy.copy(data) == data
    assert copy.deepcopy(data) == data


# --- helpers ----------------------------------------------------------------------------------------------------


def test_hand_selects_by_name():
    data = _data()
    assert data.hand("left") is data.left
    assert data.hand("right") is data.right
    with pytest.raises(ValueError, match="unknown hand"):
        data.hand("middle")


def test_buttons_pressed():
    buttons = _buttons(A=True, Y=True)
    assert buttons.pressed("A") is True
    assert buttons.pressed("B") is False
    assert buttons.pressed("X") is False
    assert buttons.pressed("Y") is True
    with pytest.raises(ValueError, match="unknown button"):
        buttons.pressed("Z")
    with pytest.raises(ValueError, match="unknown button"):
        buttons.pressed("a")


def test_released_triggers_only_changes_index_triggers():
    data = _data(
        left=_hand(index_trigger=0.9, hand_trigger=0.3),
        right=_hand(index_trigger=1.0, hand_trigger=0.6, pos=(1.0, 1.0, 1.0)),
        buttons=_buttons(A=True),
    )
    released = data.released_triggers()
    assert released.left.index_trigger == 0.0
    assert released.right.index_trigger == 0.0
    assert released.left == dataclasses.replace(data.left, index_trigger=0.0)
    assert released.right == dataclasses.replace(data.right, index_trigger=0.0)
    assert released.buttons == data.buttons
    assert released.head == data.head
    assert released.timestamp == data.timestamp
    assert released.seq == data.seq
    # the original is untouched
    assert data.left.index_trigger == 0.9
    assert data.right.index_trigger == 1.0


def test_swapped_hands():
    data = _data(buttons=_buttons(X=True))
    swapped = data.swapped_hands()
    assert swapped.left == data.right
    assert swapped.right == data.left
    assert swapped.buttons == data.buttons
    assert swapped.swapped_hands() == data


# --- simpub conversion ------------------------------------------------------------------------------------------


def test_from_simpub_dict_reads_iris_fields_and_fills_defaults():
    data = ControllerData.from_simpub_dict(_simpub_packet())
    assert data.left.pos == (0.1, 0.2, 0.3)
    assert data.left.rot == (0.0, 0.0, 0.7071067811865476, 0.7071067811865476)
    assert data.left.vel == (0.01, 0.02, 0.03)
    assert data.left.ang_vel == (0.1, 0.0, -0.1)
    assert data.left.index_trigger == 0.25
    assert data.left.hand_trigger == 0.75
    assert data.right.pos == (-0.1, -0.2, -0.3)
    assert data.right.index_trigger == 1.0
    assert data.right.hand_trigger == 0.0
    assert data.buttons == Buttons(A=True, B=False, X=False, Y=True)
    # defaults for fields the IRIS packet lacks
    for hand in (data.left, data.right):
        assert hand.tracked is True
        assert hand.thumbstick == (0.0, 0.0)
    assert data.head == PoseData.identity()
    assert data.timestamp == 0.0
    assert data.seq == 0


def test_from_simpub_dict_accepts_numpy_values():
    packet = _simpub_packet()
    packet["left"]["pos"] = np.array([1.0, 2.0, 3.0])
    packet["left"]["index_trigger"] = np.float32(0.5)
    packet["A"] = np.bool_(False)
    data = ControllerData.from_simpub_dict(packet)
    assert data.left.pos == (1.0, 2.0, 3.0)
    assert data.left.index_trigger == 0.5
    assert data.buttons.A is False


@pytest.mark.parametrize("key", ["left", "right", "A", "B", "X", "Y"])
def test_from_simpub_dict_missing_top_level_key_raises(key: str):
    packet = _simpub_packet()
    del packet[key]
    with pytest.raises(ValueError, match=f"controller packet is missing required key\\(s\\): {key}"):
        ControllerData.from_simpub_dict(packet)


@pytest.mark.parametrize("hand", ["left", "right"])
@pytest.mark.parametrize("key", ["pos", "rot", "vel", "ang_vel", "index_trigger", "hand_trigger"])
def test_from_simpub_dict_missing_hand_key_raises(hand: str, key: str):
    packet = _simpub_packet()
    del packet[hand][key]
    with pytest.raises(ValueError, match=f"{hand} is missing required key\\(s\\): {key}"):
        ControllerData.from_simpub_dict(packet)


def test_from_simpub_dict_rejects_unknown_keys():
    packet = _simpub_packet()
    packet["Z"] = True
    with pytest.raises(ValueError, match="unknown key"):
        ControllerData.from_simpub_dict(packet)
    packet = _simpub_packet()
    packet["right"]["thumbstick"] = [0.0, 0.0]
    with pytest.raises(ValueError, match="right has unknown key"):
        ControllerData.from_simpub_dict(packet)


@pytest.mark.parametrize("packet", [None, [], "left", 1])
def test_from_simpub_dict_rejects_non_mappings(packet: Any):
    with pytest.raises(TypeError, match="controller packet must be a mapping"):
        ControllerData.from_simpub_dict(packet)


def test_from_simpub_dict_rejects_invalid_values():
    packet = _simpub_packet()
    packet["left"]["index_trigger"] = 1.5
    with pytest.raises(ValueError, match="index_trigger"):
        ControllerData.from_simpub_dict(packet)

    packet = _simpub_packet()
    packet["right"]["pos"] = [0.0, 0.0]
    with pytest.raises(ValueError, match="pos"):
        ControllerData.from_simpub_dict(packet)

    packet = _simpub_packet()
    packet["B"] = 1
    with pytest.raises(TypeError, match="B must be a bool"):
        ControllerData.from_simpub_dict(packet)

    packet = _simpub_packet()
    packet["left"] = None
    with pytest.raises(TypeError, match="left must be a mapping"):
        ControllerData.from_simpub_dict(packet)


def test_as_simpub_dict_has_exactly_the_iris_shape():
    result = _data(buttons=_buttons(B=True, X=True)).as_simpub_dict()
    assert set(result) == {"left", "right", "A", "B", "X", "Y"}
    for hand in ("left", "right"):
        assert set(result[hand]) == {"pos", "rot", "vel", "ang_vel", "index_trigger", "hand_trigger"}
        for key in ("pos", "rot", "vel", "ang_vel"):
            assert _exact(result[hand][key], list)
            assert all(_exact(v, float) for v in result[hand][key])
        assert _exact(result[hand]["index_trigger"], float)
        assert _exact(result[hand]["hand_trigger"], float)
    assert result["A"] is False
    assert result["B"] is True
    assert result["X"] is True
    assert result["Y"] is False
    assert result["right"]["pos"] == [0.4, 0.5, 0.6]


def test_simpub_round_trip():
    packet = _simpub_packet()
    data = ControllerData.from_simpub_dict(packet)
    assert data.as_simpub_dict() == packet
    assert ControllerData.from_simpub_dict(data.as_simpub_dict()) == data


def test_round_trip_from_typed_keeps_iris_fields_and_drops_the_rest():
    data = _data(
        left=_hand(index_trigger=0.3, tracked=False, thumbstick=(0.5, -0.5)),
        head=PoseData(pos=(0.0, 0.0, 1.7), rot=(0.0, 0.0, 0.0, 1.0)),
    )
    back = ControllerData.from_simpub_dict(data.as_simpub_dict())
    assert back.as_simpub_dict() == data.as_simpub_dict()
    assert back.left.index_trigger == 0.3
    # fields outside the IRIS packet fall back to defaults
    assert back.left.tracked is True
    assert back.left.thumbstick == (0.0, 0.0)
    assert back.head == PoseData.identity()
    assert back.timestamp == 0.0
    assert back.seq == 0


def test_as_simpub_dict_returns_fresh_lists():
    data = _data()
    result = data.as_simpub_dict()
    result["left"]["pos"][0] = 99.0
    assert data.left.pos[0] == 0.1
