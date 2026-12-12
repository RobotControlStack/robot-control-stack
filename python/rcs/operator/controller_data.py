"""Typed controller input for XR teleoperation.

These frozen dataclasses replace the dictionary that SimPublisher's ``MetaQuest3.get_controller_data()``
returns (the IRIS packet). Code reads ``data.right.pos`` instead of ``data["right"]["pos"]``, so a misspelt or
missing field fails in the type checker or when the data is built, not inside the control loop.

All values are validated when an instance is created: vectors must have the right length and contain finite
real numbers, triggers must lie in [0, 1], thumbstick axes in [-1, 1], and flags must be booleans. Lists and
numpy arrays are accepted for vector fields and are stored as tuples of Python floats. Invalid input raises
``TypeError`` (wrong type) or ``ValueError`` (wrong length, non-finite or out-of-range value); nothing is
clamped silently.

Poses use the frame the headset app delivers them in: metres, x forward, y left, z up, quaternions in xyzw
order. ``PoseData`` is a plain value type for transport and is deliberately distinct from ``rcs.common.Pose``
(the C++ transform class used for computation).
"""

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from numbers import Real
from typing import Any, Literal

import numpy as np

Vec2 = tuple[float, float]
Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # xyzw

HandName = Literal["left", "right"]
ButtonName = Literal["A", "B", "X", "Y"]

HAND_NAMES: tuple[HandName, HandName] = ("left", "right")
BUTTON_NAMES: tuple[ButtonName, ...] = ("A", "B", "X", "Y")

_SIMPUB_HAND_KEYS = ("pos", "rot", "vel", "ang_vel", "index_trigger", "hand_trigger")
_SIMPUB_TOP_KEYS = (*HAND_NAMES, *BUTTON_NAMES)


def _is_bool(value: Any) -> bool:
    return isinstance(value, bool | np.bool_)


def _as_float(value: Any, name: str) -> float:
    if _is_bool(value) or not isinstance(value, Real):
        msg = f"{name} must be a real number, got {type(value).__name__}"
        raise TypeError(msg)
    result = float(value)
    if not math.isfinite(result):
        msg = f"{name} must be finite, got {result}"
        raise ValueError(msg)
    return result


def _as_vector(value: Any, length: int, name: str) -> tuple[float, ...]:
    if isinstance(value, str | bytes | Mapping):
        msg = f"{name} must be a sequence of {length} numbers, got {type(value).__name__}"
        raise TypeError(msg)
    try:
        items = list(value)
    except TypeError:
        msg = f"{name} must be a sequence of {length} numbers, got {type(value).__name__}"
        raise TypeError(msg) from None
    if len(items) != length:
        msg = f"{name} must have {length} elements, got {len(items)}"
        raise ValueError(msg)
    return tuple(_as_float(item, f"{name}[{i}]") for i, item in enumerate(items))


def _as_unit_interval(value: Any, name: str) -> float:
    result = _as_float(value, name)
    if not 0.0 <= result <= 1.0:
        msg = f"{name} must be within [0, 1], got {result}"
        raise ValueError(msg)
    return result


def _as_bool(value: Any, name: str) -> bool:
    if not _is_bool(value):
        msg = f"{name} must be a bool, got {type(value).__name__}"
        raise TypeError(msg)
    return bool(value)


def _set(obj: object, name: str, value: Any) -> None:
    # frozen dataclasses only allow assignment through object.__setattr__
    object.__setattr__(obj, name, value)


def _require_mapping(value: Any, name: str, keys: tuple[str, ...]) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        msg = f"{name} must be a mapping, got {type(value).__name__}"
        raise TypeError(msg)
    missing = [key for key in keys if key not in value]
    if missing:
        msg = f"{name} is missing required key(s): {', '.join(missing)}"
        raise ValueError(msg)
    unknown = sorted(str(key) for key in value if key not in keys)
    if unknown:
        msg = f"{name} has unknown key(s): {', '.join(unknown)}"
        raise ValueError(msg)
    return value


@dataclass(frozen=True, slots=True)
class PoseData:
    """A position and orientation (value type; not ``rcs.common.Pose``)."""

    pos: Vec3  # metres, x forward, y left, z up
    rot: Quat  # xyzw

    def __post_init__(self) -> None:
        _set(self, "pos", _as_vector(self.pos, 3, "pos"))
        _set(self, "rot", _as_vector(self.rot, 4, "rot"))

    @classmethod
    def identity(cls) -> "PoseData":
        return cls(pos=(0.0, 0.0, 0.0), rot=(0.0, 0.0, 0.0, 1.0))


@dataclass(frozen=True, slots=True)
class HandState:
    """State of one motion controller."""

    pos: Vec3  # aligned robot frame, metres
    rot: Quat  # xyzw
    vel: Vec3  # m/s, zero if the device gives none
    ang_vel: Vec3  # rad/s
    index_trigger: float  # 0..1
    hand_trigger: float  # 0..1
    tracked: bool
    thumbstick: Vec2  # x, y, each -1..1

    def __post_init__(self) -> None:
        _set(self, "pos", _as_vector(self.pos, 3, "pos"))
        _set(self, "rot", _as_vector(self.rot, 4, "rot"))
        _set(self, "vel", _as_vector(self.vel, 3, "vel"))
        _set(self, "ang_vel", _as_vector(self.ang_vel, 3, "ang_vel"))
        _set(self, "index_trigger", _as_unit_interval(self.index_trigger, "index_trigger"))
        _set(self, "hand_trigger", _as_unit_interval(self.hand_trigger, "hand_trigger"))
        _set(self, "tracked", _as_bool(self.tracked, "tracked"))
        thumbstick = _as_vector(self.thumbstick, 2, "thumbstick")
        if any(not -1.0 <= axis <= 1.0 for axis in thumbstick):
            msg = f"thumbstick axes must be within [-1, 1], got {thumbstick}"
            raise ValueError(msg)
        _set(self, "thumbstick", thumbstick)

    @property
    def pose(self) -> PoseData:
        return PoseData(pos=self.pos, rot=self.rot)

    @classmethod
    def from_simpub_dict(cls, d: Mapping[str, Any], name: str = "hand") -> "HandState":
        """Builds a hand from one side of an IRIS packet; ``tracked`` and ``thumbstick`` get defaults."""
        hand = _require_mapping(d, name, _SIMPUB_HAND_KEYS)
        return cls(
            pos=hand["pos"],
            rot=hand["rot"],
            vel=hand["vel"],
            ang_vel=hand["ang_vel"],
            index_trigger=hand["index_trigger"],
            hand_trigger=hand["hand_trigger"],
            tracked=True,
            thumbstick=(0.0, 0.0),
        )

    def as_simpub_dict(self) -> dict[str, Any]:
        return {
            "pos": list(self.pos),
            "rot": list(self.rot),
            "vel": list(self.vel),
            "ang_vel": list(self.ang_vel),
            "index_trigger": self.index_trigger,
            "hand_trigger": self.hand_trigger,
        }


@dataclass(frozen=True, slots=True)
class Buttons:
    """Face buttons; A and B are on the right controller, X and Y on the left."""

    A: bool
    B: bool
    X: bool
    Y: bool

    def __post_init__(self) -> None:
        for name in BUTTON_NAMES:
            _set(self, name, _as_bool(getattr(self, name), name))

    def pressed(self, name: str) -> bool:
        """Returns whether the button called ``name`` ("A", "B", "X" or "Y") is held."""
        if name not in BUTTON_NAMES:
            msg = f"unknown button {name!r}, expected one of {', '.join(BUTTON_NAMES)}"
            raise ValueError(msg)
        return bool(getattr(self, name))


@dataclass(frozen=True, slots=True)
class ControllerData:
    """One controller input sample from the headset."""

    left: HandState
    right: HandState
    buttons: Buttons
    head: PoseData
    timestamp: float  # headset clock, seconds
    seq: int

    def __post_init__(self) -> None:
        for name, kind in (("left", HandState), ("right", HandState), ("buttons", Buttons), ("head", PoseData)):
            value = getattr(self, name)
            if not isinstance(value, kind):
                msg = f"{name} must be a {kind.__name__}, got {type(value).__name__}"
                raise TypeError(msg)
        _set(self, "timestamp", _as_float(self.timestamp, "timestamp"))
        if _is_bool(self.seq) or not isinstance(self.seq, int | np.integer):
            msg = f"seq must be an int, got {type(self.seq).__name__}"
            raise TypeError(msg)
        if self.seq < 0:
            msg = f"seq must not be negative, got {self.seq}"
            raise ValueError(msg)
        _set(self, "seq", int(self.seq))

    def hand(self, name: str) -> HandState:
        """Returns the hand called ``name`` ("left" or "right")."""
        if name == "left":
            return self.left
        if name == "right":
            return self.right
        msg = f"unknown hand {name!r}, expected 'left' or 'right'"
        raise ValueError(msg)

    def swapped_hands(self) -> "ControllerData":
        """Returns a copy with the left and right hand states exchanged; buttons stay where they are."""
        return replace(self, left=self.right, right=self.left)

    def released_triggers(self) -> "ControllerData":
        """Returns a copy with both index triggers at 0.0, which makes an operator let go of its clutch."""
        return replace(
            self,
            left=replace(self.left, index_trigger=0.0),
            right=replace(self.right, index_trigger=0.0),
        )

    @classmethod
    def from_simpub_dict(cls, d: Mapping[str, Any]) -> "ControllerData":
        """Builds controller data from a SimPublisher/IRIS ``MotionController`` packet.

        The packet must have exactly the keys ``left``, ``right``, ``A``, ``B``, ``X`` and ``Y``, and each hand
        exactly ``pos``, ``rot``, ``vel``, ``ang_vel``, ``index_trigger`` and ``hand_trigger``. Fields the packet
        does not carry get defaults: ``tracked=True``, ``thumbstick=(0, 0)``, an identity head pose,
        ``timestamp=0.0`` and ``seq=0``.
        """
        packet = _require_mapping(d, "controller packet", _SIMPUB_TOP_KEYS)
        return cls(
            left=HandState.from_simpub_dict(packet["left"], name="left"),
            right=HandState.from_simpub_dict(packet["right"], name="right"),
            buttons=Buttons(A=packet["A"], B=packet["B"], X=packet["X"], Y=packet["Y"]),
            head=PoseData.identity(),
            timestamp=0.0,
            seq=0,
        )

    def as_simpub_dict(self) -> dict[str, Any]:
        """Returns the SimPublisher/IRIS packet: per hand lists of floats and two triggers, plus four buttons."""
        return {
            "left": self.left.as_simpub_dict(),
            "right": self.right.as_simpub_dict(),
            "A": self.buttons.A,
            "B": self.buttons.B,
            "X": self.buttons.X,
            "Y": self.buttons.Y,
        }
