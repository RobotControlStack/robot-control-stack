"""Helpers for Feetech STS3215 servos on an `st3215_bus` bus, ported from lerobot's Feetech motor bus (0.7.1).

They cover what lerobot's bus did for rcs_so101: the sign-magnitude encoding of registers, its calibration
file format and checked EEPROM access.
"""

import json
import typing
from dataclasses import asdict, dataclass
from pathlib import Path

import st3215_bus

# Role name of the single bus in `st3215_bus.Buses`.
BUS = "arm"

COUNTS_PER_TURN = 4096

# Sign bits of the sign-magnitude encoded registers of the STS3215.
OFFSET_SIGN_BIT = 11
POSITION_SIGN_BIT = 15


def encode_sign_magnitude(value: int, sign_bit: int) -> int:
    magnitude = abs(value)
    if magnitude >= 1 << sign_bit:
        msg = f"Magnitude of {value} does not fit below sign bit {sign_bit}."
        raise ValueError(msg)
    return (1 << sign_bit) | magnitude if value < 0 else magnitude


def decode_sign_magnitude(value: int, sign_bit: int) -> int:
    magnitude = value & ((1 << sign_bit) - 1)
    return -magnitude if value & (1 << sign_bit) else magnitude


@dataclass(frozen=True)
class MotorCalibration:
    """Calibration of one motor, the fields of lerobot's `MotorCalibration`."""

    id: int
    drive_mode: int
    homing_offset: int
    range_min: int
    range_max: int


def write_calibration_file(path: str | Path, motors: dict[str, MotorCalibration]) -> None:
    """Write a calibration in lerobot's format, `{motor name: MotorCalibration fields}`."""
    Path(path).write_text(json.dumps({name: asdict(cal) for name, cal in motors.items()}, indent=4))


def decode_positions(raw: dict[int, int]) -> dict[int, int]:
    """Present positions as read from the servos to signed counts, a position below zero has bit 15 set."""
    return {motor: decode_sign_magnitude(count, POSITION_SIGN_BIT) for motor, count in raw.items()}


def write_eeprom_checked(bus: st3215_bus.Buses, register: str, values: dict[int, int]) -> None:
    """Write an EEPROM register and raise if any motor could not be verified."""
    failed = bus.write_eeprom(register, {BUS: values}).get(BUS, [])
    if failed:
        msg = f"Writing {register} to motors {failed} could not be verified. Is the servo power supply on?"
        raise RuntimeError(msg)


def read_eeprom_complete(bus: st3215_bus.Buses, register: str, motors: typing.Sequence[int]) -> dict[int, int]:
    values = bus.read_eeprom(register, list(motors)).get(BUS, {})
    missing = [motor for motor in motors if motor not in values]
    if missing:
        msg = f"Motors {missing} did not answer the {register} read. Is the servo power supply on?"
        raise RuntimeError(msg)
    return values
