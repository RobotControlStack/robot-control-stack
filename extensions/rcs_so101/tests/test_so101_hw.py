import json
import typing
from pathlib import Path

import numpy as np
import pytest
from rcs_so101 import calibrate, hw
from rcs_so101.hw import (
    ALL_MOTORS,
    ARM_MOTORS,
    GRIPPER_MOTOR,
    MOTOR_IDS,
    SO101,
    SO101Calibration,
    SO101Config,
    SO101Gripper,
)
from rcs_so101.utils import (
    OFFSET_SIGN_BIT,
    MotorCalibration,
    decode_sign_magnitude,
    encode_sign_magnitude,
)
from typer.testing import CliRunner

import rcs
from rcs import common

LIMITS = np.asarray(rcs.ROBOTS[common.RobotType.SO101].joint_limits)
HOME = np.asarray(rcs.ROBOTS[common.RobotType.SO101].q_home)
# homing offsets as lerobot computes them, one negative to exercise the sign-magnitude encoding
OFFSETS = {1: 120, 2: -340, 3: 15, 4: 0, 5: -7, 6: 600}
RANGES = {motor: (800 + 10 * motor, 3200 - 10 * motor) for motor in ALL_MOTORS}


def lerobot_calibration(drive_modes: dict[int, int] | None = None) -> dict[str, dict[str, int]]:
    """A calibration file as lerobot writes it."""
    drive_modes = drive_modes or {}
    return {
        name: {
            "id": motor,
            "drive_mode": drive_modes.get(motor, 0),
            "homing_offset": OFFSETS[motor],
            "range_min": RANGES[motor][0],
            "range_max": RANGES[motor][1],
        }
        for name, motor in MOTOR_IDS.items()
    }


class FakeBuses:
    """Stands in for `st3215_bus.Buses`, records every call and never touches a serial port."""

    instances: typing.ClassVar[list["FakeBuses"]] = []

    def __init__(self, ports: dict[str, str], timeout_ms: int = 20):
        self.ports = ports
        self.timeout_ms = timeout_ms
        self.positions = {motor: (low + high) // 2 for motor, (low, high) in RANGES.items()}
        # EEPROM as a calibrated and configured arm has it
        self.eeprom = {
            "Offset": {m: encode_sign_magnitude(o, OFFSET_SIGN_BIT) for m, o in OFFSETS.items()},
            "MinAngleLimit": {m: low for m, (low, _) in RANGES.items()},
            "MaxAngleLimit": {m: high for m, (_, high) in RANGES.items()},
            "Mode": dict.fromkeys(ALL_MOTORS, 0),
            "PCoef": dict.fromkeys(ALL_MOTORS, 16),
            "ICoef": dict.fromkeys(ALL_MOTORS, 0),
            "DCoef": dict.fromkeys(ALL_MOTORS, 32),
            "MaxTorque": dict.fromkeys(ALL_MOTORS, 1000) | {GRIPPER_MOTOR: 500},
            "ProtectionCurrent": dict.fromkeys(ALL_MOTORS, 500) | {GRIPPER_MOTOR: 250},
            "OverloadTorque": dict.fromkeys(ALL_MOTORS, 80) | {GRIPPER_MOTOR: 25},
        }
        self.silent: set[int] = set()
        self.calls: list[tuple] = []
        self.closed = False
        FakeBuses.instances.append(self)

    def read_positions(self, motors=ALL_MOTORS):
        self.calls.append(("read_positions",))
        return {"arm": {motor: self.positions[motor] for motor in motors if motor not in self.silent}}

    def read_eeprom(self, register, motors):
        self.calls.append(("read_eeprom", register))
        return {"arm": {motor: self.eeprom[register][motor] for motor in motors if motor not in self.silent}}

    def write_eeprom(self, register, values):
        self.calls.append(("write_eeprom", register, dict(values["arm"])))
        self.eeprom[register].update(values["arm"])
        return {"arm": []}

    def write_register(self, register, values):
        self.calls.append(("write_register", register, dict(values["arm"])))

    def write_goals(self, goals):
        self.calls.append(("write_goals", dict(goals["arm"])))
        self.positions.update(goals["arm"])

    def set_torque(self, enable, motors=ALL_MOTORS):
        self.calls.append(("set_torque", enable, list(motors)))

    def close(self):
        self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False

    def writes(self) -> list[tuple]:
        return [call for call in self.calls if not call[0].startswith("read_")]


class FakeIK(common.Kinematics):
    def forward(self, q0, tcp_offset=None):
        return common.Pose()

    def inverse(self, pose, q0, tcp_offset=None):
        return q0


@pytest.fixture(autouse=True)
def _fake_bus(monkeypatch):
    FakeBuses.instances = []
    monkeypatch.setattr(hw.st3215_bus, "Buses", FakeBuses)
    # every call reads the bus, so the tests see each read
    monkeypatch.setattr(hw, "READ_MAX_AGE", 0.0)


def write_file(directory: Path, doc: dict, name: str = "follower") -> Path:
    path = directory / f"{name}.json"
    path.write_text(json.dumps(doc))
    return path


@pytest.fixture()
def robot_cfg(tmp_path) -> SO101Config:
    write_file(tmp_path, lerobot_calibration())
    return SO101Config(
        calibration_dir=str(tmp_path),
        port="/dev/fake",
        robot_type=common.RobotType.SO101,
        dof=5,
        joint_limits=LIMITS,
        q_home=HOME,
    )


@pytest.fixture()
def robot(robot_cfg) -> SO101:
    return SO101(robot_cfg, FakeIK())


def test_sign_magnitude():
    assert encode_sign_magnitude(-340, 11) == 0x800 | 340
    assert decode_sign_magnitude(0x800 | 340, 11) == -340
    assert decode_sign_magnitude(0x8000 | 12, 15) == -12
    for value in (-2047, -1, 0, 1, 2047):
        assert decode_sign_magnitude(encode_sign_magnitude(value, 11), 11) == value
    with pytest.raises(ValueError, match="does not fit"):
        encode_sign_magnitude(2048, 11)


def test_calibration_matches_lerobot_normalization(tmp_path):
    cal = SO101Calibration.from_file(write_file(tmp_path, lerobot_calibration()), LIMITS)
    # lerobot: norm = (count - min) / (max - min) * 200 - 100, the old rcs_so101 mapped [-100, 100] onto the limits
    counts = {motor: low + (high - low) // 4 for motor, (low, high) in RANGES.items()}
    lerobot_norm = np.array(
        [(counts[m] - RANGES[m][0]) / (RANGES[m][1] - RANGES[m][0]) * 200 - 100 for m in ARM_MOTORS]
    )
    expected = (lerobot_norm + 100) / 200 * (LIMITS[1] - LIMITS[0]) + LIMITS[0]
    np.testing.assert_allclose(cal.arm_angles(counts), expected)
    # round trip within one count, out of range values clamp
    assert all(abs(cal.arm_counts(expected)[m] - counts[m]) <= 1 for m in ARM_MOTORS)
    assert cal.arm_counts(LIMITS[1] + 1) == {m: RANGES[m][1] for m in ARM_MOTORS}
    np.testing.assert_allclose(cal.arm_angles(dict.fromkeys(ALL_MOTORS, 0)), LIMITS[0])
    # gripper: lerobot's RANGE_0_100 divided by 100
    low, high = RANGES[GRIPPER_MOTOR]
    assert cal.gripper_width(low) == 0.0
    assert cal.gripper_width(high) == 1.0
    assert cal.gripper_count(0.5) == round((low + high) / 2)


def test_drive_mode_reverses(tmp_path):
    reversed_modes = dict.fromkeys(ALL_MOTORS, 1)
    cal = SO101Calibration.from_file(write_file(tmp_path, lerobot_calibration(reversed_modes)), LIMITS)
    low_counts = {m: RANGES[m][0] for m in ALL_MOTORS}
    np.testing.assert_allclose(cal.arm_angles(low_counts), LIMITS[1])
    assert cal.arm_counts(LIMITS[1]) == {m: RANGES[m][0] for m in ARM_MOTORS}
    assert cal.gripper_width(RANGES[GRIPPER_MOTOR][0]) == 1.0
    assert cal.gripper_count(0.0) == RANGES[GRIPPER_MOTOR][1]


def test_calibration_validation(tmp_path):
    with pytest.raises(FileNotFoundError, match="rcs_so101.calibrate"):
        SO101Calibration.from_file(tmp_path / "missing.json", LIMITS)
    doc = lerobot_calibration()
    del doc["gripper"]
    with pytest.raises(ValueError, match="gripper"):
        SO101Calibration.from_file(write_file(tmp_path, doc), LIMITS)
    doc = lerobot_calibration()
    doc["elbow_flex"]["id"] = 9
    with pytest.raises(ValueError, match="elbow_flex"):
        SO101Calibration.from_file(write_file(tmp_path, doc), LIMITS)
    doc = lerobot_calibration()
    doc["wrist_roll"]["range_max"] = doc["wrist_roll"]["range_min"]
    with pytest.raises(ValueError, match="wrist_roll"):
        SO101Calibration.from_file(write_file(tmp_path, doc), LIMITS)


def test_connect_on_calibrated_arm_writes_no_eeprom(robot):  # noqa: ARG001
    bus = FakeBuses.instances[-1]
    assert bus.ports == {"arm": "/dev/fake"}
    writes = bus.writes()
    assert not [w for w in writes if w[0] == "write_eeprom"]
    # acceleration, then the present position as goal before torque
    assert writes[0] == ("write_register", "Acc", dict.fromkeys(ALL_MOTORS, hw.ACCELERATION))
    assert writes[1][0] == "write_goals"
    assert writes[2] == ("set_torque", True, list(ALL_MOTORS))


def test_connect_writes_differing_calibration_and_settings(robot_cfg, monkeypatch):
    original_init = FakeBuses.__init__

    def uncalibrated(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        self.eeprom["Offset"][2] = 0
        self.eeprom["MaxAngleLimit"][6] = 4095
        self.eeprom["PCoef"] = dict.fromkeys(ALL_MOTORS, 32)
        # factory gripper limits, as on an arm lerobot < 0.4 configured
        self.eeprom["MaxTorque"][GRIPPER_MOTOR] = 1000

    monkeypatch.setattr(FakeBuses, "__init__", uncalibrated)
    SO101(robot_cfg, FakeIK())
    bus = FakeBuses.instances[-1]
    writes = bus.writes()
    assert writes[0] == ("set_torque", False, list(ALL_MOTORS))
    eeprom = {w[1]: w[2] for w in writes if w[0] == "write_eeprom"}
    assert eeprom == {
        "Offset": {2: encode_sign_magnitude(-340, 11)},
        "MaxAngleLimit": {6: RANGES[6][1]},
        "PCoef": dict.fromkeys(ALL_MOTORS, 16),
        "MaxTorque": {GRIPPER_MOTOR: 500},
    }
    assert writes[-1] == ("set_torque", True, list(ALL_MOTORS))


def test_connect_fails_and_releases_port_without_power(robot_cfg, monkeypatch):
    original_init = FakeBuses.__init__

    def unpowered(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        self.silent = {3}

    monkeypatch.setattr(FakeBuses, "__init__", unpowered)
    with pytest.raises(RuntimeError, match=r"\[3\]"):
        SO101(robot_cfg, FakeIK())
    assert FakeBuses.instances[-1].closed


def test_joint_and_gripper_commands(robot):
    bus = FakeBuses.instances[-1]
    robot.set_joint_position(HOME)
    assert bus.calls[-1] == ("write_goals", robot._calibration.arm_counts(HOME))
    np.testing.assert_allclose(robot.get_joint_position(), HOME, atol=2e-3)

    gripper = SO101Gripper(robot)
    gripper.open()
    assert bus.calls[-1] == ("write_goals", {GRIPPER_MOTOR: RANGES[GRIPPER_MOTOR][1]})
    assert gripper.get_normalized_width() == 1.0
    gripper.grasp()
    assert gripper.get_normalized_width() == 0.0
    with pytest.raises(ValueError, match="between 0 and 1"):
        gripper.set_normalized_width(1.5)


def test_positions_below_zero_clamp_to_range_min(robot):
    bus = FakeBuses.instances[-1]
    bus.positions[1] = 0x8000 | 5
    np.testing.assert_allclose(robot.get_joint_position()[0], LIMITS[0][0])


def test_hold_last_value_then_error_on_silent_motor(robot):
    bus = FakeBuses.instances[-1]
    before = robot.get_joint_position()
    bus.silent = {2}
    for _ in range(robot.get_config().max_missed_reads):
        np.testing.assert_allclose(robot.get_joint_position(), before)
    with pytest.raises(RuntimeError, match=r"\[2\]"):
        robot.get_joint_position()


def test_close_moves_home_and_releases(robot):
    bus = FakeBuses.instances[-1]
    robot.close()
    writes = bus.writes()
    assert writes[-2] == ("write_goals", robot._calibration.arm_counts(HOME))
    assert writes[-1] == ("set_torque", False, list(ALL_MOTORS))
    assert bus.closed
    robot.close()
    with pytest.raises(RuntimeError, match="closed"):
        robot.set_joint_position(HOME)


def test_configurable_pid(robot_cfg):
    robot_cfg.position_p_coefficient = 20
    SO101(robot_cfg, FakeIK())
    eeprom = {w[1]: w[2] for w in FakeBuses.instances[-1].writes() if w[0] == "write_eeprom"}
    assert eeprom == {"PCoef": dict.fromkeys(ALL_MOTORS, 20)}


def test_half_turn_offset_is_clamped():
    assert calibrate.half_turn_offset(2047) == 0
    assert calibrate.half_turn_offset(0) == -2047
    # 4095 needs 2048, which the sign-magnitude register cannot hold
    assert calibrate.half_turn_offset(4095) == 2047


def test_calibrate_procedure(monkeypatch, tmp_path):
    actual = {motor: 1000 + 100 * motor for motor in ALL_MOTORS}

    def record_ranges(bus):
        positions = calibrate.read_all(bus)
        recorded = calibrate.RECORDED_MOTORS
        return {m: positions[m] - 300 for m in recorded}, {m: positions[m] + 400 for m in recorded}

    monkeypatch.setattr(calibrate, "record_ranges", record_ranges)
    original_read_all = calibrate.read_all

    def read_all(bus):
        # the servo reports Actual_Position - Offset
        offsets = {m: decode_sign_magnitude(bus.eeprom["Offset"][m], 11) for m in ALL_MOTORS}
        bus.positions = {m: actual[m] - offsets[m] for m in ALL_MOTORS}
        return original_read_all(bus)

    monkeypatch.setattr(calibrate, "read_all", read_all)
    monkeypatch.setattr("builtins.input", lambda *_: "")
    result = CliRunner().invoke(
        calibrate.app, ["--port", "/dev/fake", "--id", "follower", "--calibration-dir", str(tmp_path)]
    )
    assert result.exit_code == 0, result.output

    doc = json.loads((tmp_path / "follower.json").read_text())
    assert set(doc) == set(MOTOR_IDS)
    bus = FakeBuses.instances[-1]
    assert bus.closed
    for name, motor in MOTOR_IDS.items():
        offset = actual[motor] - calibrate.HALF_TURN
        # the wrist roll turns fully and spans the whole encoder
        low, high = (0, 4095) if name == "wrist_roll" else (calibrate.HALF_TURN - 300, calibrate.HALF_TURN + 400)
        assert doc[name] == {"id": motor, "drive_mode": 0, "homing_offset": offset, "range_min": low, "range_max": high}
        assert bus.eeprom["Offset"][motor] == encode_sign_magnitude(offset, 11)
        assert bus.eeprom["MinAngleLimit"][motor] == low
    # the written file loads, and an arm calibrated with it needs no EEPROM writes
    SO101Calibration.from_file(tmp_path / "follower.json", LIMITS)
    assert MotorCalibration(**doc["gripper"]).id == GRIPPER_MOTOR
