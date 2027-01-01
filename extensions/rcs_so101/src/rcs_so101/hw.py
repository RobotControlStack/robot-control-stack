"""Hardware abstraction layer for the SO101 arm.

The SO101 is driven by six Feetech STS3215 servos on one serial bus: motors 1-5 are the arm joints and motor 6
is the gripper. `SO101` owns the bus through the `st3215_bus` bindings, `SO101Gripper` commands motor 6 through
the same handle.

The behaviour follows lerobot's SO follower as of lerobot 0.7.1. The calibration is lerobot's: a file `<calibration_dir>/<id>.json` that maps each motor name to its id,
drive mode, homing offset and calibrated range, as written by `lerobot-calibrate` or by
`python -m rcs_so101.calibrate`. A file made with lerobot works unchanged.

Lifecycle on hardware:

- Construction loads the calibration, opens the port and checks the Offset, MinAngleLimit and MaxAngleLimit
  registers of all motors against the file. Motors that differ get the file's values written, like lerobot
  does when a calibration file is accepted. Then the servos are configured like lerobot's SO follower
  (position mode, PID 16/0/32, acceleration 254, reduced torque and current limits on the gripper), the
  present position is set as goal and torque is enabled.
- Not configured, because `st3215_bus` does not expose the registers: lerobot also sets Return_Delay_Time to 0
  and clears bit 4 of the Phase register. An arm that lerobot configured once keeps both.
- `close()` moves home and disables torque.
"""

import json
import logging
import threading
import time
import typing
from pathlib import Path

import numpy as np
import st3215_bus
from rcs.common_typing import RobotConfigKwargs
from rcs.utils import SimpleFrameRate
from rcs_so101.utils import (
    BUS,
    OFFSET_SIGN_BIT,
    MotorCalibration,
    decode_positions,
    decode_sign_magnitude,
    encode_sign_magnitude,
    read_eeprom_complete,
    write_eeprom_checked,
)

from rcs import common

logger = logging.getLogger(__name__)

# Motor names as lerobot's SO101 follower and leader use them, in the order of the joints.
MOTOR_IDS = {
    "shoulder_pan": 1,
    "shoulder_lift": 2,
    "elbow_flex": 3,
    "wrist_flex": 4,
    "wrist_roll": 5,
    "gripper": 6,
}
ARM_MOTORS = (1, 2, 3, 4, 5)
GRIPPER_MOTOR = 6
ALL_MOTORS = (*ARM_MOTORS, GRIPPER_MOTOR)

# Servo settings applied at construction, the values lerobot's SO follower configures.
POSITION_MODE = 0
ACCELERATION = 254
# The gripper gets 50% of the maximum torque and current and 25% torque when overloaded, to avoid burnout.
GRIPPER_EEPROM_SETTINGS = {"MaxTorque": 500, "ProtectionCurrent": 250, "OverloadTorque": 25}

# Complete reads tried at construction before giving up.
READ_ATTEMPTS = 5

# A bus read is reused for this long in seconds, so that one env step, which asks for the joints, the
# cartesian pose and the gripper, costs a single read.
READ_MAX_AGE = 0.005


class SO101Calibration:
    """Maps encoder counts to joint angles with the per motor ranges of one arm.

    Each arm motor's calibrated travel `[range_min, range_max]` maps linearly onto the joint limits
    `[lower, upper]`, reversed for motors with `drive_mode` 1. Counts outside the travel are clamped, as
    lerobot does. The gripper's travel maps onto a normalized width between 0 (closed) and 1 (open).
    """

    def __init__(self, motors: dict[str, MotorCalibration], joint_limits: np.ndarray, source: str = "calibration"):
        missing = [name for name in MOTOR_IDS if name not in motors]
        if missing:
            msg = f"{source}: no calibration for motors {missing}, an SO101 needs {list(MOTOR_IDS)}."
            raise ValueError(msg)
        wrong_ids = [name for name, motor_id in MOTOR_IDS.items() if motors[name].id != motor_id]
        if wrong_ids:
            msg = f"{source}: motors {wrong_ids} have unexpected ids, expected {MOTOR_IDS}."
            raise ValueError(msg)
        collapsed = [name for name in MOTOR_IDS if motors[name].range_min >= motors[name].range_max]
        if collapsed:
            msg = f"{source}: motors {collapsed} have range_min >= range_max, redo their calibration."
            raise ValueError(msg)
        joint_limits = np.asarray(joint_limits, dtype=np.float64)
        if joint_limits.shape != (2, len(ARM_MOTORS)):
            msg = f"Expected joint limits of shape (2, {len(ARM_MOTORS)}), got {joint_limits.shape}."
            raise ValueError(msg)
        self.motors = {name: motors[name] for name in MOTOR_IDS}
        self.by_id = {cal.id: cal for cal in self.motors.values()}
        self._lower, self._upper = joint_limits
        arm = [self.by_id[motor] for motor in ARM_MOTORS]
        self._count_min = np.array([cal.range_min for cal in arm], dtype=np.float64)
        self._count_max = np.array([cal.range_max for cal in arm], dtype=np.float64)
        self._reversed = np.array([bool(cal.drive_mode) for cal in arm])

    @classmethod
    def from_file(cls, path: str | Path, joint_limits: np.ndarray) -> "SO101Calibration":
        path = Path(path)
        if not path.is_file():
            msg = (
                f"Calibration file {path} not found. Calibrate the arm with `python -m rcs_so101.calibrate` "
                "(or lerobot's `lerobot-calibrate`), see the rcs_so101 README."
            )
            raise FileNotFoundError(msg)
        doc = json.loads(path.read_text())
        motors = {name: MotorCalibration(**{k: int(v) for k, v in values.items()}) for name, values in doc.items()}
        return cls(motors, joint_limits, source=str(path))

    def arm_angles(self, counts: dict[int, int]) -> np.ndarray:
        raw = np.array([counts[motor] for motor in ARM_MOTORS], dtype=np.float64)
        fraction = (np.clip(raw, self._count_min, self._count_max) - self._count_min) / (
            self._count_max - self._count_min
        )
        fraction = np.where(self._reversed, 1.0 - fraction, fraction)
        return self._lower + fraction * (self._upper - self._lower)

    def arm_counts(self, q: np.ndarray) -> dict[int, int]:
        """Inverse of `arm_angles`, clamped to the calibrated travel of each motor."""
        fraction = np.clip((np.asarray(q, dtype=np.float64) - self._lower) / (self._upper - self._lower), 0.0, 1.0)
        fraction = np.where(self._reversed, 1.0 - fraction, fraction)
        raw = self._count_min + fraction * (self._count_max - self._count_min)
        return {motor: int(round(count)) for motor, count in zip(ARM_MOTORS, raw, strict=True)}

    def gripper_width(self, count: int) -> float:
        cal = self.by_id[GRIPPER_MOTOR]
        fraction = (min(max(count, cal.range_min), cal.range_max) - cal.range_min) / (cal.range_max - cal.range_min)
        return 1.0 - fraction if cal.drive_mode else fraction

    def gripper_count(self, width: float) -> int:
        cal = self.by_id[GRIPPER_MOTOR]
        fraction = float(np.clip(width, 0.0, 1.0))
        if cal.drive_mode:
            fraction = 1.0 - fraction
        return int(round(cal.range_min + fraction * (cal.range_max - cal.range_min)))

    def register_writes(self, bus: st3215_bus.Buses) -> dict[str, dict[int, int]]:
        """Calibration registers whose value on the servos differs from this calibration, with the values to write."""
        offsets = read_eeprom_complete(bus, "Offset", ALL_MOTORS)
        mins = read_eeprom_complete(bus, "MinAngleLimit", ALL_MOTORS)
        maxes = read_eeprom_complete(bus, "MaxAngleLimit", ALL_MOTORS)
        writes: dict[str, dict[int, int]] = {"Offset": {}, "MinAngleLimit": {}, "MaxAngleLimit": {}}
        for motor, cal in self.by_id.items():
            if decode_sign_magnitude(offsets[motor], OFFSET_SIGN_BIT) != cal.homing_offset:
                writes["Offset"][motor] = encode_sign_magnitude(cal.homing_offset, OFFSET_SIGN_BIT)
            if mins[motor] != cal.range_min:
                writes["MinAngleLimit"][motor] = cal.range_min
            if maxes[motor] != cal.range_max:
                writes["MaxAngleLimit"][motor] = cal.range_max
        return {register: values for register, values in writes.items() if values}


class SO101Config(common.RobotConfig):

    def __init__(
        self,
        id: str = "follower",
        port: str = "/dev/ttyACM0",
        calibration_dir: str = ".",
        timeout_ms: int = 20,
        max_missed_reads: int = 10,
        position_p_coefficient: int = 16,
        position_i_coefficient: int = 0,
        position_d_coefficient: int = 32,
        **kwargs: typing.Unpack[RobotConfigKwargs],
    ):
        super().__init__(**kwargs)
        # The calibration is read from <calibration_dir>/<id>.json.
        self.id = id
        self.port = port
        self.calibration_dir = calibration_dir
        # Timeout in milliseconds of a single servo request.
        self.timeout_ms = timeout_ms
        # A motor that misses more consecutive reads than this raises an error, until then its last value is held.
        self.max_missed_reads = max_missed_reads
        # PID gains of the servos' position control, lerobot's defaults (the servo default of P is 32, which shakes).
        self.position_p_coefficient = position_p_coefficient
        self.position_i_coefficient = position_i_coefficient
        self.position_d_coefficient = position_d_coefficient


class SO101(common.Robot):
    def __init__(self, cfg: SO101Config, ik: common.Kinematics):
        super().__init__()
        self._closed = True
        self.ik = ik
        self._robot_config = cfg
        self._calibration = SO101Calibration.from_file(
            Path(cfg.calibration_dir) / f"{cfg.id}.json", np.asarray(cfg.joint_limits)
        )
        self._counts: dict[int, int] = {}
        self._read_lock = threading.Lock()
        self._missed = dict.fromkeys(ALL_MOTORS, 0)
        self._read_at = -np.inf

        self._thread: threading.Thread | None = None
        self._running = False
        self._goal = None
        self._goal_lock = threading.Lock()
        self._rate_limiter = SimpleFrameRate(30, "teleop readout")

        self._bus = st3215_bus.Buses({BUS: cfg.port}, timeout_ms=cfg.timeout_ms)
        self._closed = False
        try:
            self._connect()
        except Exception:
            self._bus.close()
            self._closed = True
            raise
        self._last_joint = self._calibration.arm_angles(self._counts)
        logger.info("SO101 connected on %s.", cfg.port)

    def __del__(self):
        if not getattr(self, "_closed", True):
            self._bus.close()

    def _connect(self) -> None:
        """Apply the calibration and lerobot's servo settings, then hold the present position."""
        eeprom_writes = self._calibration_writes() | self._settings_writes()
        if eeprom_writes:
            # torque is off while EEPROM is written, like lerobot does at connect
            self._bus.set_torque(False, list(ALL_MOTORS))
            for register, values in eeprom_writes.items():
                logger.info("Writing %s of motors %s.", register, sorted(values))
                write_eeprom_checked(self._bus, register, values)
        self._bus.write_register("Acc", {BUS: dict.fromkeys(ALL_MOTORS, ACCELERATION)})
        # the goal of every motor is set to its present position before torque is enabled, so the servos
        # never snap to a stale goal from an earlier session
        raw = self._read_complete()
        self._bus.write_goals({BUS: raw})
        self._bus.set_torque(True, list(ALL_MOTORS))

    def _calibration_writes(self) -> dict[str, dict[int, int]]:
        writes = self._calibration.register_writes(self._bus)
        if writes:
            logger.warning(
                "The calibration on the servos differs from %s/%s.json, writing the file's calibration to them.",
                self._robot_config.calibration_dir,
                self._robot_config.id,
            )
        return writes

    def _settings_writes(self) -> dict[str, dict[int, int]]:
        """EEPROM settings that differ from lerobot's SO follower configuration."""
        cfg = self._robot_config
        settings = {
            register: dict.fromkeys(ALL_MOTORS, value)
            for register, value in {
                "Mode": POSITION_MODE,
                "PCoef": cfg.position_p_coefficient,
                "ICoef": cfg.position_i_coefficient,
                "DCoef": cfg.position_d_coefficient,
            }.items()
        } | {register: {GRIPPER_MOTOR: value} for register, value in GRIPPER_EEPROM_SETTINGS.items()}
        writes = {}
        for register, wanted in settings.items():
            current = read_eeprom_complete(self._bus, register, list(wanted))
            differ = {motor: value for motor, value in wanted.items() if current[motor] != value}
            if differ:
                writes[register] = differ
        return writes

    def get_cartesian_position(self) -> common.Pose:
        return self.ik.forward(self.get_joint_position())

    def get_cartesian_flange_position(self) -> common.Pose:
        return self.get_cartesian_position()

    def get_ik(self) -> common.Kinematics | None:
        return self.ik

    def _get_joint_position(self) -> np.ndarray[tuple[typing.Literal[5]], np.dtype[np.float64]]:  # type: ignore
        joints_in_rad = self._calibration.arm_angles(self._read())
        self._last_joint = joints_in_rad
        return joints_in_rad

    def get_joint_position(self) -> np.ndarray[tuple[typing.Literal[5]], np.dtype[np.float64]]:  # type: ignore
        return self._get_joint_position()

    def get_gripper_width(self) -> float:
        """Normalized gripper width, 0 is closed and 1 is open."""
        return self._calibration.gripper_width(self._read()[GRIPPER_MOTOR])

    def set_gripper_width(self, width: float) -> None:
        """Command the normalized gripper width, 0 is closed and 1 is open."""
        self._assert_open()
        self._bus.write_goals({BUS: {GRIPPER_MOTOR: self._calibration.gripper_count(width)}})

    def get_config(self):
        return self._robot_config

    def get_state(self) -> common.RobotState:
        return common.RobotState()

    def move_home(self) -> None:
        home = typing.cast(
            np.ndarray[tuple[typing.Literal[5]], np.dtype[np.float64]],
            self._robot_config.q_home,
        )
        logger.info("Moving to home position %s.", home)
        self.set_joint_position(home)

    def reset(self) -> None:
        pass

    def set_cartesian_position(self, pose: common.Pose) -> None:
        joints = self.ik.inverse(pose, q0=self.get_joint_position())
        if joints is not None:
            self.set_joint_position(joints)
            self._last_cart = pose

    def _set_joint_position(self, q: np.ndarray[tuple[typing.Literal[5]], np.dtype[np.float64]]) -> None:  # type: ignore
        self._assert_open()
        self._last_joint = q
        self._bus.write_goals({BUS: self._calibration.arm_counts(q)})

    def set_joint_position(self, q: np.ndarray[tuple[typing.Literal[5]], np.dtype[np.float64]]) -> None:  # type: ignore
        self._set_joint_position(q)

    def _controller(self):
        logger.info("Controller thread started")
        while self._running:

            with self._goal_lock:
                goal = self._goal
            if goal is None:
                self._rate_limiter()
                continue
            current_pos = self._get_joint_position()
            if np.allclose(current_pos, goal, atol=np.deg2rad(5)):
                self._rate_limiter()
                continue
            # interpolate with max 90 degree / s
            max_step = np.deg2rad(90) * self._rate_limiter.get_frame_time()
            delta = goal - current_pos
            # how many steps are needed to reach the goal
            steps_needed = np.ceil(np.max(np.abs(delta)) / max_step)
            for i in range(int(steps_needed)):
                if not self._running:
                    return
                # calculate the next position
                step = delta / steps_needed * (i + 1)
                new_pos = current_pos + step
                self._set_joint_position(new_pos)

                self._rate_limiter()
                # check if new goal is set
                with self._goal_lock:
                    if self._goal is None or not np.allclose(goal, self._goal, atol=np.deg2rad(1)):
                        break

    def start_controller_thread(self):
        self._running = True
        self._thread = threading.Thread(target=self._controller, daemon=True)
        self._thread.start()

    def stop_controller_thread(self):
        logger.info("Stopping controller thread")
        self._running = False
        with self._goal_lock:
            self._goal = None
        if self._thread is not None and self._thread.is_alive():
            self._thread.join()

    def close(self):
        """Move home, disable torque and release the serial port."""
        if self._closed:
            return
        try:
            self.move_home()
            self.stop_controller_thread()
            self._bus.set_torque(False, list(ALL_MOTORS))
        finally:
            self._closed = True
            self._bus.close()

    def _assert_open(self) -> None:
        if self._closed:
            msg = f"SO101 on {self._robot_config.port} is closed."
            raise RuntimeError(msg)

    def _read(self) -> dict[int, int]:
        """Present positions in counts. A motor that misses a read keeps its last value for a few reads."""
        self._assert_open()
        with self._read_lock:
            if time.monotonic() - self._read_at < READ_MAX_AGE:
                return dict(self._counts)
        got = decode_positions(self._bus.read_positions(list(ALL_MOTORS)).get(BUS, {}))
        with self._read_lock:
            for motor in ALL_MOTORS:
                if motor in got:
                    self._counts[motor] = got[motor]
                    self._missed[motor] = 0
                else:
                    self._missed[motor] += 1
            silent = [motor for motor, missed in self._missed.items() if missed > self._robot_config.max_missed_reads]
            if silent:
                msg = (
                    f"Motors {silent} on {self._robot_config.port} did not answer "
                    f"{self._robot_config.max_missed_reads} reads in a row. Check their cables and the servo power "
                    "supply."
                )
                raise RuntimeError(msg)
            self._read_at = time.monotonic()
            return dict(self._counts)

    def _read_complete(self) -> dict[int, int]:
        """One read in which every motor answered, as raw positions."""
        got: dict[int, int] = {}
        for _ in range(READ_ATTEMPTS):
            got = self._bus.read_positions(list(ALL_MOTORS)).get(BUS, {})
            if all(motor in got for motor in ALL_MOTORS):
                with self._read_lock:
                    self._counts = decode_positions(got)
                    self._missed = dict.fromkeys(ALL_MOTORS, 0)
                    self._read_at = time.monotonic()
                return dict(got)
        missing = [motor for motor in ALL_MOTORS if motor not in got]
        msg = (
            f"Motors {missing} on {self._robot_config.port} did not answer in {READ_ATTEMPTS} attempts. "
            "Is the servo power supply on?"
        )
        raise RuntimeError(msg)


class SO101Gripper(common.Gripper):
    """RCS gripper sharing the servo bus of an `SO101` instance."""

    def __init__(self, robot: SO101):
        super().__init__()
        self._robot = robot
        self._cfg = common.GripperConfig()

    def get_normalized_width(self) -> float:
        return self._robot.get_gripper_width()

    def get_config(self) -> common.GripperConfig:
        return self._cfg

    def grasp(self) -> None:
        """
        Close the gripper to grasp an object.
        """
        self.shut()

    def open(self) -> None:
        """
        Open the gripper to its maximum width.
        """
        self.set_normalized_width(1.0)

    def reset(self) -> None:
        pass

    def close(self) -> None:
        """The servo bus belongs to the robot, which closes it."""

    def set_normalized_width(self, width: float, _: float = 0) -> None:
        """
        Set the gripper width to a normalized value between 0 and 1.
        """
        if not (0 <= width <= 1):
            msg = f"Width must be between 0 and 1, got {width}."
            raise ValueError(msg)
        self._robot.set_gripper_width(width)

    def shut(self) -> None:
        """
        Close the gripper.
        """
        self.set_normalized_width(0.0)
