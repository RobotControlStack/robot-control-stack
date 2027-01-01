"""Teleoperation of SO101 arms with SO101 leader arms.

A leader is an SO101 built as an input device, with a trigger in place of the gripper jaw. Its motors 1-5 give the
joint targets of the follower and motor 6, the trigger, gives its gripper width. Each leader is mapped through its own
calibration (lerobot's format, see the rcs_so101 README) onto the joint limits of the SO101 model, the same mapping
the follower uses, so both arms agree on the joint angles.

At connect the leader's torque is disabled and its calibration registers are checked against the calibration file,
the file's values are written to servos that differ, as for the follower. Apart from that the leader is only read.
"""

import copy
import logging
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import st3215_bus
from rcs.envs.base import ControlMode, RelativeTo
from rcs.operator.interface import BaseOperator, BaseOperatorConfig, TeleopCommands
from rcs.sim.sim import Sim
from rcs.utils import SimpleFrameRate
from rcs_so101.hw import ALL_MOTORS, GRIPPER_MOTOR, READ_ATTEMPTS, SO101Calibration
from rcs_so101.utils import BUS, decode_positions, write_eeprom_checked

import rcs
from rcs import common

# pynput raises an ImportError also when it is installed but cannot reach the desktop session, e.g. over SSH
# without DISPLAY, so the error is kept for the warning.
PYNPUT_IMPORT_ERROR: ImportError | None = None
try:
    from pynput import keyboard

    HAS_PYNPUT = True
except ImportError as e:
    HAS_PYNPUT = False
    PYNPUT_IMPORT_ERROR = e

logger = logging.getLogger(__name__)


@dataclass
class SO101LeaderArmConfig:
    port: str = "/dev/ttyACM1"
    # The calibration is read from <calibration_dir>/<id>.json.
    id: str = "leader"
    calibration_dir: str = "."
    # Timeout in milliseconds of a single servo request.
    timeout_ms: int = 20
    # A motor that misses more consecutive reads than this raises an error, until then its last value is held.
    max_missed_reads: int = 10


class SO101Leader:
    """Reads the servo bus of one leader arm."""

    def __init__(self, config: SO101LeaderArmConfig):
        self._config = config
        self._joint_limits = np.asarray(rcs.ROBOTS[common.RobotType.SO101].joint_limits, dtype=np.float64)
        self._calibration = SO101Calibration.from_file(
            Path(config.calibration_dir) / f"{config.id}.json", self._joint_limits
        )
        self._missed = dict.fromkeys(ALL_MOTORS, 0)
        self._bus = st3215_bus.Buses({BUS: config.port}, timeout_ms=config.timeout_ms)
        try:
            self._connect()
            self._counts = self._read_complete()
        except Exception:
            self._bus.close()
            raise

    def _connect(self) -> None:
        # the leader is moved by hand, a servo that holds its position would fight the human
        self._bus.set_torque(False, list(ALL_MOTORS))
        writes = self._calibration.register_writes(self._bus)
        if writes:
            logger.warning(
                "The calibration on the leader on %s differs from %s/%s.json, writing the file's calibration to it.",
                self._config.port,
                self._config.calibration_dir,
                self._config.id,
            )
            for register, values in writes.items():
                logger.info("Writing %s of motors %s.", register, sorted(values))
                write_eeprom_checked(self._bus, register, values)

    def get_joint_and_gripper_positions(self) -> tuple[np.ndarray, float]:
        """Follower joint targets in rad and the normalized follower gripper width, 0 is closed and 1 is open."""
        counts = self._read()
        return self._calibration.arm_angles(counts), self._calibration.gripper_width(counts[GRIPPER_MOTOR])

    def close(self):
        self._bus.close()

    def _read(self) -> dict[int, int]:
        """Present positions in counts. A motor that misses a read keeps its last value for a few reads."""
        got = decode_positions(self._bus.read_positions(list(ALL_MOTORS)).get(BUS, {}))
        for motor in ALL_MOTORS:
            if motor in got:
                self._counts[motor] = got[motor]
                self._missed[motor] = 0
            else:
                self._missed[motor] += 1
        silent = [motor for motor, missed in self._missed.items() if missed > self._config.max_missed_reads]
        if silent:
            msg = (
                f"Motors {silent} of the leader on {self._config.port} did not answer {self._config.max_missed_reads} "
                "reads in a row. Check their cables and the servo power supply."
            )
            raise RuntimeError(msg)
        return dict(self._counts)

    def _read_complete(self) -> dict[int, int]:
        """One read in which every motor answered."""
        got: dict[int, int] = {}
        for _ in range(READ_ATTEMPTS):
            got = decode_positions(self._bus.read_positions(list(ALL_MOTORS)).get(BUS, {}))
            if all(motor in got for motor in ALL_MOTORS):
                return got
        missing = [motor for motor in ALL_MOTORS if motor not in got]
        msg = (
            f"Motors {missing} of the leader on {self._config.port} did not answer in {READ_ATTEMPTS} attempts. "
            "Is the servo power supply on?"
        )
        raise RuntimeError(msg)


class SO101LeaderOperator(BaseOperator):
    control_mode = (ControlMode.JOINTS, RelativeTo.NONE)

    def __init__(self, config: "SO101LeaderConfig", sim: Sim | None = None):
        super().__init__(config, sim)
        self.config: SO101LeaderConfig
        self._resource_lock = threading.Lock()
        self._cmd_lock = threading.Lock()

        self._exit_requested = False
        self._commands = TeleopCommands()

        self.controller_names = list(self.config.arms.keys())

        self._last_joints: dict[str, np.ndarray | None] = {name: None for name in self.controller_names}
        self._last_gripper = {name: 1.0 for name in self.controller_names}
        self._leaders: dict[str, SO101Leader] = {}
        try:
            for name, arm_cfg in self.config.arms.items():
                self._leaders[name] = SO101Leader(arm_cfg)
        except Exception:
            for leader in self._leaders.values():
                leader.close()
            raise

        if HAS_PYNPUT:
            self._listener = keyboard.Listener(on_press=self._on_press)
            self._listener.start()
            logger.info("Keys:\n%s", self.key_help())
        else:
            logger.warning("pynput could not be imported, keyboard triggers disabled: %s", PYNPUT_IMPORT_ERROR)

    def key_help(self) -> str:
        """One line per key and what it does."""
        cfg = self.config
        return "\n".join(
            f"  {'space' if key == ' ' else key}: {action}"
            for key, action in [
                (cfg.sync_key, "move the robot to the leader within 3 seconds, then follow it"),
                (cfg.record_key, "start recording the episode"),
                (cfg.success_key, "mark the episode as successful, save it and reset"),
                (cfg.failure_key, "mark the episode as failed, save it and reset"),
            ]
        )

    def _on_press(self, key):
        # pynput reports the space bar as `Key.space`, which has no character
        char = " " if HAS_PYNPUT and key == keyboard.Key.space else getattr(key, "char", None)
        cfg = self.config
        with self._cmd_lock:
            if char == cfg.sync_key:
                self._commands.sync_position = True
            elif char == cfg.record_key:
                self._commands.record = True
            elif char == cfg.success_key:
                self._commands.success = True
            elif char == cfg.failure_key:
                self._commands.failure = True

    def consume_commands(self) -> TeleopCommands:
        with self._cmd_lock:
            cmds = copy.copy(self._commands)
            self._commands = TeleopCommands()
            return cmds

    def reset_operator_state(self):
        # the leader is absolute, there is no internal state to reset
        pass

    def consume_action(self) -> dict[str, Any]:
        actions: dict[str, Any] = {}
        with self._resource_lock:
            for name in self.controller_names:
                joints = self._last_joints[name]
                if joints is not None:
                    actions[name] = {
                        "joints": joints.copy(),
                        "gripper": np.array([self._last_gripper[name]]),
                    }
        return actions

    def run(self):
        rate_limiter = SimpleFrameRate(self.config.read_frequency, "so101 leader readout")

        while not self._exit_requested:
            for name, leader in self._leaders.items():
                try:
                    joints, gripper = leader.get_joint_and_gripper_positions()
                    with self._resource_lock:
                        self._last_joints[name] = joints
                        self._last_gripper[name] = gripper
                except Exception as e:
                    logger.warning("Error reading SO101 leader %s: %s", name, e)

            rate_limiter()

    def close(self):
        self._exit_requested = True
        if HAS_PYNPUT and hasattr(self, "_listener"):
            self._listener.stop()
        if self.is_alive() and threading.current_thread() != self:
            self.join(timeout=1.0)
        for leader in self._leaders.values():
            leader.close()


@dataclass(kw_only=True)
class SO101LeaderConfig(BaseOperatorConfig):
    operator_class: type[BaseOperator] = field(default=SO101LeaderOperator)
    # One leader per robot, keyed by the name of the robot it drives: {"right": SO101LeaderArmConfig(...)}
    arms: dict[str, SO101LeaderArmConfig] = field(default_factory=lambda: {"right": SO101LeaderArmConfig()})
    # Keys of the teleop commands, " " is the space bar.
    sync_key: str = "s"
    record_key: str = " "
    success_key: str = "x"
    failure_key: str = "r"
