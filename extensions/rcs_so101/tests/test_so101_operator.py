import logging
import time
import typing
from types import SimpleNamespace

import numpy as np
import pytest
from rcs.envs.base import ControlMode, CoverWrapper, MultiRobotWrapper, RelativeTo
from rcs.envs.configs import EmptyWorldSO101
from rcs.operator.interface import TeleopCommands, TeleopLoop
from rcs_so101 import hw, operator
from rcs_so101.configs import DefaultSO101HardwareEnv
from rcs_so101.hw import ALL_MOTORS, GRIPPER_MOTOR, SO101Calibration
from rcs_so101.operator import (
    SO101Leader,
    SO101LeaderArmConfig,
    SO101LeaderConfig,
    SO101LeaderOperator,
)
from rcs_so101.utils import OFFSET_SIGN_BIT, encode_sign_magnitude
from test_so101_hw import OFFSETS, RANGES, FakeBuses, lerobot_calibration, write_file

import rcs
from rcs import common

LIMITS = np.asarray(rcs.ROBOTS[common.RobotType.SO101].joint_limits)
Q_HOME = np.asarray(rcs.ROBOTS[common.RobotType.SO101].q_home)


@pytest.fixture(autouse=True)
def _fakes(monkeypatch):
    FakeBuses.instances = []
    monkeypatch.setattr(hw.st3215_bus, "Buses", FakeBuses)
    monkeypatch.setattr(hw, "READ_MAX_AGE", 0.0)
    # no keyboard listener in the tests, `_on_press` is called directly
    monkeypatch.setattr(operator, "HAS_PYNPUT", False)


@pytest.fixture()
def arm_cfg(tmp_path) -> SO101LeaderArmConfig:
    write_file(tmp_path, lerobot_calibration(), name="leader")
    return SO101LeaderArmConfig(port="/dev/fake-leader", id="leader", calibration_dir=str(tmp_path))


@pytest.fixture()
def leader_cal(arm_cfg) -> SO101Calibration:
    return SO101Calibration.from_file(f"{arm_cfg.calibration_dir}/{arm_cfg.id}.json", LIMITS)


@pytest.fixture()
def op(arm_cfg):
    op = SO101LeaderOperator(SO101LeaderConfig(arms={"right": arm_cfg}))
    yield op
    op.close()


def leader_buses() -> list[FakeBuses]:
    return [bus for bus in FakeBuses.instances if bus.ports == {"arm": "/dev/fake-leader"}]


def bus() -> FakeBuses:
    return leader_buses()[-1]


def set_leader(leader_bus: FakeBuses, cal: SO101Calibration, q: np.ndarray, gripper: float):
    leader_bus.positions.update(cal.arm_counts(q))
    leader_bus.positions[GRIPPER_MOTOR] = cal.gripper_count(gripper)


def wait_for(predicate, timeout: float = 5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(0.002)
    msg = "timed out"
    raise AssertionError(msg)


def test_leader_disables_torque_and_never_writes_goals(op, arm_cfg, leader_cal):
    assert bus().ports == {"arm": "/dev/fake-leader"}
    assert bus().timeout_ms == arm_cfg.timeout_ms
    op.start()
    wait_for(op.consume_action)
    set_leader(bus(), leader_cal, Q_HOME, 0.5)
    wait_for(lambda: np.allclose(op.consume_action()["right"]["joints"], Q_HOME, atol=2e-3))
    op.close()
    assert not op.is_alive()
    # a calibrated leader: only torque off, no EEPROM writes, no goals
    assert bus().writes() == [("set_torque", False, list(ALL_MOTORS))]
    assert bus().closed


def test_joints_and_gripper_follow_the_calibration(arm_cfg, leader_cal):
    leader = SO101Leader(arm_cfg)
    rng = np.random.default_rng(0)
    for q in [Q_HOME, LIMITS[0], LIMITS[1]] + [rng.uniform(*LIMITS) for _ in range(5)]:
        for width in (0.0, 0.3, 1.0):
            set_leader(bus(), leader_cal, q, width)
            joints, gripper = leader.get_joint_and_gripper_positions()
            assert joints.shape == (5,)
            np.testing.assert_allclose(joints, q, atol=2e-3)
            assert gripper == pytest.approx(width, abs=2e-3)


def test_positions_below_zero_read_as_range_min(arm_cfg):
    leader = SO101Leader(arm_cfg)
    # a negative present position has bit 15 set, it is clamped to the start of the range
    bus().positions = {motor: 0x8000 | 5 for motor in ALL_MOTORS}
    joints, gripper = leader.get_joint_and_gripper_positions()
    np.testing.assert_allclose(joints, LIMITS[0])
    assert gripper == 0.0


def test_differing_calibration_is_written_to_the_leader(monkeypatch, arm_cfg, caplog):
    original = FakeBuses.__init__

    def init(self, ports, timeout_ms=20):
        original(self, ports, timeout_ms)
        self.eeprom["Offset"][2] = 0
        self.eeprom["MaxAngleLimit"][6] = 4095

    monkeypatch.setattr(FakeBuses, "__init__", init)
    with caplog.at_level(logging.WARNING, logger=operator.__name__):
        SO101Leader(arm_cfg).close()
    assert "calibration on the leader on /dev/fake-leader differs" in caplog.text
    writes = bus().writes()
    # torque is off before the EEPROM is written
    assert writes[0] == ("set_torque", False, list(ALL_MOTORS))
    assert ("write_eeprom", "Offset", {2: encode_sign_magnitude(OFFSETS[2], OFFSET_SIGN_BIT)}) in writes
    assert ("write_eeprom", "MaxAngleLimit", {6: RANGES[6][1]}) in writes
    assert not any(call[0] == "write_goals" for call in writes)


def test_missed_reads_hold_last_value_then_raise(arm_cfg):
    leader = SO101Leader(arm_cfg)
    held, _ = leader.get_joint_and_gripper_positions()
    bus().silent = {3}
    bus().positions[2] += 100
    for _ in range(arm_cfg.max_missed_reads):
        joints, _ = leader.get_joint_and_gripper_positions()
        assert joints[2] == held[2]
        assert joints[1] != held[1]
    with pytest.raises(RuntimeError, match=r"Motors \[3\] of the leader on /dev/fake-leader did not answer 10 reads"):
        leader.get_joint_and_gripper_positions()
    # a motor that answers again resets its count
    bus().silent = set()
    leader.get_joint_and_gripper_positions()
    bus().silent = {3}
    for _ in range(arm_cfg.max_missed_reads):
        leader.get_joint_and_gripper_positions()


def test_construction_needs_calibration_and_every_motor(monkeypatch, arm_cfg):
    with pytest.raises(FileNotFoundError, match="rcs_so101.calibrate"):
        SO101Leader(SO101LeaderArmConfig(id="missing", calibration_dir=arm_cfg.calibration_dir))

    original = FakeBuses.__init__

    def silent_gripper(self, ports, timeout_ms=20):
        original(self, ports, timeout_ms)
        self.silent = {GRIPPER_MOTOR}

    monkeypatch.setattr(FakeBuses, "__init__", silent_gripper)
    with pytest.raises(RuntimeError, match=r"Motors \[6\] did not answer the Offset read"):
        SO101LeaderOperator(SO101LeaderConfig(arms={"right": arm_cfg}))
    assert bus().closed

    def silent_positions(self, ports, timeout_ms=20):
        original(self, ports, timeout_ms)
        self.read_positions = lambda _motors: {"arm": {}}

    monkeypatch.setattr(FakeBuses, "__init__", silent_positions)
    with pytest.raises(RuntimeError, match=r"Motors \[1, 2, 3, 4, 5, 6\] of the leader.*power supply"):
        SO101LeaderOperator(SO101LeaderConfig(arms={"right": arm_cfg}))
    assert bus().closed


def test_second_leader_failing_closes_the_first(tmp_path, arm_cfg):
    with pytest.raises(FileNotFoundError):
        SO101LeaderOperator(
            SO101LeaderConfig(
                arms={"right": arm_cfg, "left": SO101LeaderArmConfig(id="missing", calibration_dir=str(tmp_path))}
            )
        )
    assert bus().closed


def test_silent_motor_is_logged_by_the_read_thread(op, caplog):
    op.start()
    wait_for(op.consume_action)
    held = op.consume_action()["right"]["joints"]
    bus().silent = {5}
    bus().positions[1] += 200
    with caplog.at_level(logging.WARNING, logger=operator.__name__):
        wait_for(lambda: any("Motors [5] of the leader" in r.getMessage() for r in caplog.records))
    assert "Error reading SO101 leader right" in caplog.records[-1].getMessage()
    # the last good reading is kept
    np.testing.assert_array_equal(op.consume_action()["right"]["joints"][1:], held[1:])
    assert op.is_alive()


def test_consume_action_format(tmp_path, arm_cfg, leader_cal):
    write_file(tmp_path, lerobot_calibration(), name="left_leader")
    left = SO101LeaderArmConfig(port="/dev/fake-left", id="left_leader", calibration_dir=str(tmp_path))
    op = SO101LeaderOperator(SO101LeaderConfig(arms={"right": arm_cfg, "left": left}))
    try:
        assert op.controller_names == ["right", "left"]
        assert op.control_mode == (ControlMode.JOINTS, RelativeTo.NONE)
        # nothing until the leaders were read
        assert op.consume_action() == {}
        right_bus, left_bus = FakeBuses.instances
        set_leader(right_bus, leader_cal, Q_HOME, 0.25)
        set_leader(left_bus, leader_cal, np.zeros(5), 1.0)
        op.start()
        wait_for(lambda: len(op.consume_action()) == 2)
        actions = op.consume_action()
        assert set(actions) == {"right", "left"}
        np.testing.assert_allclose(actions["right"]["joints"], Q_HOME, atol=2e-3)
        for action in actions.values():
            assert set(action) == {"joints", "gripper"}
            assert action["joints"].shape == (5,)
            assert action["gripper"].shape == (1,)
        assert actions["right"]["gripper"][0] == pytest.approx(0.25, abs=2e-3)
        np.testing.assert_allclose(actions["left"]["joints"], np.zeros(5), atol=2e-3)
        assert actions["left"]["gripper"][0] == pytest.approx(1.0)
        # a copy, not the operator's state
        actions["right"]["joints"][:] = 0.0
        assert not np.allclose(op.consume_action()["right"]["joints"], 0.0)
    finally:
        op.close()


def test_keyboard_commands(op):
    assert op.consume_commands() == TeleopCommands()
    op._on_press(SimpleNamespace(char="s"))
    cmds = op.consume_commands()
    assert cmds.sync_position
    assert not cmds.failure
    # edge triggered
    assert op.consume_commands() == TeleopCommands()
    op._on_press(SimpleNamespace(char="r"))
    assert op.consume_commands() == TeleopCommands(failure=True)
    op._on_press(SimpleNamespace(char="x"))
    assert op.consume_commands() == TeleopCommands(success=True)
    op._on_press(SimpleNamespace(char=" "))
    assert op.consume_commands() == TeleopCommands(record=True)
    # other keys and special keys without a character do nothing
    op._on_press(SimpleNamespace(char="q"))
    op._on_press(SimpleNamespace(char=None))
    op._on_press(object())
    assert op.consume_commands() == TeleopCommands()


def test_configured_keys(arm_cfg):
    op = SO101LeaderOperator(
        SO101LeaderConfig(arms={"right": arm_cfg}, sync_key="a", record_key="b", success_key="c", failure_key="d")
    )
    try:
        for char, expected in [
            ("a", TeleopCommands(sync_position=True)),
            ("b", TeleopCommands(record=True)),
            ("c", TeleopCommands(success=True)),
            ("d", TeleopCommands(failure=True)),
        ]:
            op._on_press(SimpleNamespace(char=char))
            assert op.consume_commands() == expected
        op._on_press(SimpleNamespace(char="s"))
        assert op.consume_commands() == TeleopCommands()
    finally:
        op.close()


def test_key_help_lists_every_key(op):
    lines = op.key_help().splitlines()
    assert [line.split(":")[0].strip() for line in lines] == ["s", "space", "x", "r"]


def test_keyboard_commands_with_pynput(monkeypatch, op):
    keyboard = pytest.importorskip("pynput.keyboard")
    monkeypatch.setattr(operator, "HAS_PYNPUT", True)
    op._on_press(keyboard.Key.space)
    assert op.consume_commands() == TeleopCommands(record=True)
    op._on_press(keyboard.KeyCode.from_char("x"))
    assert op.consume_commands() == TeleopCommands(success=True)
    # other special keys do nothing
    op._on_press(keyboard.Key.enter)
    assert op.consume_commands() == TeleopCommands()


def test_without_pynput_keyboard_is_disabled(monkeypatch, arm_cfg, caplog):
    monkeypatch.setattr(operator, "PYNPUT_IMPORT_ERROR", ImportError("failed to acquire X connection"))
    with caplog.at_level(logging.WARNING, logger=operator.__name__):
        op = SO101LeaderOperator(SO101LeaderConfig(arms={"right": arm_cfg}))
    op.close()
    assert "keyboard triggers disabled: failed to acquire X connection" in caplog.text


def drive(monkeypatch, tele: TeleopLoop, steps: int, on_step: typing.Callable[[int], None]):
    """Run `environment_step_loop`: sync first, then `steps` operator steps, calling `on_step` before each."""
    consume_commands = tele.operator.consume_commands
    count = 0

    def commands() -> TeleopCommands:
        nonlocal count
        count += 1
        cmds = consume_commands()
        if count == 1:
            cmds.sync_position = True
        else:
            on_step(count - 2)
        if count > steps:
            tele._exit_requested = True
        return cmds

    monkeypatch.setattr(tele.operator, "consume_commands", commands)
    tele.environment_step_loop()


def leader_pose(offset: float) -> np.ndarray:
    q = Q_HOME.copy()
    q[[0, 1, 3, 4]] += np.array([0.3, -0.2, 0.25, 0.5]) + offset
    return np.clip(q, LIMITS[0], LIMITS[1])


def follow_leader(monkeypatch, env, op: SO101LeaderOperator, leader_cal: SO101Calibration, atol: float):
    """Sync the follower to the leader, move the leader and check that the follower tracks it."""
    leader_bus = leader_buses()[0]
    set_leader(leader_bus, leader_cal, leader_pose(0.0), 0.3)
    seen = []

    def on_step(i):
        seen.append(tele._last_obs["right"])
        if i == 0:
            set_leader(leader_bus, leader_cal, leader_pose(0.04), 0.6)
            wait_for(lambda: np.allclose(op.consume_action()["right"]["joints"], leader_pose(0.04), atol=2e-3))

    tele = TeleopLoop(env, op, env_frequency=10)
    with tele:
        wait_for(op.consume_action)
        drive(monkeypatch, tele, 5, on_step)
    assert not op.is_alive()

    # right after the sync
    np.testing.assert_allclose(seen[0]["joints"], leader_pose(0.0), atol=atol)
    # tracking the leader
    np.testing.assert_allclose(tele._last_obs["right"]["joints"], leader_pose(0.04), atol=atol)
    assert not any(call[0] == "write_goals" for call in leader_bus.writes())
    return seen


def test_teleop_loop_in_simulation(monkeypatch, arm_cfg, leader_cal):
    creator = EmptyWorldSO101()
    cfg = creator.config()
    cfg.headless = True
    cfg.sim_cfg.realtime = False
    cfg.camera_cfgs = None
    cfg.control_mode = SO101LeaderOperator.control_mode[0]
    cfg.relative_to = SO101LeaderOperator.control_mode[1]
    cfg.wrapper_cfg.binary_gripper = False
    env = creator.create_env(cfg)
    op = SO101LeaderOperator(SO101LeaderConfig(arms={"right": arm_cfg}), env.get_wrapper_attr("sim"))
    with env:
        follow_leader(monkeypatch, env, op, leader_cal, atol=2e-2)


def test_teleop_loop_on_hardware(monkeypatch, tmp_path, arm_cfg, leader_cal):
    write_file(tmp_path, lerobot_calibration(), name="follower")
    creator = DefaultSO101HardwareEnv()
    creator.port = "/dev/fake-follower"
    creator.id = "follower"
    creator.calibration_dir = str(tmp_path)
    cfg = creator.config()
    cfg.relative_to = SO101LeaderOperator.control_mode[1]
    cfg.wrapper_cfg.binary_gripper = False
    # TeleopLoop addresses the robots by name
    env = CoverWrapper(MultiRobotWrapper({"right": creator.create_env(cfg)}))
    op = SO101LeaderOperator(SO101LeaderConfig(arms={"right": arm_cfg}, simulation=False))
    with env:
        seen = follow_leader(monkeypatch, env, op, leader_cal, atol=5e-3)
    # the follower's gripper goes to the leader's trigger width
    assert float(np.asarray(seen[-1]["gripper"]).reshape(-1)[0]) == pytest.approx(0.6, abs=0.01)
