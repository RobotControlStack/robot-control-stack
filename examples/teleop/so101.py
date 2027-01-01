"""
Teleoperation of an SO101 with an SO101 leader arm: the leader's joints give the joint targets of the robot and its
trigger the gripper width. In simulation the SO101 in the MuJoCo viewer follows the leader, with --hardware the
follower arm does.

Install the rcs_so101 extension as described in extensions/rcs_so101/README.md and pynput (`pip install pynput`),
which reads the keys from the desktop session. The calibration of each arm is read from `<calibration-dir>/<id>.json`,
in lerobot's format: files made with `lerobot-calibrate` or `python -m rcs_so101.calibrate` work unchanged.

Keys:
- s: moves the robot to the leader within 3 seconds, then it follows the leader. Until s is pressed the robot
  holds its position.
- space: starts recording the episode to --dataset.
- x: marks the episode as successful, saves it and resets the env, press s to follow the leader again.
- r: marks the episode as failed, saves it and resets the env, press s to follow the leader again.
- Ctrl+C: ends the session. On hardware the follower moves home and its torque is disabled.

With --record, every episode is recorded from its reset on, without pressing space.
"""

import logging
import multiprocessing
from typing import Annotated

import gymnasium as gym
import typer
from rcs._core.common import RobotPlatform
from rcs._core.sim import SimConfig
from rcs.envs.base import CoverWrapper, MultiRobotWrapper
from rcs.envs.configs import EmptyWorldSO101
from rcs.envs.storage_wrapper import StorageWrapper
from rcs.operator.interface import TeleopLoop
from rcs_so101.configs import DefaultSO101HardwareEnv
from rcs_so101.operator import (
    SO101LeaderArmConfig,
    SO101LeaderConfig,
    SO101LeaderOperator,
)

logger = logging.getLogger(__name__)

# The teleop loop matches the robot to its leader by name. The simulated SO101 is named "right".
ROBOT_NAME = "right"
RECORD_FPS = 30
INSTRUCTION = "pick up cube"


def get_env(
    hardware: bool,
    leader_port: str,
    follower_port: str,
    calibration_dir: str,
    leader_id: str,
    follower_id: str,
    record: bool,
    dataset: str,
) -> tuple[gym.Env, SO101LeaderOperator]:
    config = SO101LeaderConfig(
        arms={ROBOT_NAME: SO101LeaderArmConfig(port=leader_port, id=leader_id, calibration_dir=calibration_dir)},
        simulation=not hardware,
    )
    env_rel: gym.Env
    if hardware:
        env_creator = DefaultSO101HardwareEnv()
        env_creator.port = follower_port
        env_creator.id = follower_id
        env_creator.calibration_dir = calibration_dir
        hw_cfg = env_creator.config()
        hw_cfg.control_mode = config.operator_class.control_mode[0]
        hw_cfg.relative_to = config.operator_class.control_mode[1]
        hw_cfg.frequency = RECORD_FPS
        hw_cfg.wrapper_cfg.binary_gripper = False
        # TeleopLoop addresses the robots by name
        env_rel = CoverWrapper(MultiRobotWrapper({ROBOT_NAME: env_creator.create_env(hw_cfg)}))
        operator = SO101LeaderOperator(config)
    else:
        scene = EmptyWorldSO101()
        sim_cfg_data = scene.config()
        sim_cfg_data.sim_cfg = SimConfig(
            async_control=True, realtime=True, frequency=RECORD_FPS, max_convergence_steps=500
        )
        sim_cfg_data.control_mode = config.operator_class.control_mode[0]
        sim_cfg_data.relative_to = config.operator_class.control_mode[1]
        sim_cfg_data.wrapper_cfg.binary_gripper = False
        # opens the MuJoCo viewer, as the scene is not headless
        env_rel = scene.create_env(sim_cfg_data)
        operator = SO101LeaderOperator(config, env_rel.get_wrapper_attr("sim"))

    # With --record every episode is recorded from its reset on, without it the StorageWrapper only records after
    # the record key (space) was pressed.
    env_rel = StorageWrapper(
        env_rel,
        dataset,
        INSTRUCTION,
        batch_size=32,
        always_record=record,
        max_rows_per_group=100,
        max_rows_per_file=1000,
    )
    return env_rel, operator


app = typer.Typer(add_completion=False, rich_markup_mode="markdown")


@app.command(help=__doc__)
def main(
    hardware: Annotated[bool, typer.Option(help="drive the follower arm instead of the simulation")] = False,
    leader_port: Annotated[
        str, typer.Option(help="serial port of the leader, see `ls /dev/serial/by-id/`")
    ] = "/dev/ttyACM1",
    follower_port: Annotated[str, typer.Option(help="serial port of the follower")] = "/dev/ttyACM0",
    calibration_dir: Annotated[str, typer.Option(help="directory of the calibration files")] = "calibration",
    leader_id: Annotated[str, typer.Option(help="calibration of the leader: <calibration-dir>/<id>.json")] = "leader",
    follower_id: Annotated[
        str, typer.Option(help="calibration of the follower: <calibration-dir>/<id>.json")
    ] = "follower",
    record: Annotated[bool, typer.Option(help="record every episode from its reset, without pressing space")] = False,
    dataset: Annotated[str, typer.Option(help="directory the recordings are written to")] = "so101_teleop",
):
    logging.basicConfig(level=logging.INFO)

    env_rel, operator = get_env(
        hardware, leader_port, follower_port, calibration_dir, leader_id, follower_id, record, dataset
    )
    env_rel.reset()
    robot_platform = RobotPlatform.HARDWARE if hardware else RobotPlatform.SIMULATION
    tele = TeleopLoop(env_rel, operator, env_frequency=RECORD_FPS, robot_platform=robot_platform)
    # StorageWrapper.close does not close the env it wraps: closing it moves the follower home and releases it
    with env_rel.env, env_rel, tele:  # type: ignore
        try:
            tele.environment_step_loop()
        except KeyboardInterrupt:
            print("\nStopping.")
        finally:
            # the MuJoCo viewer subprocess can hang while it exits, end it instead of waiting for it
            for child in multiprocessing.active_children():
                child.terminate()


if __name__ == "__main__":
    app()
