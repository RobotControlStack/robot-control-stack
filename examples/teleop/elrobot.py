"""
Teleoperation of an ElRobot with an ElRobot leader arm. The leader is an ElRobot with a handle and a trigger in place of
the gripper: its joints give the joint targets of the robot and its trigger the gripper width. In simulation the ElRobot
in the MuJoCo viewer follows the leader, on hardware the follower arm does.

Install the rcs_elrobot extension as described in extensions/rcs_elrobot/README.md and pynput (`pip install pynput`),
which reads the keys from the desktop session. Export the calibrations of the arms into CALIBRATION_DIR as
<LEADER_ID>.json and, for hardware, <FOLLOWER_ID>.json, see "Servo calibration" in extensions/rcs_elrobot/README.md.

To teleoperate the follower arm on hardware, set ROBOT_INSTANCE to RobotPlatform.HARDWARE and FOLLOWER_PORT to its
serial port.

Keys:
- s: moves the robot to the leader within 3 seconds, then it follows the leader. Until s is pressed the robot
  holds its position.
- space: starts recording the episode to DATASET_PATH.
- x: marks the episode as successful, saves it and resets the env, press s to follow the leader again.
- r: marks the episode as failed, saves it and resets the env, press s to follow the leader again.
- Ctrl+C: ends the session.

With --record, every episode is recorded from its reset on, without pressing space.
"""

import argparse
import json
import logging
import multiprocessing

import gymnasium as gym
import numpy as np
from rcs._core.common import RobotPlatform
from rcs._core.sim import SimConfig
from rcs.envs.configs import EmptyWorldElRobot
from rcs.envs.storage_wrapper import StorageWrapper
from rcs.operator.interface import TeleopLoop
from rcs_elrobot.camera import CameraCalibration
from rcs_elrobot.configs import DefaultElRobotMultiHardwareEnv
from rcs_elrobot.operator import (
    ElRobotLeaderArmConfig,
    ElRobotLeaderConfig,
    ElRobotLeaderOperator,
)

logger = logging.getLogger(__name__)

ROBOT_INSTANCE = RobotPlatform.SIMULATION
# The teleop loop matches the robot to its leader by name. The simulated ElRobot is named "right".
ROBOT_NAME = "right"

# Serial ports of the arms, use `ls /dev/serial/by-id/` to list them.
FOLLOWER_PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_<FOLLOWER_SERIAL>-if00"
LEADER_PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_<LEADER_SERIAL>-if00"
# The calibration of each arm is read from <CALIBRATION_DIR>/<id>.json.
CALIBRATION_DIR = "calibration"
FOLLOWER_ID = "elrobot"
LEADER_ID = "elrobot_leader"

# Video device of the wrist camera on hardware, use `ls /dev/v4l/by-id/` to list them. None runs without camera.
WRIST_CAMERA: str | None = None
# Width, height and fps requested from the wrist camera.
WRIST_CAMERA_MODE = (1280, 720, 30)
# Your own calibration of the wrist camera: width, height, camera_matrix and dist_coeffs (k1, k2, p1, p2, k3).
WRIST_CAMERA_CALIBRATION: str | None = None

RECORD_FPS = 30

DATASET_PATH = "elrobot_teleop"
INSTRUCTION = "pick up cube"

config = ElRobotLeaderConfig(
    arms={ROBOT_NAME: ElRobotLeaderArmConfig(port=LEADER_PORT, id=LEADER_ID, calibration_dir=CALIBRATION_DIR)},
    simulation=ROBOT_INSTANCE == RobotPlatform.SIMULATION,
)


def load_camera_calibration(path: str) -> CameraCalibration:
    with open(path) as f:
        data = json.load(f)
    return CameraCalibration(
        width=data["width"],
        height=data["height"],
        camera_matrix=np.array(data["camera_matrix"]),
        dist_coeffs=np.array(data["dist_coeffs"]),
    )


def get_env(record: bool):
    env_rel: gym.Env
    if ROBOT_INSTANCE == RobotPlatform.HARDWARE:
        env_creator = DefaultElRobotMultiHardwareEnv()
        env_creator.robot_name = ROBOT_NAME
        env_creator.port = FOLLOWER_PORT
        env_creator.calibration_dir = CALIBRATION_DIR
        env_creator.id = FOLLOWER_ID
        env_creator.camera = WRIST_CAMERA
        env_creator.camera_width, env_creator.camera_height, env_creator.camera_fps = WRIST_CAMERA_MODE
        if WRIST_CAMERA_CALIBRATION is not None:
            env_creator.camera_calibration = load_camera_calibration(WRIST_CAMERA_CALIBRATION)
        hw_cfg = env_creator.config()
        hw_cfg.control_mode = config.operator_class.control_mode[0]
        hw_cfg.relative_to = config.operator_class.control_mode[1]
        hw_cfg.frequency = RECORD_FPS
        hw_cfg.wrapper_cfg.binary_gripper = False
        env_rel = env_creator.create_env(hw_cfg)
        operator = ElRobotLeaderOperator(config)
    else:
        scene = EmptyWorldElRobot()
        sim_cfg_data = scene.config()
        sim_cfg_data.sim_cfg = SimConfig(
            async_control=True, realtime=True, frequency=RECORD_FPS, max_convergence_steps=500
        )
        sim_cfg_data.control_mode = config.operator_class.control_mode[0]
        sim_cfg_data.relative_to = config.operator_class.control_mode[1]
        sim_cfg_data.wrapper_cfg.binary_gripper = False
        # opens the MuJoCo viewer, as the scene is not headless
        env_rel = scene.create_env(sim_cfg_data)
        operator = ElRobotLeaderOperator(config, env_rel.get_wrapper_attr("sim"))

    # With --record every episode is recorded from its reset on, without it the StorageWrapper only records after
    # the record key (space) was pressed.
    env_rel = StorageWrapper(
        env_rel,
        DATASET_PATH,
        INSTRUCTION,
        batch_size=32,
        always_record=record,
        max_rows_per_group=100,
        max_rows_per_file=1000,
    )
    return env_rel, operator


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--record",
        action="store_true",
        help="record every episode from its reset to DATASET_PATH, without pressing space",
    )
    args = parser.parse_args()
    env_rel, operator = get_env(args.record)
    env_rel.reset()
    tele = TeleopLoop(env_rel, operator, env_frequency=RECORD_FPS, robot_platform=ROBOT_INSTANCE)
    # StorageWrapper.close does not close the env it wraps: closing it stops the camera and releases the arm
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
    main()
