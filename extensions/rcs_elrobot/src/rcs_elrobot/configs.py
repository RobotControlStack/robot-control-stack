from rcs._core.common import GripperConfig, GripperType, RobotType
from rcs.camera.hw import HardwareCameraCreatorConfig
from rcs.envs.base import ControlMode, RelativeTo
from rcs_elrobot.camera import CameraCalibration, usb_camera_config
from rcs_elrobot.creators import (
    ElRobotHardwareEnvCreatorConfig,
    ElRobotMultiHardwareEnvCreatorConfig,
    RCSElRobotConfigEnvCreator,
    RCSElRobotMultiConfigEnvCreator,
)
from rcs_elrobot.hw import ElRobotConfig

import rcs


class DefaultElRobotHardwareEnv(RCSElRobotConfigEnvCreator):
    port = "/dev/ttyACM0"
    # the calibration is read from <calibration_dir>/<id>.json
    id = "elrobot"
    calibration_dir = "."
    # device of the wrist camera, e.g. "/dev/video0", None runs without camera
    camera: str | None = None
    # width, height and fps requested from the wrist camera, by default the same mode as the simulated wrist camera
    camera_width: int = 1280
    camera_height: int = 720
    camera_fps: int = 30
    # your own calibration of the wrist camera, None reports all zero intrinsics
    camera_calibration: CameraCalibration | None = None

    def config(self) -> ElRobotHardwareEnvCreatorConfig:
        robot_type = RobotType.ElRobot
        robot_cfg = ElRobotConfig(
            port=self.port,
            id=self.id,
            calibration_dir=self.calibration_dir,
            robot_type=robot_type,
            kinematic_model_path=rcs.ROBOTS[robot_type].mjcf_model_path,
            attachment_site=rcs.ROBOTS[robot_type].attachment_site,
            dof=rcs.ROBOTS[robot_type].dof,
            joint_limits=rcs.ROBOTS[robot_type].joint_limits,
            q_home=rcs.ROBOTS[robot_type].q_home,
            # The attachment site of the mjcf is already the grasp point between the jaws.
            end_effector=rcs.common.EndEffectorConfig(tcp_offset=rcs.common.Pose()),
        )

        camera_cfgs = None
        if self.camera is not None:
            camera_cfgs = {
                "wrist": HardwareCameraCreatorConfig(
                    camera_type_id="usb",
                    camera_cfgs={
                        "wrist": usb_camera_config(
                            self.camera,
                            resolution_width=self.camera_width,
                            resolution_height=self.camera_height,
                            frame_rate=self.camera_fps,
                            calibration=self.camera_calibration,
                        )
                    },
                )
            }

        return ElRobotHardwareEnvCreatorConfig(
            control_mode=ControlMode.JOINTS,
            robot_cfg=robot_cfg,
            gripper_cfg=GripperConfig(gripper_type=GripperType.ElRobot),
            camera_cfgs=camera_cfgs,
            max_relative_movement=0.2,
            relative_to=RelativeTo.LAST_STEP,
            frequency=30.0,
        )


class DefaultElRobotMultiHardwareEnv(RCSElRobotMultiConfigEnvCreator):
    """One ElRobot addressed by `robot_name`, e.g. for `TeleopLoop`, with the wrist camera on top of the arms."""

    robot_name = "right"
    port = "/dev/ttyACM0"
    # the calibration is read from <calibration_dir>/<id>.json
    id = "elrobot"
    calibration_dir = "."
    # device of the wrist camera, e.g. "/dev/video0", None runs without camera
    camera: str | None = None
    # width, height and fps requested from the wrist camera, by default the same mode as the simulated wrist camera
    camera_width: int = 1280
    camera_height: int = 720
    camera_fps: int = 30
    # your own calibration of the wrist camera, None reports all zero intrinsics
    camera_calibration: CameraCalibration | None = None

    def config(self) -> ElRobotMultiHardwareEnvCreatorConfig:
        base = DefaultElRobotHardwareEnv()
        base.port = self.port
        base.id = self.id
        base.calibration_dir = self.calibration_dir
        base.camera = self.camera
        base.camera_width = self.camera_width
        base.camera_height = self.camera_height
        base.camera_fps = self.camera_fps
        base.camera_calibration = self.camera_calibration
        cfg = base.config()

        return ElRobotMultiHardwareEnvCreatorConfig(
            control_mode=ControlMode.JOINTS,
            robot_cfgs={self.robot_name: cfg.robot_cfg},
            gripper_cfgs={self.robot_name: cfg.gripper_cfg},
            camera_cfgs=cfg.camera_cfgs,
            max_relative_movement=0.2,
            relative_to=RelativeTo.LAST_STEP,
            frequency=30.0,
        )
