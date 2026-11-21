import copy
import time
from typing import Literal

import gymnasium as gym
import numpy as np
from rcs._core.common import GripperType, RobotType
from rcs._core.sim import SimCameraConfig, SimConfig, SimGripperConfig, SimRobotConfig
from rcs.envs.base import ControlMode, RelativeTo
from rcs.envs.scenes import (
    CameraAdderConfig,
    SimEnvCreator,
    SimEnvCreatorConfig,
    WrapperConfig,
)

import rcs
from rcs import (
    CAMERA_PATHS,
    DEFAULT_TRANSFORMS,
    GRIPPER_MOUNT_OFFSETS,
    GRIPPER_TCP_OFFSETS,
    OBJECT_PATHS,
    SCENE_PATHS,
)


class EmptyWorldFR3(SimEnvCreator):
    robot_prefix_template = "right"
    gripper_prefix_template = "gripper"

    def config(self) -> SimEnvCreatorConfig:
        q_home = rcs.ROBOTS[RobotType.FR3].q_home.copy()
        q_home[-1] = np.pi / 4
        robot_cfg: SimRobotConfig[Literal[7]] = SimRobotConfig(
            robot_type=RobotType.FR3,
            tcp_offset=GRIPPER_TCP_OFFSETS[rcs.common.GripperType.FrankaHand],
            attachment_site=rcs.ROBOTS[RobotType.FR3].attachment_site,
            kinematic_model_path=rcs.ROBOTS[RobotType.FR3].mjcf_model_path,
            joint_rotational_tolerance=0.05 * (np.pi / 180.0),
            seconds_between_callbacks=0.1,
            trajectory_trace=False,
            arm_collision_geoms=[
                "fr3_link0_collision",
                "fr3_link1_collision",
                "fr3_link2_collision",
                "fr3_link3_collision",
                "fr3_link4_collision",
                "fr3_link5_collision",
                "fr3_link6_collision",
                "fr3_link7_collision",
            ],
            joints=[
                "fr3_joint1",
                "fr3_joint2",
                "fr3_joint3",
                "fr3_joint4",
                "fr3_joint5",
                "fr3_joint6",
                "fr3_joint7",
            ],
            actuators=[
                "fr3_joint1",
                "fr3_joint2",
                "fr3_joint3",
                "fr3_joint4",
                "fr3_joint5",
                "fr3_joint6",
                "fr3_joint7",
            ],
            base="base",
            dof=rcs.ROBOTS[RobotType.FR3].dof,
            joint_limits=rcs.ROBOTS[RobotType.FR3].joint_limits,
            q_home=q_home,
        )

        robot_cfgs: dict[str, SimRobotConfig] = {self.robot_prefix_template: robot_cfg}
        sim_cfg: SimConfig = SimConfig(async_control=False, realtime=True, frequency=1, max_convergence_steps=1000)

        control_mode: ControlMode = ControlMode.CARTESIAN_TQuat
        task_cfg = None
        scene: str = SCENE_PATHS["empty_world"]
        gripper_cfg = SimGripperConfig(
            epsilon_inner=0.005,
            epsilon_outer=0.005,
            seconds_between_callbacks=0.1,
            ignored_collision_geoms=[],
            collision_geoms=["hand_c", "finger_0_left", "finger_0_right"],
            collision_geoms_fingers=["finger_0_left", "finger_0_right"],
            joints=["finger_joint1", "finger_joint2"],
            max_joint_width=0.04,
            min_joint_width=0.0,
            actuator="hand_actuator",
            max_actuator_width=255.0,
            min_actuator_width=0.0,
            gripper_type=GripperType.FrankaHand,
        )
        gripper_cfgs: dict[str, SimGripperConfig] = {self.robot_prefix_template: gripper_cfg}
        camera_cfgs: dict[str, SimCameraConfig] | None = {
            "bird_eye": SimCameraConfig(
                identifier="bird_eye",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
            "wrist": SimCameraConfig(
                identifier="wrist",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
        }
        max_relative_movement: float | tuple[float, float] | None = None
        relative_to: RelativeTo = RelativeTo.LAST_STEP

        robot_to_shared_base_frame: dict[str, rcs.common.Pose] | None = {self.robot_prefix_template: rcs.common.Pose()}
        wrapper_cfg: WrapperConfig = WrapperConfig(binary_gripper=True, home_on_reset=True)
        headless = False
        add_gravcomp = True

        shared_base_frame_to_root_frame = rcs.common.Pose()
        root_frame_to_world = rcs.common.Pose()

        alternative_combined_robot_mjcf: str | None = None

        world_frame_objects: dict[str, tuple[str, rcs.common.Pose]] | None = None
        root_frame_objects: dict[str, tuple[str, rcs.common.Pose]] | None = None

        add_camera_adds: dict[str, CameraAdderConfig] | None = {
            "bird_eye": CameraAdderConfig(
                fovy=60.0,
                offset=rcs.common.Pose(
                    translation=np.array([0.271, -0.000, 2.080]),
                    quaternion=np.array([0.0060, -0.0060, -0.7067, 0.7074]),
                ),
            ),
            "wrist": CameraAdderConfig(
                fovy=60.0,
                offset=rcs.common.Pose(
                    translation=np.array([0.0, 0.0, 0.0]), quaternion=np.array([0.0, 0.0, -0.3826834, 0.9238795])
                )
                * rcs.common.Pose(
                    translation=np.array([0.062, -0.009, 0.05245]), rpy_vector=np.array([0.0, np.pi, -np.pi / 2])
                ),
                robot_name=self.robot_prefix_template,
            ),
        }
        gripper_offsets: dict[str, rcs.common.Pose] | None = {
            self.robot_prefix_template: GRIPPER_MOUNT_OFFSETS[rcs.common.GripperType.FrankaHand]
        }
        return SimEnvCreatorConfig(
            robot_cfgs=robot_cfgs,
            sim_cfg=sim_cfg,
            control_mode=control_mode,
            task_cfg=task_cfg,
            scene=scene,
            gripper_cfgs=gripper_cfgs,
            camera_cfgs=camera_cfgs,
            max_relative_movement=max_relative_movement,
            relative_to=relative_to,
            robot_to_shared_base_frame=robot_to_shared_base_frame,
            wrapper_cfg=wrapper_cfg,
            headless=headless,
            add_gravcomp=add_gravcomp,
            shared_base_frame_to_root_frame=shared_base_frame_to_root_frame,
            root_frame_to_world=root_frame_to_world,
            alternative_combined_robot_mjcf=alternative_combined_robot_mjcf,
            world_frame_objects=world_frame_objects,
            root_frame_objects=root_frame_objects,
            camera_adds=add_camera_adds,
            gripper_offsets=gripper_offsets,
        )


class EmptyWorldDroid(EmptyWorldFR3):

    def config(self) -> SimEnvCreatorConfig:
        cfg = super().config()
        lead_robot_name = self.lead_robot_name(cfg)

        robot_cfg = cfg.robot_cfgs[lead_robot_name]
        robot_cfg.tcp_offset = GRIPPER_TCP_OFFSETS[rcs.common.GripperType.Robotiq2F85]
        robot_cfg.q_home = rcs.ROBOTS[RobotType.FR3].q_home.copy()

        assert cfg.gripper_cfgs is not None
        gripper_cfg = cfg.gripper_cfgs[lead_robot_name]
        gripper_cfg.actuator = "fingers_actuator"
        gripper_cfg.joints = ["right_driver_joint", "left_driver_joint"]
        gripper_cfg.collision_geoms = []
        gripper_cfg.collision_geoms_fingers = []
        gripper_cfg.max_actuator_width = 0
        gripper_cfg.min_actuator_width = 255
        gripper_cfg.max_joint_width = 0.005
        gripper_cfg.min_joint_width = 1.0
        gripper_cfg.gripper_type = GripperType.Robotiq2F85

        cfg.gripper_offsets = {lead_robot_name: GRIPPER_MOUNT_OFFSETS[rcs.common.GripperType.Robotiq2F85]}

        cfg.robot_frame_objects = {
            "right": {
                "zed_mount": (
                    OBJECT_PATHS["droid_wrist_mount"],
                    rcs.common.Pose(
                        rpy_vector=np.array([-np.pi / 2, 0, np.pi / 2]), translation=np.array([-0.034, 0, -0.008])
                    ),
                )
            },
        }
        cfg.camera_adds = {
            "wrist": CameraAdderConfig(
                xml_path=CAMERA_PATHS["zed_mini"],
                offset=rcs.common.Pose(
                    translation=np.array([-0.077, 0.009, -0.008]),
                    rpy_vector=np.deg2rad([0, -70, 0]),
                ),
                robot_name="right",
            ),
            "over_shoulder_left": CameraAdderConfig(
                xml_path=CAMERA_PATHS["zed2i"],
                offset=rcs.common.Pose(
                    # values from RoboLab
                    translation=np.array([0.039831, 0.577923, 0.676088]),
                    quaternion=np.array([-0.415841, 0.851484, 0.287128, -0.140028]),
                ),
            ),
            "over_shoulder_right": CameraAdderConfig(
                xml_path=CAMERA_PATHS["zed2i"],
                offset=rcs.common.Pose(
                    # values from RoboLab
                    translation=np.array([0.039831, -0.577923, 0.676088]),
                    quaternion=np.array([0.851484, -0.415841, -0.140028, 0.287128]),
                ),
            ),
            "front": CameraAdderConfig(
                xml_path=CAMERA_PATHS["zed2i"],
                offset=rcs.common.Pose(
                    # values from head camera in RoboLab
                    translation=np.array([1.51669, -0.005, 1.01102]),
                    quaternion=np.array([0.335028, 0.622701, 0.622701, -0.335028]),
                ),
            ),
        }
        cfg.camera_cfgs = {
            "over_shoulder_left": SimCameraConfig(
                identifier="over_shoulder_left",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
            "over_shoulder_right": SimCameraConfig(
                identifier="over_shoulder_right",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
            "front": SimCameraConfig(
                identifier="front",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
            "wrist": SimCameraConfig(
                identifier="wrist",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
        }

        return cfg


class EmptyWorldFR3Duo(SimEnvCreator):

    def config(self) -> SimEnvCreatorConfig:
        robot_cfg: SimRobotConfig[Literal[7]] = SimRobotConfig(
            tcp_offset=GRIPPER_TCP_OFFSETS[rcs.common.GripperType.Robotiq2F85],
            robot_type=RobotType.FR3,
            attachment_site=rcs.ROBOTS[RobotType.FR3].attachment_site,
            kinematic_model_path=rcs.ROBOTS[RobotType.FR3].mjcf_model_path,
            joint_rotational_tolerance=0.05 * (np.pi / 180.0),
            seconds_between_callbacks=0.1,
            trajectory_trace=False,
            arm_collision_geoms=[
                "fr3_link0_collision",
                "fr3_link1_collision",
                "fr3_link2_collision",
                "fr3_link3_collision",
                "fr3_link4_collision",
                "fr3_link5_collision",
                "fr3_link6_collision",
                "fr3_link7_collision",
            ],
            joints=[
                "fr3_joint1",
                "fr3_joint2",
                "fr3_joint3",
                "fr3_joint4",
                "fr3_joint5",
                "fr3_joint6",
                "fr3_joint7",
            ],
            actuators=[
                "fr3_joint1",
                "fr3_joint2",
                "fr3_joint3",
                "fr3_joint4",
                "fr3_joint5",
                "fr3_joint6",
                "fr3_joint7",
            ],
            base="base",
            dof=rcs.ROBOTS[RobotType.FR3].dof,
            joint_limits=rcs.ROBOTS[RobotType.FR3].joint_limits,
            q_home=rcs.HOME_POSITIONS["FR3_DUO_LEFT"],
        )
        robot_cfg_right: SimRobotConfig[Literal[7]] = copy.deepcopy(robot_cfg)
        robot_cfg_right.q_home = rcs.HOME_POSITIONS["FR3_DUO_RIGHT"]

        robot_cfgs: dict[str, SimRobotConfig] = {"left": robot_cfg, "right": robot_cfg_right}
        sim_cfg: SimConfig = SimConfig(async_control=False, realtime=True, frequency=1, max_convergence_steps=1000)

        control_mode: ControlMode = ControlMode.CARTESIAN_TQuat
        task_cfg = None
        scene: str = SCENE_PATHS["empty_world"]
        gripper_cfg = SimGripperConfig(
            epsilon_inner=0.005,
            epsilon_outer=0.005,
            seconds_between_callbacks=0.1,
            ignored_collision_geoms=[],
            collision_geoms=[],
            collision_geoms_fingers=[],
            joints=["right_driver_joint", "left_driver_joint"],
            max_joint_width=0.005,
            min_joint_width=1.0,
            actuator="fingers_actuator",
            max_actuator_width=0,
            min_actuator_width=255,
            gripper_type=GripperType.Robotiq2F85,
        )

        gripper_cfg_right = copy.deepcopy(gripper_cfg)
        gripper_cfgs: dict[str, SimGripperConfig] = {"left": gripper_cfg, "right": gripper_cfg_right}

        camera_cfgs: dict[str, SimCameraConfig] | None = {
            "head": SimCameraConfig(
                identifier="head",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
            "left_wrist": SimCameraConfig(
                identifier="left_wrist",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
            "right_wrist": SimCameraConfig(
                identifier="right_wrist",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
        }
        max_relative_movement: float | tuple[float, float] | None = None
        relative_to: RelativeTo = RelativeTo.LAST_STEP
        robot_to_shared_base_frame: dict[str, rcs.common.Pose] | None = {
            "left": DEFAULT_TRANSFORMS["FR3_DUOMOUNT_LEFT_ROBOT"],
            "right": DEFAULT_TRANSFORMS["FR3_DUOMOUNT_RIGHT_ROBOT"],
        }
        wrapper_cfg: WrapperConfig = WrapperConfig(binary_gripper=False, home_on_reset=True)
        headless = False
        add_gravcomp = True
        shared_base_frame_to_root_frame = DEFAULT_TRANSFORMS["FR3_DUOMOUNT_HEIGHT_OFFSET"]
        root_frame_to_world = rcs.common.Pose()
        alternative_combined_robot_mjcf: str | None = None
        world_frame_objects: dict[str, tuple[str, rcs.common.Pose]] | None = None
        root_frame_objects: dict[str, tuple[str, rcs.common.Pose]] | None = {
            "duo_mount": (OBJECT_PATHS["fr3_duo_mount"], DEFAULT_TRANSFORMS["FR3_DUOMOUNT_BASE"]),
        }
        robot_frame_objects: dict[str, dict[str, tuple[str, rcs.common.Pose]]] | None = {
            "left": {
                "left_d405_mount": (
                    OBJECT_PATHS["robotiq_d405_mount"],
                    DEFAULT_TRANSFORMS["FR3_ROBOTIQ_WRIST_D405_MOUNT"],
                )
            },
            "right": {
                "right_d405_mount": (
                    OBJECT_PATHS["robotiq_d405_mount"],
                    DEFAULT_TRANSFORMS["FR3_ROBOTIQ_WRIST_D405_MOUNT"],
                )
            },
        }
        add_camera_adds: dict[str, CameraAdderConfig] | None = {
            "head": CameraAdderConfig(
                xml_path=CAMERA_PATHS["zed_mini"],
                offset=rcs.common.Pose(
                    # if duo_mount is spawned at [0, 0, 0.342], these are the offsets
                    DEFAULT_TRANSFORMS["FR3_DUOMOUNT_ZEDMINI_CAMERA"]
                ),
            ),
            "left_wrist": CameraAdderConfig(
                xml_path=CAMERA_PATHS["d405"],
                offset=rcs.common.Pose(DEFAULT_TRANSFORMS["FR3_ROBOTIQ_WRIST_D405_CAMERA"]),  # 20deg offset from normal
                robot_name="left",
            ),
            "right_wrist": CameraAdderConfig(
                xml_path=CAMERA_PATHS["d405"],
                offset=rcs.common.Pose(DEFAULT_TRANSFORMS["FR3_ROBOTIQ_WRIST_D405_CAMERA"]),  # 20deg offset from normal
                robot_name="right",
            ),
        }
        gripper_offset = GRIPPER_MOUNT_OFFSETS[rcs.common.GripperType.Robotiq2F85]
        return SimEnvCreatorConfig(
            robot_cfgs=robot_cfgs,
            sim_cfg=sim_cfg,
            control_mode=control_mode,
            task_cfg=task_cfg,
            scene=scene,
            gripper_cfgs=gripper_cfgs,
            camera_cfgs=camera_cfgs,
            max_relative_movement=max_relative_movement,
            relative_to=relative_to,
            robot_to_shared_base_frame=robot_to_shared_base_frame,
            wrapper_cfg=wrapper_cfg,
            headless=headless,
            add_gravcomp=add_gravcomp,
            shared_base_frame_to_root_frame=shared_base_frame_to_root_frame,
            root_frame_to_world=root_frame_to_world,
            alternative_combined_robot_mjcf=alternative_combined_robot_mjcf,
            world_frame_objects=world_frame_objects,
            root_frame_objects=root_frame_objects,
            robot_frame_objects=robot_frame_objects,
            camera_adds=add_camera_adds,
            gripper_offsets={"left": gripper_offset, "right": gripper_offset},
        )


class EmptyWorldUR5e(EmptyWorldFR3):

    def config(self) -> SimEnvCreatorConfig:
        rt = RobotType.UR5e
        cfg = super().config()
        lead_robot_name = self.lead_robot_name(cfg)

        robot_cfg = cfg.robot_cfgs[lead_robot_name]
        robot_cfg.tcp_offset = GRIPPER_TCP_OFFSETS[rcs.common.GripperType.Robotiq2F85]
        robot_cfg.attachment_site = rcs.ROBOTS[rt].attachment_site
        robot_cfg.kinematic_model_path = rcs.ROBOTS[rt].mjcf_model_path
        robot_cfg.arm_collision_geoms = []
        robot_cfg.joints = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]
        robot_cfg.actuators = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]
        robot_cfg.dof = rcs.ROBOTS[rt].dof
        robot_cfg.joint_limits = rcs.ROBOTS[rt].joint_limits
        robot_cfg.q_home = rcs.ROBOTS[rt].q_home
        robot_cfg.base = "base"

        assert cfg.gripper_cfgs is not None
        gripper_cfg = cfg.gripper_cfgs[lead_robot_name]

        gripper_cfg.actuator = "fingers_actuator"
        gripper_cfg.joints = ["right_driver_joint", "left_driver_joint"]
        gripper_cfg.collision_geoms = []
        gripper_cfg.collision_geoms_fingers = []
        gripper_cfg.max_actuator_width = 0
        gripper_cfg.min_actuator_width = 255
        gripper_cfg.max_joint_width = 0.005
        gripper_cfg.min_joint_width = 1.0
        gripper_cfg.gripper_type = GripperType.Robotiq2F85

        cfg.camera_cfgs = None
        cfg.camera_adds = None
        cfg.gripper_offsets = None

        return cfg


class EmptyWorldXArm7(EmptyWorldFR3):

    def config(self) -> SimEnvCreatorConfig:
        rt = RobotType.XArm7
        cfg = super().config()
        lead_robot_name = self.lead_robot_name(cfg)

        robot_cfg = cfg.robot_cfgs[lead_robot_name]
        robot_cfg.robot_type = rt
        robot_cfg.tcp_offset = rcs.common.Pose()
        robot_cfg.attachment_site = rcs.ROBOTS[rt].attachment_site
        robot_cfg.kinematic_model_path = rcs.ROBOTS[rt].mjcf_model_path
        robot_cfg.arm_collision_geoms = []
        robot_cfg.joints = [
            "joint1",
            "joint2",
            "joint3",
            "joint4",
            "joint5",
            "joint6",
            "joint7",
        ]
        robot_cfg.actuators = [
            "act1",
            "act2",
            "act3",
            "act4",
            "act5",
            "act6",
            "act7",
        ]
        robot_cfg.dof = rcs.ROBOTS[rt].dof
        robot_cfg.joint_limits = rcs.ROBOTS[rt].joint_limits
        robot_cfg.q_home = rcs.ROBOTS[rt].q_home
        robot_cfg.base = "base"

        cfg.gripper_cfgs = None
        cfg.camera_cfgs = None
        cfg.camera_adds = None
        cfg.gripper_offsets = None

        return cfg


class EmptyWorldSO101(EmptyWorldFR3):
    # The gripper is part of the so101 mjcf, so its joint and actuator are prefixed with the robot.
    gripper_prefix_template = EmptyWorldFR3.robot_prefix_template

    def config(self) -> SimEnvCreatorConfig:
        rt = RobotType.SO101
        cfg = super().config()
        lead_robot_name = self.lead_robot_name(cfg)

        robot_cfg = cfg.robot_cfgs[lead_robot_name]
        robot_cfg.robot_type = rt
        robot_cfg.tcp_offset = rcs.common.Pose()
        robot_cfg.attachment_site = "gripper"
        robot_cfg.kinematic_model_path = rcs.ROBOTS[rt].mjcf_model_path
        robot_cfg.arm_collision_geoms = []
        robot_cfg.joints = ["1", "2", "3", "4", "5"]
        robot_cfg.actuators = ["1", "2", "3", "4", "5"]
        robot_cfg.dof = rcs.ROBOTS[rt].dof
        robot_cfg.joint_limits = rcs.ROBOTS[rt].joint_limits
        robot_cfg.q_home = rcs.ROBOTS[rt].q_home
        robot_cfg.base = "base"

        assert cfg.gripper_cfgs is not None
        gripper_cfg = cfg.gripper_cfgs[lead_robot_name]
        gripper_cfg.min_actuator_width = -0.17453292519943295
        gripper_cfg.max_actuator_width = 1.7453292519943295
        gripper_cfg.min_joint_width = -0.17453292519943295
        gripper_cfg.max_joint_width = 1.7453292519943295
        gripper_cfg.actuator = "6"
        gripper_cfg.joints = ["6"]
        gripper_cfg.collision_geoms = []
        gripper_cfg.collision_geoms_fingers = []
        gripper_cfg.gripper_type = GripperType.SO101

        cfg.camera_cfgs = None
        cfg.camera_adds = None
        cfg.gripper_offsets = None

        return cfg


class EmptyWorldYam(EmptyWorldFR3):
    # The gripper is part of the yam mjcf, so its joint and actuator are prefixed with the robot.
    gripper_prefix_template = EmptyWorldFR3.robot_prefix_template

    def config(self) -> SimEnvCreatorConfig:
        rt = RobotType.Yam
        cfg = super().config()
        lead_robot_name = self.lead_robot_name(cfg)

        robot_cfg = cfg.robot_cfgs[lead_robot_name]
        robot_cfg.robot_type = rt
        robot_cfg.tcp_offset = GRIPPER_TCP_OFFSETS[GripperType.Yam]
        robot_cfg.attachment_site = rcs.ROBOTS[rt].attachment_site
        robot_cfg.kinematic_model_path = rcs.ROBOTS[rt].mjcf_model_path
        robot_cfg.arm_collision_geoms = []
        robot_cfg.joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
        robot_cfg.actuators = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
        robot_cfg.dof = rcs.ROBOTS[rt].dof
        robot_cfg.joint_limits = rcs.ROBOTS[rt].joint_limits
        robot_cfg.q_home = rcs.ROBOTS[rt].q_home
        robot_cfg.base = "arm"

        assert cfg.gripper_cfgs is not None
        gripper_cfg = cfg.gripper_cfgs[lead_robot_name]
        gripper_cfg.gripper_type = GripperType.Yam
        gripper_cfg.actuator = "gripper"
        # right_finger is driven by an equality constraint, so only the actuated finger is listed
        gripper_cfg.joints = ["left_finger"]
        gripper_cfg.collision_geoms = []
        gripper_cfg.collision_geoms_fingers = []
        gripper_cfg.min_joint_width = 0.0
        gripper_cfg.max_joint_width = 0.0475
        gripper_cfg.min_actuator_width = 0.0
        gripper_cfg.max_actuator_width = 0.0475

        cfg.camera_cfgs = None
        cfg.camera_adds = None
        cfg.gripper_offsets = None

        return cfg


class EmptyWorldRizon4S(EmptyWorldFR3):
    """Flexiv Rizon 4s with the Flexiv Grav (GN-01) gripper mounted on the flange."""

    def config(self) -> SimEnvCreatorConfig:
        rt = RobotType.Rizon4S
        cfg = super().config()
        lead_robot_name = self.lead_robot_name(cfg)

        robot_cfg = cfg.robot_cfgs[lead_robot_name]
        robot_cfg.robot_type = rt
        robot_cfg.tcp_offset = GRIPPER_TCP_OFFSETS[GripperType.FlexivGrav]
        robot_cfg.attachment_site = rcs.ROBOTS[rt].attachment_site
        robot_cfg.kinematic_model_path = rcs.ROBOTS[rt].mjcf_model_path
        robot_cfg.arm_collision_geoms = []
        robot_cfg.joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]
        robot_cfg.actuators = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]
        robot_cfg.dof = rcs.ROBOTS[rt].dof
        robot_cfg.joint_limits = rcs.ROBOTS[rt].joint_limits
        robot_cfg.q_home = rcs.ROBOTS[rt].q_home
        robot_cfg.base = "base"

        assert cfg.gripper_cfgs is not None
        gripper_cfg = cfg.gripper_cfgs[lead_robot_name]
        gripper_cfg.gripper_type = GripperType.FlexivGrav
        # The actuator is commanded in finger opening width (0 m closed, 0.1 m open).
        gripper_cfg.actuator = "fingers_actuator"
        gripper_cfg.min_actuator_width = 0.0
        gripper_cfg.max_actuator_width = 0.1
        # Width is read back from the driving knuckle joints, whose angle maps linearly to the width.
        gripper_cfg.joints = ["left_outer_knuckle_joint", "right_outer_knuckle_joint"]
        gripper_cfg.min_joint_width = -0.155
        gripper_cfg.max_joint_width = 0.7854
        gripper_cfg.collision_geoms = ["left_pad1", "left_pad2", "right_pad1", "right_pad2"]
        gripper_cfg.collision_geoms_fingers = ["left_pad1", "left_pad2", "right_pad1", "right_pad2"]

        cfg.gripper_offsets = {lead_robot_name: GRIPPER_MOUNT_OFFSETS[GripperType.FlexivGrav]}
        # D405 wrist camera on a rail screwed to the accessory pocket of the wrist link, see assets/objects/rizon_d405_wrist_mount
        cfg.robot_frame_objects = {
            lead_robot_name: {
                "d405_mount": (
                    OBJECT_PATHS["rizon_d405_wrist_mount"],
                    DEFAULT_TRANSFORMS["RIZON_D405_WRIST_MOUNT"],
                )
            },
        }
        cfg.camera_cfgs = {
            "wrist": SimCameraConfig(
                identifier="wrist",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
        }
        cfg.camera_adds = {
            "wrist": CameraAdderConfig(
                xml_path=CAMERA_PATHS["d405"],
                offset=DEFAULT_TRANSFORMS["RIZON_D405_WRIST_CAMERA"],
                robot_name=lead_robot_name,
            ),
        }

        return cfg


class EmptyWorldYamDuo(SimEnvCreator):
    """Bimanual yam setup as used by MolmoAct2: two yams on a 2060 aluminium extrusion that is clamped to
    a table, a d405 on each wrist and a d435 head camera on an extendable desk mount behind the arms."""

    # The gripper is part of the yam mjcf, so its joint and actuator are prefixed with the robot.
    gripper_prefix_template = SimEnvCreator.robot_prefix_template

    def config(self) -> SimEnvCreatorConfig:
        yam = EmptyWorldYam()
        yam_cfg = yam.config()
        lead_robot_name = yam.lead_robot_name(yam_cfg)
        assert yam_cfg.gripper_cfgs is not None
        robot_cfg = yam_cfg.robot_cfgs[lead_robot_name]
        robot_cfg.q_home = rcs.HOME_POSITIONS["YAM_DUO"]
        gripper_cfg = yam_cfg.gripper_cfgs[lead_robot_name]

        robot_cfgs: dict[str, SimRobotConfig] = {"left": robot_cfg, "right": copy.deepcopy(robot_cfg)}
        gripper_cfgs: dict[str, SimGripperConfig] = {"left": gripper_cfg, "right": copy.deepcopy(gripper_cfg)}

        camera_cfgs: dict[str, SimCameraConfig] | None = {
            name: SimCameraConfig(
                identifier=name,
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            )
            for name in ("head", "left_wrist", "right_wrist")
        }
        robot_to_shared_base_frame: dict[str, rcs.common.Pose] | None = {
            "left": DEFAULT_TRANSFORMS["YAM_DUOMOUNT_LEFT_ROBOT"],
            "right": DEFAULT_TRANSFORMS["YAM_DUOMOUNT_RIGHT_ROBOT"],
        }
        root_frame_objects: dict[str, tuple[str, rcs.common.Pose]] | None = {
            "table": (OBJECT_PATHS["table"], DEFAULT_TRANSFORMS["YAM_DUOMOUNT_TABLE"]),
            "duo_mount": (OBJECT_PATHS["yam_duo_mount"], DEFAULT_TRANSFORMS["YAM_DUOMOUNT_BASE"]),
            "camera_desk_mount": (
                OBJECT_PATHS["camera_desk_mount"],
                DEFAULT_TRANSFORMS["YAM_DUOMOUNT_CAMERA_DESK_MOUNT"],
            ),
        }
        robot_frame_objects: dict[str, dict[str, tuple[str, rcs.common.Pose]]] | None = {
            robot_name: {
                f"{robot_name}_d405_mount": (
                    OBJECT_PATHS["yam_d405_wrist_mount"],
                    DEFAULT_TRANSFORMS["YAM_D405_WRIST_MOUNT"],
                )
            }
            for robot_name in robot_cfgs
        }
        camera_adds: dict[str, CameraAdderConfig] | None = {
            "head": CameraAdderConfig(
                xml_path=CAMERA_PATHS["d435i"],
                offset=rcs.common.Pose(DEFAULT_TRANSFORMS["YAM_DUOMOUNT_D435_CAMERA"]),
            ),
            "left_wrist": CameraAdderConfig(
                xml_path=CAMERA_PATHS["d405"],
                offset=rcs.common.Pose(DEFAULT_TRANSFORMS["YAM_D405_WRIST_CAMERA"]),
                robot_name="left",
            ),
            "right_wrist": CameraAdderConfig(
                xml_path=CAMERA_PATHS["d405"],
                offset=rcs.common.Pose(DEFAULT_TRANSFORMS["YAM_D405_WRIST_CAMERA"]),
                robot_name="right",
            ),
        }
        return SimEnvCreatorConfig(
            robot_cfgs=robot_cfgs,
            sim_cfg=yam_cfg.sim_cfg,
            control_mode=yam_cfg.control_mode,
            scene=SCENE_PATHS["empty_world"],
            gripper_cfgs=gripper_cfgs,
            camera_cfgs=camera_cfgs,
            robot_to_shared_base_frame=robot_to_shared_base_frame,
            wrapper_cfg=WrapperConfig(binary_gripper=False, home_on_reset=True),
            add_gravcomp=True,
            shared_base_frame_to_root_frame=DEFAULT_TRANSFORMS["YAM_DUOMOUNT_HEIGHT_OFFSET"],
            root_frame_objects=root_frame_objects,
            robot_frame_objects=robot_frame_objects,
            camera_adds=camera_adds,
        )


class EmptyWorldRizon4SDuo(SimEnvCreator):
    """Two Flexiv Rizon 4s with Grav grippers, 0.3 m apart in y and each tilted 45 degrees about x away from the other
    (right arm +45 degrees, left arm -45 degrees).

    The shared base frame sits between the two bases, actions and observations are expressed in it.
    """

    def config(self) -> SimEnvCreatorConfig:
        single = EmptyWorldRizon4S()
        single_cfg = single.config()
        base_robot_cfg = single_cfg.robot_cfgs[single.lead_robot_name(single_cfg)]
        assert single_cfg.gripper_cfgs is not None
        base_gripper_cfg = single_cfg.gripper_cfgs[single.lead_robot_name(single_cfg)]

        robot_cfgs: dict[str, SimRobotConfig] = {}
        gripper_cfgs: dict[str, SimGripperConfig] = {}
        for name in ("left", "right"):
            robot_cfg = copy.deepcopy(base_robot_cfg)
            robot_cfg.q_home = rcs.HOME_POSITIONS[f"RIZON4S_DUO_{name.upper()}"]
            robot_cfgs[name] = robot_cfg
            gripper_cfgs[name] = copy.deepcopy(base_gripper_cfg)

        grav_offset = GRIPPER_MOUNT_OFFSETS[GripperType.FlexivGrav]
        # D405 wrist camera on its mount on each arm, see EmptyWorldRizon4S
        robot_frame_objects = {
            name: {
                f"{name}_d405_mount": (
                    OBJECT_PATHS["rizon_d405_wrist_mount"],
                    DEFAULT_TRANSFORMS["RIZON_D405_WRIST_MOUNT"],
                )
            }
            for name in ("left", "right")
        }
        camera_cfgs = {
            f"{name}_wrist": SimCameraConfig(
                identifier=f"{name}_wrist",
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            )
            for name in ("left", "right")
        }
        camera_adds = {
            f"{name}_wrist": CameraAdderConfig(
                xml_path=CAMERA_PATHS["d405"],
                offset=DEFAULT_TRANSFORMS["RIZON_D405_WRIST_CAMERA"],
                robot_name=name,
            )
            for name in ("left", "right")
        }
        return SimEnvCreatorConfig(
            robot_cfgs=robot_cfgs,
            gripper_cfgs=gripper_cfgs,
            gripper_offsets={"left": grav_offset, "right": grav_offset},
            sim_cfg=SimConfig(async_control=False, realtime=True, frequency=1, max_convergence_steps=1000),
            control_mode=ControlMode.CARTESIAN_TQuat,
            scene=SCENE_PATHS["empty_world"],
            robot_frame_objects=robot_frame_objects,
            camera_cfgs=camera_cfgs,
            camera_adds=camera_adds,
            relative_to=RelativeTo.LAST_STEP,
            robot_to_shared_base_frame={
                "left": DEFAULT_TRANSFORMS["RIZON4S_DUO_LEFT_ROBOT"],
                "right": DEFAULT_TRANSFORMS["RIZON4S_DUO_RIGHT_ROBOT"],
            },
            shared_base_frame_to_root_frame=DEFAULT_TRANSFORMS["RIZON4S_DUO_HEIGHT_OFFSET"],
            wrapper_cfg=WrapperConfig(binary_gripper=False, home_on_reset=True),
            # the tilted arms sag under gravity with the mjcf's position gains, like the FR3 duo they are compensated
            add_gravcomp=True,
        )


class EmptyWorldElRobot(EmptyWorldFR3):
    # The gripper is part of the elrobot mjcf, so its joint and actuator are prefixed with the robot.
    gripper_prefix_template = EmptyWorldFR3.robot_prefix_template

    def config(self) -> SimEnvCreatorConfig:
        rt = RobotType.ElRobot
        cfg = super().config()
        lead_robot_name = self.lead_robot_name(cfg)

        robot_cfg = cfg.robot_cfgs[lead_robot_name]
        robot_cfg.robot_type = rt
        robot_cfg.tcp_offset = rcs.common.Pose()
        robot_cfg.attachment_site = rcs.ROBOTS[rt].attachment_site
        robot_cfg.kinematic_model_path = rcs.ROBOTS[rt].mjcf_model_path
        # the servo friction stalls the joints up to frictionloss / kp = 2.9 mrad (0.17 deg) short of the target
        robot_cfg.joint_rotational_tolerance = 0.2 * (np.pi / 180.0)
        robot_cfg.arm_collision_geoms = []
        robot_cfg.joints = [f"rev_motor_0{i}" for i in range(1, 8)]
        robot_cfg.actuators = [f"rev_motor_0{i}" for i in range(1, 8)]
        robot_cfg.dof = rcs.ROBOTS[rt].dof
        robot_cfg.joint_limits = rcs.ROBOTS[rt].joint_limits
        robot_cfg.q_home = rcs.ROBOTS[rt].q_home
        robot_cfg.base = "base_link"

        assert cfg.gripper_cfgs is not None
        gripper_cfg = cfg.gripper_cfgs[lead_robot_name]
        gripper_cfg.gripper_type = GripperType.ElRobot
        gripper_cfg.actuator = "rev_motor_08"
        # the jaws follow rev_motor_08 through equality constraints, so only the servo joint is listed
        gripper_cfg.joints = ["rev_motor_08"]
        gripper_cfg.collision_geoms = []
        gripper_cfg.collision_geoms_fingers = []
        gripper_cfg.min_joint_width = 0.0
        gripper_cfg.max_joint_width = 2.2028
        gripper_cfg.min_actuator_width = 0.0
        gripper_cfg.max_actuator_width = 2.2028

        # the wrist camera is part of the elrobot mjcf, so it is not added and its name only needs the robot prefix
        cfg.camera_cfgs = {
            "wrist": SimCameraConfig(
                identifier=self.robot_prefix_template.format(robot_name=lead_robot_name) + "wrist_camera",
                # a native 16:9 mode of the U20CAM wrist camera, like the other RCS sim cameras
                resolution_width=1280,
                resolution_height=720,
                frame_rate=30,
            ),
        }
        cfg.camera_adds = None
        cfg.gripper_offsets = None

        return cfg


gym.register(id="rcs/fr3", entry_point=EmptyWorldFR3())
gym.register(id="rcs/duo", entry_point=EmptyWorldFR3Duo())
gym.register(id="rcs/droid", entry_point=EmptyWorldDroid())
gym.register(id="rcs/ur5e", entry_point=EmptyWorldUR5e())
gym.register(id="rcs/xarm7", entry_point=EmptyWorldXArm7())
gym.register(id="rcs/so101", entry_point=EmptyWorldSO101())
gym.register(id="rcs/yam", entry_point=EmptyWorldYam())
gym.register(id="rcs/rizon4s", entry_point=EmptyWorldRizon4S())
gym.register(id="rcs/yam_duo", entry_point=EmptyWorldYamDuo())
gym.register(id="rcs/rizon4s_duo", entry_point=EmptyWorldRizon4SDuo())
gym.register(id="rcs/elrobot", entry_point=EmptyWorldElRobot())


if __name__ == "__main__":
    env = gym.make("rcs/yam")
    obs, info = env.reset()
    print(obs)
    # Duo
    for _ in range(100):
        for _ in range(10):
            # move 1cm in x direction (forward) and close gripper
            act = {
                "left": {"tquat": [0.01, 0, 0, 0, 0, 0, 1], "gripper": [0]},
                "right": {"tquat": [0.01, 0, 0, 0, 0, 0, 1], "gripper": [0]},
            }
            obs, reward, terminated, truncated, info = env.step(act)
            # print(obs)
            print(reward, terminated, truncated, info)
            time.sleep(1.0)
        for _ in range(10):
            # move 1cm in negative x direction (backward) and open gripper
            act = {
                "left": {"tquat": [-0.01, 0, 0, 0, 0, 0, 1], "gripper": [1]},
                "right": {"tquat": [-0.01, 0, 0, 0, 0, 0, 1], "gripper": [1]},
            }
            obs, reward, terminated, truncated, info = env.step(act)
            # print(obs)
            print(reward, terminated, truncated, info)
            time.sleep(1.0)
    # # Single arm
    # for _ in range(100):
    #     for _ in range(10):
    #         # move 1cm in x direction (forward) and close gripper
    #         act = {"robot": {"tquat": [0.01, 0, 0, 0, 0, 0, 1], "gripper": [0]}}
    #         obs, reward, terminated, truncated, info = env.step(act)
    #         print(obs)
    #         time.sleep(1.0)
    #     for _ in range(10):
    #         # move 1cm in negative x direction (backward) and open gripper
    #         act = {"robot": {"tquat": [-0.01, 0, 0, 0, 0, 0, 1], "gripper": [1]}}
    #         obs, reward, terminated, truncated, info = env.step(act)
    #         print(obs)
    #         time.sleep(1.0)
