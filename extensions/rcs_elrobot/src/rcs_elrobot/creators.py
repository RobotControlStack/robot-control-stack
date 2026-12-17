import dataclasses
import logging
from dataclasses import dataclass, field

import gymnasium as gym
from rcs._core.common import GripperConfig
from rcs.camera.hw import (
    HardwareCameraCreatorConfig,
    IdentityCalibrationStrategy,
    create_hardware_camera_set,
)
from rcs.envs.base import (
    CameraSetWrapper,
    ControlMode,
    CoverWrapper,
    GripperWrapper,
    HardwareEnv,
    MultiRobotWrapper,
    RelativeActionSpace,
    RelativeTo,
    RobotWrapper,
)
from rcs.envs.scenes import RCSEnvCreator, WrapperConfig
from rcs_elrobot.camera import WristCameraCalibration
from rcs_elrobot.hw import ElRobot, ElRobotConfig, ElRobotGripper

import rcs

logger = logging.getLogger(__name__)
logger.setLevel(logging.INFO)

# Name of the wrist camera in the observations.
WRIST = "wrist"


def _with_wrist_extrinsics(
    camera_cfgs: dict[str, HardwareCameraCreatorConfig] | None, robot: ElRobot
) -> dict[str, HardwareCameraCreatorConfig] | None:
    """Give a USB wrist camera extrinsics from the arm pose, unless a `calibration` is passed for it."""
    if camera_cfgs is None:
        return None
    result: dict[str, HardwareCameraCreatorConfig] = {}
    for key, cfg in camera_cfgs.items():
        strategies = dict(cfg.calibration or {})
        result[key] = cfg
        if cfg.camera_type_id == "usb" and WRIST in cfg.camera_cfgs and WRIST not in strategies:
            strategies[WRIST] = WristCameraCalibration(robot)
            # the camera set looks up a strategy for every camera once any is given
            for name in cfg.camera_cfgs:
                strategies.setdefault(name, IdentityCalibrationStrategy())
            result[key] = dataclasses.replace(cfg, calibration=strategies)
    return result


def _attach_camera_set(
    env: gym.Env, camera_cfgs: dict[str, HardwareCameraCreatorConfig] | None, include_depth: bool
) -> gym.Env:
    camera_set = create_hardware_camera_set(camera_cfgs)
    if camera_cfgs is None or camera_set is None:
        return env
    # The camera set opens the cameras in its polling thread, where an error, e.g. a camera that does not deliver
    # the requested mode, only ends in a timeout of `wait_for_frames`. Opening them here first raises it right away.
    for cfg, camera in zip(camera_cfgs.values(), camera_set.cameras, strict=True):
        if cfg.camera_type_id == "usb":
            camera.open()
            camera.close()
    camera_set.start()
    camera_set.wait_for_frames()
    # sets the extrinsics, `CameraSetWrapper.reset` then waits for fresh frames that carry them
    camera_set.calibrate()
    logger.info("CameraSet started")
    return CameraSetWrapper(env, camera_set, include_depth)


@dataclass(kw_only=True)
class ElRobotHardwareEnvCreatorConfig:
    robot_cfg: ElRobotConfig
    control_mode: ControlMode
    gripper_cfg: GripperConfig | None = None
    camera_cfgs: dict[str, HardwareCameraCreatorConfig] | None = None
    max_relative_movement: float | tuple[float, float] | None = None
    relative_to: RelativeTo = RelativeTo.LAST_STEP
    frequency: float | None = 30.0
    """Control frequency in Hz, rate limits env.step(). None disables rate limiting."""
    wrapper_cfg: WrapperConfig = field(default_factory=WrapperConfig)


class RCSElRobotConfigEnvCreator(RCSEnvCreator[ElRobotHardwareEnvCreatorConfig]):
    def create_env(self, cfg: ElRobotHardwareEnvCreatorConfig) -> gym.Env:
        ik = rcs.common.Pin(
            cfg.robot_cfg.kinematic_model_path,
            cfg.robot_cfg.attachment_site,
            urdf=cfg.robot_cfg.kinematic_model_path.endswith(".urdf"),
            joint_limits=cfg.robot_cfg.joint_limits,
        )
        robot = ElRobot(cfg.robot_cfg, ik)
        env: gym.Env = HardwareEnv(frequency=cfg.frequency)
        env = RobotWrapper(env, robot, cfg.control_mode, home_on_reset=cfg.wrapper_cfg.home_on_reset)

        if cfg.gripper_cfg is not None:
            # The gripper motor is on the arm's servo bus, so it shares the robot handle.
            gripper = ElRobotGripper(cfg.gripper_cfg, robot)
            env = GripperWrapper(env, gripper, binary=cfg.wrapper_cfg.binary_gripper)

        env = _attach_camera_set(env, _with_wrist_extrinsics(cfg.camera_cfgs, robot), cfg.wrapper_cfg.include_depth)

        if cfg.relative_to != RelativeTo.NONE:
            env = RelativeActionSpace(env, max_mov=cfg.max_relative_movement, relative_to=cfg.relative_to)
        return CoverWrapper(env)

    def config(self) -> ElRobotHardwareEnvCreatorConfig:
        msg = "Implement config() in a subclass or pass `cfg=` explicitly."
        raise NotImplementedError(msg)


@dataclass(kw_only=True)
class ElRobotMultiHardwareEnvCreatorConfig:
    robot_cfgs: dict[str, ElRobotConfig]
    control_mode: ControlMode
    gripper_cfgs: dict[str, GripperConfig | None] | None = None
    camera_cfgs: dict[str, HardwareCameraCreatorConfig] | None = None
    wrist_camera_arm: str | None = None
    """Name of the arm in `robot_cfgs` the wrist camera is mounted on, None means the first one."""
    max_relative_movement: float | tuple[float, float] | None = None
    relative_to: RelativeTo = RelativeTo.LAST_STEP
    robot_to_shared_base_frame: dict[str, rcs.common.Pose] | None = None
    frequency: float | None = 30.0
    """Control frequency in Hz, rate limits env.step(). None disables rate limiting."""
    wrapper_cfg: WrapperConfig = field(default_factory=WrapperConfig)


class RCSElRobotMultiConfigEnvCreator(RCSEnvCreator[ElRobotMultiHardwareEnvCreatorConfig]):
    def create_env(self, cfg: ElRobotMultiHardwareEnvCreatorConfig) -> gym.Env:
        envs: dict[str, gym.Env] = {}
        for robot_name, robot_cfg in cfg.robot_cfgs.items():
            envs[robot_name] = RCSElRobotConfigEnvCreator().create_env(
                ElRobotHardwareEnvCreatorConfig(
                    robot_cfg=robot_cfg,
                    control_mode=cfg.control_mode,
                    gripper_cfg=cfg.gripper_cfgs[robot_name] if cfg.gripper_cfgs is not None else None,
                    # The cameras are attached once around the combined env instead of per arm.
                    camera_cfgs=None,
                    max_relative_movement=cfg.max_relative_movement,
                    relative_to=cfg.relative_to,
                    frequency=cfg.frequency,
                    wrapper_cfg=cfg.wrapper_cfg,
                )
            )
        env: gym.Env = MultiRobotWrapper(envs, cfg.robot_to_shared_base_frame)
        # the wrist camera's extrinsics follow the joints of the arm it is mounted on
        wrist_arm = envs[cfg.wrist_camera_arm or next(iter(envs))].get_wrapper_attr("robot")
        env = _attach_camera_set(env, _with_wrist_extrinsics(cfg.camera_cfgs, wrist_arm), cfg.wrapper_cfg.include_depth)
        return CoverWrapper(env)

    def config(self) -> ElRobotMultiHardwareEnvCreatorConfig:
        msg = "Implement config() in a subclass or pass `cfg=` explicitly."
        raise NotImplementedError(msg)
