# ATTENTION: auto generated from C++ code, use `make stubgen` to update!
"""
common module
"""
from __future__ import annotations

import typing

import numpy
import pybind11_stubgen.typing_ext

__all__: list[str] = [
    "BaseCameraConfig",
    "CartesianController",
    "CartesianInterpolator",
    "CartesianSetpoint",
    "ControllerState",
    "EndEffectorConfig",
    "FR3JointController",
    "FR3JointControllerConfig",
    "FR3OSC",
    "FR3OSCConfig",
    "FrankaHandTCPOffset",
    "GraspType",
    "Gripper",
    "GripperConfig",
    "GripperState",
    "GripperType",
    "HARDWARE",
    "Hand",
    "HandConfig",
    "HandState",
    "HandType",
    "IdentityRotMatrix",
    "IdentityRotQuatVec",
    "IdentityTranslation",
    "JointController",
    "JointInterpolator",
    "JointPD",
    "JointPDConfig",
    "JointSetpoint",
    "Kinematics",
    "LATERAL_GRASP",
    "LinearCartesianInterpolator",
    "LinearJointInterpolator",
    "OSC",
    "OSCConfig",
    "POWER_GRASP",
    "PRECISION_GRASP",
    "Payload",
    "Pin",
    "PinocchioDynamics",
    "Pose",
    "RPY",
    "Robot",
    "RobotConfig",
    "RobotPlatform",
    "RobotState",
    "RobotType",
    "RotVec",
    "SIMULATION",
    "SafeCartesianController",
    "SafeJointController",
    "SafetyConfig",
    "SafetyStage",
    "TRIPOD_GRASP",
]
M = typing.TypeVar("M", bound=int)

class BaseCameraConfig:
    frame_rate: int
    identifier: str
    resolution_height: int
    resolution_width: int
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self, identifier: str, frame_rate: int, resolution_width: int, resolution_height: int) -> None: ...
    @typing.overload
    def __init__(self, other: BaseCameraConfig) -> None:
        """
        Copy of other.
        """

class CartesianController:
    def reset(self, state: ControllerState) -> None: ...
    def set_goal(self, pose_goal: Pose, duration: float | None = None) -> None: ...
    def step(self, state: ControllerState) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]: ...

class CartesianInterpolator:
    def reset(self, pose: Pose) -> None: ...
    def set_goal(self, pose_goal: Pose, duration: float | None = None) -> None: ...
    def step(self, dt: float) -> CartesianSetpoint: ...

class CartesianSetpoint:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    def __init__(self, other: CartesianSetpoint) -> None:
        """
        Copy of other.
        """

    @property
    def pose(self) -> Pose: ...
    @property
    def twist(self) -> numpy.ndarray[tuple[typing.Literal[6]], numpy.dtype[numpy.float64]]: ...

class ControllerState:
    coriolis: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    dq: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    dt: float
    gravity: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    jacobian: numpy.ndarray[tuple[typing.Literal[6], M], numpy.dtype[numpy.float64]]
    mass: numpy.ndarray[tuple[M, M], numpy.dtype[numpy.float64]]
    q: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    tcp_pose: Pose
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(self, other: ControllerState) -> None:
        """
        Copy of other.
        """

class EndEffectorConfig:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self, tcp_offset: Pose = ..., payload: Payload | None = None) -> None: ...
    @typing.overload
    def __init__(self, other: EndEffectorConfig) -> None:
        """
        Copy of other.
        """

    @property
    def payload(self) -> Payload | None:
        """
        Mass properties after the flange for torque control. None: sim uses the MJCF bodies, hardware what the robot reports (Desk). Set: sim compensates gravity with it, hardware warns if Desk differs.
        """

    @payload.setter
    def payload(self, arg0: Payload | None) -> None: ...
    @property
    def tcp_offset(self) -> Pose:
        """
        TCP relative to the flange (attachment site)
        """

    @tcp_offset.setter
    def tcp_offset(self, arg0: Pose) -> None: ...

class FR3JointControllerConfig:
    kd: numpy.ndarray[tuple[typing.Literal[7]], numpy.dtype[numpy.float64]]
    kp: numpy.ndarray[tuple[typing.Literal[7]], numpy.dtype[numpy.float64]]
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(self, other: FR3JointControllerConfig) -> None:
        """
        Copy of other.
        """

class FR3OSCConfig:
    kp_orientation: float
    kp_position: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]
    nullspace_q: numpy.ndarray[tuple[typing.Literal[7]], numpy.dtype[numpy.float64]]
    residual_mass: numpy.ndarray[tuple[typing.Literal[7]], numpy.dtype[numpy.float64]]
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(self, other: FR3OSCConfig) -> None:
        """
        Copy of other.
        """

class GraspType:
    """
    Members:

      POWER_GRASP

      PRECISION_GRASP

      LATERAL_GRASP

      TRIPOD_GRASP
    """

    LATERAL_GRASP: typing.ClassVar[GraspType]  # value = <GraspType.LATERAL_GRASP: 2>
    POWER_GRASP: typing.ClassVar[GraspType]  # value = <GraspType.POWER_GRASP: 0>
    PRECISION_GRASP: typing.ClassVar[GraspType]  # value = <GraspType.PRECISION_GRASP: 1>
    TRIPOD_GRASP: typing.ClassVar[GraspType]  # value = <GraspType.TRIPOD_GRASP: 3>
    __members__: typing.ClassVar[
        dict[str, GraspType]
    ]  # value = {'POWER_GRASP': <GraspType.POWER_GRASP: 0>, 'PRECISION_GRASP': <GraspType.PRECISION_GRASP: 1>, 'LATERAL_GRASP': <GraspType.LATERAL_GRASP: 2>, 'TRIPOD_GRASP': <GraspType.TRIPOD_GRASP: 3>}
    def __eq__(self, other: typing.Any) -> bool: ...
    def __getstate__(self) -> int: ...
    def __hash__(self) -> int: ...
    def __index__(self) -> int: ...
    def __init__(self, value: int) -> None: ...
    def __int__(self) -> int: ...
    def __ne__(self, other: typing.Any) -> bool: ...
    def __repr__(self) -> str: ...
    def __setstate__(self, state: int) -> None: ...
    def __str__(self) -> str: ...
    @property
    def name(self) -> str: ...
    @property
    def value(self) -> int: ...

class Gripper:
    def __init__(self) -> None: ...
    def close(self) -> None: ...
    def get_config(self) -> GripperConfig: ...
    def get_normalized_width(self) -> float: ...
    def get_state(self) -> GripperState: ...
    def grasp(self) -> None: ...
    def is_grasped(self) -> bool: ...
    def open(self) -> None: ...
    def reset(self) -> None: ...
    def set_normalized_width(self, width: float, force: float = 0) -> None: ...
    def shut(self) -> None: ...

class GripperConfig:
    gripper_type: GripperType
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self, gripper_type: GripperType = ...) -> None: ...
    @typing.overload
    def __init__(self, other: GripperConfig) -> None:
        """
        Copy of other.
        """

class GripperState:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(self, other: GripperState) -> None:
        """
        Copy of other.
        """

class GripperType:
    ElRobot: typing.ClassVar[GripperType]  # value = <GripperType: ElRobot>
    FlexivGrav: typing.ClassVar[GripperType]  # value = <GripperType: FlexivGrav>
    FrankaHand: typing.ClassVar[GripperType]  # value = <GripperType: FrankaHand>
    PandaHand: typing.ClassVar[GripperType]  # value = <GripperType: PandaHand>
    Robotiq2F85: typing.ClassVar[GripperType]  # value = <GripperType: Robotiq2F85>
    Robotiq2F85Digit: typing.ClassVar[GripperType]  # value = <GripperType: Robotiq2F85Digit>
    Robotiq2F85UR: typing.ClassVar[GripperType]  # value = <GripperType: Robotiq2F85UR>
    SO101: typing.ClassVar[GripperType]  # value = <GripperType: SO101>
    Yam: typing.ClassVar[GripperType]  # value = <GripperType: Yam>
    @staticmethod
    def get_all() -> list[GripperType]: ...
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    def __eq__(self, arg0: typing.Any) -> bool: ...
    def __hash__(self) -> int: ...
    @typing.overload
    def __init__(self, arg0: str) -> None: ...
    @typing.overload
    def __init__(self, other: GripperType) -> None:
        """
        Copy of other.
        """

    def __repr__(self) -> str: ...
    @property
    def id(self) -> str: ...

class Hand:
    def __init__(self) -> None: ...
    def close(self) -> None: ...
    def get_config(self) -> HandConfig: ...
    def get_normalized_joint_poses(self) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]: ...
    def get_state(self) -> HandState: ...
    def grasp(self) -> None: ...
    def is_grasped(self) -> bool: ...
    def open(self) -> None: ...
    def reset(self) -> None: ...
    def set_normalized_joint_poses(self, q: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]) -> None: ...
    def shut(self) -> None: ...

class HandConfig:
    hand_type: HandType
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self, hand_type: HandType = ...) -> None: ...
    @typing.overload
    def __init__(self, other: HandConfig) -> None:
        """
        Copy of other.
        """

class HandState:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(self, other: HandState) -> None:
        """
        Copy of other.
        """

class HandType:
    TilburgHand: typing.ClassVar[HandType]  # value = <HandType: TilburgHand>
    @staticmethod
    def get_all() -> list[HandType]: ...
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    def __eq__(self, arg0: typing.Any) -> bool: ...
    def __hash__(self) -> int: ...
    @typing.overload
    def __init__(self, arg0: str) -> None: ...
    @typing.overload
    def __init__(self, other: HandType) -> None:
        """
        Copy of other.
        """

    def __repr__(self) -> str: ...
    @property
    def id(self) -> str: ...

class JointController:
    def reset(self, state: ControllerState) -> None: ...
    def set_goal(
        self, q_goal: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]], duration: float | None = None
    ) -> None: ...
    def step(self, state: ControllerState) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]: ...

class JointInterpolator:
    def reset(self, q: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]) -> None: ...
    def set_goal(
        self, q_goal: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]], duration: float | None = None
    ) -> None: ...
    def step(self, dt: float) -> JointSetpoint: ...

class JointPDConfig:
    kd: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    kp: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    velocity_feedforward: bool
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(
        self,
        kp: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]],
        kd: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]],
        velocity_feedforward: bool = False,
    ) -> None: ...
    @typing.overload
    def __init__(self, other: JointPDConfig) -> None:
        """
        Copy of other.
        """

class JointSetpoint:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    def __init__(self, other: JointSetpoint) -> None:
        """
        Copy of other.
        """

    @property
    def dq(self) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]: ...
    @property
    def q(self) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]: ...

class Kinematics:
    def __init__(self) -> None: ...
    def forward(self, q0: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]], tcp_offset: Pose = ...) -> Pose: ...
    def inverse(
        self, pose: Pose, q0: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]], tcp_offset: Pose = ...
    ) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] | None: ...

class OSCConfig:
    kp_nullspace: float
    kp_orientation: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]
    kp_position: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]
    nullspace_q: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    residual_mass: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    velocity_feedforward: bool
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(self, other: OSCConfig) -> None:
        """
        Copy of other.
        """

class Payload:
    com: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]
    inertia: numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]]
    mass: float
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(
        self,
        mass: float,
        com: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]],
        inertia: numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]],
    ) -> None: ...
    @typing.overload
    def __init__(self, other: Payload) -> None:
        """
        Copy of other.
        """

class PinocchioDynamics:
    def __init__(self, model_path: str, urdf: bool, flange_frame: str, tcp_offset: Pose = ...) -> None:
        """
        Rigid-body dynamics of one arm, the same quantities as libfranka's franka::Model.

        Args:
            model_path: MJCF or URDF file containing only the arm, robot base at the model root.
                Joint armature in the file is ignored.
            urdf: Load ``model_path`` as URDF instead of MJCF.
            flange_frame: Frame the payload and the TCP are attached to, e.g. the attachment site.
            tcp_offset: TCP relative to the flange.
        """

    def compute(
        self,
        q: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]],
        dq: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]],
        dt: float = 0.0,
    ) -> ControllerState: ...
    def dof(self) -> int: ...
    def get_payload(self) -> Payload: ...
    def set_gravity(self, gravity: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]) -> None: ...
    def set_payload(self, payload: Payload) -> None: ...
    def set_tcp_offset(self, tcp_offset: Pose) -> None: ...

class Pose:
    def __getstate__(self) -> typing.Annotated[list[float], pybind11_stubgen.typing_ext.FixedSize(16)]: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(
        self, pose_matrix: numpy.ndarray[tuple[typing.Literal[4], typing.Literal[4]], numpy.dtype[numpy.float64]]
    ) -> None: ...
    @typing.overload
    def __init__(
        self,
        rotation: numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]],
        translation: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]],
    ) -> None: ...
    @typing.overload
    def __init__(
        self,
        quaternion: numpy.ndarray[tuple[typing.Literal[4]], numpy.dtype[numpy.float64]],
        translation: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]],
    ) -> None: ...
    @typing.overload
    def __init__(
        self, rpy: RPY, translation: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]
    ) -> None: ...
    @typing.overload
    def __init__(
        self,
        rpy_vector: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]],
        translation: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]],
    ) -> None: ...
    @typing.overload
    def __init__(self, translation: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]) -> None: ...
    @typing.overload
    def __init__(self, quaternion: numpy.ndarray[tuple[typing.Literal[4]], numpy.dtype[numpy.float64]]) -> None: ...
    @typing.overload
    def __init__(self, rpy: RPY) -> None: ...
    @typing.overload
    def __init__(
        self, rotation: numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]]
    ) -> None: ...
    @typing.overload
    def __init__(self, pose: Pose) -> None: ...
    def __mul__(self, arg0: Pose) -> Pose: ...
    def __setstate__(self, arg0: typing.Annotated[list[float], pybind11_stubgen.typing_ext.FixedSize(16)]) -> None: ...
    def __str__(self) -> str: ...
    def interpolate(self, dest_pose: Pose, progress: float) -> Pose: ...
    def inverse(self) -> Pose: ...
    def is_close(self, other: Pose, eps_r: float = 1e-08, eps_t: float = 1e-08) -> bool: ...
    def limit_rotation_angle(self, max_angle: float) -> Pose: ...
    def limit_translation_length(self, max_length: float) -> Pose: ...
    def pose_matrix(self) -> numpy.ndarray[tuple[typing.Literal[4], typing.Literal[4]], numpy.dtype[numpy.float64]]: ...
    def rotation_m(self) -> numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]]: ...
    def rotation_q(self) -> numpy.ndarray[tuple[typing.Literal[4]], numpy.dtype[numpy.float64]]: ...
    def rotation_q_wxyz(self) -> numpy.ndarray[tuple[typing.Literal[4]], numpy.dtype[numpy.float64]]: ...
    def rotation_rpy(self) -> RPY: ...
    def rotvec(self) -> numpy.ndarray[tuple[typing.Literal[6]], numpy.dtype[numpy.float64]]: ...
    def total_angle(self) -> float: ...
    def translation(self) -> numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]: ...
    def xyzrpy(self) -> numpy.ndarray[tuple[typing.Literal[6]], numpy.dtype[numpy.float64]]: ...

class RPY:
    pitch: float
    roll: float
    yaw: float
    def __add__(self, arg0: RPY) -> RPY: ...
    def __getstate__(self) -> tuple: ...
    @typing.overload
    def __init__(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> None: ...
    @typing.overload
    def __init__(self, rpy: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]) -> None: ...
    def __setstate__(self, arg0: tuple) -> None: ...
    def __str__(self) -> str: ...
    def as_quaternion_vector(self) -> numpy.ndarray[tuple[typing.Literal[4]], numpy.dtype[numpy.float64]]: ...
    def as_vector(self) -> numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]: ...
    def is_close(self, other: RPY, eps: float = 1e-08) -> bool: ...
    def rotation_matrix(
        self,
    ) -> numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]]: ...

class Robot:
    def __init__(self) -> None: ...
    def close(self) -> None: ...
    def get_base_pose_in_world_coordinates(self) -> Pose: ...
    def get_cartesian_flange_position(self) -> Pose: ...
    def get_cartesian_position(self) -> Pose: ...
    def get_config(self) -> RobotConfig: ...
    def get_ik(self) -> Kinematics | None: ...
    def get_joint_position(self) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]: ...
    def get_state(self) -> RobotState: ...
    def move_home(self) -> None: ...
    def reset(self) -> None: ...
    def set_cartesian_position(self, pose: Pose) -> None: ...
    def set_joint_position(self, q: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]) -> None: ...
    def to_pose_in_robot_coordinates(self, pose_in_world_coordinates: Pose) -> Pose: ...
    def to_pose_in_world_coordinates(self, pose_in_robot_coordinates: Pose) -> Pose: ...

class RobotConfig(typing.Generic[M]):
    attachment_site: str
    controller: JointPDConfig | OSCConfig | FR3JointControllerConfig | FR3OSCConfig | None
    dof: int
    end_effector: EndEffectorConfig
    joint_limits: numpy.ndarray[tuple[typing.Literal[2], M], numpy.dtype[numpy.float64]]
    kinematic_model_path: str
    q_home: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] | None
    robot_platform: RobotPlatform
    robot_type: RobotType
    safety: SafetyConfig | None
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(
        self,
        robot_type: RobotType = ...,
        dof: int = 0,
        joint_limits: numpy.ndarray[tuple[typing.Literal[2], M], numpy.dtype[numpy.float64]] = ...,
        robot_platform: RobotPlatform = ...,
        end_effector: EndEffectorConfig = ...,
        attachment_site: str = "",
        kinematic_model_path: str = "",
        q_home: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] | None = None,
    ) -> None: ...
    @typing.overload
    def __init__(self, other: RobotConfig) -> None:
        """
        Copy of other.
        """

class RobotPlatform:
    """
    Members:

      HARDWARE

      SIMULATION
    """

    HARDWARE: typing.ClassVar[RobotPlatform]  # value = <RobotPlatform.HARDWARE: 1>
    SIMULATION: typing.ClassVar[RobotPlatform]  # value = <RobotPlatform.SIMULATION: 0>
    __members__: typing.ClassVar[
        dict[str, RobotPlatform]
    ]  # value = {'HARDWARE': <RobotPlatform.HARDWARE: 1>, 'SIMULATION': <RobotPlatform.SIMULATION: 0>}
    def __eq__(self, other: typing.Any) -> bool: ...
    def __getstate__(self) -> int: ...
    def __hash__(self) -> int: ...
    def __index__(self) -> int: ...
    def __init__(self, value: int) -> None: ...
    def __int__(self) -> int: ...
    def __ne__(self, other: typing.Any) -> bool: ...
    def __repr__(self) -> str: ...
    def __setstate__(self, state: int) -> None: ...
    def __str__(self) -> str: ...
    @property
    def name(self) -> str: ...
    @property
    def value(self) -> int: ...

class RobotState:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self) -> None: ...
    @typing.overload
    def __init__(self, other: RobotState) -> None:
        """
        Copy of other.
        """

class RobotType:
    ElRobot: typing.ClassVar[RobotType]  # value = <RobotType: ElRobot>
    FR3: typing.ClassVar[RobotType]  # value = <RobotType: FR3>
    Panda: typing.ClassVar[RobotType]  # value = <RobotType: Panda>
    Rizon4S: typing.ClassVar[RobotType]  # value = <RobotType: Rizon4S>
    SO101: typing.ClassVar[RobotType]  # value = <RobotType: SO101>
    UR5e: typing.ClassVar[RobotType]  # value = <RobotType: UR5e>
    XArm7: typing.ClassVar[RobotType]  # value = <RobotType: XArm7>
    Yam: typing.ClassVar[RobotType]  # value = <RobotType: Yam>
    @staticmethod
    def get_all() -> list[RobotType]: ...
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    def __eq__(self, arg0: typing.Any) -> bool: ...
    def __hash__(self) -> int: ...
    @typing.overload
    def __init__(self, arg0: str) -> None: ...
    @typing.overload
    def __init__(self, other: RobotType) -> None:
        """
        Copy of other.
        """

    def __repr__(self) -> str: ...
    @property
    def id(self) -> str: ...

class RotVec:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self, vec: numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]) -> None: ...
    @typing.overload
    def __init__(self, other: RotVec) -> None:
        """
        Copy of other.
        """

    def __str__(self) -> str: ...
    def as_quaternion_vector(self) -> numpy.ndarray[tuple[typing.Literal[4]], numpy.dtype[numpy.float64]]: ...
    def as_vector(self) -> numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]: ...
    def is_close(self, other: RotVec, eps: float = 1e-08) -> bool: ...
    def rotation_matrix(
        self,
    ) -> numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]]: ...

class SafetyConfig:
    deceleration: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    limit_damping: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    max_torque_rate: float
    max_velocity: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    spring_range: float
    spring_torque: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    torque_limit: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    velocity_margin: float
    velocity_offset: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(
        self,
        torque_limit: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] = ...,
        max_torque_rate: float = ...,
        max_velocity: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] = ...,
        deceleration: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] = ...,
        velocity_offset: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] = ...,
        limit_damping: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] = ...,
        velocity_margin: float = 0.8,
        spring_torque: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] = ...,
        spring_range: float = 0.05,
    ) -> None: ...
    @typing.overload
    def __init__(self, other: SafetyConfig) -> None:
        """
        Copy of other.
        """

class SafetyStage:
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(
        self,
        config: SafetyConfig,
        joint_limits: numpy.ndarray[tuple[typing.Literal[2], M], numpy.dtype[numpy.float64]],
        timestep: float,
    ) -> None: ...
    @typing.overload
    def __init__(self, other: SafetyStage) -> None:
        """
        Copy of other.
        """

    def apply(
        self, tau: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]], state: ControllerState
    ) -> numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]]: ...
    def reset(self, state: ControllerState) -> None: ...

class FR3OSC(CartesianController):
    def __init__(self, config: FR3OSCConfig, interpolator: CartesianInterpolator) -> None: ...

class OSC(CartesianController):
    def __init__(self, config: OSCConfig, interpolator: CartesianInterpolator) -> None: ...

class SafeCartesianController(CartesianController):
    def __init__(
        self,
        controller: CartesianController,
        config: SafetyConfig,
        joint_limits: numpy.ndarray[tuple[typing.Literal[2], M], numpy.dtype[numpy.float64]],
        timestep: float,
    ) -> None: ...

class LinearCartesianInterpolator(CartesianInterpolator):
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self, duration: float) -> None: ...
    @typing.overload
    def __init__(self, other: LinearCartesianInterpolator) -> None:
        """
        Copy of other.
        """

class FR3JointController(JointController):
    def __init__(self, config: FR3JointControllerConfig, interpolator: JointInterpolator) -> None: ...

class JointPD(JointController):
    def __init__(
        self,
        kp: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]],
        kd: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]],
        interpolator: JointInterpolator,
        velocity_feedforward: bool = False,
    ) -> None: ...

class SafeJointController(JointController):
    def __init__(
        self,
        controller: JointController,
        config: SafetyConfig,
        joint_limits: numpy.ndarray[tuple[typing.Literal[2], M], numpy.dtype[numpy.float64]],
        timestep: float,
    ) -> None: ...

class LinearJointInterpolator(JointInterpolator):
    def __copy__(self) -> typing.Any: ...
    def __deepcopy__(self, arg0: dict) -> typing.Any: ...
    @typing.overload
    def __init__(self, duration: float) -> None: ...
    @typing.overload
    def __init__(self, other: LinearJointInterpolator) -> None:
        """
        Copy of other.
        """

class Pin(Kinematics):
    def __init__(
        self,
        path: str,
        frame_id: str = "fr3_link8",
        urdf: bool = False,
        nullspace_q: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] | None = None,
        nullspace_gain: numpy.ndarray[tuple[M], numpy.dtype[numpy.float64]] | None = None,
        enforce_limits: bool = True,
        base_frame: str | None = None,
        joint_limits: numpy.ndarray[tuple[typing.Literal[2], M], numpy.dtype[numpy.float64]] | None = None,
    ) -> None:
        """
        Numerical inverse kinematics (damped least squares) on a Pinocchio model.

        Joint vectors (``q0`` and the solution) hold only the joints of the kinematic chain from
        ``base_frame`` (or the model root) to ``frame_id``, in base to tip order. Other joints of the model,
        such as the fingers of a gripper that is part of the robot model or the joints that move
        ``base_frame``, are left out and kept at their neutral position.

        Args:
            path: MJCF or URDF file of the robot.
            frame_id: Frame whose pose forward and inverse refer to, usually the attachment site.
            urdf: Load ``path`` as URDF instead of MJCF.
            nullspace_q: Preferred posture of the joints, used as a secondary task in the null space of
                the pose task, one entry per chain joint. None disables the posture task. Must be given
                together with ``nullspace_gain``.
            nullspace_gain: Per joint gain of the posture task, one entry per chain joint. Entries must be
                non-negative and at least one positive; a joint with gain 0 has no posture target, but the
                null space projection can still move it. Gains above 1/dt are capped to 1/dt. If the
                posture task keeps the solver from reaching the pose, the solve is repeated without it.
            enforce_limits: Clamp every solver step to the joint limits.
            base_frame: Frame where the kinematic chain starts and in which poses are expressed. It may be
                moved by joints, which are not part of the chain and do not affect the poses. It must lie on
                the chain to ``frame_id`` with at least one joint between them. None uses the root body of
                the model, whose own pose Pinocchio ignores.
            joint_limits: Joint limits for the clamping as a 2 x n matrix, lower limits in the first row and
                upper limits in the second, usually the ``joint_limits`` of the robot config. They replace
                the limits of the chain joints and need one column per chain joint. None
                uses the joint ranges of the MJCF or URDF. Joints with an infinite limit or an empty range
                (lower >= upper) are treated as unlimited. Only used if ``enforce_limits`` is True.
        """

def FrankaHandTCPOffset() -> numpy.ndarray[tuple[typing.Literal[4], typing.Literal[4]], numpy.dtype[numpy.float64]]: ...
def IdentityRotMatrix() -> numpy.ndarray[tuple[typing.Literal[3], typing.Literal[3]], numpy.dtype[numpy.float64]]: ...
def IdentityRotQuatVec() -> numpy.ndarray[tuple[typing.Literal[4]], numpy.dtype[numpy.float64]]: ...
def IdentityTranslation() -> numpy.ndarray[tuple[typing.Literal[3]], numpy.dtype[numpy.float64]]: ...

HARDWARE: RobotPlatform  # value = <RobotPlatform.HARDWARE: 1>
LATERAL_GRASP: GraspType  # value = <GraspType.LATERAL_GRASP: 2>
POWER_GRASP: GraspType  # value = <GraspType.POWER_GRASP: 0>
PRECISION_GRASP: GraspType  # value = <GraspType.PRECISION_GRASP: 1>
SIMULATION: RobotPlatform  # value = <RobotPlatform.SIMULATION: 0>
TRIPOD_GRASP: GraspType  # value = <GraspType.TRIPOD_GRASP: 3>
