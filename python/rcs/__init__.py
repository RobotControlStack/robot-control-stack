"""Robot control stack python bindings."""

import contextlib
import io
import os
import shutil
import tempfile
import zipfile
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Any

import numpy as np
import requests
from rcs._core import __version__, common

from rcs import camera, envs, registry, sim

GITHUB_ASSET_ARCHIVE_URL = "https://github.com/RobotControlStack/robot-control-stack/archive/refs/tags/{tag}.zip"
# written into the assets directory after a complete download, holds the version the assets belong to
ASSETS_VERSION_FILE = ".version"


def download_assets(
    version: str,
    prefix: Path,
    github_asset_archive_url: str,
    assets_dirname: str = "assets",
) -> None:
    tag = f"v{version.split('+', maxsplit=1)[0]}"
    response = requests.get(github_asset_archive_url.format(tag=tag), timeout=60)
    response.raise_for_status()

    prefix.mkdir(parents=True, exist_ok=True)
    # extract next to the final location and move it into place at the end, so that other processes
    # never see a partially written assets directory
    staging = Path(tempfile.mkdtemp(prefix=f".{assets_dirname}-", dir=prefix))
    try:
        found_assets = False
        with zipfile.ZipFile(io.BytesIO(response.content)) as archive:
            for member in archive.infolist():
                parts = PurePosixPath(member.filename).parts
                if len(parts) < 2 or parts[1] != assets_dirname:
                    continue

                found_assets = True
                target = staging.joinpath(*parts[1:])
                if member.is_dir():
                    target.mkdir(parents=True, exist_ok=True)
                else:
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_bytes(archive.read(member))

        if not found_assets:
            msg = f"Could not find {assets_dirname} in the downloaded GitHub archive."
            raise FileNotFoundError(msg)

        new_assets_dir = staging / assets_dirname
        (new_assets_dir / ASSETS_VERSION_FILE).write_text(version)
        assets_dir = prefix / assets_dirname
        with contextlib.suppress(FileNotFoundError):
            os.replace(assets_dir, staging / "outdated")
        try:
            os.replace(new_assets_dir, assets_dir)
        except OSError:
            # another process installed the assets in the meantime
            if not _has_assets_version(assets_dir, version):
                raise
    finally:
        shutil.rmtree(staging, ignore_errors=True)


def _has_assets_version(assets_dir: Path, version: str) -> bool:
    version_file = assets_dir / ASSETS_VERSION_FILE
    return version_file.is_file() and version_file.read_text() == version


def get_prefix(
    env_prefix: str | None,
    editable_prefix: Path,
    default_prefix: Path,
    version: str,
    github_asset_archive_url: str,
    assets_dirname: str = "assets",
    download_fn: Callable[[str, Path, str, str], None] = download_assets,
) -> str:
    def has_required_assets(prefix: Path) -> bool:
        assets_dir = prefix / assets_dirname
        if not assets_dir.is_dir():
            return False
        if (assets_dir / ASSETS_VERSION_FILE).is_file():
            return _has_assets_version(assets_dir, version)
        # assets without a version file at a user provided prefix (e.g. a source checkout) are used as they are,
        # in the default prefix they are from an older or interrupted download
        return bool(env_prefix)

    if env_prefix:
        prefix = Path(env_prefix).expanduser().resolve()
    else:
        editable_prefix = editable_prefix.resolve()
        if (editable_prefix / assets_dirname).is_dir():
            return str(editable_prefix)
        prefix = default_prefix.resolve()

    if not has_required_assets(prefix):
        prefix.mkdir(parents=True, exist_ok=True)
        print(f"Assets for version {version} not found at {prefix / assets_dirname}, downloading them now.")
        download_fn(version, prefix, github_asset_archive_url, assets_dirname)

    return str(prefix)


RCS_PREFIX = get_prefix(
    os.environ.get("RCS_PREFIX"),
    Path(__file__).resolve().parents[2],
    Path.home() / ".rcs",
    __version__,
    GITHUB_ASSET_ARCHIVE_URL,
)


@dataclass(kw_only=True)
class RobotMetaConfig:

    robot_type: common.RobotType
    """Type of the robot. Checkout all registered types by RobotType.get_all()"""
    mjcf_model_path: str
    """Path to the Mujoco XML file that describes the kinematics."""
    dof: int
    "Number of degree of freedom of the robot arm"
    q_home: np.ndarray
    """joint angles in radiant of the robots task independent default home pose, shape: (N,)"""
    joint_limits: np.ndarray
    """hard joint limits of this robot, shape (2, N)"""
    attachment_site: str = "attachment_site"
    """mjcf site to use for IK"""
    torque_limit: np.ndarray | None = None
    """joint torque limits in Nm for the safety stage of torque controllers, shape (N,), None: no safety stage"""
    max_torque_rate: float = float("inf")
    """joint torque rate limit in Nm/s for the safety stage"""
    max_joint_velocity: np.ndarray | None = None
    """joint-limit guard of the safety stage (see common.SafetyConfig): allowed velocity towards a limit at distance
    d is min(max_joint_velocity, sqrt(2 joint_deceleration d) - joint_velocity_offset), shape (N,)"""
    joint_deceleration: np.ndarray | None = None
    joint_velocity_offset: np.ndarray | None = None
    limit_damping: np.ndarray | None = None
    """Nm s/rad on the velocity towards a limit above 80% of the allowed one, None: no damper"""
    limit_spring_torque: np.ndarray | None = None
    """Nm of the soft end stop at the zero-velocity point in front of each limit, None: no spring"""

    def apply(self, cfg: common.RobotConfig) -> common.RobotConfig:
        """Sets the robot specific fields of cfg (type, model, IK site, dof, joint limits, home pose, safety).

        The C++ configs leave them empty, so that the values live only here. Returns cfg.
        """
        cfg.robot_type = self.robot_type
        cfg.kinematic_model_path = self.mjcf_model_path
        cfg.attachment_site = self.attachment_site
        cfg.dof = self.dof
        cfg.joint_limits = self.joint_limits.copy()
        cfg.q_home = self.q_home.copy()

        def array(value: np.ndarray | None) -> np.ndarray:
            return np.empty(0) if value is None else np.asarray(value, dtype=np.float64).copy()

        cfg.safety = (
            common.SafetyConfig(
                torque_limit=array(self.torque_limit),
                max_torque_rate=self.max_torque_rate,
                max_velocity=array(self.max_joint_velocity),
                deceleration=array(self.joint_deceleration),
                velocity_offset=array(self.joint_velocity_offset),
                limit_damping=array(self.limit_damping),
                spring_torque=array(self.limit_spring_torque),
            )
            if self.torque_limit is not None
            else None
        )
        return cfg


ROBOTS: dict[common.RobotType, RobotMetaConfig] = {
    common.RobotType.FR3: RobotMetaConfig(
        robot_type=common.RobotType.FR3,
        mjcf_model_path="assets/robots/fr3/fr3.xml",
        dof=7,
        q_home=np.array([0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, 0.0]),
        joint_limits=np.array(
            [
                [-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508],
                [2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508],
            ]
        ),
        # Franka robot specification; the rate limit is franka::limitRate (kMaxTorqueRate - kLimitEps)
        torque_limit=np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0]),
        max_torque_rate=1000.0 - 1e-3,
        # position based velocity limits from the URDF the FR3s report (velocity, deceleration_limit and
        # velocity_offset of position_based_velocity_limits), as libfranka's getUpperJointVelocityLimits
        max_joint_velocity=np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26]),
        joint_deceleration=np.array([6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0]),
        joint_velocity_offset=np.array([0.652, 0.25, 0.2005, 0.3542, 0.5738, 0.4885, 0.4592]),
        # enough to brake a fast approach of the arm before the limit in sim, see test_safety_stage.py
        limit_damping=np.array([100.0, 100.0, 100.0, 100.0, 20.0, 20.0, 20.0]),
        limit_spring_torque=np.array([10.0, 10.0, 10.0, 10.0, 3.0, 3.0, 3.0]),
    ),
    common.RobotType.Panda: RobotMetaConfig(
        robot_type=common.RobotType.Panda,
        mjcf_model_path="assets/robots/panda/panda.xml",
        dof=7,
        q_home=np.array([0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, 0.0]),
        joint_limits=np.array(
            [
                [
                    -166.0 / 180.0 * np.pi,
                    -101.0 / 180.0 * np.pi,
                    -166.0 / 180.0 * np.pi,
                    -176.0 / 180.0 * np.pi,
                    -166.0 / 180.0 * np.pi,
                    -1.0 / 180.0 * np.pi,
                    -166.0 / 180.0 * np.pi,
                ],
                [
                    166.0 / 180.0 * np.pi,
                    101.0 / 180.0 * np.pi,
                    166.0 / 180.0 * np.pi,
                    -4.0 / 180.0 * np.pi,
                    166.0 / 180.0 * np.pi,
                    215.0 / 180.0 * np.pi,
                    166.0 / 180.0 * np.pi,
                ],
            ]
        ),
        # Franka robot specification; the rate limit is franka::limitRate (kMaxTorqueRate - kLimitEps)
        torque_limit=np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0]),
        max_torque_rate=1000.0 - 1e-3,
        # no position based velocity limits: the plain sqrt(2 a d) with the specified velocity and acceleration
        max_joint_velocity=np.array([2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61]),
        joint_deceleration=np.array([15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0]),
        # enough to brake a fast approach of the arm before the limit in sim, see test_safety_stage.py
        limit_damping=np.array([100.0, 100.0, 100.0, 100.0, 20.0, 20.0, 20.0]),
        limit_spring_torque=np.array([10.0, 10.0, 10.0, 10.0, 3.0, 3.0, 3.0]),
    ),
    common.RobotType.XArm7: RobotMetaConfig(
        robot_type=common.RobotType.XArm7,
        mjcf_model_path="assets/robots/xarm7/xarm7.xml",
        dof=7,
        q_home=np.array([0, -45.0 / 180.0 * np.pi, 0, 15.0 / 180.0 * np.pi, 0, -25.0 / 180.0 * np.pi, 0]),
        joint_limits=np.array(
            [
                [-2 * np.pi, -2.059488, -2 * np.pi, -0.191986, -2 * np.pi, -1.692969, -2 * np.pi],
                [2 * np.pi, 2.094395, 2 * np.pi, 3.92699, 2 * np.pi, np.pi, 2 * np.pi],
            ]
        ),
    ),
    common.RobotType.UR5e: RobotMetaConfig(
        robot_type=common.RobotType.UR5e,
        mjcf_model_path="assets/robots/ur5e/ur5e.xml",
        dof=6,
        q_home=np.array([0.0, -2.02711196, 1.64630026, -1.18999615, -1.57079762, 0.0]),
        joint_limits=np.array(
            [
                [-2 * np.pi, -2 * np.pi, -1 * np.pi, -2 * np.pi, -2 * np.pi, -2 * np.pi],
                [2 * np.pi, 2 * np.pi, 1 * np.pi, 2 * np.pi, 2 * np.pi, 2 * np.pi],
            ]
        ),
    ),
    common.RobotType.SO101: RobotMetaConfig(
        robot_type=common.RobotType.SO101,
        mjcf_model_path="assets/robots/so101/so101.xml",
        dof=5,
        q_home=np.array([-0.01914898, -1.90521916, 1.56476701, 1.04783839, -1.40323926]),
        joint_limits=np.array(
            [
                [
                    -1.9198621771937616,
                    -1.9198621771937634,
                    -1.7453292519943295,
                    -1.6580627969561903,
                    -2.7925268969992407,
                ],
                [1.9198621771937616, 1.9198621771937634, 1.5707963267948966, 1.6580627969561903, 2.7925268969992407],
            ]
        ),
        attachment_site="gripper",
    ),
    common.RobotType.Yam: RobotMetaConfig(
        robot_type=common.RobotType.Yam,
        mjcf_model_path="assets/robots/yam/yam.xml",
        dof=6,
        q_home=np.array([0.0, 1.047, 1.047, 0.0, 0.0, 0.0]),
        joint_limits=np.array(
            [
                [-2.61799, 0.0, 0.0, -1.69297, -1.5708, -2.0944],
                [3.14159, 3.66519, 3.14159, 1.5708, 1.5708, 2.0944],
            ]
        ),
        attachment_site="tcp_site",
    ),
    common.RobotType.Rizon4S: RobotMetaConfig(
        robot_type=common.RobotType.Rizon4S,
        mjcf_model_path="assets/robots/rizon4s/rizon4s.xml",
        dof=7,
        # flange pointing straight down (joint2 - joint4 + joint6 = -pi/2), about 0.56 m in front of
        # and 0.46 m above the base
        q_home=np.array([0.0, -0.2, 0.0, 1.8, 0.0, 2.0 - np.pi / 2, 0.0]),
        joint_limits=np.array(
            [
                [-2.8798, -2.3562, -3.0543, -1.9548, -3.0543, -1.4835, -3.0543],
                [2.8798, 2.3562, 3.0543, 2.7751, 3.0543, 4.6251, 3.0543],
            ]
        ),
    ),
    common.RobotType.ElRobot: RobotMetaConfig(
        robot_type=common.RobotType.ElRobot,
        mjcf_model_path="assets/robots/elrobot/elrobot.xml",
        dof=7,
        # joint 6 is bent because the wrist rolls (joints 5 and 7) are collinear at q6 = 0
        q_home=np.array([0.0, -0.2, -0.05, -0.2, 0.0, 0.95, 0.0]),
        joint_limits=np.array(
            [
                [-1.5509, -1.6122, -1.761, -1.7533, -2.62, -1.3775, -3.2014],
                [1.5509, 1.6122, 1.761, 1.7533, 3.252, 1.7641, 2.7336],
            ]
        ),
    ),
}


GRIPPER_PATHS: dict[common.GripperType, str] = {
    common.GripperType.FrankaHand: "assets/grippers/franka_hand/franka_hand.xml",
    common.GripperType.PandaHand: "assets/grippers/franka_hand/franka_hand.xml",
    common.GripperType.Robotiq2F85: "assets/grippers/robotiq_2f85/robotiq_2f85.xml",
    common.GripperType.FlexivGrav: "assets/grippers/flexiv_grav/flexiv_grav.xml",
}

GRIPPER_TCP_OFFSETS: dict[common.GripperType, common.Pose] = {
    common.GripperType.FrankaHand: common.Pose(pose_matrix=common.FrankaHandTCPOffset()),
    common.GripperType.PandaHand: common.Pose(pose_matrix=common.FrankaHandTCPOffset()),
    common.GripperType.Robotiq2F85: common.Pose(translation=np.array([0, 0.0, 0.1493])),
    # The yam gripper is part of the robot mjcf, hence it needs no entry in GRIPPER_PATHS
    # and no mount offset, only the offset from the flange to the point between the fingers.
    common.GripperType.Yam: common.Pose(translation=np.array([0.0, 0.0, 0.1347])),
    # The "grav_tcp" frame of Flexiv's URDF, which Flexiv's own software uses as TCP. It sits roughly at the
    # pad center of the fully open gripper; the closed finger tips ("closed_fingers_tcp") are at 0.2 m.
    common.GripperType.FlexivGrav: common.Pose(translation=np.array([0.0, 0.0, 0.15])),
}

GRIPPER_MOUNT_OFFSETS: dict[common.GripperType, common.Pose] = {
    common.GripperType.FrankaHand: common.Pose(
        rotation=common.FrankaHandTCPOffset()[:3, :3], translation=np.array([0.0, 0.0, 0.0])
    ),
    common.GripperType.PandaHand: common.Pose(
        rotation=common.FrankaHandTCPOffset()[:3, :3], translation=np.array([0.0, 0.0, 0.0])
    ),
    common.GripperType.Robotiq2F85: common.Pose(
        translation=np.array([0.0, 0.0, 0.0]), quaternion=np.array([0.0, 0.0, 0.7071068, 0.7071068])
    ),
    common.GripperType.FlexivGrav: common.Pose(
        translation=np.array([0.0, 0.0, 0.0]), quaternion=np.array([0.0, 0.0, 1.0, 0.0])
    ),
}

SCENE_PATHS: dict[str, str] = {"empty_world": "assets/scenes/empty_world/scene.xml"}

OBJECT_PATHS: dict[str, str] = {
    "fr3_duo_mount": "assets/objects/fr3_duo_mount/fr3_duo_mount.xml",
    "fr3_single_mount": "assets/objects/fr3_single_mount/fr3_single_mount.xml",
    "robotiq_d405_mount": "assets/objects/robotiq_d405_mount/robotiq_d405_mount.xml",
    "droid_wrist_mount": "assets/objects/droid_wrist_mount/droid_wrist_mount.xml",
    "yam_duo_mount": "assets/objects/yam_duo_mount/yam_duo_mount.xml",
    "yam_d405_wrist_mount": "assets/objects/yam_d405_wrist_mount/yam_d405_wrist_mount.xml",
    "camera_desk_mount": "assets/objects/camera_desk_mount/camera_desk_mount.xml",
    "table": "assets/objects/table/table.xml",
    "rizon_d405_wrist_mount": "assets/objects/rizon_d405_wrist_mount/rizon_d405_wrist_mount.xml",
    "green_cuboid": "assets/objects/green_cuboid/green_cuboid.xml",
    "green_cube": "assets/objects/green_cube/green_cube.xml",
    "red_cube": "assets/objects/red_cube/red_cube.xml",
}

CAMERA_PATHS: dict[str, str] = {
    "d405": "assets/cameras/d405/d405.xml",
    "d435i": "assets/cameras/d435i/d435i.xml",
    "zed_mini": "assets/cameras/zed_mini/zed_mini.xml",
    "zed2i": "assets/cameras/zed2i/zed2i.xml",
}

# we add our task classes here
TASKS: dict[str, Any] = {}

DEFAULT_TRANSFORMS = {
    "FR3_ROBOTIQ_WRIST_D405_MOUNT": common.Pose(
        translation=np.array([0.0, 0.0, 0.0]), quaternion=np.array([0.0, 0.0, 0.7071068, 0.7071068])
    ),
    "FR3_ROBOTIQ_WRIST_D405_CAMERA": common.Pose(
        translation=np.array([0.060, 0.0, 0.0665]), rpy_vector=np.array([-np.pi / 2, -np.pi * 11 / 18, 0])
    ),
    "FR3_DUOMOUNT_HEIGHT_OFFSET": common.Pose(
        translation=np.array([0.0, 0.0, 0.342]), quaternion=np.array([0.0, 0.0, 0.0, 1.0])
    ),
    "FR3_DUOMOUNT_BASE": common.Pose(translation=np.array([0.0, 0.0, 0.0]), quaternion=np.array([0.0, 0.0, 0.0, 1.0])),
    "FR3_DUOMOUNT_LEFT_ROBOT": common.Pose(
        translation=np.array([0.0, 0.05018, 0.0]), quaternion=np.array([-0.436978, 0.0225312, -0.243326, 0.865641])
    ),
    "FR3_DUOMOUNT_RIGHT_ROBOT": common.Pose(
        translation=np.array([0.0, -0.05018, 0.0]), quaternion=np.array([0.436978, 0.0225312, 0.243326, 0.865641])
    ),
    # Rizon 4s duo: bases 0.3 m apart in y, each tilted 45 degrees about x away from the other arm (the right arm
    # by +45 degrees, the left one by -45 degrees, like the FR3 duo), and the shared frame lifted above the floor so
    # that the tilted bases clear the ground plane.
    "RIZON4S_DUO_LEFT_ROBOT": common.Pose(
        translation=np.array([0.0, 0.15, 0.0]), rpy_vector=np.array([np.deg2rad(-45), 0.0, 0.0])
    ),
    "RIZON4S_DUO_RIGHT_ROBOT": common.Pose(
        translation=np.array([0.0, -0.15, 0.0]), rpy_vector=np.array([np.deg2rad(45), 0.0, 0.0])
    ),
    "RIZON4S_DUO_HEIGHT_OFFSET": common.Pose(translation=np.array([0.0, 0.0, 0.3])),
    "FR3_DUOMOUNT_ZEDMINI_CAMERA": common.Pose(
        translation=np.array([0.0113, -0.0245, 0.695]),
        rpy_vector=np.array([0.0, np.pi * 41 / 180, 0.0]),
    ),
    # yam duo: two yams on a 2060 extrusion clamped to the back edge of a table (MolmoAct2 reference setup),
    # the root frame is the floor below the extrusion centre, the shared base frame is the extrusion's top face
    "YAM_DUOMOUNT_HEIGHT_OFFSET": common.Pose(translation=np.array([0.0, 0.0, 0.77])),
    "YAM_DUOMOUNT_BASE": common.Pose(translation=np.array([0.0, 0.0, 0.75])),
    "YAM_DUOMOUNT_TABLE": common.Pose(translation=np.array([-0.095, 0.0, 0.0])),
    "YAM_DUOMOUNT_LEFT_ROBOT": common.Pose(translation=np.array([0.0, 0.22, 0.0])),
    "YAM_DUOMOUNT_RIGHT_ROBOT": common.Pose(translation=np.array([0.0, -0.22, 0.0])),
    "YAM_DUOMOUNT_CAMERA_DESK_MOUNT": common.Pose(translation=np.array([-0.07, 0.0, 0.75])),
    # d435i on the ball head of the desk mount, looking forward and pitched 64deg down,
    # chosen to match the framing of the top camera in the MolmoAct2 bimanual yam datasets
    "YAM_DUOMOUNT_D435_CAMERA": common.Pose(translation=np.array([-0.06, 0.0, 1.6]))
    * common.Pose(rpy_vector=np.array([0.0, np.deg2rad(64), 0.0]), translation=np.array([0.0, 0.0, 0.0]))
    * common.Pose(rpy_vector=np.array([np.pi / 2, 0.0, np.pi / 2]), translation=np.array([0.0, 0.0, 0.0])),
    # wrist d405 on i2rt's bracket for the linear_4310 gripper, extrinsics from i2rt's yam station model,
    # both in the yam's tcp_site frame, the bracket pose is the d405's optical frame
    "YAM_D405_WRIST_MOUNT": common.Pose(
        translation=np.array([-0.07043, 0.0, 0.07701]), rpy_vector=np.deg2rad([-25.0, 0.0, -90.0])
    ),
    "YAM_D405_WRIST_CAMERA": common.Pose(
        translation=np.array([-0.07043, -0.009, 0.07701]), rpy_vector=np.deg2rad([90.0, -65.0, 0.0])
    ),
    # Rizon 4s D405 wrist camera (assets/objects/rizon_d405_wrist_mount): a rail screwed to the accessory pocket on
    # the front of the wrist link carries the camera on the -x side of the gripper (facing away from the robot in the
    # home pose), optical axis tilted 20 deg towards the fingers, image up pointing away from the gripper so that the
    # fingers show at the bottom of the image, stereo baseline (and USB port) along flange y. Both poses are in the
    # flange (attachment-site) frame; gripper and TCP are unaffected.
    "RIZON_D405_WRIST_MOUNT": common.Pose(),
    "RIZON_D405_WRIST_CAMERA": common.Pose(
        translation=np.array([-0.065, 0.0, 0.052]), rpy_vector=np.array([np.pi / 2, -np.pi * 70 / 180, 0.0])
    ),
}

HOME_POSITIONS = {
    # calculated from
    # "left": {"xyzrpy": [0.61, 0.21, 0.40, -np.pi, np.deg2rad(-20), 0], "gripper": [0]},
    # "right": {"xyzrpy": [0.61, -0.21, 0.40, -np.pi, np.deg2rad(-20), 0], "gripper": [0]},
    "FR3_DUO_LEFT": np.array([0.48797692, -0.57224476, -0.58536988, -2.57958827, 0.86400183, 2.0530809, -0.85965005]),
    "FR3_DUO_RIGHT": np.array([-0.48797676, -0.57224472, 0.58536959, -2.57958788, -0.86400148, 2.05308196, 0.85965057]),
    "FR3_DROID": np.array([0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, 0.0]),
    # folded rest pose, grasp point 0.25m in front of and 0.15m above the yam base, gripper pitched 20deg down
    "YAM_DUO": np.array([0.0, 0.3349, 0.2267, -0.2408, 0.0, 0.0]),
    # IK solutions for the Rizon 4s duo with the TCP at [0.40, +-0.20, 0.10] in the shared base frame, pointing down
    "RIZON4S_DUO_LEFT": np.array([-0.355, -0.444, 0.072, 2.063, 0.834, 0.485, -0.862]),
    "RIZON4S_DUO_RIGHT": np.array([0.476, -0.44, 0.168, 2.35, -0.785, 0.498, 1.29]),
}

# Append RCS package prefix to all asset paths
for path_dict in (SCENE_PATHS, OBJECT_PATHS, CAMERA_PATHS):
    for name, path in path_dict.items():
        abs_path = os.path.join(RCS_PREFIX, path)
        if not os.path.isfile(abs_path):
            error_msg = f"Asset {name} not found at path: {abs_path}. Please make sure to download the assets."
            raise FileNotFoundError(error_msg)
        else:
            path_dict[name] = abs_path
for gripper_type, path in GRIPPER_PATHS.items():
    abs_path = os.path.join(RCS_PREFIX, path)
    if not os.path.isfile(abs_path):
        error_msg = f"Asset {gripper_type} not found at path: {abs_path}. Please make sure to download the assets."
        raise FileNotFoundError(error_msg)
    GRIPPER_PATHS[gripper_type] = abs_path
for robot_name, robot_cfg in ROBOTS.items():
    abs_path = os.path.join(RCS_PREFIX, robot_cfg.mjcf_model_path)
    if not os.path.isfile(abs_path):
        error_msg = f"Robot model {robot_name} not found at path: {abs_path}. Please make sure to download the assets."
        raise FileNotFoundError(error_msg)
    else:
        robot_cfg.mjcf_model_path = abs_path

# make submodules available
__all__ = [
    "__doc__",
    "__version__",
    "common",
    "sim",
    "camera",
    "envs",
    "registry",
    "ROBOTS",
    "GRIPPER_PATHS",
    "SCENE_PATHS",
    "OBJECT_PATHS",
    "CAMERA_PATHS",
    "HOME_POSITIONS",
    "TASKS",
]
