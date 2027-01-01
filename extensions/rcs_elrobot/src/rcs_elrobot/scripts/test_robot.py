"""Script for testing an ElRobot connection, joint control, the gripper and the gentle release.

Usage: python -m rcs_elrobot.scripts.test_robot --port /dev/serial/by-id/usb-...

--port is the serial port of the arm, --calibration-dir the directory holding the calibration file (default
"calibration") and --id the name of the arm (default "elrobot"), the calibration file is <calibration-dir>/<id>.json,
see the extension README. Keep the workspace clear, the arm moves. Every step waits for Enter, Ctrl+C aborts and
still releases the arm.
"""

import argparse
import contextlib
import os
import sys
import threading
import time

import numpy as np
from rcs_elrobot.hw import ElRobot, ElRobotConfig, ElRobotGripper

import rcs
from rcs import common

# Size in rad of the test moves and the rate at which they are streamed.
TEST_MOVE = 0.1
RATE = 30.0
# Refresh rate in Hz of the live readout in step 1.
READOUT_RATE = 10.0


def ramp_to(robot: ElRobot, start: np.ndarray, target: np.ndarray, duration: float = 1.0) -> None:
    """Stream a straight line from `start` to `target` in steps well below `max_joint_step`."""
    steps = int(duration * RATE)
    for i in range(1, steps + 1):
        robot.set_joint_position(start + (target - start) * i / steps)
        time.sleep(1.0 / RATE)


def format_joints(q: np.ndarray) -> str:
    """Joint angles in degrees, rounded to 0.1, fixed width."""
    return " ".join(f"{d:7.1f}" for d in np.rad2deg(q))


def format_tcp(pose: common.Pose) -> str:
    """TCP position in m, rounded to mm, fixed width."""
    x, y, z = pose.translation()
    return f"x={x:7.3f} y={y:7.3f} z={z:7.3f}"


def live_readout(robot: ElRobot, gripper: ElRobotGripper, prompt: str) -> None:
    """Refresh joints (deg), TCP position (m) and gripper width on one line until the user presses Enter.

    Only reads, the arm stays limp.
    """
    enter = threading.Event()

    def wait_for_enter() -> None:
        with contextlib.suppress(EOFError):
            input()
        enter.set()

    threading.Thread(target=wait_for_enter, daemon=True).start()
    print(prompt)
    while not enter.is_set():
        width = gripper.get_normalized_width()
        line = (
            f"joints [deg]: {format_joints(robot.get_joint_position())} | "
            f"tcp [m]: {format_tcp(robot.get_cartesian_position())} | gripper: {width:.3f}"
        )
        print("\r" + line, end="", flush=True)
        enter.wait(1.0 / READOUT_RATE)
    print()


def main() -> None:
    parser = argparse.ArgumentParser(description="Step by step bring-up test of an ElRobot arm.")
    parser.add_argument("--port", required=True, help="serial port of the arm, e.g. a /dev/serial/by-id/... path")
    parser.add_argument("--calibration-dir", default="calibration", help="directory of the calibration file")
    parser.add_argument("--id", default="elrobot", help="arm id, the calibration file is <calibration-dir>/<id>.json")
    args = parser.parse_args()

    robot_config = ElRobotConfig(port=args.port, calibration_dir=args.calibration_dir, id=args.id)
    ik = rcs.common.Pin(
        robot_config.kinematic_model_path,
        robot_config.attachment_site,
        urdf=False,
        joint_limits=robot_config.joint_limits,
    )
    # Opening the robot only reads, the arm stays limp.
    robot = ElRobot(robot_config, ik)
    gripper = ElRobotGripper(common.GripperConfig(gripper_type=common.GripperType.ElRobot), robot)

    aborted = False
    try:
        live_readout(
            robot,
            gripper,
            "Move the arm by hand and check that the readings follow. Press Enter to engage torque...",
        )
        robot.engage()
        print("Engaged, the arm should hold its pose without moving.")
        # Ramps start from the last commanded joints, not the measured ones: the servos settle below their goal under
        # load, so a measured start would make the first step exceed max_joint_step.
        commanded = robot.get_joint_position()

        for joint in range(robot_config.dof):
            input(f"Press Enter to move joint {joint + 1} by +-{TEST_MOVE} rad...")
            q = commanded.copy()
            for offset in (TEST_MOVE, -TEST_MOVE, 0.0):
                target = q.copy()
                target[joint] += offset
                ramp_to(robot, commanded, target)
                commanded = target
            print(f"  joints [deg]: {format_joints(robot.get_joint_position())}")

        input("Press Enter to cycle the gripper...")
        for width in (1.0, 0.0, 1.0):
            gripper.set_normalized_width(width)
            time.sleep(1.5)
            print(f"  commanded {width:.1f}, measured {gripper.get_normalized_width():.3f}")

        input("Press Enter to move to the home position...")
        robot.move_home()
        time.sleep(1.0)
        assert robot_config.q_home is not None
        commanded = np.asarray(robot_config.q_home)
        print(f"Joints [deg]: {format_joints(robot.get_joint_position())}, home: {format_joints(robot_config.q_home)}")

        input("Press Enter for a small cartesian move down...")
        start_pose = robot.ik.forward(commanded, common.Pose()) * robot_config.end_effector.tcp_offset
        steps = int(RATE)
        for i in range(1, steps + 1):
            target_pose = common.Pose(
                translation=start_pose.translation() + np.array([0.0, 0.0, -0.02 * i / steps]),
                quaternion=start_pose.rotation_q(),
            )
            robot.set_cartesian_position(target_pose)
            time.sleep(1.0 / RATE)
        z_target = target_pose.translation()[2]
        z_measured = robot.get_cartesian_position().translation()[2]
        print(f"TCP z [m]: commanded {z_target:.3f}, measured {z_measured:.3f}")

        input("Support the arm, then press Enter to release it...")
    except KeyboardInterrupt:
        print("\nAborted.")
        aborted = True
    finally:
        robot.close()
    if aborted:
        # A readout thread may still sit in input(), exit hard so the interpreter shutdown does not abort on it.
        sys.stdout.flush()
        os._exit(130)
    print("done")


if __name__ == "__main__":
    main()
