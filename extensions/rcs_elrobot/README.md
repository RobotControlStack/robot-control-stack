# RCS ElRobot Extension

Support for [ElRobot](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot), NormaCore's open
source 7 DoF arm, and its leader arm in RCS. The servos are driven through
[`st3215-bus`](https://pypi.org/project/st3215-bus/).

This extension depends on [`rcs-core`](https://pypi.org/project/rcs-core/).
Documentation: <https://robotcontrolstack.org/extensions/rcs_elrobot>

## Installation

```shell
pip install "rcs-elrobot[camera]"
```

From a checkout, at the repository root:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_usb_cam
pip install -ve "extensions/rcs_elrobot[camera]"
```

The `camera` extra is for the wrist camera.

## Serial port

```shell
sudo usermod -aG dialout $USER    # log in again afterwards
ls /dev/serial/by-id/              # stable port names of the arms
```

## Servo calibration

Run all commands from one directory, `calibration/` is relative to it.

Start NormaCore's station with its TCP interface
([instructions](https://github.com/norma-core/norma-core/tree/main/software/station/bin/station)), then calibrate
and save both arms in its UI:

```shell
station --web --tcp 127.0.0.1:8888
```

With the station running, export both arms:

```shell
st3215-export-calibration --list    # serials and ports of the buses
st3215-export-calibration --out calibration --name <FOLLOWER_SERIAL>=elrobot --name <LEADER_SERIAL>=elrobot_leader
```

This writes `calibration/elrobot.json` and `calibration/elrobot_leader.json`. Stop the station before using RCS,
both need the serial ports.

## Bring-up

```shell
python -m rcs_elrobot.scripts.test_robot --port /dev/serial/by-id/usb-...
```

Steps through readout, joint moves, gripper, home and release. Reads `calibration/elrobot.json`. The arm moves.

## Usage

```python
from rcs.envs.base import ControlMode
from rcs_elrobot.configs import DefaultElRobotHardwareEnv

env_creator = DefaultElRobotHardwareEnv()
env_creator.port = "/dev/serial/by-id/usb-..."
env_creator.calibration_dir = "calibration"

cfg = env_creator.config()
cfg.control_mode = ControlMode.JOINTS

env = env_creator.create_env(cfg)
obs, info = env.reset()
...
env.close()
```

## Teleoperation with the leader arm

```shell
pip install pynput
python examples/teleop/elrobot.py              # simulation by default
python examples/teleop/elrobot.py --record     # records every episode to DATASET_PATH
```

Set `LEADER_PORT` in `examples/teleop/elrobot.py`. For hardware also set
`ROBOT_INSTANCE = RobotPlatform.HARDWARE` and `FOLLOWER_PORT`. For the wrist camera see [Wrist camera](#wrist-camera).

- `s`: sync the follower to the leader (3 s), then follow.
- `r`: mark a failure and reset, then `s` again.
- Ctrl+C: end the session. On hardware press it once, the arm sinks to rest over `release_duration` (3 s).

`ElRobotLeaderArmConfig` settings:

- `wrist_offset` (default π/2): roll between the leader handle and the follower gripper of the official build.
- `trigger_full_open` (default `1.0`): trigger travel that fully opens the gripper, e.g. `0.55`.

## Wrist camera

Calibrate the camera with OpenCV (`cv2.calibrateCamera`, 5 distortion coefficients) and save the result as
`calibration/wrist_camera.json`, with `w` x `h` the resolution of your calibration images:

```json
{
  "width": w,
  "height": h,
  "camera_matrix": [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
  "dist_coeffs": [k1, k2, p1, p2, k3]
}
```

Then set in `examples/teleop/elrobot.py`:

```python
WRIST_CAMERA = "/dev/v4l/by-id/usb-...-video-index0"
WRIST_CAMERA_CALIBRATION = "calibration/wrist_camera.json"
```

RCS requests 1280x720 at 30 fps and raises an error if the camera delivers another mode. Set `WRIST_CAMERA_MODE`, or
in your own code `camera_width`, `camera_height` and `camera_fps`, to request another one.

Without a calibration the recorded intrinsics are zero. The extrinsics are computed from the joint positions. In your
own code, set `camera` and `camera_calibration` (`rcs_elrobot.camera.CameraCalibration`, same four fields) of
`DefaultElRobotHardwareEnv` or `DefaultElRobotMultiHardwareEnv`.

## Safety notes

- Torque is enabled by the first command, holding the present position.
- `max_joint_step` (default 0.05 rad) bounds the joint step per command, larger steps are clamped with a warning.
- `close()` lets the arm sink to rest over `release_duration` (default 3 s). A killed process leaves the servos
  holding their last goal.
- Nothing is written to the servos' EEPROM, the arm runs with its NormaCore settings.
