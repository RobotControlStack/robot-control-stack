# RCS ElRobot Extension

Support for [ElRobot](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot), NormaCore's open
source 7 DoF arm, and its leader arm.

## Installation

```shell
pip install "rcs-elrobot[camera]"
```

From a checkout:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_usb_cam
pip install -ve "extensions/rcs_elrobot[camera]"
```

Export the servo calibration from NormaCore's station:

```shell
st3215-export-calibration --out calibration --name <FOLLOWER_SERIAL>=elrobot --name <LEADER_SERIAL>=elrobot_leader
```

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
```

The simulated counterpart is `rcs/elrobot`.

## Teleoperation example

[examples/teleop/elrobot.py](../../examples/teleop/elrobot.py) drives the arm from the leader arm, in simulation
or on hardware.

See `extensions/rcs_elrobot/README.md` for serial access, calibration, bring-up, teleoperation and the wrist camera.
