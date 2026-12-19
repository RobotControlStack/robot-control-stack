# RCS SO101 Extension

This extension provides support for the SO101 robot in RCS.

## Installation

```shell
pip install rcs-so101
```

For local development from this repository:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_so101 --no-build-isolation
```

## Driver and Calibration

The servos are driven directly through [`st3215-bus`](https://pypi.org/project/st3215-bus/), `lerobot` is not needed.
The calibration is read from `<calibration_dir>/<id>.json` in lerobot's format, so a file made with `lerobot-calibrate` works unchanged.
To calibrate an arm without lerobot:

```shell
python -m rcs_so101.calibrate --port /dev/ttyACM0 --id follower --calibration-dir calibration
```

With torque off, move the arm to the middle of its range of motion and press ENTER, then move every joint through its entire range and press ENTER again.
The homing offsets and ranges are written to the servos and to the file.
When the arm connects, servos whose calibration registers differ from the file get the file's values written.
