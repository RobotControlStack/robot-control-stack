# RCS SO101 Extension

Support for the SO101 robot in RCS.

This extension depends on [`rcs-core`](https://pypi.org/project/rcs-core/).
Documentation: <https://robotcontrolstack.org/extensions/rcs_so101>

## Installation

Install from PyPI:

```shell
pip install rcs-so101
```

Warning: plain `pip install rcs-so101` will install the published `rcs-core` dependency from PyPI.

Install from a local checkout for development:

```shell
pip install -ve . --no-build-isolation
```

If you want this extension to use your local RCS checkout instead of the published `rcs-core` package, first install the main package from the repository root:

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

For current examples, see [examples/so101](../../examples/so101).
