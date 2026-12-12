# RCS WebXR Extension

WebXR teleoperation app for RCS. The operator opens a URL in the Meta Quest browser, enters AR and
teleoperates; no APK and no separate alignment script are needed. The browser app ships inside the
Python package.

This extension depends on [`rcs-core`](https://pypi.org/project/rcs-core/).

This extension is under construction.

## Installation

Install from PyPI:

```shell
pip install rcs-webxr
```

Warning: plain `pip install rcs-webxr` will install the published `rcs-core` dependency from PyPI.

If you want this extension to use your local RCS checkout instead of the published `rcs-core` package, first install the main package from the repository root:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_webxr
```

## Tests

```shell
pytest extensions/rcs_webxr/tests
```
