# RCS WebXR Extension

Teleoperation app for the Meta Quest 3 that runs in the headset's web browser. The operator opens a URL in the
Quest browser, presses "Enter AR", aligns the robot frame by hand once and teleoperates; no APK and no separate
alignment script are needed. The browser app ships inside the Python package. The Python side keeps
SimPublisher's classes (`MetaQuest3`, `MujocoPublisher`, `VideoStreamerManager`) and returns typed
`ControllerData`; it replaces the IRIS Quest app and SimPublisher.

Status: tested with automated tests and an emulated Quest 3, **not yet on a real headset**.

This extension depends on [`rcs-core`](https://pypi.org/project/rcs-core/).

## Installation

```shell
pip install rcs-webxr
```

Released wheels contain the built browser app (from the first RCS release that includes this extension). Note
that this installs the published `rcs-core` from PyPI. To use your local RCS checkout instead, install from the
repository root:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_webxr
```

A source install builds the browser app with `npm ci && npm run build` in `web/` and therefore needs Node.js 20
or newer with npm; without it the build stops with an error. To reuse a bundle that is already built in
`src/rcs_webxr/web_dist`, set `RCS_WEBXR_SKIP_WEB_BUILD=1`.

## Quick start

Check the connection without a robot:

```shell
python -m rcs_webxr monitor
```

Open the printed `https://` address in the Quest browser, accept the self-signed certificate once, press
"Enter AR" and watch the controller data printed on the PC. Show any MuJoCo model in AR:

```shell
python -m rcs_webxr serve --scene path/to/model.xml
```

Teleoperate a robot with the examples in [`examples/teleop`](../../examples/teleop/README.md):

```shell
cd examples/teleop
python franka.py
```

## Documentation

- [Extension documentation](../../docs/extensions/rcs_webxr.md): architecture, Python API, command line,
  configuration, security, limitations, migration from IRIS/SimPublisher, on-device checklist
  ([online](https://robotcontrolstack.org/extensions/rcs_webxr))
- [Teleoperation guide](../../examples/teleop/README.md) for operators
- [Wire protocol](protocol/README.md)

## Browser app development

```shell
cd extensions/rcs_webxr/web
npm ci
npm run dev        # vite dev server
npm run build      # writes the bundle to ../src/rcs_webxr/web_dist
npm run lint
npm run typecheck
npm test           # vitest unit tests
npx playwright install chromium
npm run test:e2e   # playwright end-to-end tests, headless chromium
```

## Tests

```shell
MUJOCO_GL=egl pytest extensions/rcs_webxr/tests
```
