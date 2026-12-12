# RCS WebXR Extension

`rcs_webxr` is the teleoperation app for the Meta Quest 3. The operator opens a URL in the Quest browser, presses
"Enter AR" and teleoperates; there is no app to install on the headset and no separate alignment script. The
browser app ships inside the Python package, and the Python side keeps the classes and calls of SimPublisher, so
existing teleop scripts run with small changes. It replaces the IRIS Quest app and the SimPublisher client.

The teleop examples `examples/teleop/franka.py`, `yam.py` and `rizon.py` use it; their
[README](https://github.com/RobotControlStack/robot-control-stack/blob/master/examples/teleop/README.md) is the
step-by-step guide for operators. This page describes the extension itself.

```{warning}
This build has been tested with unit and integration tests, a scripted headset client (`FakeHeadset`) and an
emulated Quest 3 in headless Chromium, but **not on a real Meta Quest 3**. The [on-device
checklist](#on-device-checklist) below is the plan for the first session on a headset.
```

## Architecture

Three layers, connected by one WebSocket and, for camera video, one WebRTC connection:

1. **Browser app** (`extensions/rcs_webxr/web`, TypeScript, three.js). Runs in the Quest browser. It opens a
   WebXR `immersive-ar` session with passthrough, reads both controllers every XR frame and sends their poses,
   triggers and buttons in the robot frame; it draws the MuJoCo scene, the camera windows, the menu, the frame
   marker and the feedback. The robot frame is set in the headset and stored there. Outside a headset the same
   page is a desktop viewer with mouse orbit controls.
2. **Python package** (`rcs_webxr`). `WebXRServer` serves the app and the WebSocket on one port (HTTPS with a
   self-signed certificate by default) from a background thread. Behind it are the classes with SimPublisher's
   interface: `MetaQuest3` (controller input), `MujocoPublisher` (scene export and live poses) and
   `VideoStreamerManager` (camera windows over WebRTC, encoded with aiortc and PyAV). One server per process is
   shared by all of them: the first one created starts it.
3. **RCS core**. `QuestOperator` (`rcs.operator.quest`) reads `MetaQuest3` and turns controller motion into
   relative Cartesian actions; `TeleopLoop` applies them to the environment and drives recording. Nothing below
   `QuestOperator` knows that a browser is involved. The typed controller data (`ControllerData`) lives in
   `rcs.operator.controller_data` in `rcs-core`.

Everything on the wire uses RCS conventions: metres, x forward, y left, z up, quaternions xyzw. The wire protocol
is specified in
[extensions/rcs_webxr/protocol/README.md](https://github.com/RobotControlStack/robot-control-stack/blob/master/extensions/rcs_webxr/protocol/README.md).

## Installation

```shell
pip install rcs-webxr
```

Released wheels contain the built browser app; this works from the first RCS release that includes the
extension. From a checkout of this repository:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_webxr
```

A source install builds the browser app with `npm ci && npm run build` in `extensions/rcs_webxr/web` and needs
Node.js 20 or newer with npm; without them the build stops with an error that says so. To reuse a bundle that is
already built in `src/rcs_webxr/web_dist`, set `RCS_WEBXR_SKIP_WEB_BUILD=1`.

The Python dependencies are `rcs-core`, `websockets`, `cryptography` (certificate), `aiortc` (WebRTC, with PyAV
for H.264) and `fast-simplification` (mesh simplification).

## Python API

### `MetaQuest3` and `ControllerData`

```python
import time

from rcs_webxr.server import get_server
from rcs_webxr.xr_device.meta_quest3 import MetaQuest3

server = get_server("0.0.0.0", 8443)  # HTTPS on all interfaces; only the first call configures the server
server.announce()  # prints the URL to open in the headset
quest = MetaQuest3("RCSNode")  # the page sends "RCSNode" unless opened with ?device=<name>
quest.register_button_press_event("A", lambda: print("A pressed"))
quest.wait_for_connection()

while True:
    data = quest.get_controller_data()  # None until input arrives, and while the headset is away
    if data is not None:
        print(data.right.pos, data.right.rot, data.right.index_trigger, data.right.hand_trigger, data.buttons.A)
    time.sleep(0.1)
```

`get_controller_data()` returns a frozen `ControllerData`: `left` and `right` are `HandState`s with `pos`
(metres), `rot` (quaternion xyzw), `vel`, `ang_vel`, `index_trigger` and `hand_trigger` (0 to 1), `tracked` and
`thumbstick`; `buttons` has `A`, `B`, `X`, `Y`; `head` is the head pose; `timestamp` and `seq` come from the
headset. Poses are in the robot frame the operator aligned in the headset. `data.as_simpub_dict()` returns
SimPublisher's dictionary for code that still indexes it, and `ControllerData.from_simpub_dict()` converts back.

The device makes the robot hold, so that a teleop loop needs no extra checks: `get_controller_data()` returns
`None` when no operator is connected or no input arrived for 0.2 s, and reports the index triggers as released
while there is no AR session, the session is hidden, the menu is open, a tracking-reset pop-up waits for an
answer, or (per hand) a controller is not tracked. After a hold the data comes once more with the index triggers
released, so a clutch on the index trigger has to be pulled again. Button press callbacks do not fire during a
hold. `quest.hold_reason()` says why the whole controller holds.

`register_trigger_press_event(trigger, hand, callback)` and `register_trigger_release_event(...)` fire when a
trigger crosses 0.9 upwards or 0.1 downwards, as in SimPublisher. `quest.report(recording=..., command=...)`
shows the recording state and the last command (`"start"`, `"success"`, `"failure"`) in the headset's status
line and vibrates the controllers; `QuestOperator` calls it. `get_hand_tracking_data()` always returns `None`.

### `MujocoPublisher`

```python
import mujoco
from rcs_webxr.sim.mj_publisher import MujocoPublisher

model = mujoco.MjModel.from_xml_path("scene.xml")
data = mujoco.MjData(model)
publisher = MujocoPublisher(model, data, "0.0.0.0", visible_geoms_groups=[1, 2], max_triangles=100_000)
print(publisher.export.report.summary())  # bodies, geoms, triangles, texture bytes, budget
while True:
    mujoco.mj_step(model, data)  # the publisher thread sends the body poses 60 times per second
```

The signature is SimPublisher's: `MujocoPublisher(mj_model, mj_data, host, no_rendered_objects,
no_tracked_objects, visible_geoms_groups)`. `host` is the address the server binds to if it does not run yet;
`port` and `tls` can be given as keyword arguments for the same case. Creating the publisher exports the model
once (bodies, geoms, meshes, materials, textures, lights) and keeps the scene updated from `mj_data` in a
background thread (`fps=60` by default; `fps=0` and `publisher.publish()` after each step for exact frames).
`publisher.close()` removes the scene from the browsers.

Further keyword arguments go to the scene export (`rcs_webxr.scene.export_scene`):

| Argument | Default | Meaning |
| --- | --- | --- |
| `max_triangles` | `250_000` | budget of rendered triangles; above it meshes are simplified (`None`: no budget) |
| `simplify` | `True` | simplify meshes to the budget; `False` sends them unchanged |
| `max_simplify_error` | `0.002` | a mesh is simplified less if its surface would move by more than this (metres) |
| `max_texture_size` | `2048` | larger textures are downsampled (pixels) |
| `max_texture_bytes` | 16 MiB | a warning is logged above this |
| `mesh_cache`, `mesh_cache_dir` | `True`, see below | keep simplified meshes on disk |

Simplifying the FR3 duo scene takes about half a minute on the first start; the result is cached by mesh content
in `~/.rcs/webxr/mesh_cache` (or `$RCS_WEBXR_MESH_CACHE`), so later starts take a second or two. Textured meshes
are not simplified. Floor geoms (planes) are hidden in AR, where the real floor shows; `?ar_floor=1` in the page
address shows them.

### `VideoStreamerManager`

```python
from rcs_webxr.core.video_streamer import VideoStreamerManager

manager = VideoStreamerManager("0.0.0.0", max_width=960, max_rate=30, bitrate=1_500_000)
wrist = manager.create_streamer("wrist_camera", 1280, 720)  # window "wrist"
wrist.update_cv_image(bgr_image)  # BGR as OpenCV delivers it; copies and returns at once

left = manager.create_streamer("head_camera_left", 1280, 720)  # the two eyes of camera "head" ...
right = manager.create_streamer("head_camera_right", 1280, 720)  # ... become one stereo window "head"
left.update_cv_image(left_image)
right.update_cv_image(right_image)

scene = manager.create_stereo_streamer("scene", 1280, 720)  # explicit stereo window
scene.update_cv_images(left_image, right_image)
```

Every stream becomes a camera window in the headset, sent as H.264 (Constrained Baseline) over WebRTC; the
browser falls back to VP8 if it lacks H.264. Window names: a topic `<name>_camera` is shown as window `<name>`;
`<name>_camera_left` and `<name>_camera_right` are paired into one stereo window `<name>` whose video track
carries both images side by side, so both eyes always show the same instant (images more than 50 ms apart are
not paired). The headset shows the left image only to the left eye and the right image only to the right eye.
`QuestOperator` with `QuestConfig(display_cameras=True)` names the cameras of the observation this way: camera
`<cam>` becomes `<cam>_camera`, and the eyes `<cam>_left`/`<cam>_right`, or `<cam>`/`<cam>_right` as the ZED
extension names them with `include_right`, become the stereo window `<cam>`.

Stream settings, for the manager (all its streams) or per `create_streamer`/`create_stereo_streamer` call:

| Setting | Default | Meaning |
| --- | --- | --- |
| `max_width` | 960 | images are scaled down to this width (per eye) before encoding |
| `max_rate` | 30 | frames per second at most |
| `bitrate` | 1.5 Mbit/s | encoder target of a mono window |
| `stereo_bitrate` (manager only) | 3 Mbit/s | encoder target of a stereo window |
| `pair_timeout` (manager only) | 0.05 s | how long one eye's image waits for the other's |

Encoding runs on the PC's CPU: two 720p wrist cameras and a stereo head camera take about one core. The bitrate
is fixed, there is no adaptation to the Wi-Fi link.

### Testing your own teleop setup with `FakeHeadset`

`rcs_webxr.testing.FakeHeadset` is a scripted client that talks to the server like the browser app: it enters
AR, streams controller states, presses buttons, opens the menu, sends tracking resets, receives the scene,
status, vibration and (with `video=True`) the camera video. Use it to test teleop code without a headset:

```python
import time

from rcs_webxr.server import get_server, reset_server
from rcs_webxr.testing import FakeHeadset
from rcs_webxr.xr_device.meta_quest3 import MetaQuest3


def wait_for(read, done, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = read()
        if done(value):
            return value
        time.sleep(0.01)
    raise TimeoutError


def test_right_trigger_reaches_the_device():
    server = get_server("127.0.0.1", 0, tls=False)  # ephemeral port, no certificate
    try:
        quest = MetaQuest3("RCSNode")
        with FakeHeadset(server) as headset:
            headset.enter_xr()
            headset.start_streaming(rate=90)  # like the browser: input every XR frame
            headset.hold_trigger("right", send=False)
            data = wait_for(quest.get_controller_data, lambda d: d is not None and d.right.index_trigger == 1.0)
            assert data.left.index_trigger == 0.0
            headset.open_menu()  # the robot holds while the menu is open
            wait_for(quest.get_controller_data, lambda d: d is not None and d.right.index_trigger == 0.0)
    finally:
        reset_server()
```

With `tls=False` no certificate is created. Set `RCS_WEBXR_MESH_CACHE` to a temporary directory in tests that
publish meshes, so the cache is not written to the home directory. The extension's own tests
(`extensions/rcs_webxr/tests`, e.g. `test_teleop_fr3_duo.py` and `test_teleop_examples.py`) drive
`QuestOperator`, `TeleopLoop` and the example scripts this way.

## Command line

```shell
python -m rcs_webxr monitor
python -m rcs_webxr serve --scene path/to/model.xml
```

- `monitor` serves the app, prints the URL and then the operator's controller data five times per second, with
  the hold rules applied (`holding: menu open`, ...). Use it to check the connection, the axes and the buttons
  without a robot. Options: `--device NAME` (default `RCSNode`), `--rate HZ`, `--duration SECONDS`.
- `serve` shows any MuJoCo model (MJCF) in AR, exported like `MujocoPublisher` does. The model holds its initial
  pose (`--keyframe N` to start from a keyframe); `--animate` steps it in real time without control input.
  Options: `--groups 1,2` (geom groups, default `0,1,2,3,4`), `--fps`, `--duration`.

Both take the server options `--host` (default `0.0.0.0`), `--port` (default 8443), `--no-tls` and
`--cert-dir`. Example, the FR3 model of this repository over USB:

```shell
adb reverse tcp:8443 tcp:8443
python -m rcs_webxr serve --scene assets/robots/fr3/fr3.xml --host 127.0.0.1 --no-tls
```

and open `http://localhost:8443/` in the Quest browser.

## Configuration

| What | Where | Default |
| --- | --- | --- |
| Bind address | `QuestConfig.mq3_addr`, `MQ3_ADDR` in the examples, `host` of the classes, `--host` | `10.42.0.1` in `QuestConfig` and the examples, `0.0.0.0` in the CLI and `get_server()` |
| Port (page and WebSocket) | `QuestConfig.port`, `WEBXR_PORT`, `port`, `--port` | 8443 |
| TLS | `QuestConfig.tls`, `WEBXR_TLS`, `tls`, `--no-tls` | on |
| Stale-input timeout, state rate, ping interval | `get_server(..., stale_input_timeout=0.2, state_rate=60.0, ping_interval=1.0)` before anything else creates the server | 0.2 s, 60 Hz, 1 s |
| Device name | `MetaQuest3(device_name)`; page `?device=` | `RCSNode` |

The server is created once per process by whichever of `MetaQuest3`, `MujocoPublisher`, `VideoStreamerManager`
or `QuestOperator` comes first; later ones attach to it and log a warning if they ask for another host, port or
TLS setting. In the examples the settings are passed to both the publisher and `QuestConfig` for that reason.

Files and environment variables:

| Path or variable | Content |
| --- | --- |
| `~/.rcs/webxr/cert.pem`, `key.pem` | the self-signed certificate and its key (mode 0600), created on the first HTTPS start and reused while valid (825 days); the directory is `$RCS_PREFIX/webxr` if `RCS_PREFIX` is set, or `--cert-dir` |
| `~/.rcs/webxr/mesh_cache` | simplified meshes; `RCS_WEBXR_MESH_CACHE` overrides it, `mesh_cache_dir=` per publisher |
| `RCS_WEBXR_SKIP_WEB_BUILD=1` | a source install reuses the existing browser bundle instead of running npm |

The certificate covers `localhost`, `127.0.0.1`, the host name and the PC's IPv4 addresses. When the PC gets a
new address, a new certificate is made that keeps the old names, and the headset shows the warning once more.

Page parameters (append to the URL): `?role=viewer` (watch without controlling), `?device=<name>`,
`?ar_floor=1` (draw floor geoms in AR).

## Security

- **LAN only.** The server has no authentication. Anyone who can reach the port can load the page and connect.
  A connection becomes operator, and drives the robot, if its device name matches (`RCSNode` by default); a new
  operator connection with the same name **takes over** from the current one. Every other connection is a
  viewer, whose input is ignored. Run it only on a network you control, bind it to the interface of the
  headset's network (`MQ3_ADDR`) rather than `0.0.0.0` where the PC is on other networks too, and do not
  forward the port to the internet.
- **Self-signed TLS.** HTTPS is there because browsers only allow WebXR in a secure context; the certificate is
  self-signed and accepted by hand in the headset once. It encrypts the traffic but does not prove the server's
  identity to the browser beyond that first acceptance. The private key is stored with mode 0600.
- **Video** runs on WebRTC (DTLS-SRTP encrypted) directly between PC and headset, with host candidates only and
  no STUN or TURN servers.
- **The page connects only to its own server.** The WebSocket address is derived from the page's address. The
  `?ws=` parameter (for tests and development) is honoured only if it points to the page's own host, or when the
  page itself is served from `localhost`, so a crafted link cannot make a page on the headset send controller
  input to another machine.
- The server serves only the files of the built app, refuses paths outside it, and limits the size of messages
  from browsers (64 KiB).

## Limitations

- **No QR code alignment yet.** The robot frame is placed by hand in the headset ("Align by hand", then the
  offset steppers for x, y, z in millimetres and three rotations in degrees). Alignment from a printed QR code, as
  in the IRIS app, is planned; the Quest browser does not offer marker tracking, so it needs its own
  implementation.
- **No hand tracking.** `get_hand_tracking_data()` returns `None`; a hand without controller counts as an
  untracked controller.
- **One headset per server.** One operator at a time; other browsers are viewers.
- **Persistence depends on the browser.** The frame is stored as a persistent WebXR anchor. In a private window,
  or after the site data is cleared, it is not, and has to be placed again in each session.
- **Rendering.** Phong materials without shadows or reflections; mesh simplification keeps the scene within the
  triangle budget. Ellipsoids are drawn as scaled spheres.
- **Video.** CPU encoding, fixed bitrate, local network only (no relay), not through `adb reverse`.
- **Not tested on hardware.** See the checklist below.

## Migration from IRIS and SimPublisher

The IRIS Quest app, the SimPublisher client (`simpub`) and `examples/teleop/quest_align_frame.py` are removed.
The new path needs no APK and no extra Python package beyond `rcs_webxr`.

Imports:

| Before (`simpub`) | Now (`rcs_webxr`) |
| --- | --- |
| `from simpub.xr_device.meta_quest3 import MetaQuest3` | `from rcs_webxr.xr_device.meta_quest3 import MetaQuest3` |
| `from simpub.sim.mj_publisher import MujocoPublisher` | `from rcs_webxr.sim.mj_publisher import MujocoPublisher` |
| `from simpub.core.video_streamer import VideoStreamerManager` | `from rcs_webxr.core.video_streamer import VideoStreamerManager` |

Controller data is a typed `ControllerData` instead of a dictionary: `data["right"]["pos"]` becomes
`data.right.pos`, `data["A"]` becomes `data.buttons.A`. While you migrate, `data.as_simpub_dict()` returns the
old dictionary (same keys, lists of floats), and `ControllerData.from_simpub_dict(d)` builds the typed data from
one. `QuestOperator` accepts both.

What replaced each removed piece:

| Removed | Replacement |
| --- | --- |
| IRIS APK on the Quest (and the fork matching the RCS version) | the browser app, served by the script; open the printed URL |
| Discovery by multicast (`pyzlc`, `239.255.10.10:7720`) and ZeroMQ | one HTTPS/WebSocket port (8443) on the address you configure, plus WebRTC for video |
| Dashboard on port 5000: scan, rename the device to `RCSNode`, toggle origin, apply offset | no scan or rename: the page calls itself `RCSNode`; alignment happens in the headset menu |
| `quest_align_frame.py` (place the axis ball with the controller, press a button on the dashboard) | "Align by hand" in the headset menu, offset steppers, stored as a persistent anchor; `python -m rcs_webxr monitor` for the connection check |
| QR alignment of the IRIS app | not available yet, planned |
| Offsets in `~/.simpub/scene.json` | offset steppers in the menu, stored in the browser |
| JPEG video panels | H.264 camera windows over WebRTC, stereo windows for two-eyed cameras |
| `FakeSimPublisher` in `QuestOperator` (brought up the IRIS node on hardware) | nothing needed: `QuestOperator` starts the server itself |
| SimPublisher's scene classes (`SimScene`, `SimObject`, `MjModelParser`) | internal scene export (`rcs_webxr.scene`), not a public interface |

Arguments that keep their meaning: `MetaQuest3(device_name)`, `MujocoPublisher(..., host, ...)` and
`VideoStreamerManager(ip_addr)` take the PC's address to serve on, as before; `QuestConfig.mq3_addr` too. New
`QuestConfig` fields: `port` and `tls`. In `examples/teleop` the scripts gained `WEBXR_PORT`, `WEBXR_TLS` and
`HEADLESS`. The wire protocol is new: the IRIS APK cannot connect to the new server, and the browser app cannot
connect to SimPublisher.

## On-device checklist

**This build has never run on a real headset.** Everything has been verified with automated tests, the scripted
`FakeHeadset` and IWER (Meta's WebXR emulator) in headless Chromium. The checklist below is the first test session
on a Meta Quest 3. It is ordered so that the platform assumptions the app is built on come first: if one of them
fails, later steps may not make sense, so note it and decide whether to continue. Fill in the "Result" column
(pass, fail, or what you saw); what fails becomes an issue with a regression test where the emulator allows one.

**Session details**

| Item | Value |
| --- | --- |
| Date, tester | |
| RCS commit (`git rev-parse --short HEAD`) | |
| Quest OS and browser version (Settings, About; browser menu, About) | |
| Network (hotspot, lab Wi-Fi, USB) and PC address | |

**Preparation.** On the PC, from the repository root:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_webxr
```

To read the browser's console during the session, enable developer mode on the Quest, connect it by USB and
open `chrome://inspect` in Chrome on the PC (remote debugging of the Quest browser). To see the PC-side log of
a teleop script, start it with logging enabled, e.g. from `examples/teleop`:

```shell
python -c "import logging, runpy; logging.basicConfig(level=logging.INFO); runpy.run_path('franka.py', run_name='__main__')"
```

### 1. Connection and secure context

Start `python -m rcs_webxr monitor --host <PC address>` on the PC.

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 1.1 | Open the printed `https://` URL in the Quest browser | a certificate warning; after "Advanced", proceed, the page loads | |
| 1.2 | Look at the page | Connection connected, Role operator, Device RCSNode; the monitor prints "connected, no input" | |
| 1.3 | Reload the page | the warning does not come back; the page reconnects as operator | |
| 1.4 | Stop the monitor, start it with `--host 127.0.0.1 --no-tls`, run `adb reverse tcp:8443 tcp:8443`, open `http://localhost:8443/` | the page loads without a warning and "Enter AR" is enabled | |

### 2. AR session, controllers and buttons (platform assumptions)

Monitor running as in 1.1 or 1.4.

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 2.1 | Press "Enter AR" | an `immersive-ar` session with passthrough: you see the room; the page's HTML is not visible inside the session, only 3D panels | |
| 2.2 | Move both controllers | the monitor streams poses of both hands at about the headset frame rate (input rate in the status line 72, 90 or 120 Hz) | |
| 2.3 | Pull each index trigger and hand trigger slowly | `index` and `grip` of the right hand go 0 to 1 smoothly | |
| 2.4 | Press A, B (right) and X, Y (left) | the monitor shows `buttons A`, `B`, `X`, `Y` respectively | |
| 2.5 | Press the menu button on the left controller | the menu opens in front of you; the monitor prints `holding: menu open`; press again: it closes | |
| 2.6 | Put one controller down out of view of the headset | that hand shows `untracked` in the monitor; its index trigger reads 0 | |
| 2.7 | Put both controllers down and use hand tracking | hands count as no controller: both untracked; nothing moves | |
| 2.8 | Leave AR with "Exit AR" in the menu, re-enter | the monitor prints `holding: no XR session` while out of AR | |

### 3. Menu, pointing and panels

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 3.1 | Point at menu buttons with either controller and pull the index trigger | the ray comes out of the controller tip and hits what you aim at; the click acts on that button | |
| 3.2 | Read the menu (0.5 m wide at 0.6 m) and the status line (about 16 cm wide, 10 cm above the left controller) | text readable without leaning in | |
| 3.3 | Click around the menu while the monitor runs | the monitor shows released index triggers and no button presses from the menu clicks | |
| 3.4 | Look at panels and rays near the robot or the scene | drawn on top of everything; note whether this is confusing | |

### 4. Alignment and persistence

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 4.1 | Menu, "Align by hand"; grab the marker by putting the controller on it (within 10 cm) and pulling the index trigger; move and release | the marker follows the controller and stays where released; with "Keep level" it stays upright | |
| 4.2 | Grab the marker by pointing at it from a distance | same as 4.1 | |
| 4.3 | Align the marker with the robot base (x forward, y left, z up); in the monitor, move the right controller forward, left, up | `pos` changes in +x, +y, +z respectively | |
| 4.4 | Use the offset steppers (x, y, z, rot x, rot y, rot z; -10, -1, +1, +10) | the marker moves 1 mm / 1 degree per step; "Reset offset" undoes them | |
| 4.5 | Exit AR and re-enter | the menu says "Robot frame: restored from the last session"; the marker is where you left it | |
| 4.6 | Reload the page, enter AR | as 4.5 | |
| 4.7 | Close the browser completely, reopen the URL, enter AR | as 4.5 | |
| 4.8 | Open the URL in a private window, place the marker | the menu says "Alignment will not persist"; nothing hangs; after re-entering the frame is not restored | |

### 5. Tracking reset

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 5.1 | In AR, recenter the view (hold the Meta button) | the pop-up "Tracking was reset" appears in front of you; the monitor prints `holding: tracking reset not acknowledged`; a teleop script prints a warning | |
| 5.2 | Check the marker after the recenter | it stays at the same place in the room (the anchor); a short "not tracked" warning is acceptable | |
| 5.3 | Answer "Frame is still correct" | the pop-up closes, the hold ends | |
| 5.4 | Recenter again, answer "Realign now" | the menu opens with "Align by hand" active | |

### 6. Feedback

Run `examples/teleop/franka.py` in simulation (default settings, `MQ3_ADDR` set to the PC address).

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 6.1 | Look at the status line | "Connected · not recording", last command, RTT and input rate; note the RTT | |
| 6.2 | Press A | the status line says REC; a red dot appears at the edge of the view (about 20 degrees right, 15 degrees up), visible to both eyes but not in the way; one vibration pulse | |
| 6.3 | Press B, then A, then Y | two pulses on B and three on Y, clearly different; the dot disappears after each | |

### 7. Simulated scene

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 7.1 | Start `franka.py` the first time with an empty mesh cache | the PC takes about half a minute before printing the URL; the second start is fast | |
| 7.2 | Look at the FR3 duo scene in AR | robots and cube visible, correct scale and placement relative to the marker; the floor is not drawn | |
| 7.3 | Watch the frame rate (status line input rate, smoothness when moving the head) | steady at the headset rate with the default budget of 250k triangles; note any stutter | |
| 7.4 | Teleoperate: hold the right index trigger and move | the right arm follows; on release it stays; the hand trigger closes the gripper | |
| 7.5 | Record an episode with A, then B | a Parquet episode is written below `DATASET_PATH` | |

### 8. Camera windows and stereo

Set `display_cameras=True` in `franka.py`; on hardware with the wrist RealSense cameras and the ZED head camera.

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 8.1 | Look at the windows | a row of windows 0.9 m in front of the robot base and 0.9 m up; wrist cameras flat, the head camera as one window | |
| 8.2 | Check the head camera window with each eye closed in turn | each eye sees only its own image; depth looks plausible | |
| 8.3 | Check that the stereo video plays at all | it plays; if not, the 1920x540 frame exceeds H.264 level 3.1, which the offer advertises: note it | |
| 8.4 | Adjust the convergence of the head window in the menu | the depth of the picture moves relative to the window surface; note a comfortable value | |
| 8.5 | "Arrange windows": grab a window, move it, scale it with the thumbstick; hide one; reload | the layout is restored after the reload | |
| 8.6 | Watch the CPU load on the PC (`top`) | about one core for two wrist cameras and the stereo head camera; the teleop loop keeps its rate | |
| 8.7 | Watch picture quality and delay over the Wi-Fi | note bitrate adequacy (fixed 1.5 Mbit/s mono, 3 Mbit/s stereo) and visible delay | |

### 9. Hold behaviour on the real link

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 9.1 | While holding the index trigger and moving, open the menu | the arm stops; after closing the menu it moves only after a new trigger pull | |
| 9.2 | While moving, take the headset off or press the Meta button | the arm stops (session hidden); no jump afterwards | |
| 9.3 | Switch the PC's Wi-Fi off for a few seconds during teleoperation | the arm stops within 0.2 s; after the link returns, the page reconnects and teleoperation continues after a new trigger pull | |

### 10. Hardware teleoperation

Only after sections 1 to 9 pass. Robots in their working mode, emergency stop at hand, reduced speed (e.g.
`speed_factor` 0.1 to 0.3 in `franka.py`).

| # | Step | Expected | Result |
| --- | --- | --- | --- |
| 10.1 | Align the marker to the real robot base | the marker matches the base visibly through passthrough | |
| 10.2 | Small motions along x, y, z with the right controller | the right arm moves in the same directions as the controller, by the same distance | |
| 10.3 | Rotate the controller about each axis | the gripper rotates the same way | |
| 10.4 | Gripper with the hand trigger | proportional opening and closing | |
| 10.5 | Both arms (dual setups) | the left controller moves the left arm, the right the right arm (`yam.py`: swapped, see its README section) | |
| 10.6 | Record a short episode with A and B | written to `DATASET_PATH`; status and vibration as in section 6 | |
