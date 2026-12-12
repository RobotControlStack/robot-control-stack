# Teleoperation

## Teleoperation with Meta Quest 3

Teleoperate one or two robot arms with a Meta Quest 3, in simulation or on hardware, and record demonstrations.
The scripts are [`franka.py`](franka.py) (FR3 duo), [`yam.py`](yam.py) (I2RT YAM) and [`rizon.py`](rizon.py)
(Flexiv Rizon 4s duo).

### How does it work?

The headset runs the teleoperation app in its web browser. The app comes from the
[`rcs_webxr`](../../extensions/rcs_webxr/README.md) extension: when a script starts, it serves the app from the PC
and prints the address to open in the headset. No app has to be installed on the Quest.

The browser sends the controller poses and buttons to the PC. `QuestOperator` (`rcs.operator.quest`) turns them
into relative Cartesian actions: while you hold the index trigger of a controller, the arm follows that
controller's motion since you pulled the trigger; when you let go, the arm stays where it is and the next pull
starts from there. Buttons start and stop recording with the
[`StorageWrapper`](../../python/rcs/envs/storage_wrapper.py). In simulation the MuJoCo scene is drawn in the
headset on top of the passthrough view; on hardware you see the real robot.

Status: this browser app replaces the IRIS Quest app and SimPublisher. It has been tested with automated tests
and an emulated Quest 3 in a desktop browser, but **not yet on a real Quest 3**. The checklist for the first
session on a headset is in the [rcs_webxr documentation](../../docs/extensions/rcs_webxr.md#on-device-checklist).

### Installation

[Install RCS](https://robotcontrolstack.org/getting_started/index.html) and the `rcs_webxr` extension. From a
checkout of this repository:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_webxr
```

Installing `rcs_webxr` from source builds the browser app and needs Node.js 20 or newer with npm
(`node --version`). A released wheel (`pip install rcs-webxr`) contains the built app and needs no Node; it is
available from the first RCS release that includes the extension.

For hardware, also install the extension of your robot (see the sections below) and of your cameras.

### Configuration

Settings are module-level constants at the top of each script:

| Setting | Meaning |
| --- | --- |
| `ROBOT_INSTANCE` | `RobotPlatform.SIMULATION` or `RobotPlatform.HARDWARE` |
| `MQ3_ADDR` | the PC's address the server binds to, see below; default `10.42.0.1` |
| `WEBXR_PORT` | port of the page and its WebSocket; default `8443` |
| `WEBXR_TLS` | `True` (default): HTTPS with a self-signed certificate. `False`: plain HTTP, only for USB with `adb reverse` |
| `HEADLESS` | simulation only: `True` runs without the MuJoCo viewer window on the PC |
| `DATASET_PATH`, `INSTRUCTION` | where the recorded episodes go (relative to the working directory) and their instruction text |
| `config = QuestConfig(...)` | `display_cameras=True` shows the camera images in the headset; `switched_left_right=True` swaps the controllers |

**Choosing `MQ3_ADDR`.** The server only listens on this address, so it must be an address of the PC on the
network the Quest is connected to. Find it with `ip addr`: it is the `inet` address of the interface on the
Quest's network, e.g. `192.168.1.23`. `10.42.0.1` is the PC's address when the PC shares a Wi-Fi hotspot with
NetworkManager and the Quest joins that hotspot. `"0.0.0.0"` listens on all interfaces and prints every address
the page can be opened at; anyone who can reach the PC on any of its networks can then open the page and connect
as operator (see [security](../../docs/extensions/rcs_webxr.md#security)). If the address is not one of the PC's,
the script stops with `OSError: could not bind on any address out of [('10.42.0.1', 8443)]`.

### Running

1. Connect the PC and the Quest to the same network (or see [USB](#connecting-over-usb) below) and set
   `MQ3_ADDR` in the script.
2. Optional, to check the connection without a robot: `python -m rcs_webxr monitor --host <MQ3_ADDR>`, open the
   printed address in the headset (steps 4 to 6), and watch the controller poses and buttons printed on the PC.
   Stop it with Ctrl-C before you start a teleop script; both use port 8443.
3. Start the script from this directory, e.g.

   ```shell
   cd examples/teleop
   python franka.py
   ```

   It prints the address to open, for example:

   ```text
   Open https://10.42.0.1:8443/ in the headset browser.
     The certificate is self-signed: accept the browser's warning once.
   ```

   The first start in simulation takes longer (about half a minute for the FR3 duo): the robot meshes are
   simplified for the headset and cached in `~/.rcs/webxr/mesh_cache`. Later starts reuse the cache.
4. In the Quest, open the Browser and enter the printed address. The first time, the browser warns that the
   connection is not private, because the certificate is self-signed: choose "Advanced" and proceed to the
   address. The warning comes once per headset and PC address.
5. The page shows the connection state; it should say connected, with role "operator" and the mode (simulation
   or hardware). Press **Enter AR**. You see the room through passthrough and, in simulation, the robot scene.
6. Align the robot frame once (next section). The alignment is stored in the headset and restored the next time.
7. Teleoperate (see [Controls](#controls)).

### Aligning the robot frame

The app draws the robot frame as a coordinate-axis marker: red x, green y, blue z. Controller poses are
reported in this frame, and the scene is drawn relative to it. Align it with the robot base the actions are
expressed in: for `franka.py` and `rizon.py` the shared frame between the two arm bases, for `yam.py` the base of
the arm; x points forward, y left, z up.

1. Press the **menu button** on the left controller (the button with three lines). The menu opens in front of
   you. While the menu is open the robot holds: the index triggers are not passed to the robot.
2. Under "Alignment", switch on **Align by hand**. Leave **Keep level** on (default): the frame's z axis then
   stays vertical and only its position and heading follow your hand.
3. Point at the marker, or put your controller on it, pull the index trigger, move the marker to the robot base
   and turn it so that x points forward, then release the trigger.
4. Fine-tune with the offset steppers (x, y, z in millimetres; rot x, rot y, rot z in degrees; buttons -10, -1,
   +1, +10). **Reset offset** sets them back to zero.
5. Switch "Align by hand" off and press the menu button again (or **Close**) to close the menu.

The menu line under "Alignment" says whether the frame is placed by hand, restored from the last session, or not
aligned. The frame is stored as a persistent anchor of the browser; in a private window it cannot be stored and
the menu says "Alignment will not persist", so you have to place it again in every session. Alignment with a QR
code, as the IRIS app had, is not available yet; it is planned.

### Controls

| Control | Action |
| --- | --- |
| Index trigger (hold) | clutch: the arm of that controller follows the controller's motion; release to stop |
| Hand trigger (grip) | gripper of that arm: pulled closes, released opens (proportional) |
| A (right controller) | start recording |
| B (right controller) | end the episode as a success: it is written with `success` true and the environment resets |
| Y (left controller) | end the episode as a failure: it is written with `success` false and the environment resets |
| Menu button (left controller) | open or close the menu |

Recording stops with every reset: press A again for the next episode. Episodes are written as Parquet files
below `DATASET_PATH`.

`franka.py` and `rizon.py` map the left controller to the left arm and the right controller to the right arm.
`yam.py` sets `switched_left_right=True`: the left controller drives the arm named "right" and the right
controller the arm named "left". Its simulation has a single arm (named "right"), which follows the left
controller.

### Feedback in the headset

- A **status line** above the left controller: connected or disconnected, "REC" while recording, the last
  command, round-trip time and input rate. The menu's "Status" section shows the same in more detail, including
  the mode.
- A **red dot** at the edge of your view while recording runs.
- **Vibration** of both controllers: one pulse when recording starts, two on success, three on failure.

### When the robot holds

The arms do not move, and a held index trigger is ignored, while:

- no headset is connected as operator, or no input arrived for 0.2 s (e.g. Wi-Fi dropout);
- you are not in AR (before "Enter AR", after "Exit AR"), or the browser session is hidden (e.g. the Meta menu
  is open);
- the menu is open;
- the tracking-reset pop-up is open (below);
- a controller is not tracked (only that controller's arm holds).

When the hold ends, the trigger counts as released: release and pull the index trigger again to continue. The
arm does not jump to where the controller moved in the meantime.

**Tracking reset.** If the headset resets its tracking (for example when you recenter the view), a pop-up says
"Tracking was reset" and the robot holds until you answer. **Realign now** opens the menu with "Align by hand"
active; **Frame is still correct** continues. The script prints a warning on the PC when tracking is reset.

### Camera windows

With `display_cameras=True` in the script's `QuestConfig` (the scripts ship with `False`), every camera image
of the observation is shown in a window in the headset, sent as video over WebRTC. By default the windows stand
in a row 0.9 m in front of the robot base (along its x axis) and 0.9 m above it, facing back towards the base.
A stereo camera, such as the ZED head camera in `franka.py` (`include_right`), becomes one 3D window that shows
the left image to the left eye and the right image to the right eye.

In the menu under "Camera windows": show or hide each window, adjust the convergence of a stereo window, and
**Arrange windows**: point at a window, hold the index trigger to move it, and push the thumbstick up or down
while holding to scale it; **Reset layout** returns to the default. The layout is stored per PC address.

Video needs a direct network path between the PC and the headset (see [Troubleshooting](#troubleshooting)).

### Simulation and hardware

- **Simulation** (`ROBOT_INSTANCE = RobotPlatform.SIMULATION`): the MuJoCo scene is published to the headset
  (`MujocoPublisher`) and the MuJoCo viewer opens on the PC unless `HEADLESS = True`. You can watch the same
  scene in a desktop browser on the PC: open the printed address with `?role=viewer` appended, e.g.
  `https://10.42.0.1:8443/?role=viewer`. Without `?role=viewer`, the desktop page takes over the operator role
  from the headset.
- **Hardware** (`ROBOT_INSTANCE = RobotPlatform.HARDWARE`): no scene is drawn, only the frame marker and the
  feedback; you see the real robot through passthrough. Start at low speed (`speed_factor` in `franka.py`) and
  check the axes with small motions first.

`franka.py` on hardware:

Dual arm is supported for a setup where the two robots face each other like ALOHA; for other setups change
`robot2world` in the script.

1. Install the [FR3 extension](https://robotcontrolstack.org/extensions/rcs_fr3.html) and put the robots into
   FCI mode.
2. In [`franka.py`](franka.py), set `ROBOT_INSTANCE = RobotPlatform.HARDWARE` and the IP addresses in
   `ROBOT2IP`. Remove the left robot if you only have one.
3. Cameras: RealSense serial numbers in `CAMERA_DICT` (needs the
   [RealSense extension](https://robotcontrolstack.org/extensions/rcs_realsense.html)), the ZED head camera in
   `ZED_CAMERA_DICT` (needs the [ZED extension](https://robotcontrolstack.org/extensions/rcs_zed.html)); set
   either to `None` to run without.

### Connecting over USB

With a USB cable the page can be served as `http://localhost`, which the browser accepts for WebXR without a
certificate. Enable developer mode on the Quest, connect it to the PC and check that `adb devices` lists it.

1. In the script set `MQ3_ADDR = "127.0.0.1"` and `WEBXR_TLS = False`.
2. Forward the port from the headset to the PC (again after every reconnect of the cable):

   ```shell
   adb reverse tcp:8443 tcp:8443
   ```

3. Start the script and open `http://localhost:8443/` in the Quest browser.

For the connection check: `python -m rcs_webxr monitor --host 127.0.0.1 --no-tls`.

Camera windows do not travel through `adb reverse`: the video connection needs the headset to reach the PC
over the network as well.

## Teleoperation of a YAM with Meta Quest 3

[`yam.py`](yam.py) teleoperates two [YAM](https://robotcontrolstack.org/extensions/rcs_yam) arms on hardware
and one arm in simulation. Follow the Quest steps above and align the robot frame to the arm base (x front,
y left, z up). The script swaps the controllers (`switched_left_right=True`, see [Controls](#controls)).

1. Install the [YAM extension](https://robotcontrolstack.org/extensions/rcs_yam) and bring up its CAN interfaces
   (`sudo ip link set can0 up type can bitrate 1000000`, the same for `can1`).
2. In [`yam.py`](yam.py), keep `ROBOT_INSTANCE = RobotPlatform.HARDWARE` and set `CAN_CHANNELS` to your
   interfaces, or set `RobotPlatform.SIMULATION` to try it in simulation first (the script ships with
   `HARDWARE`).
3. To record RealSense cameras, install the
   [RealSense extension](https://robotcontrolstack.org/extensions/rcs_realsense) and put your camera serial
   numbers (`rs-enumerate-devices -s`) into `CAMERA_DICT`, or set it to `None` to run without cameras.

## Teleoperation of a Rizon 4s duo with Meta Quest 3

[`rizon.py`](rizon.py) teleoperates two [Flexiv Rizon 4s](https://robotcontrolstack.org/extensions/rcs_flexiv)
with Grav grippers. The arms stand 30 cm apart in y and are each tilted by 45 degrees about x away from the other
arm (right +45, left -45 degrees); actions are expressed in the shared frame between the two bases (x front,
y left, z up), so align the robot frame in the headset to that frame.

1. Install the [Flexiv extension](https://robotcontrolstack.org/extensions/rcs_flexiv), put both robots into auto
   mode and release the E-stops.
2. In [`rizon.py`](rizon.py), set `ROBOT_INSTANCE = RobotPlatform.HARDWARE`, the serial numbers in `ROBOT_SN`
   and the tool name of the gripper, or keep `RobotPlatform.SIMULATION` to try it in simulation first
   (`rcs/rizon4s_duo`).
3. If your arms are mounted differently, adapt `ROBOT_TO_SHARED_BASE_FRAME` in the script.

## Teleoperation with Franka GELLO Duo

Teleoperate your Franka Duo using the [Franka GELLO Duo](https://franka.de/de-de/product-prototypes).
Install dependencies via

```shell
pip install -r requirements.txt
```

and make sure the `GelloConfig` is commented in and the `QuestConfig` is commented out and adapt your USB IDs to
it. In simulation `franka.py` still publishes the scene, so you can watch it in the headset or in a desktop
browser with `?role=viewer`.

## Troubleshooting

- **"Your connection is not private" in the Quest browser.** Expected with the self-signed certificate: choose
  "Advanced" and proceed. If the warning comes back every time, the PC got a new certificate, e.g. because
  `~/.rcs/webxr` was deleted. Over USB use `WEBXR_TLS = False` and `http://localhost:8443/` instead.
- **The page does not load.** The PC and the Quest must be on the same network and able to reach each other
  (some guest and campus Wi-Fi networks isolate clients). Check that `MQ3_ADDR` is the PC's address on that
  network, that the script is running, and that a firewall allows TCP port 8443 (`sudo ufw allow 8443/tcp`).
- **"Enter AR" is disabled.** It needs a connection, the operator role (next point) and WebXR, which the browser
  only offers on HTTPS or `http://localhost`: a page opened as `http://<ip>:8443/` gets no AR, use `https://` or
  USB.
- **The page shows role "viewer" instead of "operator".** A viewer receives everything but cannot control the
  robot. Causes: the address has `?role=viewer`, or `?device=` names another device than the script's
  (`RCSNode`). Open the address without parameters. Viewers are not promoted when the operator leaves; reload
  the page.
- **The headset lost control when a second browser connected.** A new browser with the same device name takes
  over the operator role; the old page shows "Reconnect". Open other browsers with `?role=viewer`.
- **No video in the camera windows.** WebRTC runs directly between the PC and the headset, without relay
  servers: the headset must reach the PC on a non-loopback address of its network, and the firewall must
  allow incoming UDP from the headset (e.g. `sudo ufw allow from <quest-ip>`). The menu's "Status" section shows
  the video state.
- **The first start is slow.** The meshes are simplified once and cached in `~/.rcs/webxr/mesh_cache` (set
  `RCS_WEBXR_MESH_CACHE` to use another directory). Later starts are fast.
- **The alignment is gone in the next session.** Private windows do not keep the anchor ("Alignment will not
  persist"); clearing the browser's site data removes it too. Use a normal window.
- **The arm does not move although I hold the trigger.** See [When the robot holds](#when-the-robot-holds):
  close the menu, answer the tracking-reset pop-up, make sure the controller is tracked, then release and pull
  the trigger again.
