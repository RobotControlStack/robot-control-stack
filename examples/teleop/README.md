# Franka Teleoperation

## Teleoperation with Meta Quest 3
Teleoperate your robot (optinally dual arm) with the Meta Quest

### How does it work?
In the script [`franka.py`](franka.py) we use the [IRIS platform](https://intuitive-robots.github.io/iris-project-page/index.html) to get controller poses from the meta quest.
With the relative space wrapper and the relative to configured origin setting theses poses are then apply to the robot in a delta fashion whenever the trigger button is pressed.
The buttons are used to start and stop data recording with the [`StorageWrapper`](robot-control-stack/python/rcs/envs/storage_wrapper.py).

### Installation
[Install RCS](https://robotcontrolstack.org/getting_started/index.html) and the [FR3 extension](https://robotcontrolstack.org/extensions/rcs_fr3.html) (the script is writte for the FR3 as example but can be easily adapted for other robots).
Install the IRIS APK on your quest following [these instructions](https://github.com/intuitive-robots/IRIS-Meta-Quest3) but use the APK from our fork released [here](https://github.com/RobotControlStack/IRIS-Meta-Quest3/releases/tag/rcsv0.7.x) to ensure compatibility (the official IRIS APK and our older `rcsv1` release are not compatible).
Finally, install [SimPub](https://github.com/intuitive-robots/SimPublisher) the IRIS python client by

```shell
pip install -r requirements.txt
git clone https://github.com/RobotControlStack/SimPublisher.git
cd SimPublisher
pip install -ve .
```

### Configuration

#### Teleoperating in sim

1. go to [`franka.py`](franka.py) and set `ROBOT_INSTANCE = RobotPlatform.SIMULATION`

#### Teleoperating a real robot
Note that dual arm is only supported for a aloha like setup where the robot face each other (for more advanced setups you need to change the transformation between the robots yourself).
1. put your robots into FCI mode
2. go to [`franka.py`](franka.py), set `ROBOT_INSTANCE = RobotPlatform.HARDWARE` and set your IP addresses of your robots. Remove the left robot if you only have one.


### Running
1. Make sure your computer and quest is in the same subnetwork and they can ping each other.
2. Check your local machine IP using `ip addr` in the terminal and note the IP address of the network interface in the same subnet as your Quest (e.g. `192.168.1.x` or `10.42.0.1`). Replace it in `examples/teleop/franka.py`: `MQ3_ADDR = "<your_pc_ip>"`
3. Start IRIS meta quest app on your quest (it should be located in the Library under "Unknown Sources" after installation)
4. Run the [`quest_align_frame.py`](quest_align_frame.py) script once. Navigate to the link printed on the top likely [http://127.0.0.1:5000](http://127.0.0.1:5000).
    - click scan
    - your meta quest should show up
    - click change name and type "RCSNode" and click ok (this needs to be done only once)
    - restart both the app and the script
    - the script should now print a bunch of numbers (the controller poses) which means the connection is working
5. Put on your quest (don't remove it until done with teleop, otherwise the axis might change and you need to recalibrate), you should see a white ball with coordinate axis somewhere in your room (red is x, green is y and blue is z)
6. Use the right controller to change the orientation of the coordinate axis to fit your right robot (for franka: x front, y left, z up)
7. Click the "teleportation scene" button on the still open website
8. Cancel the script
9. Start the teleoperation script [`franka.py`](franka.py) and enjoy.


## Teleoperation of a YAM with Meta Quest 3
[`yam.py`](yam.py) is the same setup for a single [YAM](https://robotcontrolstack.org/extensions/rcs_yam) arm.
Follow the quest steps above, they are identical, and align the coordinate axis to the arm base (x front, y left, z up).
The arm follows the right controller, so keep `ROBOT_NAME = "right"` unless you also change the controller mapping.
1. install the [YAM extension](https://robotcontrolstack.org/extensions/rcs_yam) and bring up its CAN interface (`sudo ip link set can0 up type can bitrate 1000000`)
2. go to [`yam.py`](yam.py), set `ROBOT_INSTANCE = RobotPlatform.HARDWARE` and set `CAN_CHANNEL` to your interface, or keep `RobotPlatform.SIMULATION` to try it in sim first
3. to record RealSense cameras, install the [RealSense extension](https://robotcontrolstack.org/extensions/rcs_realsense) and put your camera serial numbers (`rs-enumerate-devices -s`) into `CAMERA_DICT`, or set it to `None` to run without cameras

## Teleoperation of a Rizon 4s duo with Meta Quest 3
[`rizon.py`](rizon.py) teleoperates two [Flexiv Rizon 4s](https://robotcontrolstack.org/extensions/rcs_flexiv) with Grav grippers.
The arms stand 30 cm apart in y and are each tilted by 45 degrees about x away from the other arm (right +45, left -45 degrees); actions are expressed in the shared frame between the two bases (x front, y left, z up), so align the quest coordinate axis to that frame.
1. install the [Flexiv extension](https://robotcontrolstack.org/extensions/rcs_flexiv), put both robots into auto mode and release the E-stops
2. go to [`rizon.py`](rizon.py), set `ROBOT_INSTANCE = RobotPlatform.HARDWARE`, the serial numbers in `ROBOT_SN` and the tool name of the gripper, or keep `RobotPlatform.SIMULATION` to try it in sim first (`rcs/rizon4s_duo`)
3. if your arms are mounted differently, adapt `ROBOT_TO_SHARED_BASE_FRAME` in the script

## Teleoperation of an ElRobot with its leader arm
[`elrobot.py`](elrobot.py) drives an [ElRobot](https://robotcontrolstack.org/extensions/rcs_elrobot) from its leader arm, in simulation or on hardware. Run all commands from the repository root.
1. install the [ElRobot extension](https://robotcontrolstack.org/extensions/rcs_elrobot) and pynput (`pip install pynput`)
2. export both calibrations from NormaCore's station, then stop the station: `st3215-export-calibration --out calibration --name <FOLLOWER_SERIAL>=elrobot --name <LEADER_SERIAL>=elrobot_leader`
3. go to [`elrobot.py`](elrobot.py) and set `LEADER_PORT`. For hardware set `ROBOT_INSTANCE = RobotPlatform.HARDWARE` and `FOLLOWER_PORT`. For the wrist camera see [Wrist camera](../../extensions/rcs_elrobot/README.md#wrist-camera)
4. run `python examples/teleop/elrobot.py`, or `python examples/teleop/elrobot.py --record` to record every episode to `DATASET_PATH`
5. press `s` to sync the follower to the leader (3 s) and follow, `space` to start recording, `x` to mark a success or `r` a failure (both save the episode and reset), Ctrl+C once to end (on hardware the arm sinks to rest over 3 s first)

## Teleoperation of an SO101 with its leader arm
[`so101.py`](so101.py) drives an [SO101](https://robotcontrolstack.org/extensions/rcs_so101) from its leader arm, in simulation or on hardware. Run all commands from the repository root.
1. install the [SO101 extension](https://robotcontrolstack.org/extensions/rcs_so101) and pynput (`pip install pynput`)
2. put the calibrations of both arms into one directory as `<id>.json`, files from `lerobot-calibrate` work unchanged, or calibrate with `python -m rcs_so101.calibrate`
3. run `python examples/teleop/so101.py --leader-port <LEADER_PORT> --calibration-dir <DIR> --leader-id <LEADER_ID>` for simulation, add `--hardware --follower-port <FOLLOWER_PORT> --follower-id <FOLLOWER_ID>` for the follower arm and `--record` to record every episode
4. press `s` to sync the follower to the leader (3 s) and follow, `space` to start recording, `x` to mark a success or `r` a failure (both save the episode and reset), Ctrl+C to end (on hardware the follower moves home first)

## Teleoperation with Franka GELLO Duo
Teleoperate your Franka Duo using the [Franka GELLO Duo](https://franka.de/de-de/product-prototypes).
Install dependencies via
```shell
pip install -r requirements.txt
```
and make sure the `GelloConfig` is commented in and the `QuestConfig` is commented out and adapt your USB IDs to it.
GELLO has no buttons, the keyboard gives the commands: `s` syncs the robots to GELLO, `space` starts recording, `x` marks a success and `r` a failure (both save the episode and reset). The keys can be changed with `GelloConfig(keys=KeyboardKeys(...))` from `rcs.operator.keyboard`.