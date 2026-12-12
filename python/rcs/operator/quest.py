import copy
import logging
import threading
from collections.abc import Callable, Container, Mapping
from dataclasses import dataclass, field
from time import sleep
from typing import Any

import numpy as np
from rcs._core.common import Pose
from rcs.envs.base import ArmWithGripper, ControlMode, RelativeTo
from rcs.operator.controller_data import ControllerData
from rcs.operator.interface import BaseOperator, BaseOperatorConfig, TeleopCommands
from rcs.sim.sim import Sim
from rcs.utils import SimpleFrameRate

logger = logging.getLogger(__name__)

_INSTALL_HINT = (
    "QuestOperator needs the rcs_webxr extension (the WebXR teleoperation app). Install it with "
    "`pip install -e extensions/rcs_webxr` from the RCS repository."
)

# The headset device class. ``None`` means rcs_webxr's ``MetaQuest3``, which is imported on first use so that
# this module imports without the extension. Tests replace it with a fake that takes the device name.
MetaQuest3: Any = None


def _import_webxr_device() -> tuple[Callable[..., Any], Any]:
    """rcs_webxr's ``get_server`` and ``MetaQuest3``; a clear ImportError if the extension is missing."""
    try:
        from rcs_webxr.server import get_server
        from rcs_webxr.xr_device.meta_quest3 import MetaQuest3 as WebXRMetaQuest3
    except ImportError as e:
        raise ImportError(_INSTALL_HINT) from e
    return get_server, WebXRMetaQuest3


def _import_video_streamer_manager() -> Any:
    """rcs_webxr's ``VideoStreamerManager``; a clear ImportError if the extension is missing."""
    try:
        from rcs_webxr.core.video_streamer import VideoStreamerManager
    except ImportError as e:
        raise ImportError(_INSTALL_HINT) from e
    return VideoStreamerManager


class QuestOperator(BaseOperator):

    control_mode = (ControlMode.CARTESIAN_TQuat, RelativeTo.CONFIGURED_ORIGIN)
    controller_names: list[str] = ["left", "right"]  # noqa: RUF012

    def __init__(self, config: "QuestConfig", sim: Sim | None = None):
        super().__init__(config, sim)
        self.config: QuestConfig

        self._resource_lock = threading.Lock()
        self._cmd_lock = threading.Lock()

        self._start_btn = "A"
        self._stop_btn = "B"
        self._unsuccessful_btn = "Y"

        self._prev_data: ControllerData | None = None
        self._exit_requested = False
        self._grp_pos = {key: 1.0 for key in self.controller_names}  # start with opened gripper
        self._last_controller_pose = {key: Pose() for key in self.controller_names}
        self._offset_pose = {key: Pose() for key in self.controller_names}
        # Set by reset_operator_state(): the next sample treats the previous index triggers as released, so a
        # trigger still held across an env reset counts as a new press (re-clutch) instead of continuing the old one.
        self._reclutch = {key: False for key in self.controller_names}

        self._commands = TeleopCommands()
        self._reset_origin_to_current()

        self._step_env = False
        self._set_frame = {key: Pose() for key in self.controller_names}
        self._video_stream_manager: Any = None
        self._video_streamers: dict[str, Any] = {}
        self._video_errors_logged: set[str] = set()
        # The headset connects to the process-wide rcs_webxr server on config.mq3_addr. In simulation the scene is
        # published by a MujocoPublisher; on hardware nothing is published and the operator sees the real robot.
        self._reader = self._open_device()

    def _open_device(self) -> Any:
        device_class = MetaQuest3
        if device_class is None:
            get_server, device_class = _import_webxr_device()
            server = get_server(self.config.mq3_addr, self.config.port, tls=self.config.tls)
            server.announce()
        return device_class("RCSNode")

    def _reset_origin_to_current(self, controller: str | None = None):
        with self._cmd_lock:
            if controller is None:
                self._commands.reset_origin_to_current = {key: True for key in self.controller_names}
            else:
                self._commands.reset_origin_to_current[controller] = True

    def _reset_state(self):
        with self._resource_lock:
            for controller in self.controller_names:
                self._offset_pose[controller] = Pose()
                self._last_controller_pose[controller] = Pose()
                self._grp_pos[controller] = 1
                self._reclutch[controller] = True

    def _swap_controller_input(self, input_data: ControllerData) -> ControllerData:
        if not self.config.switched_left_right:
            return input_data
        return input_data.swapped_hands()

    @staticmethod
    def _to_controller_data(raw: Any) -> ControllerData | None:
        """Accepts what the reader returns: None, typed ControllerData or a SimPublisher/IRIS packet dict."""
        if raw is None or isinstance(raw, ControllerData):
            return raw
        if isinstance(raw, Mapping):
            return ControllerData.from_simpub_dict(raw)
        msg = f"unsupported controller data of type {type(raw).__name__}"
        raise TypeError(msg)

    def consume_commands(self) -> TeleopCommands:
        # must be threadsafe
        with self._cmd_lock:
            cmds = copy.copy(self._commands)
            self._commands = TeleopCommands()
            return cmds

    def reset_operator_state(self):
        """Resets the hardware offsets when the environment resets."""
        self._reset_state()
        self._reset_origin_to_current()

    def consume_action(self) -> dict[str, ArmWithGripper]:
        transforms = {}
        with self._resource_lock:
            for controller in self.controller_names:
                transform = Pose(
                    translation=(
                        self._last_controller_pose[controller].translation()  # type: ignore
                        - self._offset_pose[controller].translation()
                    ),
                    quaternion=(
                        self._last_controller_pose[controller] * self._offset_pose[controller].inverse()
                    ).rotation_q(),
                )

                set_axes = Pose(quaternion=self._set_frame[controller].rotation_q())

                transform = set_axes.inverse() * transform * set_axes
                if not self.config.include_rotation:
                    transform = Pose(translation=transform.translation())  # identity rotation
                transforms[controller] = ArmWithGripper(
                    tquat=np.concatenate([transform.translation(), transform.rotation_q()]),
                    gripper=np.array([self._grp_pos[controller]]),
                )
        return transforms

    def set_camera(self, observation: dict) -> None:
        if not self.config.display_cameras:
            return
        frames = observation.get("frames")
        if not isinstance(frames, dict):
            return

        if self._video_stream_manager is None:
            # camera windows in the headset, on the same rcs_webxr server as the device
            manager_class = _import_video_streamer_manager()
            self._video_stream_manager = manager_class(self.config.mq3_addr, port=self.config.port, tls=self.config.tls)

        for camera_name, camera_data in frames.items():
            if not isinstance(camera_data, dict) or "rgb" not in camera_data:
                continue
            rgb = camera_data["rgb"]
            if not isinstance(rgb, dict) or "data" not in rgb:
                continue
            frame = rgb["data"]
            try:
                if camera_name not in self._video_streamers:
                    height, width = frame.shape[:2]
                    stream_topic = self._get_stream_topic_name(camera_name, frames)
                    self._video_streamers[camera_name] = self._video_stream_manager.create_streamer(
                        stream_topic, width, height
                    )
                self._video_streamers[camera_name].update_cv_image(frame[:, :, ::-1])
            except Exception:
                # a camera window must never stop teleoperation
                if camera_name not in self._video_errors_logged:
                    self._video_errors_logged.add(camera_name)
                    logger.exception("could not show camera %r in the headset", camera_name)

    @staticmethod
    def _get_stream_topic_name(camera_name: str, camera_names: Container[str] = ()) -> str:
        """The video topic of a camera: ``<name>_camera``, or ``<name>_camera_left``/``_right`` for the two eyes of
        a stereo camera, which the headset shows as one stereo window ``<name>``.

        The eyes are ``<name>_left`` and ``<name>_right``, or ``<name>`` and ``<name>_right`` as the ZED extension
        names them with ``include_right`` (``camera_names`` are all cameras of the observation).
        """
        if not camera_name.endswith(("_left", "_right")) and f"{camera_name}_right" in camera_names:
            return f"{camera_name}_camera_left"
        if camera_name.endswith("_left"):
            return f"{camera_name[:-len('_left')]}_camera_left"
        if camera_name.endswith("_right"):
            return f"{camera_name[:-len('_right')]}_camera_right"
        return f"{camera_name}_camera"

    def close(self):
        self._reader.disconnect()
        self._exit_requested = True
        # not from the operator thread itself (it would wait for itself), and not before start()
        if self.ident is not None and threading.current_thread() is not self:
            self.join()

    def run(self):
        rate_limiter = SimpleFrameRate(self.config.read_frequency, "teleop readout")
        warning_raised = False
        invalid_reported = False

        while not self._exit_requested:
            raw_data = self._reader.get_controller_data()
            try:
                input_data = self._to_controller_data(raw_data)
            except (TypeError, ValueError) as e:
                # keep the current state, as for a missing packet, instead of ending the thread
                if not invalid_reported:
                    logger.error("[Quest Reader] dropping invalid controller packet: %s", e)
                    invalid_reported = True
                rate_limiter()
                continue
            invalid_reported = False

            if input_data is None:
                if not warning_raised:
                    logger.warning("[Quest Reader] packets empty")
                    warning_raised = True
                sleep(0.5)
                continue

            if warning_raised:
                logger.warning("[Quest Reader] packets arriving again")
                warning_raised = False

            self._process(input_data)
            rate_limiter()

    def _process(self, input_data: ControllerData) -> None:
        """Updates commands, poses and grippers from one controller sample."""
        input_data = self._swap_controller_input(input_data)
        prev_data = self._prev_data

        # === Update Semantic Commands ===
        reports: list[tuple[bool, str]] = []  # (recording, command) to show in the headset
        with self._cmd_lock:
            if self._rising_edge(input_data, prev_data, self._start_btn):
                self._commands.record = True
                reports.append((True, "start"))

            if self._rising_edge(input_data, prev_data, self._stop_btn):
                self._commands.success = True
                reports.append((False, "success"))  # the env resets, which ends the recording

            if self._rising_edge(input_data, prev_data, self._unsuccessful_btn):
                self._commands.failure = True
                reports.append((False, "failure"))
        for recording, command in reports:
            self._report(recording, command)

        # === Update Poses & Grippers ===
        for controller in self.controller_names:
            hand = input_data.hand(controller)
            last_controller_pose = Pose(
                translation=np.array(hand.pos),
                quaternion=np.array(hand.rot),
            )
            # if controller == "left":
            #     last_controller_pose = (
            #         Pose(translation=np.array([0, 0, 0]), rpy=RPY(roll=0, pitch=0, yaw=np.deg2rad(180)))  # type: ignore
            #         * last_controller_pose
            #     )

            trigger_pressed = hand.index_trigger > 0.5
            released = False
            # One lock section from reading the re-clutch flag to writing the poses, so that a concurrent
            # reset_operator_state() either happens before (and this sample re-clutches) or after (and the next does).
            with self._resource_lock:
                # after a reset the previous trigger counts as released: a still-held trigger is a new press
                reclutch = self._reclutch[controller]
                self._reclutch[controller] = False
                prev_trigger_pressed = (
                    not reclutch and prev_data is not None and prev_data.hand(controller).index_trigger > 0.5
                )

                if trigger_pressed and not prev_trigger_pressed:
                    # trigger just pressed (first data sample with button pressed)
                    self._offset_pose[controller] = last_controller_pose
                    self._last_controller_pose[controller] = last_controller_pose

                elif not trigger_pressed and prev_trigger_pressed:
                    self._last_controller_pose[controller] = Pose()
                    self._offset_pose[controller] = Pose()
                    released = True

                elif trigger_pressed:
                    # button is pressed
                    self._last_controller_pose[controller] = last_controller_pose

                # hand trigger pulled (1) closes the gripper; RCS uses 1 for open and 0 for closed
                self._grp_pos[controller] = 1.0 - hand.hand_trigger
            if released:
                self._reset_origin_to_current(controller)

        self._prev_data = input_data

    def _report(self, recording: bool, command: str) -> None:
        """Shows the recording state and the command in the headset (status line and vibration).

        Readers without ``report`` (e.g. test fakes) are skipped; a failing report never stops
        the operator thread.
        """
        report = getattr(self._reader, "report", None)
        if not callable(report):
            return
        try:
            report(recording=recording, command=command)
        except Exception:
            logger.exception("[Quest Reader] could not report %r to the headset", command)

    @staticmethod
    def _rising_edge(data: ControllerData, prev_data: ControllerData | None, button: str) -> bool:
        return data.buttons.pressed(button) and (prev_data is None or not prev_data.buttons.pressed(button))


@dataclass(kw_only=True)
class QuestConfig(BaseOperatorConfig):
    operator_class: type[BaseOperator] = field(default=QuestOperator)
    include_rotation: bool = True
    mq3_addr: str = "10.42.0.1"
    switched_left_right: bool = False
    display_cameras: bool = True
    port: int = 8443
    """Port of the rcs_webxr server (page and WebSocket); only used if the server does not run yet."""
    tls: bool = True
    """Serve the page over HTTPS with a self-signed certificate (needed for WebXR, except through adb reverse)."""
