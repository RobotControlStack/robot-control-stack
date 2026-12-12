"""The Meta Quest 3 as an XR device, with the interface of SimPublisher's ``MetaQuest3``.

``MetaQuest3(device_name)`` attaches to the process-wide WebXR server and reads the operator browser's
``input``. The calls the RCS teleop scripts make keep working: ``get_controller_data()``,
``get_hand_tracking_data()``, ``register_button_press_event()``, ``register_trigger_press_event()``,
``register_trigger_release_event()``, ``wait_for_connection()``, ``disconnect()`` and ``connected``. The data is
a typed :class:`~rcs.operator.controller_data.ControllerData` instead of SimPublisher's dictionary;
``data.as_simpub_dict()`` gives the dictionary for code that is not migrated yet.

**Hold rules** (protocol README, section 8.3). The device makes the robot hold, i.e. ``get_controller_data()``
returns ``None`` or reports the index triggers as released, while

* no operator is connected, or no ``input`` arrived for ``stale_input_timeout`` seconds: ``None``;
* there is no XR session (before ``xr_entered``, after ``xr_exited``), the session is ``hidden``, the menu is
  open, or a tracking reset is pending (``tracking_reset`` until ``reset_acknowledged``): both index triggers
  read 0;
* a controller is not tracked: that hand's index trigger reads 0.

After any hold ends, the data is delivered once more with the index triggers released (per hand), so an
operator that clutches on the index trigger lets go and grabs again instead of jumping to where the controller
went meanwhile. "Delivered" means returned by ``get_controller_data()``, so a reader that polls slower than the
headset sends still sees the release. Press and release callbacks see the same rules packet by packet: the
first ``input`` after a hold has its index triggers released. Button press callbacks do not fire while the
whole controller holds (no XR session, hidden, menu open, reset pending), so that a button used in the menu
does not start a recording.

**Feedback.** :meth:`MetaQuest3.report` shows recording state and the last command in the headset's status line
and vibrates the controllers on start (1 pulse), success (2) and failure (3).
"""

import enum
import logging
import time
from collections.abc import Callable
from dataclasses import replace
from typing import Any, Literal

from rcs.operator.controller_data import (
    BUTTON_NAMES,
    HAND_NAMES,
    ControllerData,
    HandName,
)
from rcs_webxr import protocol
from rcs_webxr.server import ClientInfo, WebXRServer
from rcs_webxr.types import Command, Hand, HapticCommand, StatusInfo
from rcs_webxr.xr_device.xr_device import XRDevice

__all__ = [
    "COMMAND_HAPTICS",
    "TRIGGER_PRESS_THRESHOLD",
    "TRIGGER_RELEASE_THRESHOLD",
    "HoldReason",
    "MetaQuest3",
    "TriggerType",
]

logger = logging.getLogger(__name__)

TriggerType = Literal["hand_trigger", "index_trigger"]
TRIGGER_NAMES: tuple[TriggerType, ...] = ("index_trigger", "hand_trigger")
_SIMPUB_TRIGGER_ORDER: tuple[TriggerType, ...] = ("hand_trigger", "index_trigger")
#: A trigger press event fires when the value rises above this after being below it (as in SimPublisher).
TRIGGER_PRESS_THRESHOLD = 0.9
#: A trigger release event fires when the value falls below this after being above it (as in SimPublisher).
TRIGGER_RELEASE_THRESHOLD = 0.1

#: Vibration for each recording command: start 1 pulse, success 2, failure 3.
COMMAND_HAPTICS: dict[Command, HapticCommand] = {
    "start": HapticCommand(hand="both", strength=0.6, duration=0.12, pulses=1, gap=0.0),
    "success": HapticCommand(hand="both", strength=0.6, duration=0.1, pulses=2, gap=0.1),
    "failure": HapticCommand(hand="both", strength=0.8, duration=0.1, pulses=3, gap=0.1),
}


class HoldReason(enum.Enum):
    """Why the whole controller holds (index triggers released)."""

    NO_XR_SESSION = "no XR session"
    HIDDEN = "session hidden"
    MENU_OPEN = "menu open"
    RESET_PENDING = "tracking reset not acknowledged"


Callback = Callable[[], Any]


class MetaQuest3(XRDevice):
    """Controller input of the operator's Meta Quest 3 browser; see the module documentation.

    Args:
        device_name: the device name the page sends in ``hello`` (``RCSNode`` by default).
        server: the server to attach to; by default the process-wide one (:func:`rcs_webxr.server.get_server`).
        clock: monotonic clock in seconds, for tests.
        stale_input_timeout: seconds without ``input`` until the device reports no data; by default the
            server's ``settings.stale_input_timeout`` (0.2 s).
    """

    def __init__(
        self,
        device_name: str = "RCSNode",
        *,
        server: WebXRServer | None = None,
        clock: Callable[[], float] = time.monotonic,
        stale_input_timeout: float | None = None,
    ) -> None:
        self.button_press_event: dict[str, list[Callback]] = {name: [] for name in BUTTON_NAMES}
        self.left_trigger_press_event: dict[str, list[Callback]] = {name: [] for name in TRIGGER_NAMES}
        self.left_trigger_release_event: dict[str, list[Callback]] = {name: [] for name in TRIGGER_NAMES}
        self.right_trigger_press_event: dict[str, list[Callback]] = {name: [] for name in TRIGGER_NAMES}
        self.right_trigger_release_event: dict[str, list[Callback]] = {name: [] for name in TRIGGER_NAMES}
        self._latest: ControllerData | None = None
        self._arrival: float | None = None
        self._last_event_data: ControllerData | None = None
        self._release_on_get = dict.fromkeys(HAND_NAMES, True)
        self._release_on_event = dict.fromkeys(HAND_NAMES, True)
        self._xr = False
        self._hidden = False
        self._menu_open = False
        self._reset_pending = False
        super().__init__("Meta Quest 3", device_name, server=server, clock=clock)
        self.stale_input_timeout = (
            stale_input_timeout if stale_input_timeout is not None else self.server.settings.stale_input_timeout
        )
        self._subscribe(self.server.on_message(protocol.Input, self._on_input))
        self._subscribe(self.server.on_message(protocol.Session, self._on_session))

    # -----------------------------------------------------------------------------------------------------------
    # SimPublisher interface
    # -----------------------------------------------------------------------------------------------------------

    def get_controller_data(self) -> ControllerData | None:
        """The newest controller data with the hold rules applied, or ``None`` while there is none."""
        with self._lock:
            data = self._latest
            if not self._running or self._operator is None or data is None or self._arrival is None:
                return None
            if self.clock() - self._arrival > self.stale_input_timeout:
                self._hold_all(self._release_on_get)
                return None
            holding = self.hold_reason() is not None
            released: list[HandName] = []
            for hand in HAND_NAMES:
                if holding or not data.hand(hand).tracked:
                    self._release_on_get[hand] = True
                    released.append(hand)
                elif self._release_on_get[hand]:
                    self._release_on_get[hand] = False  # delivered released once after the hold
                    released.append(hand)
            return _release_index_triggers(data, released)

    def get_hand_tracking_data(self) -> Any:
        """Hand tracking is not supported yet; always ``None`` (SimPublisher returns ``None`` until data came).

        A later version returns typed hand data here.
        """
        return None

    def register_button_press_event(self, button: str, callback: Callback) -> None:
        """Calls ``callback()`` when ``button`` ("A", "B", "X" or "Y") goes from released to pressed."""
        if button not in self.button_press_event:
            msg = f"unknown button {button!r}, expected one of {', '.join(BUTTON_NAMES)}"
            raise ValueError(msg)
        with self._lock:
            self.button_press_event[button].append(callback)

    def register_trigger_press_event(self, trigger: TriggerType, hand: str, callback: Callback) -> None:
        """Calls ``callback()`` when ``trigger`` of ``hand`` rises above 0.9 from below 0.9."""
        events = self._trigger_events(trigger, hand, self.left_trigger_press_event, self.right_trigger_press_event)
        with self._lock:
            events.append(callback)

    def register_trigger_release_event(self, trigger: TriggerType, hand: str, callback: Callback) -> None:
        """Calls ``callback()`` when ``trigger`` of ``hand`` falls below 0.1 from above 0.1."""
        events = self._trigger_events(trigger, hand, self.left_trigger_release_event, self.right_trigger_release_event)
        with self._lock:
            events.append(callback)

    @staticmethod
    def _trigger_events(
        trigger: str, hand: str, left: dict[str, list[Callback]], right: dict[str, list[Callback]]
    ) -> list[Callback]:
        if hand not in HAND_NAMES:
            msg = f"Invalid hand {hand!r}, expected 'left' or 'right'"
            raise ValueError(msg)
        if trigger not in TRIGGER_NAMES:
            msg = f"unknown trigger {trigger!r}, expected 'index_trigger' or 'hand_trigger'"
            raise ValueError(msg)
        return (left if hand == "left" else right)[trigger]

    # -----------------------------------------------------------------------------------------------------------
    # feedback to the headset
    # -----------------------------------------------------------------------------------------------------------

    def report(
        self,
        *,
        recording: bool | None = None,
        command: Command | None = None,
        text: str | None = None,
        haptic: bool = True,
    ) -> None:
        """Updates the headset's status line; fields left ``None`` keep their value.

        With a ``command`` ("start", "success" or "failure") the controllers also vibrate (1, 2 or 3 pulses)
        unless ``haptic`` is false. The status is shown to every browser, also ones that connect later.
        """
        current = self.server.status
        status = StatusInfo(
            recording=current.recording if recording is None else recording,
            last_command=current.last_command if command is None else command,
            text=current.text if text is None else text,
        )
        self.send_status(status)
        if command is not None and haptic:
            self.send_haptic(COMMAND_HAPTICS[command])

    def send_status(self, status: StatusInfo) -> None:
        """Sends ``status`` to every browser and keeps it for browsers that connect later."""
        self.server.publish_status(status)

    def send_haptic(self, command: HapticCommand) -> None:
        """Vibrates the operator's controllers."""
        self.server.send_haptic(protocol.Haptic(haptic=command))

    def vibrate(
        self, hand: Hand = "both", strength: float = 0.5, duration: float = 0.1, pulses: int = 1, gap: float = 0.1
    ) -> None:
        """Vibrates ``hand`` ("left", "right" or "both"): ``pulses`` pulses of ``duration`` s, ``gap`` s apart."""
        self.send_haptic(HapticCommand(hand=hand, strength=strength, duration=duration, pulses=pulses, gap=gap))

    # -----------------------------------------------------------------------------------------------------------
    # hold state
    # -----------------------------------------------------------------------------------------------------------

    def hold_reason(self) -> HoldReason | None:
        """Why the whole controller holds right now, or ``None`` (stale input and tracking are not included)."""
        with self._lock:
            if not self._xr:
                return HoldReason.NO_XR_SESSION
            if self._hidden:
                return HoldReason.HIDDEN
            if self._menu_open:
                return HoldReason.MENU_OPEN
            if self._reset_pending:
                return HoldReason.RESET_PENDING
            return None

    @staticmethod
    def _hold_all(pending: dict[HandName, bool]) -> None:
        for hand in HAND_NAMES:
            pending[hand] = True

    def _operator_changed(self, client: ClientInfo | None) -> None:
        with self._lock:
            # a new page starts without a session; the data of an earlier connection is not used
            self._latest = None
            self._arrival = None
            self._last_event_data = None
            self._xr = self._hidden = self._menu_open = self._reset_pending = False
            self._hold_all(self._release_on_get)
            self._hold_all(self._release_on_event)

    def _on_session(self, client: ClientInfo, msg: protocol.Session) -> None:
        if not self._is_operator(client):
            return
        event = msg.event
        with self._lock:
            if event == "xr_entered":
                self._xr, self._hidden, self._menu_open, self._reset_pending = True, False, False, False
            elif event == "xr_exited":
                self._xr, self._hidden, self._menu_open, self._reset_pending = False, False, False, False
            elif event == "hidden":
                self._hidden = True
            elif event == "visible":
                self._hidden = False
            elif event == "menu_opened":
                self._menu_open = True
            elif event == "menu_closed":
                self._menu_open = False
            elif event == "tracking_reset":
                self._reset_pending = True
            elif event == "reset_acknowledged":
                self._reset_pending = False
            reason = self.hold_reason()
            if reason is not None:
                self._hold_all(self._release_on_get)
                self._hold_all(self._release_on_event)
        if event == "tracking_reset":
            logger.warning(
                "%r: tracking was reset in the headset, the robot frame may have moved; holding until the operator "
                "answers the pop-up",
                self.device_name,
            )
        elif event == "reset_acknowledged":
            logger.info("%r: tracking reset acknowledged (%s)", self.device_name, msg.reset_answer)
        else:
            logger.info("%r: session event %s", self.device_name, event)
        if reason is not None:
            logger.info("%r: holding (%s)", self.device_name, reason.value)

    def _on_input(self, client: ClientInfo, msg: protocol.Input) -> None:
        if not self._is_operator(client):
            return
        data = msg.to_controller_data()
        now = self.clock()
        with self._lock:
            if self._arrival is not None and now - self._arrival > self.stale_input_timeout:
                self._hold_all(self._release_on_get)
                self._hold_all(self._release_on_event)
            self._latest = data
            self._arrival = now
            holding = self.hold_reason() is not None
            released: list[HandName] = []
            for hand in HAND_NAMES:
                if holding or not data.hand(hand).tracked:
                    self._release_on_get[hand] = True
                    self._release_on_event[hand] = True
                    released.append(hand)
                elif self._release_on_event[hand]:
                    self._release_on_event[hand] = False
                    released.append(hand)
            current = _release_index_triggers(data, released)
            previous, self._last_event_data = self._last_event_data, current
            callbacks = self._edge_callbacks(previous, current, buttons=not holding) if previous is not None else []
        for callback in callbacks:
            try:
                callback()
            except Exception:
                logger.exception("MetaQuest3 callback %r failed", callback)

    def _edge_callbacks(self, previous: ControllerData, current: ControllerData, *, buttons: bool) -> list[Callback]:
        callbacks: list[Callback] = []
        if buttons:
            for button, registered in self.button_press_event.items():
                if current.buttons.pressed(button) and not previous.buttons.pressed(button):
                    callbacks.extend(registered)
        sides = (
            ("left", self.left_trigger_press_event, self.left_trigger_release_event),
            ("right", self.right_trigger_press_event, self.right_trigger_release_event),
        )
        # in SimPublisher's order: per hand, first the press events, then the release events
        for hand, press, release in sides:
            now, before = current.hand(hand), previous.hand(hand)
            for trigger in _SIMPUB_TRIGGER_ORDER:
                if (
                    getattr(now, trigger) > TRIGGER_PRESS_THRESHOLD
                    and getattr(before, trigger) < TRIGGER_PRESS_THRESHOLD
                ):
                    callbacks.extend(press[trigger])
            for trigger in _SIMPUB_TRIGGER_ORDER:
                if (
                    getattr(now, trigger) < TRIGGER_RELEASE_THRESHOLD
                    and getattr(before, trigger) > TRIGGER_RELEASE_THRESHOLD
                ):
                    callbacks.extend(release[trigger])
        return callbacks


def _release_index_triggers(data: ControllerData, hands: list[HandName]) -> ControllerData:
    if not hands:
        return data
    left = replace(data.left, index_trigger=0.0) if "left" in hands else data.left
    right = replace(data.right, index_trigger=0.0) if "right" in hands else data.right
    return replace(data, left=left, right=right)
