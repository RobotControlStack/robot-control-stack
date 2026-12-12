"""MetaQuest3 hold rules, callbacks and feedback, driven deterministically with a fake clock."""

import dataclasses
import functools
import logging
import threading
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import pytest
from rcs.operator.controller_data import ControllerData
from rcs_webxr import protocol
from rcs_webxr.server import ClientInfo, WebXRServer, get_server, reset_server
from rcs_webxr.testing import neutral_controller_data
from rcs_webxr.types import HapticCommand, StatusInfo
from rcs_webxr.xr_device.meta_quest3 import COMMAND_HAPTICS, HoldReason, MetaQuest3


class FakeClock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt


def client(client_id: int = 1, role: str = "operator", device_name: str = "RCSNode") -> ClientInfo:
    return ClientInfo(
        client_id=client_id,
        role=role,  # type: ignore[arg-type]
        device_name=device_name,
        remote_address="127.0.0.1:1",
        xr_available=True,
        connected_at=0.0,
    )


class Driver:
    """Feeds a MetaQuest3 what the server would, without sockets."""

    def __init__(self, device: MetaQuest3, clock: FakeClock) -> None:
        self.device = device
        self.clock = clock
        self.op = client()
        self.data = neutral_controller_data()
        self.seq = 0

    def connect(self, info: ClientInfo | None = None) -> None:
        self.op = info or self.op
        self.device._on_connection(self.op, True)

    def disconnect(self) -> None:
        self.device._on_connection(self.op, False)

    def session(self, event: Any, answer: Any = None, sender: ClientInfo | None = None) -> None:
        self.device._on_session(sender or self.op, protocol.Session(event=event, reset_answer=answer, timestamp=0.0))

    def send(self, sender: ClientInfo | None = None, dt: float = 0.01, **hands: dict[str, Any]) -> None:
        self.clock.advance(dt)
        for hand, fields in hands.items():
            state = dataclasses.replace(self.data.hand(hand), **fields)
            if hand == "left":
                self.data = dataclasses.replace(self.data, left=state)
            else:
                self.data = dataclasses.replace(self.data, right=state)
        msg = protocol.Input.from_controller_data(dataclasses.replace(self.data, seq=self.seq))
        self.seq += 1
        self.device._on_input(sender or self.op, msg)

    def hand(self, hand: str, **fields: Any) -> None:
        self.send(**{hand: fields})  # type: ignore[arg-type]

    def buttons(self, **pressed: bool) -> None:
        self.data = dataclasses.replace(self.data, buttons=dataclasses.replace(self.data.buttons, **pressed))
        self.send()

    def triggers(self) -> tuple[float, float] | None:
        data = self.device.get_controller_data()
        return None if data is None else (data.left.index_trigger, data.right.index_trigger)

    def ready(self) -> None:
        """Operator connected, in XR, both index triggers held, and the release after connecting consumed."""
        self.connect()
        self.session("xr_entered")
        self.send(left={"index_trigger": 1.0}, right={"index_trigger": 1.0})
        assert self.triggers() == (0.0, 0.0)  # first data after the hold of "not connected"
        assert self.triggers() == (1.0, 1.0)


@pytest.fixture()
def server(tmp_path: Path) -> WebXRServer:
    # never started: the tests call the device's handlers directly
    return WebXRServer("127.0.0.1", 0, tls=False, web_root=tmp_path)


@pytest.fixture()
def clock() -> FakeClock:
    return FakeClock()


@pytest.fixture()
def device(server: WebXRServer, clock: FakeClock) -> Iterator[MetaQuest3]:
    quest = MetaQuest3("RCSNode", server=server, clock=clock)
    yield quest
    quest.disconnect()


@pytest.fixture()
def drv(device: MetaQuest3, clock: FakeClock) -> Driver:
    return Driver(device, clock)


# ---------------------------------------------------------------------------------------------------------------
# connection
# ---------------------------------------------------------------------------------------------------------------


def test_no_data_before_operator_and_input(device: MetaQuest3, drv: Driver):
    assert not device.connected
    assert device.get_controller_data() is None
    drv.connect()
    assert device.connected
    assert device.get_controller_data() is None  # connected, but no input yet
    drv.send()
    data = device.get_controller_data()
    assert isinstance(data, ControllerData)
    assert data.seq == 0


def test_registers_device_name_and_stale_timeout(server: WebXRServer, device: MetaQuest3):
    assert server.device_name == "RCSNode"
    assert device.stale_input_timeout == server.settings.stale_input_timeout == 0.2
    assert device.device_type == "Meta Quest 3"
    device.disconnect()
    assert server.device_name is None
    device.disconnect()  # idempotent


def test_other_devices_viewers_and_other_clients_are_ignored(device: MetaQuest3, drv: Driver):
    drv.connect(client(1, device_name="Other"))
    assert not device.connected
    drv.connect(client(2, role="viewer"))
    assert not device.connected
    drv.connect(client(3))
    stranger = client(4)
    drv.send(sender=stranger)
    drv.session("xr_entered", sender=stranger)
    assert device.get_controller_data() is None
    drv.device._on_connection(stranger, False)  # not our operator: nothing changes
    assert device.connected
    drv.connect(client(3))  # announced twice: nothing changes
    assert device.connected


def test_operator_disconnect_returns_none(device: MetaQuest3, drv: Driver):
    drv.ready()
    drv.disconnect()
    assert not device.connected
    assert device.get_controller_data() is None


def test_wait_for_connection(device: MetaQuest3, drv: Driver):
    assert device.wait_for_connection(0.01) is False
    timer = threading.Timer(0.05, drv.connect)
    timer.start()
    assert device.wait_for_connection(5) is True
    timer.join()
    device.disconnect()
    assert device.wait_for_connection(0.01) is False


def test_attaches_to_an_operator_that_connected_first(
    server: WebXRServer, clock: FakeClock, monkeypatch: pytest.MonkeyPatch
):
    monkeypatch.setattr(WebXRServer, "operator", property(lambda _self: client(9)))
    quest = MetaQuest3("RCSNode", server=server, clock=clock)
    try:
        assert quest.connected
    finally:
        quest.disconnect()


def test_uses_shared_server_by_default(web_root: Path, cert_dir: Path):
    shared = get_server("127.0.0.1", 0, tls=False, web_root=web_root, cert_dir=cert_dir)
    first = MetaQuest3("RCSNode")
    second = MetaQuest3("RCSNode")
    try:
        assert first.server is shared
        assert second.server is shared
        with pytest.raises(ValueError, match="already serves device"):
            MetaQuest3("Other")
    finally:
        first.disconnect()
        second.disconnect()
        reset_server()


# ---------------------------------------------------------------------------------------------------------------
# hold rules (protocol README 8.3)
# ---------------------------------------------------------------------------------------------------------------


def test_stale_input_returns_none_then_releases(device: MetaQuest3, drv: Driver, clock: FakeClock):
    drv.ready()
    clock.advance(0.19)
    assert drv.triggers() == (1.0, 1.0)  # just before the timeout: still fresh
    clock.advance(0.02)
    assert device.get_controller_data() is None
    drv.send(dt=0.0)
    assert drv.triggers() == (0.0, 0.0)  # first data after the gap
    assert drv.triggers() == (1.0, 1.0)


def test_gap_between_packets_releases_even_without_a_read(drv: Driver):
    drv.ready()
    drv.send(dt=0.5)  # nobody called get_controller_data during the gap
    assert drv.triggers() == (0.0, 0.0)
    drv.send()
    assert drv.triggers() == (1.0, 1.0)


@pytest.mark.parametrize(
    ("start", "end", "reason"),
    [
        ("xr_exited", "xr_entered", HoldReason.NO_XR_SESSION),
        ("hidden", "visible", HoldReason.HIDDEN),
        ("menu_opened", "menu_closed", HoldReason.MENU_OPEN),
        ("tracking_reset", "reset_acknowledged", HoldReason.RESET_PENDING),
    ],
)
def test_session_holds(device: MetaQuest3, drv: Driver, start: str, end: str, reason: HoldReason):
    drv.ready()
    drv.session(start)
    assert device.hold_reason() is reason
    assert drv.triggers() == (0.0, 0.0)  # also before the next packet
    drv.send()
    data = device.get_controller_data()
    assert data is not None
    assert (data.left.index_trigger, data.right.index_trigger) == (0.0, 0.0)
    assert data.right.pos == drv.data.right.pos  # poses still flow
    drv.session(end, "frame_ok" if end == "reset_acknowledged" else None)
    assert device.hold_reason() is None
    assert drv.triggers() == (0.0, 0.0)  # delivered released once after the hold
    assert drv.triggers() == (1.0, 1.0)


def test_no_xr_session_before_xr_entered(device: MetaQuest3, drv: Driver):
    drv.connect()
    drv.send(right={"index_trigger": 1.0})
    assert device.hold_reason() is HoldReason.NO_XR_SESSION
    assert drv.triggers() == (0.0, 0.0)
    drv.session("xr_entered")
    assert drv.triggers() == (0.0, 0.0)
    assert drv.triggers() == (0.0, 1.0)


def test_xr_exited_ends_menu_and_reset(device: MetaQuest3, drv: Driver):
    drv.ready()
    drv.session("menu_opened")
    drv.session("tracking_reset")
    drv.session("xr_exited")
    drv.session("xr_entered")
    assert device.hold_reason() is None


def test_realign_keeps_holding_while_menu_is_open(device: MetaQuest3, drv: Driver):
    drv.ready()
    drv.session("tracking_reset")
    drv.session("menu_opened")
    drv.session("reset_acknowledged", "realign")
    assert device.hold_reason() is HoldReason.MENU_OPEN
    assert drv.triggers() == (0.0, 0.0)
    drv.session("menu_closed")
    assert drv.triggers() == (0.0, 0.0)
    assert drv.triggers() == (1.0, 1.0)


def test_hold_reasons_have_a_priority(device: MetaQuest3, drv: Driver):
    drv.ready()
    drv.session("tracking_reset")
    drv.session("menu_opened")
    drv.session("hidden")
    assert device.hold_reason() is HoldReason.HIDDEN
    drv.session("visible")
    assert device.hold_reason() is HoldReason.MENU_OPEN


def test_untracked_hand_releases_only_that_hand(drv: Driver):
    drv.ready()
    drv.send(left={"tracked": False})
    assert drv.triggers() == (0.0, 1.0)
    drv.send(left={"tracked": True})
    assert drv.triggers() == (0.0, 1.0)  # first data of the left hand after tracking came back
    assert drv.triggers() == (1.0, 1.0)


def test_short_tracking_loss_between_reads_still_releases(drv: Driver):
    drv.ready()
    drv.send(right={"tracked": False})
    drv.send(right={"tracked": True})  # the loss was never read
    assert drv.triggers() == (1.0, 0.0)
    assert drv.triggers() == (1.0, 1.0)


def test_reconnect_starts_without_session(device: MetaQuest3, drv: Driver):
    drv.ready()
    drv.disconnect()
    drv.connect(client(2))
    assert device.hold_reason() is HoldReason.NO_XR_SESSION
    assert device.get_controller_data() is None  # the old connection's data is not used
    drv.session("xr_entered")
    drv.send()
    assert drv.triggers() == (0.0, 0.0)
    assert drv.triggers() == (1.0, 1.0)


def test_hand_trigger_and_buttons_are_not_held(device: MetaQuest3, drv: Driver):
    drv.ready()
    drv.session("menu_opened")
    drv.send(left={"hand_trigger": 0.7})
    drv.buttons(A=True)
    data = device.get_controller_data()
    assert data is not None
    assert data.left.hand_trigger == 0.7
    assert data.buttons.A


# ---------------------------------------------------------------------------------------------------------------
# callbacks
# ---------------------------------------------------------------------------------------------------------------


def test_button_press_callbacks_fire_on_rising_edge(device: MetaQuest3, drv: Driver):
    calls: list[str] = []
    for name in "ABXY":
        device.register_button_press_event(name, functools.partial(calls.append, name))
    drv.ready()
    drv.buttons(A=True)
    drv.buttons(A=True)  # held: no new event
    drv.buttons(A=False, B=True, X=True)
    drv.buttons(Y=True)
    assert calls == ["A", "B", "X", "Y"]


def test_first_packet_fires_no_events(device: MetaQuest3, drv: Driver):
    calls: list[str] = []
    device.register_button_press_event("A", lambda: calls.append("A"))
    drv.connect()
    drv.session("xr_entered")
    drv.data = dataclasses.replace(drv.data, buttons=dataclasses.replace(drv.data.buttons, A=True))
    drv.send()
    assert calls == []


def test_button_callbacks_do_not_fire_while_holding(device: MetaQuest3, drv: Driver):
    calls: list[str] = []
    device.register_button_press_event("A", lambda: calls.append("A"))
    drv.ready()
    drv.session("menu_opened")
    drv.buttons(A=True)
    drv.buttons(A=False)
    drv.session("menu_closed")
    drv.buttons(A=True)
    assert calls == ["A"]


@pytest.mark.parametrize("hand", ["left", "right"])
@pytest.mark.parametrize("trigger", ["index_trigger", "hand_trigger"])
def test_trigger_callbacks_use_simpub_thresholds(device: MetaQuest3, drv: Driver, hand: str, trigger: Any):
    calls: list[str] = []
    device.register_trigger_press_event(trigger, hand, lambda: calls.append("press"))
    device.register_trigger_release_event(trigger, hand, lambda: calls.append("release"))
    drv.connect()
    drv.session("xr_entered")
    drv.send()
    drv.send()  # consume the release after the start
    for value in (0.5, 0.95, 0.9, 0.91, 0.2, 0.1, 0.09, 0.0, 0.5, 1.0, 0.05):
        drv.hand(hand, **{trigger: value})
    # 0.9 -> 0.91 is no press (the last value must be < 0.9), 0.1 -> 0.09 no release (it must be > 0.1)
    assert calls == ["press", "press", "release"]


def test_hold_causes_index_release_and_press_events(device: MetaQuest3, drv: Driver):
    calls: list[str] = []
    device.register_trigger_press_event("index_trigger", "right", lambda: calls.append("press"))
    device.register_trigger_release_event("index_trigger", "right", lambda: calls.append("release"))
    drv.ready()
    drv.send()  # the events have seen the trigger held
    calls.clear()
    drv.session("menu_opened")
    drv.send()
    drv.session("menu_closed")
    drv.send()  # first packet after the hold: released
    drv.send()
    assert calls == ["release", "press"]
    calls.clear()
    drv.send(dt=1.0)  # after a gap
    drv.send()
    assert calls == ["release", "press"]


def test_callback_registration_errors(device: MetaQuest3):
    with pytest.raises(ValueError, match="unknown button"):
        device.register_button_press_event("Z", lambda: None)
    with pytest.raises(ValueError, match="Invalid hand"):
        device.register_trigger_press_event("index_trigger", "middle", lambda: None)
    with pytest.raises(ValueError, match="Invalid hand"):
        device.register_trigger_release_event("hand_trigger", "both", lambda: None)
    with pytest.raises(ValueError, match="unknown trigger"):
        device.register_trigger_press_event("thumb", "left", lambda: None)  # type: ignore[arg-type]


def test_failing_callback_is_logged(device: MetaQuest3, drv: Driver, caplog: pytest.LogCaptureFixture):
    calls: list[str] = []

    def bad() -> None:
        msg = "bug"
        raise RuntimeError(msg)

    device.register_button_press_event("B", bad)
    device.register_button_press_event("B", lambda: calls.append("B"))
    drv.ready()
    with caplog.at_level(logging.ERROR):
        drv.buttons(B=True)
    assert calls == ["B"]
    assert "callback" in caplog.text


def test_no_data_and_no_events_after_disconnect(device: MetaQuest3, drv: Driver):
    calls: list[str] = []
    device.register_button_press_event("A", lambda: calls.append("A"))
    drv.ready()
    device.disconnect()
    drv.buttons(A=True)
    drv.connect()
    assert device.get_controller_data() is None
    assert not device.connected
    assert calls == []


def test_get_hand_tracking_data_is_none(device: MetaQuest3):
    assert device.get_hand_tracking_data() is None


# ---------------------------------------------------------------------------------------------------------------
# session logging and feedback
# ---------------------------------------------------------------------------------------------------------------


def test_session_events_are_logged(drv: Driver, caplog: pytest.LogCaptureFixture):
    drv.connect()
    with caplog.at_level(logging.INFO, logger="rcs_webxr.xr_device.meta_quest3"):
        drv.session("xr_entered")
        drv.session("tracking_reset")
        drv.session("reset_acknowledged", "frame_ok")
    records = [(r.levelno, r.getMessage()) for r in caplog.records]
    assert (logging.INFO, "'RCSNode': session event xr_entered") in records
    assert any(level == logging.WARNING and "tracking was reset" in text for level, text in records)
    assert (logging.INFO, "'RCSNode': tracking reset acknowledged (frame_ok)") in records


class Recorder:
    def __init__(self, server: WebXRServer, monkeypatch: pytest.MonkeyPatch) -> None:
        self.statuses: list[StatusInfo] = []
        self.haptics: list[HapticCommand] = []
        monkeypatch.setattr(server, "publish_status", self.statuses.append)
        monkeypatch.setattr(server, "send_haptic", lambda msg: self.haptics.append(msg.haptic))


def test_report_status_and_haptics(server: WebXRServer, device: MetaQuest3, monkeypatch: pytest.MonkeyPatch):
    sent = Recorder(server, monkeypatch)
    device.report(recording=True, command="start")
    assert sent.statuses[-1] == StatusInfo(recording=True, last_command="start", text="")
    assert sent.haptics == [COMMAND_HAPTICS["start"]]
    server._status = sent.statuses[-1]
    device.report(text="episode 3")
    assert sent.statuses[-1] == StatusInfo(recording=True, last_command="start", text="episode 3")
    assert len(sent.haptics) == 1
    server._status = sent.statuses[-1]
    device.report(recording=False, command="failure", haptic=False)
    assert sent.statuses[-1] == StatusInfo(recording=False, last_command="failure", text="episode 3")
    assert len(sent.haptics) == 1
    device.report(command="success")
    assert sent.haptics[-1] == COMMAND_HAPTICS["success"]
    pulses = [COMMAND_HAPTICS["start"].pulses, COMMAND_HAPTICS["success"].pulses, COMMAND_HAPTICS["failure"].pulses]
    assert pulses == [1, 2, 3]
    device.vibrate("left", strength=0.3, duration=0.2, pulses=2, gap=0.05)
    assert sent.haptics[-1] == HapticCommand(hand="left", strength=0.3, duration=0.2, pulses=2, gap=0.05)


def test_report_reaches_the_server_state(server: WebXRServer, device: MetaQuest3):
    device.report(recording=True, command="start", text="go")
    assert server.status == StatusInfo(recording=True, last_command="start", text="go")


def test_explicit_stale_timeout(server: WebXRServer, clock: FakeClock):
    quest = MetaQuest3("RCSNode", server=server, clock=clock, stale_input_timeout=1.0)
    try:
        assert quest.stale_input_timeout == 1.0
    finally:
        quest.disconnect()
