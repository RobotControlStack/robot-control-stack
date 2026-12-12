"""MetaQuest3 keeps the interface the RCS scripts use with SimPublisher's MetaQuest3.

The calls below are the ones ``QuestOperator`` (``rcs.operator.quest``), the teleop examples and the removed
``quest_align_frame.py`` made with SimPublisher, with the device fed by a FakeHeadset through the real server.
SimPublisher is not a test dependency: its packet format and its edge detection are written out here.
"""

import itertools
import math
import random
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import pytest
from rcs.operator.controller_data import ControllerData
from rcs.operator.quest import QuestOperator
from rcs_webxr import protocol
from rcs_webxr.server import WebXRServer, get_server, reset_server
from rcs_webxr.testing import FakeHeadset
from rcs_webxr.xr_device.meta_quest3 import MetaQuest3

MakeServer = Callable[..., WebXRServer]


@pytest.fixture()
def shared(web_root: Path, cert_dir: Path) -> Iterator[WebXRServer]:
    """The process-wide server, as the scripts get it, on an ephemeral port."""
    server = get_server("127.0.0.1", 0, web_root=web_root, cert_dir=cert_dir)
    yield server
    reset_server()


def count_inputs(server: WebXRServer) -> list[int]:
    seen: list[int] = []
    server.on_message(protocol.Input, lambda _c, m: seen.append(m.seq))
    return seen


def wait_for(predicate: Callable[[], Any], timeout: float = 5.0) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(0.002)
    pytest.fail("condition not met in time")


def test_calls_of_the_teleop_scripts(shared: WebXRServer):
    # QuestOperator: MetaQuest3("RCSNode"), get_controller_data() in a loop, disconnect() on close
    reader = MetaQuest3("RCSNode")
    assert reader.server is shared
    assert reader.connected is False
    assert reader.get_controller_data() is None
    assert reader.get_hand_tracking_data() is None
    with FakeHeadset(shared) as headset:
        reader.wait_for_connection()
        assert reader.connected is True
        headset.enter_xr()
        headset.set_hand("right", pos=(0.5, -0.1, 1.2), rot=(0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
        data = wait_for(reader.get_controller_data)
        assert isinstance(data, ControllerData)
        pos, rot = data.right.pos, data.right.rot  # the one-line change of the migration
        assert pos == (0.5, -0.1, 1.2)
        assert rot == pytest.approx((0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
        assert QuestOperator._to_controller_data(data) is data  # what QuestOperator.run does with it
    reader.disconnect()
    assert reader.connected is False
    assert reader.get_controller_data() is None


def test_simpub_packet_format(shared: WebXRServer):
    reader = MetaQuest3("RCSNode")
    with FakeHeadset(shared) as headset:
        reader.wait_for_connection(5)
        headset.enter_xr()
        headset.set_hand("left", send=False, pos=(0.3, 0.25, 0.9), vel=(0.1, 0.0, -0.2), hand_trigger=0.4)
        headset.set_hand("right", send=False, ang_vel=(0.0, 1.5, 0.0), index_trigger=0.8)
        headset.set_buttons(send=False, A=True, Y=True)
        headset.send_input()
        wait_for(reader.get_controller_data)
        headset.send_input()  # the first data after entering XR has the index triggers released
        data = wait_for(lambda: (d := reader.get_controller_data()) is not None and d.seq == 1 and d)
    reader.disconnect()
    packet = data.as_simpub_dict()
    assert set(packet) == {"left", "right", "A", "B", "X", "Y"}
    assert (packet["A"], packet["B"], packet["X"], packet["Y"]) == (True, False, False, True)
    for hand in ("left", "right"):
        side = packet[hand]
        assert set(side) == {"pos", "rot", "vel", "ang_vel", "index_trigger", "hand_trigger"}
        for key, length in (("pos", 3), ("rot", 4), ("vel", 3), ("ang_vel", 3)):
            assert isinstance(side[key], list)
            assert len(side[key]) == length
            assert all(isinstance(v, float) for v in side[key])
        assert isinstance(side["index_trigger"], float)
        assert isinstance(side["hand_trigger"], float)
    # units and axes as delivered: metres, x forward, y left, z up; quaternions xyzw
    assert packet["left"]["pos"] == [0.3, 0.25, 0.9]
    assert packet["left"]["vel"] == [0.1, 0.0, -0.2]
    assert packet["left"]["rot"] == [0.0, 0.0, 0.0, 1.0]
    assert packet["left"]["hand_trigger"] == 0.4
    assert packet["right"]["ang_vel"] == [0.0, 1.5, 0.0]
    assert packet["right"]["index_trigger"] == 0.8
    again = ControllerData.from_simpub_dict(packet)
    assert again.as_simpub_dict() == packet


def simpub_events(packets: list[dict[str, Any]]) -> list[str]:
    """The events SimPublisher's MetaQuest3.update_motion_controller fires for consecutive packets."""
    events: list[str] = []
    for last, current in itertools.pairwise(packets):
        for button in ("A", "B", "X", "Y"):
            if current[button] and not last[button]:
                events.append(button)
        for hand in ("left", "right"):
            for trigger in ("hand_trigger", "index_trigger"):
                if current[hand][trigger] > 0.9 and last[hand][trigger] < 0.9:
                    events.append(f"{hand} {trigger} press")
            for trigger in ("hand_trigger", "index_trigger"):
                if current[hand][trigger] < 0.1 and last[hand][trigger] > 0.1:
                    events.append(f"{hand} {trigger} release")
    return events


def test_callbacks_fire_on_the_same_edges_as_simpub(shared: WebXRServer):
    reader = MetaQuest3("RCSNode")
    events: list[str] = []
    lock = threading.Lock()

    def record(name: str) -> Callable[[], None]:
        def callback() -> None:
            with lock:
                events.append(name)

        return callback

    for button in ("A", "B", "X", "Y"):
        reader.register_button_press_event(button, record(button))
    for hand in ("left", "right"):
        for trigger in ("hand_trigger", "index_trigger"):
            reader.register_trigger_press_event(trigger, hand, record(f"{hand} {trigger} press"))  # type: ignore[arg-type]
            reader.register_trigger_release_event(trigger, hand, record(f"{hand} {trigger} release"))  # type: ignore[arg-type]
    seen = count_inputs(shared)
    rng = random.Random(7)
    levels = [0.0, 0.05, 0.1, 0.11, 0.5, 0.89, 0.9, 0.91, 1.0]
    with FakeHeadset(shared) as headset:
        reader.wait_for_connection(5)
        headset.enter_xr()
        headset.hold_trigger("left", value=0.0)
        headset.hold_trigger("left", value=0.0)  # the first packet after entering XR is released anyway
        wait_for(lambda: len(seen) == 2)
        with lock:
            events.clear()
        sent = [headset.controller.as_simpub_dict()]
        for _ in range(300):
            hand = rng.choice(["left", "right"])
            trigger = rng.choice(["hand_trigger", "index_trigger"])
            headset.set_hand(hand, send=False, **{trigger: rng.choice(levels)})
            headset.set_buttons(send=False, **{rng.choice("ABXY"): rng.random() < 0.5})
            sent.append(headset.send_input().as_simpub_dict())
        wait_for(lambda: len(seen) == 302)
    reader.disconnect()
    expected = simpub_events(sent)
    assert len(expected) > 50
    with lock:
        assert sorted(events) == sorted(expected)
        assert events == expected


def test_disconnect_detaches_but_keeps_the_server(shared: WebXRServer):
    reader = MetaQuest3("RCSNode")
    reader.disconnect()
    assert shared.running
    again = MetaQuest3("Quest2")  # the name is free again
    again.disconnect()
