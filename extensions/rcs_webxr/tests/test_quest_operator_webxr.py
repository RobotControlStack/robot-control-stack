"""QuestOperator (rcs-core) on the rcs_webxr device, without a robot: the operator thread reads a FakeHeadset."""

import time
from collections.abc import Callable, Iterator
from typing import Any

import numpy as np
import pytest
from rcs.operator import quest
from rcs.operator.quest import QuestConfig, QuestOperator
from rcs_webxr import protocol
from rcs_webxr.server import get_server, shared_server
from rcs_webxr.testing import FakeHeadset
from rcs_webxr.types import Command, StatusInfo
from rcs_webxr.xr_device.meta_quest3 import COMMAND_HAPTICS, MetaQuest3


def wait_until(predicate: Callable[[], Any], timeout: float = 5.0) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(0.01)
    pytest.fail("condition not met in time")


def operator_sees(operator: QuestOperator, button: str, *, pressed: bool) -> Callable[[], bool]:
    """Whether the operator thread has processed a sample with ``button`` in that state."""

    def check() -> bool:
        data = operator._prev_data
        return data is not None and data.buttons.pressed(button) == pressed

    return check


@pytest.fixture()
def operator(capsys: pytest.CaptureFixture[str]) -> Iterator[QuestOperator]:
    assert quest.MetaQuest3 is None  # the real device, imported on first use
    op = QuestOperator(QuestConfig(simulation=False, mq3_addr="127.0.0.1", port=0, tls=False, read_frequency=200))
    out = capsys.readouterr().out
    server = shared_server()
    assert server is not None
    assert server.host == "127.0.0.1"
    assert not server.tls
    assert f"Open {server.url} in the headset browser." in out
    assert server.mode == "hardware"  # nothing is published on hardware
    op.start()
    yield op
    op.close()
    assert not op.is_alive()


def test_operator_reads_the_headset(operator: QuestOperator):
    assert isinstance(operator._reader, MetaQuest3)
    assert operator._reader.device_name == "RCSNode"
    server = get_server()
    operator.consume_commands()
    with FakeHeadset(server) as headset:
        assert operator._reader.wait_for_connection(5)
        headset.enter_xr()
        headset.hold_trigger("right", send=False)
        headset.start_streaming(rate=200)  # like the browser: input every XR frame
        wait_until(lambda: operator._prev_data is not None and operator._prev_data.right.index_trigger > 0.5)
        start = np.array(headset.controller.right.pos)
        for i in range(1, 51):
            headset.set_hand("right", send=False, pos=(float(start[0]) + 0.001 * i, float(start[1]), float(start[2])))
            headset.wait_inputs(1)
        wait_until(lambda: abs(operator.consume_action()["right"]["tquat"][0] - 0.05) < 1e-6)
        action = operator.consume_action()["right"]["tquat"]
        np.testing.assert_allclose(action, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], atol=1e-6)
        headset.set_buttons(A=True, send=False)
        headset.wait_inputs(3)
        headset.set_buttons(A=False, send=False)
        assert wait_until(lambda: operator.consume_commands().record)


def test_close_detaches_the_device_and_keeps_the_server(operator: QuestOperator):
    server = get_server()
    operator.close()
    assert not operator.is_alive()
    assert not operator._reader._running
    assert server.running
    assert server.device_name is None  # unregistered: a new operator can attach
    operator.close()  # idempotent, as TeleopLoop.stop() closes and joins again


@pytest.mark.usefixtures("operator")
def test_second_operator_reuses_the_shared_server():
    server = get_server()
    other = QuestOperator(QuestConfig(simulation=False, mq3_addr="127.0.0.1", port=0, tls=False))
    try:
        assert get_server() is server
        assert other._reader.server is server
    finally:
        other.close()


def test_commands_show_in_the_headset(operator: QuestOperator):
    """A starts recording, B ends it with success, Y with failure: status line and vibration in the headset."""
    server = get_server()
    with FakeHeadset(server) as headset:
        assert operator._reader.wait_for_connection(5)
        headset.enter_xr()
        headset.start_streaming(rate=200)
        initial = headset.wait_for(protocol.Status).status
        assert initial == StatusInfo(recording=False, last_command=None, text="")
        expected: list[Command] = []
        presses: tuple[tuple[str, bool, Command], ...] = (
            ("A", True, "start"),
            ("B", False, "success"),
            ("Y", False, "failure"),
        )
        for button, recording, command in presses:
            mark = headset.mark()
            headset.set_buttons(send=False, **{button: True})
            # hold the button until the operator has seen it (it polls the newest sample, as with a real press)
            wait_until(operator_sees(operator, button, pressed=True))
            headset.set_buttons(send=False, **{button: False})
            wait_until(operator_sees(operator, button, pressed=False))
            status = headset.wait_for(protocol.Status, since=mark).status
            assert status == StatusInfo(recording=recording, last_command=command, text="")
            haptic = headset.wait_for(protocol.Haptic, since=mark).haptic
            assert haptic == COMMAND_HAPTICS[command]
            expected.append(command)
        assert [s.last_command for s in headset.statuses[1:]] == expected
        assert [h.pulses for h in headset.haptics] == [1, 2, 3]
        cmds = operator.consume_commands()
        assert (cmds.record, cmds.success, cmds.failure) == (True, True, True)
        # a late browser (e.g. a viewer) gets the newest status right after welcome
        with FakeHeadset(server, role="viewer") as viewer:
            assert viewer.wait_for(protocol.Status).status.last_command == "failure"
            assert viewer.haptics == []


def _rgb(color: tuple[int, int, int], width: int = 128, height: int = 96) -> np.ndarray:
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[:] = color
    return image


@pytest.mark.parametrize(
    "eyes",
    [("head_left", "head_right"), ("head", "head_right")],
    ids=["left-right", "zed"],  # the ZED extension names the eyes <name> and <name>_right
)
def test_display_cameras_shows_wrist_windows_and_a_stereo_head_window(operator: QuestOperator, eyes: tuple[str, str]):
    """The frames of an observation as the RCS envs deliver them (RGB): two wrist cameras and the two eyes of the
    head camera become two mono windows and one stereo window."""
    assert operator.config.display_cameras
    red, green, blue, white = (255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255)  # RGB
    observation = {
        "frames": {
            "left_wrist": {"rgb": {"data": _rgb(green)}},
            "right_wrist": {"rgb": {"data": _rgb(white)}},
            eyes[0]: {"rgb": {"data": _rgb(red, 160, 90)}},
            eyes[1]: {"rgb": {"data": _rgb(blue, 160, 90)}},
        }
    }
    server = get_server()
    with FakeHeadset(server, video=True, timeout=20.0) as headset:
        operator.set_camera(observation)
        windows = headset.wait_until(
            lambda h: (
                h.video_windows
                if h.video_windows and len(h.video_windows) == 3 and all(w.track_id for w in h.video_windows)
                else None
            )
        )
        by_name = {w.name: w for w in windows}
        assert set(by_name) == {"left_wrist", "right_wrist", "head"}
        assert not by_name["left_wrist"].stereo and not by_name["right_wrist"].stereo
        head = by_name["head"]
        assert (head.stereo, head.width, head.height) == (True, 160, 90)
        assert len({w.track_id for w in windows}) == 3

        deadline = time.monotonic() + 20.0
        frame = None
        while time.monotonic() < deadline:
            operator.set_camera(observation)  # the env loop calls it every step
            try:
                frame = headset.wait_video_frame("head", timeout=0.2)
            except TimeoutError:
                continue
            if frame.image.shape[1] == 320:
                break
        assert frame is not None
        assert frame.image.shape == (90, 320, 3)  # left | right
        left = frame.image[:, :140].reshape(-1, 3).mean(axis=0)
        right = frame.image[:, 180:].reshape(-1, 3).mean(axis=0)
        assert np.all(np.abs(left - (0, 0, 255)) < 30), left  # BGR red
        assert np.all(np.abs(right - (255, 0, 0)) < 30), right  # BGR blue
        wrist = headset.wait_video_frame("left_wrist").image
        assert np.all(np.abs(wrist.reshape(-1, 3).mean(axis=0) - (0, 255, 0)) < 30)
