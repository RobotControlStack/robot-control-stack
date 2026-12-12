import builtins
import subprocess
import sys
import threading
from typing import Any, cast

import numpy as np
import pytest
from rcs._core.common import Pose
from rcs.operator import quest
from rcs.operator.controller_data import ControllerData
from rcs.operator.interface import TeleopCommands
from rcs.operator.quest import QuestConfig, QuestOperator


class _Config:
    switched_left_right = True
    include_rotation = True


def _hand(**overrides: Any) -> dict[str, Any]:
    hand: dict[str, Any] = {
        "pos": [0.0, 0.0, 0.0],
        "rot": [0.0, 0.0, 0.0, 1.0],
        "vel": [0.0, 0.0, 0.0],
        "ang_vel": [0.0, 0.0, 0.0],
        "index_trigger": 0.0,
        "hand_trigger": 0.0,
    }
    hand.update(overrides)
    return hand


def _packet(left: dict[str, Any] | None = None, right: dict[str, Any] | None = None, **buttons: bool) -> ControllerData:
    return ControllerData.from_simpub_dict(
        {
            "left": left or _hand(),
            "right": right or _hand(),
            "A": buttons.get("A", False),
            "B": buttons.get("B", False),
            "X": buttons.get("X", False),
            "Y": buttons.get("Y", False),
        }
    )


class _NoReader:
    def get_controller_data(self) -> None:
        return None

    def disconnect(self) -> None:
        pass


@pytest.fixture()
def unstarted_operator(monkeypatch: pytest.MonkeyPatch) -> QuestOperator:
    """A QuestOperator built by its real constructor with a fake reader; its thread is never started."""
    monkeypatch.setattr(quest, "MetaQuest3", lambda _name: _NoReader(), raising=False)
    operator = QuestOperator(QuestConfig())
    operator.consume_commands()
    return operator


def test_swap_controller_input_swaps_left_and_right_packets():
    operator = QuestOperator.__new__(QuestOperator)
    operator.config = cast(Any, _Config())

    input_data = ControllerData.from_simpub_dict(
        {
            "left": _hand(hand_trigger=0.1, index_trigger=0.2),
            "right": _hand(hand_trigger=0.9, index_trigger=0.8),
            "A": True,
            "B": False,
            "X": False,
            "Y": False,
        }
    )

    swapped = QuestOperator._swap_controller_input(operator, input_data)

    assert swapped.left == input_data.right
    assert swapped.right == input_data.left
    assert swapped.buttons.A is True


def test_consume_commands_swaps_both_reset_origin_keys():
    operator = QuestOperator.__new__(QuestOperator)
    operator.config = cast(Any, _Config())
    operator._cmd_lock = threading.Lock()
    operator._commands = TeleopCommands(reset_origin_to_current={"right": True, "left": False})

    cmds = QuestOperator.consume_commands(operator)

    assert cmds.reset_origin_to_current == {"right": True, "left": False}
    assert operator._commands.reset_origin_to_current == {}


def test_consume_action_swaps_gripper_with_controller():
    operator = QuestOperator.__new__(QuestOperator)
    operator.config = cast(Any, _Config())
    operator._resource_lock = threading.Lock()
    operator.controller_names = ["left", "right"]
    operator._last_controller_pose = {key: Pose() for key in operator.controller_names}
    operator._offset_pose = {key: Pose() for key in operator.controller_names}
    operator._set_frame = {key: Pose() for key in operator.controller_names}
    operator._grp_pos = {"left": 0.75, "right": 0.25}

    actions = QuestOperator.consume_action(operator)

    assert np.allclose(actions["left"]["gripper"], np.array([0.75]))
    assert np.allclose(actions["right"]["gripper"], np.array([0.25]))


def test_to_controller_data_accepts_none_typed_and_simpub_dicts():
    data = _packet(A=True)
    assert QuestOperator._to_controller_data(None) is None
    assert QuestOperator._to_controller_data(data) is data
    assert QuestOperator._to_controller_data(data.as_simpub_dict()) == data


@pytest.mark.parametrize(("raw", "error"), [([1, 2], TypeError), ("packet", TypeError), ({"left": {}}, ValueError)])
def test_to_controller_data_rejects_other_input(raw: Any, error: type[Exception]):
    with pytest.raises(error):
        QuestOperator._to_controller_data(raw)


def test_process_runs_one_iteration_without_a_thread(unstarted_operator: QuestOperator):
    operator = unstarted_operator
    operator._process(_packet(right=_hand(pos=[0.1, 0.2, 0.3], index_trigger=1.0, hand_trigger=0.25), A=True))
    operator._process(_packet(right=_hand(pos=[0.1, 0.2, 0.4], index_trigger=1.0, hand_trigger=0.25), A=True))

    actions = operator.consume_action()
    assert np.allclose(actions["right"]["tquat"], [0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0])
    assert np.allclose(actions["right"]["gripper"], [0.75])
    assert np.allclose(actions["left"]["tquat"], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    cmds = operator.consume_commands()
    assert cmds.record is True
    assert cmds.reset_origin_to_current == {}

    operator._process(_packet(right=_hand(pos=[0.1, 0.2, 0.4])))
    assert operator.consume_commands().reset_origin_to_current == {"right": True}
    assert not operator.is_alive()


def test_released_triggers_makes_the_operator_let_go(unstarted_operator: QuestOperator):
    operator = unstarted_operator
    held = _packet(left=_hand(index_trigger=1.0), right=_hand(pos=[0.0, 0.0, 0.1], index_trigger=1.0))
    operator._process(held)
    operator._process(held.released_triggers())
    assert operator.consume_commands().reset_origin_to_current == {"left": True, "right": True}


# --- rcs_webxr backend ------------------------------------------------------------------------------------------

_BLOCK_RCS_WEBXR = """
import importlib.abc, sys

class Block(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path=None, target=None):
        if name == "rcs_webxr" or name.startswith("rcs_webxr."):
            raise ImportError(f"No module named {name!r} (blocked)")
        return None

sys.meta_path.insert(0, Block())
"""


def test_module_imports_without_rcs_webxr_and_operator_explains_what_is_missing():
    code = (
        _BLOCK_RCS_WEBXR
        + """
import rcs.operator.quest as quest
try:
    quest.QuestOperator(quest.QuestConfig(mq3_addr="127.0.0.1"))
except ImportError as e:
    print("ImportError:", e)
"""
    )
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=False, timeout=120)
    assert result.returncode == 0, result.stderr
    assert "ImportError: QuestOperator needs the rcs_webxr extension" in result.stdout
    assert "pip install -e extensions/rcs_webxr" in result.stdout


def test_module_imports_with_rcs_webxr():
    pytest.importorskip("rcs_webxr")
    result = subprocess.run(
        [sys.executable, "-c", "import rcs.operator.quest as q; assert q.MetaQuest3 is None"],
        capture_output=True,
        text=True,
        check=False,
        timeout=120,
    )
    assert result.returncode == 0, result.stderr


def test_quest_config_defaults():
    config = QuestConfig()
    assert (config.mq3_addr, config.port, config.tls) == ("10.42.0.1", 8443, True)
    assert config.operator_class is QuestOperator


class _FakeStreamer:
    def __init__(self) -> None:
        self.images: list[np.ndarray] = []

    def update_cv_image(self, image: np.ndarray) -> None:
        self.images.append(image)


class _FakeVideoManager:
    def __init__(self, ip_addr: str, **kwargs: Any) -> None:
        self.ip_addr = ip_addr
        self.kwargs = kwargs
        self.streamers: dict[str, tuple[int, int, _FakeStreamer]] = {}

    def create_streamer(self, topic: str, width: int, height: int) -> _FakeStreamer:
        streamer = _FakeStreamer()
        self.streamers[topic] = (width, height, streamer)
        return streamer


def _observation() -> dict[str, Any]:
    image = np.zeros((4, 6, 3), dtype=np.uint8)
    image[..., 0] = 255  # RGB red
    return {
        "frames": {
            "head_left": {"rgb": {"data": image}},
            "wrist": {"rgb": {"data": image}},
            "depth_only": {"depth": {"data": image}},
        }
    }


def test_set_camera_without_rcs_webxr_raises_a_clear_error(
    unstarted_operator: QuestOperator, monkeypatch: pytest.MonkeyPatch
):
    real_import = builtins.__import__

    def blocked(name: str, *args: Any, **kwargs: Any) -> Any:
        if name.startswith("rcs_webxr"):
            msg = f"No module named {name!r} (blocked)"
            raise ImportError(msg)
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", blocked)
    with pytest.raises(ImportError, match="needs the rcs_webxr extension"):
        unstarted_operator.set_camera(_observation())
    assert unstarted_operator._video_streamers == {}


def test_a_failing_camera_window_does_not_stop_the_others(
    unstarted_operator: QuestOperator, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
):
    class FailingManager(_FakeVideoManager):
        def create_streamer(self, topic: str, width: int, height: int) -> _FakeStreamer:
            if topic == "head_camera_left":
                msg = "no window for you"
                raise ValueError(msg)
            return super().create_streamer(topic, width, height)

    monkeypatch.setattr(quest, "_import_video_streamer_manager", lambda: FailingManager)
    for _ in range(3):
        unstarted_operator.set_camera(_observation())
    manager = unstarted_operator._video_stream_manager
    assert set(manager.streamers) == {"wrist_camera"}
    assert len(manager.streamers["wrist_camera"][2].images) == 3
    assert caplog.text.count("could not show camera 'head_left'") == 1


def test_set_camera_streams_each_camera(unstarted_operator: QuestOperator, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(quest, "_import_video_streamer_manager", lambda: _FakeVideoManager)
    unstarted_operator.config.mq3_addr = "127.0.0.1"
    unstarted_operator.set_camera(_observation())
    unstarted_operator.set_camera(_observation())
    manager = unstarted_operator._video_stream_manager
    assert isinstance(manager, _FakeVideoManager)
    assert manager.ip_addr == "127.0.0.1"
    assert manager.kwargs == {"port": unstarted_operator.config.port, "tls": unstarted_operator.config.tls}
    assert set(manager.streamers) == {"head_camera_left", "wrist_camera"}
    width, height, streamer = manager.streamers["wrist_camera"]
    assert (width, height) == (6, 4)
    assert len(streamer.images) == 2
    assert streamer.images[0][0, 0].tolist() == [0, 0, 255]  # BGR for update_cv_image


def test_set_camera_pairs_the_zed_eyes(unstarted_operator: QuestOperator, monkeypatch: pytest.MonkeyPatch):
    """The ZED extension names the eyes of camera ``head`` ``head`` and ``head_right`` (``include_right``); both
    go to the topics of one stereo window."""
    monkeypatch.setattr(quest, "_import_video_streamer_manager", lambda: _FakeVideoManager)
    image = np.zeros((4, 6, 3), dtype=np.uint8)
    frames = {name: {"rgb": {"data": image}} for name in ("head", "head_right", "left_wrist", "right_wrist")}
    unstarted_operator.set_camera({"frames": frames})
    manager = unstarted_operator._video_stream_manager
    assert set(manager.streamers) == {
        "head_camera_left",
        "head_camera_right",
        "left_wrist_camera",
        "right_wrist_camera",
    }


@pytest.mark.parametrize(
    ("camera", "cameras", "topic"),
    [
        ("head", ("head", "head_right"), "head_camera_left"),
        ("head_right", ("head", "head_right"), "head_camera_right"),
        ("head_left", ("head_left", "head_right"), "head_camera_left"),
        ("head", ("head",), "head_camera"),
        ("right_wrist", ("right_wrist", "left_wrist"), "right_wrist_camera"),
        ("wrist", (), "wrist_camera"),
    ],
)
def test_stream_topic_names(camera: str, cameras: tuple[str, ...], topic: str):
    assert QuestOperator._get_stream_topic_name(camera, cameras) == topic


def test_set_camera_does_nothing_when_disabled(unstarted_operator: QuestOperator, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(quest, "_import_video_streamer_manager", pytest.fail)
    unstarted_operator.config.display_cameras = False
    unstarted_operator.set_camera(_observation())
    unstarted_operator.config.display_cameras = True
    unstarted_operator.set_camera({"frames": None})
    unstarted_operator.set_camera({})


def test_close_before_start(unstarted_operator: QuestOperator):
    unstarted_operator.close()  # never started: nothing to join
    assert not unstarted_operator.is_alive()


def test_close_from_the_operator_thread_does_not_deadlock(monkeypatch: pytest.MonkeyPatch):
    class ClosingReader(_NoReader):
        operator: QuestOperator | None = None
        disconnects = 0

        def get_controller_data(self) -> None:
            assert self.operator is not None
            self.operator.close()  # e.g. a callback in the reader that stops teleoperation

        def disconnect(self) -> None:
            self.disconnects += 1

    reader = ClosingReader()
    monkeypatch.setattr(quest, "MetaQuest3", lambda _name: reader)
    monkeypatch.setattr(quest, "sleep", lambda _s: None)
    operator = QuestOperator(QuestConfig())
    reader.operator = operator
    operator.start()
    operator.join(5)
    assert not operator.is_alive()
    assert reader.disconnects >= 1
    operator.close()  # and again from outside, as TeleopLoop.stop does


# --- feedback to the headset ------------------------------------------------------------------------------------


class _ReportingReader(_NoReader):
    def __init__(self, fail: bool = False) -> None:
        self.reports: list[dict[str, Any]] = []
        self.fail = fail

    def report(self, **kwargs: Any) -> None:
        self.reports.append(kwargs)
        if self.fail:
            msg = "headset gone"
            raise RuntimeError(msg)


def _operator_with(reader: Any, monkeypatch: pytest.MonkeyPatch) -> QuestOperator:
    monkeypatch.setattr(quest, "MetaQuest3", lambda _name: reader)
    return QuestOperator(QuestConfig())


def test_commands_are_reported_to_the_headset(monkeypatch: pytest.MonkeyPatch):
    reader = _ReportingReader()
    operator = _operator_with(reader, monkeypatch)
    operator._process(_packet(A=True))
    operator._process(_packet(A=True))  # held: no second report
    operator._process(_packet(B=True))
    operator._process(_packet(Y=True))
    operator._process(_packet(X=True))  # no command
    operator._process(_packet(A=True, B=True, Y=True))  # several at once, in this order
    assert reader.reports == [
        {"recording": True, "command": "start"},
        {"recording": False, "command": "success"},
        {"recording": False, "command": "failure"},
        {"recording": True, "command": "start"},
        {"recording": False, "command": "success"},
        {"recording": False, "command": "failure"},
    ]
    cmds = operator.consume_commands()
    assert cmds.record
    assert cmds.success
    assert cmds.failure


def test_failing_report_does_not_stop_the_operator(monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture):
    reader = _ReportingReader(fail=True)
    operator = _operator_with(reader, monkeypatch)
    operator._process(_packet(A=True))
    assert operator.consume_commands().record
    assert "could not report 'start'" in caplog.text


def test_reader_without_report_is_fine(unstarted_operator: QuestOperator):
    assert not hasattr(unstarted_operator._reader, "report")
    unstarted_operator._process(_packet(B=True))
    assert unstarted_operator.consume_commands().success
