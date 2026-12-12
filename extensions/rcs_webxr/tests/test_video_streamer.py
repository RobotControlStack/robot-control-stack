"""VideoStreamerManager and VideoStreamer: SimPublisher's interface on rcs_webxr's camera windows."""

from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
from rcs_webxr.core import video_streamer
from rcs_webxr.core.video_streamer import (
    VideoStreamer,
    VideoStreamerManager,
    window_name,
)
from rcs_webxr.server import WebXRServer, get_server, shared_server
from rtc_helpers import RED, solid


@pytest.fixture()
def server(make_server: Callable[..., WebXRServer]) -> WebXRServer:
    return make_server()


@pytest.mark.parametrize(
    ("topic", "window"),
    [
        ("left_wrist_camera", "left_wrist"),
        ("realsense_camera", "realsense"),
        ("front", "front"),
        ("_camera", "_camera"),
        ("camera_front", "camera_front"),
    ],
)
def test_window_names(topic: str, window: str):
    assert window_name(topic) == window


def test_the_calls_franka_and_quest_operator_make(server: WebXRServer):
    # QuestOperator.set_camera: VideoStreamerManager(mq3_addr), create_streamer(topic, width, height),
    # update_cv_image(rgb[:, :, ::-1])
    manager = VideoStreamerManager("127.0.0.1", server=server)
    streamer = manager.create_streamer("left_wrist_camera", 1280, 720)
    assert isinstance(streamer, VideoStreamer)
    rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
    rgb[:, :, 0] = 255  # red in RGB
    streamer.update_cv_image(rgb[:, :, ::-1])
    feed = server.video.feed("left_wrist")
    assert feed is not None
    assert feed._input is not None
    assert tuple(feed._input.images[0][0, 0]) == (0, 0, 255)  # BGR red
    assert streamer.video_source_topic == "left_wrist_camera"
    assert (streamer.width, streamer.height, streamer.window) == (1280, 720, "left_wrist")
    assert streamer.is_streaming


def test_create_streamer_is_idempotent_per_topic(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    first = manager.create_streamer("a_camera", 640, 480)
    assert manager.create_streamer("a_camera", 640, 480) is first
    assert manager.get_streamer("a_camera") is first
    assert manager.get_streamer("b_camera") is None
    assert [w.name for w in server.video.windows()] == ["a"]


def test_default_and_custom_settings(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    wrist = manager.create_streamer("wrist_camera", 1280, 720)
    assert wrist.config is not None
    assert (wrist.config.max_width, wrist.config.max_rate, wrist.config.bitrate) == (960, 30.0, 1_500_000)
    small = manager.create_streamer("digit_camera", 320, 240, max_rate=15, bitrate=300_000, max_width=160)
    assert small.config is not None
    assert (small.config.max_width, small.config.max_rate, small.config.bitrate) == (160, 15, 300_000)
    windows = {w.name: w for w in server.video.windows()}
    assert (windows["wrist"].width, windows["wrist"].height) == (960, 540)
    assert (windows["digit"].width, windows["digit"].height) == (160, 120)
    lighter = VideoStreamerManager(server=server, max_width=640, max_rate=20, bitrate=800_000)
    other = lighter.create_streamer("side_camera", 1280, 720)
    assert other.config is not None
    assert (other.config.max_width, other.config.max_rate, other.config.bitrate) == (640, 20, 800_000)


def test_stop_stream_removes_the_window_and_ignores_later_images(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    streamer = manager.create_streamer("a_camera", 64, 48)
    streamer.stop_stream()
    assert not streamer.is_streaming
    assert server.video.windows() == ()
    streamer.update_cv_image(solid(RED))  # ignored
    streamer.stop_stream()  # a second stop only logs
    assert manager.get_streamer("a_camera") is None
    again = manager.create_streamer("a_camera", 64, 48)  # can be created again
    assert again is not streamer
    assert [w.name for w in server.video.windows()] == ["a"]


def test_stop_all_streams(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    for topic in ("a_camera", "b_camera", "c"):
        manager.create_streamer(topic, 64, 48)
    assert len(server.video.windows()) == 3
    manager.stop_all_streams()
    assert server.video.windows() == ()
    assert manager.streamers == {}


def test_a_taken_window_name_falls_back_to_the_topic(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    manager.create_streamer("front", 64, 48)
    other = manager.create_streamer("front_camera", 64, 48)
    assert other.window == "front_camera"
    assert [w.name for w in server.video.windows()] == ["front", "front_camera"]


def test_attaches_to_the_process_wide_server(web_root: Path):
    assert shared_server() is None
    server = get_server("127.0.0.1", 0, tls=False, web_root=web_root)
    manager = VideoStreamerManager("127.0.0.1")
    assert manager.server is server
    manager.create_streamer("cam_camera", 64, 48)
    assert [w.name for w in server.video.windows()] == ["cam"]


def test_module_exports():
    assert set(video_streamer.__all__) >= {"VideoStreamerManager", "VideoStreamer"}
