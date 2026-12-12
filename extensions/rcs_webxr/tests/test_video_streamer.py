"""VideoStreamerManager and VideoStreamer: SimPublisher's interface on rcs_webxr's camera windows."""

import threading
import time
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


# --- stereo -----------------------------------------------------------------------------------------------------


def marked(value: int, width: int = 64, height: int = 48) -> np.ndarray:
    """An image whose pixels all hold ``value``: identifies the instant it was taken."""
    return np.full((height, width, 3), value, dtype=np.uint8)


def pair_values(server: WebXRServer, window: str) -> tuple[int, int] | None:
    feed = server.video.feed(window)
    assert feed is not None
    current = feed._input
    if current is None:
        return None
    assert len(current.images) == 2
    left, right = current.images
    return int(left[0, 0, 0]), int(right[0, 0, 0])


@pytest.mark.parametrize(
    ("topic", "expected"),
    [
        ("head_camera_left", ("head", "left")),
        ("head_camera_right", ("head", "right")),
        ("head_camera", ("head", "mono")),
        ("_camera_left", ("_camera_left", "mono")),
        ("head_left", ("head_left", "mono")),
    ],
)
def test_stream_eye(topic: str, expected: tuple[str, str]):
    assert video_streamer.stream_eye(topic) == expected


@pytest.mark.parametrize("camera", [(1280, 720), (1920, 1080), (2208, 1242)])
def test_default_stereo_windows_stay_within_the_h264_level_browsers_negotiate(
    server: WebXRServer, camera: tuple[int, int]
):
    """Browsers answer H.264 offers with level 3.1; the default stereo track (two pictures side by side) of a
    16:9 camera (ZED HD720, HD1080, 2K) must fit it. Before, 960 per eye gave 1920x540, level 3.2."""
    from rcs_webxr.webrtc import BROWSER_H264_LEVEL, h264_level

    manager = VideoStreamerManager(server=server)
    manager.create_streamer("head_camera_left", *camera)
    manager.create_streamer("head_camera_right", *camera)
    explicit = manager.create_stereo_streamer("zed", *camera)
    for name in ("head", "zed"):
        [window] = [w for w in server.video.windows() if w.name == name]
        assert window.stereo
        rate = explicit.config.max_rate if explicit.config is not None else 30.0
        assert h264_level(2 * window.width, window.height, rate) <= BROWSER_H264_LEVEL, window


def test_left_and_right_topics_form_one_stereo_window(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    left = manager.create_streamer("head_camera_left", 1280, 720)
    assert (left.window, left.eye) == ("head", "left")
    [window] = server.video.windows()
    assert (window.name, window.stereo) == ("head", False)  # one eye so far: mono, showing it
    left.update_cv_image(marked(1, 1280, 720))
    feed = server.video.feed("head")
    assert feed is not None and feed._input is not None and len(feed._input.images) == 1

    right = manager.create_streamer("head_camera_right", 1280, 720)
    [window] = server.video.windows()
    # 896 per eye: the pair side by side (1792x504) stays within H.264 level 3.1, which browsers negotiate
    assert (window.name, window.stereo, window.width, window.height) == ("head", True, 896, 504)
    assert right.config is not None and right.config.bitrate == 3_000_000
    assert left.config == right.config
    left.update_cv_image(marked(10, 1280, 720))
    assert pair_values(server, "head") is None  # waits for the right image
    right.update_cv_image(marked(20, 1280, 720))
    assert pair_values(server, "head") == (10, 20)
    # the other order: right first
    right.update_cv_image(marked(21, 1280, 720))
    left.update_cv_image(marked(11, 1280, 720))
    assert pair_values(server, "head") == (11, 21)


def test_a_missing_eye_keeps_the_previous_pair(server: WebXRServer, caplog: pytest.LogCaptureFixture):
    manager = VideoStreamerManager(server=server)
    left = manager.create_streamer("head_camera_left", 64, 48)
    right = manager.create_streamer("head_camera_right", 64, 48)
    left.update_cv_image(marked(1))
    right.update_cv_image(marked(2))
    assert pair_values(server, "head") == (1, 2)
    for value in (3, 5, 7):  # the right camera stalls
        left.update_cv_image(marked(value))
        assert pair_values(server, "head") == (1, 2)
    right.update_cv_image(marked(8))  # pairs with the newest left image only
    assert pair_values(server, "head") == (7, 8)
    window = manager._windows["head"]
    assert (window.pairs, window.unpaired) == (2, 2)
    assert sum("keeping the previous pair" in r.message for r in caplog.records) == 1


def test_a_late_eye_is_not_paired(server: WebXRServer):
    manager = VideoStreamerManager(server=server, pair_timeout=0.02)
    left = manager.create_streamer("head_camera_left", 64, 48)
    right = manager.create_streamer("head_camera_right", 64, 48)
    left.update_cv_image(marked(1))
    right.update_cv_image(marked(2))
    left.update_cv_image(marked(3))
    time.sleep(0.05)
    right.update_cv_image(marked(4))  # too late for 3: waits for the next left image instead
    assert pair_values(server, "head") == (1, 2)
    left.update_cv_image(marked(5))
    assert pair_values(server, "head") == (5, 4)


def test_pairs_from_two_threads_never_mix_instants(server: WebXRServer):
    manager = VideoStreamerManager(server=server, pair_timeout=1.0)
    left = manager.create_streamer("head_camera_left", 64, 48)
    right = manager.create_streamer("head_camera_right", 64, 48)
    feed = server.video.feed("head")
    assert feed is not None
    seen: set[tuple[int, int]] = set()
    barrier = threading.Barrier(2)

    def run(streamer: VideoStreamer) -> None:
        for value in range(1, 120):
            barrier.wait()
            streamer.update_cv_image(marked(value))

    threads = [threading.Thread(target=run, args=(s,)) for s in (left, right)]
    for thread in threads:
        thread.start()
    while any(t.is_alive() for t in threads):
        values = pair_values(server, "head")
        if values is not None:
            seen.add(values)
    for thread in threads:
        thread.join()
    seen.add(pair_values(server, "head") or (0, 0))
    assert seen
    assert all(a == b for a, b in seen), seen


def test_an_eye_that_stops_leaves_a_mono_window(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    left = manager.create_streamer("head_camera_left", 64, 48)
    right = manager.create_streamer("head_camera_right", 64, 48)
    left.stop_stream()
    [window] = server.video.windows()
    assert (window.name, window.stereo) == ("head", False)
    right.update_cv_image(marked(9))
    feed = server.video.feed("head")
    assert feed is not None and feed._input is not None
    assert int(feed._input.images[0][0, 0, 0]) == 9
    assert right.config is not None and right.config.bitrate == 1_500_000
    right.stop_stream()
    assert server.video.windows() == ()
    # and the eyes can come back
    manager.create_streamer("head_camera_right", 64, 48)
    manager.create_streamer("head_camera_left", 64, 48)
    [window] = server.video.windows()
    assert window.stereo


def test_a_third_stream_of_a_stereo_window_gets_its_own_window(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    manager.create_streamer("head_camera_left", 64, 48)
    manager.create_streamer("head_camera_right", 64, 48)
    mono = manager.create_streamer("head_camera", 64, 48)
    assert (mono.window, mono.eye) == ("head_camera", "mono")
    assert [w.name for w in server.video.windows()] == ["head", "head_camera"]


def test_explicit_stereo_streamer(server: WebXRServer):
    manager = VideoStreamerManager(server=server)
    stereo = manager.create_stereo_streamer("zed", 1280, 720, max_width=640)
    assert manager.create_stereo_streamer("zed", 1280, 720) is stereo
    assert stereo.config is not None
    assert (stereo.config.stereo, stereo.config.max_width, stereo.config.bitrate) == (True, 640, 3_000_000)
    [window] = server.video.windows()
    assert (window.name, window.width, window.height, window.stereo) == ("zed", 640, 360, True)
    stereo.update_cv_images(marked(4, 1280, 720), marked(5, 1280, 720))
    assert pair_values(server, "zed") == (4, 5)
    assert stereo.is_streaming
    manager.create_streamer("cam_camera", 64, 48)
    with pytest.raises(ValueError, match="exists"):
        manager.create_stereo_streamer("cam", 64, 48)
    manager.stop_all_streams()
    assert not stereo.is_streaming
    stereo.stop_stream()  # again: nothing happens
    stereo.update_cv_images(marked(1), marked(2))  # ignored
    assert server.video.windows() == ()
