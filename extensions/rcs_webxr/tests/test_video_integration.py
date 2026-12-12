"""Camera windows end to end: the real server streams WebRTC video to FakeHeadsets (aiortc) over localhost.

H.264 is lossy and the first frame of a new connection takes a while (ICE, DTLS, a keyframe), so the tests use
generous timeouts and check the content of pictures with large flat regions, not exact frame counts.
"""

import threading
import time
from collections.abc import Callable, Iterator
from typing import Any

import numpy as np
import pytest
from rcs_webxr.core.video_streamer import VideoStreamerManager
from rcs_webxr.server import WebXRServer
from rcs_webxr.testing import FakeHeadset
from rcs_webxr.types import StreamConfig
from rtc_helpers import (
    BLUE,
    GREEN,
    RED,
    assert_color,
    assert_quadrants,
    mean_color,
    quadrants,
    solid,
)
from webxr_helpers import wait_until

TIMEOUT = 20.0


@pytest.fixture()
def server(make_server: Callable[..., WebXRServer]) -> WebXRServer:
    return make_server()


@pytest.fixture()
def headsets(server: WebXRServer) -> Iterator[Callable[..., FakeHeadset]]:
    made: list[FakeHeadset] = []

    def make(**kwargs: Any) -> FakeHeadset:
        kwargs.setdefault("video", True)
        kwargs.setdefault("timeout", TIMEOUT)
        headset = FakeHeadset(server, **kwargs)
        made.append(headset)
        return headset

    yield make
    for headset in made:
        headset.close()


@pytest.fixture(autouse=True)
def _no_leaked_video_threads() -> Iterator[None]:
    """No thread of any kind (aiortc decoders, encoder pools, event loops) outlives a test."""
    before = set(threading.enumerate())
    yield
    deadline = time.monotonic() + 5.0
    while set(threading.enumerate()) - before and time.monotonic() < deadline:
        time.sleep(0.02)
    leaked = set(threading.enumerate()) - before
    assert not leaked, f"threads left running: {leaked}"


def whole(image: np.ndarray) -> np.ndarray:
    return mean_color(image, slice(None), slice(None))


def test_mono_window_arrives_decoded(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    feed = server.video.add_window(StreamConfig(name="quad", width=640, height=480, max_width=320))
    feed.update(quadrants(640, 480))
    headset = headsets()
    frame = headset.wait_video_frame("quad")
    assert frame.image.shape == (240, 320, 3)  # scaled down to max_width
    assert_quadrants(frame.image)
    assert frame.window == "quad"
    assert frame.mid == headset.window_mid("quad") == "0"
    assert frame.pts is not None
    assert frame.received_at <= time.monotonic()
    [window] = headset.video_windows or ()
    assert (window.name, window.width, window.height, window.stereo, window.track_id) == ("quad", 320, 240, False, "0")
    # the same image is repeated at the stream's rate
    later = headset.wait_video_frame("quad")
    assert later.index > frame.index
    assert headset.video_frame_counts["quad"] >= later.index
    assert headset.video_errors == []


@pytest.mark.parametrize("trickle", [True, False])
def test_with_and_without_trickled_candidates(server: WebXRServer, headsets: Callable[..., FakeHeadset], trickle: bool):
    server.video.add_window(StreamConfig(name="cam", width=64, height=48)).update(solid(GREEN))
    headset = headsets(trickle=trickle)
    assert_color(whole(headset.wait_video_frame("cam").image), GREEN)


def test_wait_video_frame_new_and_newest(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    feed = server.video.add_window(StreamConfig(name="cam", width=64, height=48, max_rate=10))
    headset = headsets()
    with pytest.raises(TimeoutError):
        headset.wait_video_frame("cam", timeout=0.3)  # nothing before the first image
    with pytest.raises(TimeoutError):
        headset.wait_video_frame("unknown", timeout=0.1)
    feed.update(solid(RED))
    first = headset.wait_video_frame("cam")
    newest = headset.wait_video_frame("cam", new=False)
    assert newest.index >= first.index
    feed.update(solid(BLUE))
    deadline = time.monotonic() + TIMEOUT
    while time.monotonic() < deadline:  # the newest image replaces the old one within a frame or two
        if np.allclose(whole(headset.wait_video_frame("cam").image), BLUE, atol=30):
            break
    assert_color(whole(headset.wait_video_frame("cam").image), BLUE)


def test_a_headset_without_video_ignores_offers(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    server.video.add_window(StreamConfig(name="cam", width=64, height=48))
    headset = headsets(video=False)
    headset.wait_until(lambda h: h.offers)
    assert headset.video_windows is not None
    with pytest.raises(RuntimeError, match="video=True"):
        headset.wait_video_frame("cam")
    assert headset.video_frame_counts == {}


def test_reconnect_receives_video_again(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    server.video.add_window(StreamConfig(name="cam", width=64, height=48)).update(solid(RED))
    headset = headsets()
    headset.wait_video_frame("cam")
    before = headset.video_frame_counts["cam"]
    headset.reconnect()
    assert headset.offers == [] or len(headset.offers) == 1
    frame = headset.wait_video_frame("cam")
    assert_color(whole(frame.image), RED)
    assert len(headset.offers) == 1  # a fresh negotiation on the new connection
    assert frame.index <= headset.video_frame_counts["cam"]  # counted anew on this connection
    assert before > 0
    wait_until(lambda: server.video.peer_count == 1)


def test_manager_streams_reach_the_headset(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    manager = VideoStreamerManager(server=server)
    streamer = manager.create_streamer("front_camera", 320, 240)
    streamer.update_cv_image(quadrants(320, 240))
    headset = headsets()
    assert_quadrants(headset.wait_video_frame("front").image)


def test_stereo_window_red_left_blue_right(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    manager = VideoStreamerManager(server=server)
    left = manager.create_streamer("head_camera_left", 320, 240)
    right = manager.create_streamer("head_camera_right", 320, 240)
    headset = headsets()
    left.update_cv_image(solid(RED, 320, 240))
    right.update_cv_image(solid(BLUE, 320, 240))
    frame = headset.wait_video_frame("head")
    assert frame.image.shape == (240, 640, 3)  # one track: left | right
    assert_color(mean_color(frame.image, slice(None), slice(0, 300)), RED)
    assert_color(mean_color(frame.image, slice(None), slice(340, 640)), BLUE)
    [window] = headset.video_windows or ()
    assert (window.name, window.width, window.height, window.stereo) == ("head", 320, 240, True)
    assert window.track_id == frame.mid


def test_a_right_eye_of_another_size_is_scaled_to_the_left(
    server: WebXRServer, headsets: Callable[..., FakeHeadset], caplog: pytest.LogCaptureFixture
):
    manager = VideoStreamerManager(server=server)
    stereo = manager.create_stereo_streamer("zed", 320, 240)
    headset = headsets()
    stereo.update_cv_images(solid(RED, 320, 240), solid(BLUE, 160, 100))
    frame = headset.wait_video_frame("zed")
    assert frame.image.shape == (240, 640, 3)
    assert_color(mean_color(frame.image, slice(None), slice(340, 640)), BLUE)
    assert sum("differs in size" in r.getMessage() for r in caplog.records) == 1


def test_window_list_matches_the_tracks(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    manager = VideoStreamerManager(server=server, max_width=320)
    colors = {"left_wrist": RED, "right_wrist": GREEN, "side": BLUE}
    for name, color in colors.items():
        manager.create_streamer(f"{name}_camera", 640, 360).update_cv_image(solid(color, 640, 360))
    headset = headsets()
    for name, color in colors.items():
        frame = headset.wait_video_frame(name)
        assert frame.image.shape == (180, 320, 3)
        assert_color(whole(frame.image), color)
    windows = {w.name: w for w in headset.video_windows or ()}
    assert set(windows) == set(colors)
    assert len({w.track_id for w in windows.values()}) == 3
    for name in colors:
        assert headset.wait_video_frame(name).mid == windows[name].track_id
        assert (windows[name].width, windows[name].height, windows[name].stereo) == (320, 180, False)


def test_a_window_added_later_arrives_while_the_old_one_continues(
    server: WebXRServer, headsets: Callable[..., FakeHeadset]
):
    manager = VideoStreamerManager(server=server)
    first = manager.create_streamer("a_camera", 64, 48)
    first.update_cv_image(solid(RED))
    headset = headsets()
    headset.wait_video_frame("a")
    offers = len(headset.offers)
    second = manager.create_streamer("b_camera", 64, 48)
    second.update_cv_image(solid(BLUE))
    assert_color(whole(headset.wait_video_frame("b").image), BLUE)
    assert len(headset.offers) == offers + 1  # renegotiated
    before = headset.video_frame_counts["a"]
    frame = headset.wait_video_frame("a")
    assert frame.index > before
    assert_color(whole(frame.image), RED)


def test_a_mono_eye_becomes_a_stereo_window(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    manager = VideoStreamerManager(server=server)
    left = manager.create_streamer("head_camera_left", 64, 48)
    left.update_cv_image(solid(RED))
    headset = headsets()
    assert headset.wait_video_frame("head").image.shape == (48, 64, 3)
    right = manager.create_streamer("head_camera_right", 64, 48)
    headset.wait_until(lambda h: h.video_windows and h.video_windows[0].stereo)
    deadline = time.monotonic() + TIMEOUT
    frame = None
    while time.monotonic() < deadline:
        left.update_cv_image(solid(RED))
        right.update_cv_image(solid(BLUE))
        frame = headset.wait_video_frame("head")
        if frame.image.shape[1] == 128:
            break
    assert frame is not None and frame.image.shape == (48, 128, 3)
    assert_color(mean_color(frame.image, slice(None), slice(72, 128)), BLUE)


def test_viewers_receive_video_too(server: WebXRServer, headsets: Callable[..., FakeHeadset]):
    feed = server.video.add_window(StreamConfig(name="cam", width=64, height=48))
    feed.update(solid(GREEN))
    operator = headsets()
    viewer = headsets(role="viewer")
    assert viewer.role == "viewer"
    assert_color(whole(viewer.wait_video_frame("cam").image), GREEN)
    assert_color(whole(operator.wait_video_frame("cam").image), GREEN)
    assert feed.subscriber_count == 2
    assert len(feed._encoders) == 1  # encoded once for both


def test_slow_or_absent_consumers_never_block_the_caller_or_the_input_path(
    server: WebXRServer, headsets: Callable[..., FakeHeadset]
):
    from rcs_webxr import protocol

    arrivals: list[float] = []  # server receive time minus headset send time, s
    server.on_message(protocol.Input, lambda _c, msg: arrivals.append(time.time() - msg.timestamp))
    manager = VideoStreamerManager(server=server, max_width=1280, bitrate=3_000_000)
    streamers = [manager.create_streamer(f"cam{i}_camera", 1280, 720) for i in range(3)]
    rng = np.random.default_rng(0)
    noise = (rng.random((720, 1280, 3)) * 255).astype(np.uint8)  # hard to encode
    headset = headsets()  # receives and decodes
    headsets(video=False, role="viewer")  # never answers its offers
    stalled = headsets(role="viewer")
    stalled.pause_reading()  # stops reading the WebSocket
    call_times = []
    start = time.monotonic()
    i = 0
    while time.monotonic() - start < 3.0:
        for streamer in streamers:
            t0 = time.perf_counter()
            streamer.update_cv_image(np.roll(noise, 8 * i, axis=1))
            call_times.append(time.perf_counter() - t0)
        headset.send_input()
        i += 1
        time.sleep(1 / 30)
    assert max(call_times) < 0.05, f"update_cv_image took up to {1000 * max(call_times):.1f} ms"
    wait_until(lambda: len(arrivals) >= i - 1)
    assert max(arrivals) < 0.1, f"input took up to {1000 * max(arrivals):.0f} ms to arrive"
    assert headset.wait_video_frame("cam2").image.shape == (720, 1280, 3)
    stalled.resume_reading()


def _open_fds() -> int:
    import os

    return len(os.listdir("/proc/self/fd"))


def test_stopping_the_server_closes_everything(make_server: Callable[..., WebXRServer]):
    fds = _open_fds()
    server = make_server()
    manager = VideoStreamerManager(server=server)
    manager.create_stereo_streamer("head", 64, 48).update_cv_images(solid(RED), solid(BLUE))
    manager.create_streamer("wrist_camera", 64, 48).update_cv_image(solid(GREEN))
    headset = FakeHeadset(server, video=True, timeout=TIMEOUT)
    viewer = FakeHeadset(server, video=True, role="viewer", timeout=TIMEOUT)
    try:
        headset.wait_video_frame("head")
        viewer.wait_video_frame("wrist")
        assert any(t.name.startswith("rcs_webxr-video") for t in threading.enumerate())
    finally:
        server.stop()
        headset.close()
        viewer.close()
    feeds = server.video.feeds
    assert feeds and not any(feed.running for feed in feeds)
    assert server.video.peer_count == 0
    deadline = time.monotonic() + 5.0
    while _open_fds() > fds and time.monotonic() < deadline:
        time.sleep(0.05)
    assert _open_fds() <= fds, "sockets or files left open"
