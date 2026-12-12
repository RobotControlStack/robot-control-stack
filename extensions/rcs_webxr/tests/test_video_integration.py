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
