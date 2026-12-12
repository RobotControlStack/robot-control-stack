"""WebRTC signalling over the WebSocket (server.video, protocol section 9), with a raw client and aiortc."""

import logging
import threading
import time
from collections.abc import Callable, Iterator
from typing import Any

import pytest
from rcs_webxr import protocol
from rcs_webxr.server import WebXRServer
from rcs_webxr.types import StreamConfig, VideoWindow
from rcs_webxr.video import MAX_WINDOWS, VideoHub, default_placements
from rtc_helpers import (
    BLUE,
    RED,
    LoopThread,
    Receiver,
    assert_color,
    assert_quadrants,
    mean_color,
    quadrants,
    solid,
)
from webxr_helpers import join, recv, wait_until


@pytest.fixture()
def loop() -> Iterator[LoopThread]:
    thread = LoopThread()
    yield thread
    thread.close()


@pytest.fixture()
def server(make_server: Callable[..., WebXRServer]) -> WebXRServer:
    return make_server()


def config(name: str, width: int = 320, height: int = 240, **changes: Any) -> StreamConfig:
    return StreamConfig(name=name, width=width, height=height, **changes)


class Client:
    """A raw browser connection that answers video offers with aiortc."""

    def __init__(self, server: WebXRServer, loop: LoopThread, *, trickle: bool = False, **hello: Any) -> None:
        self.ws, self.welcome = join(server, **hello)
        self.loop = loop
        self.trickle = trickle
        self.receiver = loop.run(self._make_receiver())
        self.messages: list[protocol.Message] = []

    @staticmethod
    async def _make_receiver() -> Receiver:
        return Receiver()

    def next(self, msg_type: type[Any], timeout: float = 10.0) -> Any:
        """Receives until a message of ``msg_type`` (recording the others)."""
        deadline = time.monotonic() + timeout
        while True:
            msg = recv(self.ws, max(0.01, deadline - time.monotonic()))
            self.messages.append(msg)
            if isinstance(msg, msg_type):
                return msg

    def negotiate(self) -> tuple[protocol.RtcOffer, protocol.VideoWindows]:
        """Waits for the next offer, answers it and returns the offer and the window list that follows it."""
        offer = self.next(protocol.RtcOffer)
        end = recv(self.ws)
        assert end == protocol.RtcCandidate(candidate="", sdp_mid=None, sdp_mline_index=None)
        windows = recv(self.ws)
        assert isinstance(windows, protocol.VideoWindows)
        answer, candidates = self.loop.run(self.receiver.answer(offer.sdp, strip_candidates=self.trickle))
        self.send(protocol.RtcAnswer(sdp=answer))
        for candidate in candidates:
            self.send(protocol.RtcCandidate(candidate=candidate, sdp_mid="0", sdp_mline_index=0))
        if self.trickle:
            self.send(protocol.RtcCandidate(candidate="", sdp_mid=None, sdp_mline_index=None))
        return offer, windows

    def send(self, msg: protocol.Message) -> None:
        self.ws.send(protocol.encode(msg))

    def frame(self, mid: str, count: int = 1) -> Any:
        return self.loop.run(self.receiver.wait_frames(mid, count))

    def frames(self, mid: str) -> int:
        return len(self.receiver.frames.get(mid, []))

    def close(self) -> None:
        self.ws.close()
        self.loop.run(self.receiver.close())


@pytest.fixture()
def clients(server: WebXRServer, loop: LoopThread) -> Iterator[Callable[..., Client]]:
    made: list[Client] = []

    def make(**kwargs: Any) -> Client:
        client = Client(server, loop, **kwargs)
        made.append(client)
        return client

    yield make
    for client in made:
        client.close()


def by_name(windows: protocol.VideoWindows) -> dict[str, VideoWindow]:
    return {w.name: w for w in windows.windows}


def test_video_hub_is_created_once(server: WebXRServer):
    assert server.video is server.video
    assert isinstance(server.video, VideoHub)


def test_offer_then_windows_with_mids_and_decoded_video(server: WebXRServer, clients: Callable[..., Client]):
    feed = server.video.add_window(config("quad", max_width=320))
    feed.update(quadrants(320, 240))
    client = clients()
    # session state first: status, then the window list without track ids
    assert isinstance(client.next(protocol.Status), protocol.Status)
    replayed = client.next(protocol.VideoWindows)
    assert [(w.name, w.track_id) for w in replayed.windows] == [("quad", None)]
    offer, windows = client.negotiate()
    assert "m=video" in offer.sdp and "a=sendonly" in offer.sdp
    assert "H264/90000" in offer.sdp
    window = by_name(windows)["quad"]
    assert (window.width, window.height, window.stereo, window.track_id) == (320, 240, False, "0")
    image = client.frame("0", 3)
    assert image.shape == (240, 320, 3)
    assert_quadrants(image)
    assert server.video.peer_count == 1


def test_trickled_browser_candidates_are_used(server: WebXRServer, clients: Callable[..., Client]):
    server.video.add_window(config("cam", 64, 48)).update(solid(RED))
    client = clients(trickle=True)  # the answer carries no candidates; they follow as rtc_candidate
    client.negotiate()
    assert_color(mean_color(client.frame("0"), slice(None), slice(None)), RED)


def test_windows_added_later_are_offered_and_the_old_ones_continue(server: WebXRServer, clients: Callable[..., Client]):
    red = server.video.add_window(config("red", 64, 48))
    red.update(solid(RED))
    client = clients()
    client.negotiate()
    client.frame("0")

    blue = server.video.add_window(config("blue", 64, 48, stereo=True))
    blue.update_pair(solid(RED), solid(BLUE))
    _, windows = client.negotiate()
    assert [(w.name, w.track_id, w.stereo) for w in windows.windows] == [("red", "0", False), ("blue", "1", True)]
    stereo = client.frame("1")
    assert stereo.shape == (48, 128, 3)
    assert_color(mean_color(stereo, slice(None), slice(0, 56)), RED)
    assert_color(mean_color(stereo, slice(None), slice(72, 128)), BLUE)
    before = client.frames("0")
    client.frame("0", before + 3)

    server.video.remove_window("red")
    _, windows = client.negotiate()
    assert [(w.name, w.track_id) for w in windows.windows] == [("blue", "1")]
    assert server.video.feed("red") is None
    server.video.remove_window("red")  # a no-op now


def test_a_changed_window_gets_a_new_offer_and_list(server: WebXRServer, clients: Callable[..., Client]):
    feed = server.video.add_window(config("head", 64, 48))
    feed.update(solid(RED))
    client = clients()
    client.negotiate()
    client.frame("0")
    server.video.reconfigure_window(config("head", 64, 48, stereo=True))
    server.video.reconfigure_window(config("head", 64, 48, stereo=True))  # unchanged: nothing happens
    _, windows = client.negotiate()
    assert [(w.name, w.track_id, w.stereo) for w in windows.windows] == [("head", "0", True)]
    feed.update_pair(solid(RED), solid(BLUE))
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        image = client.frame("0")
        if image.shape[1] == 128:
            break
    assert image.shape == (48, 128, 3)  # same track, now side by side


def test_changes_while_an_offer_waits_are_offered_after_the_answer(server: WebXRServer, clients: Callable[..., Client]):
    server.video.add_window(config("a", 64, 48))
    client = clients()
    offer = client.next(protocol.RtcOffer)
    client.next(protocol.VideoWindows)
    server.video.add_window(config("b", 64, 48))
    server.video.add_window(config("c", 64, 48))
    time.sleep(0.3)
    with pytest.raises(TimeoutError):
        client.next(protocol.RtcOffer, timeout=0.3)  # nothing new before the answer
    answer, _ = client.loop.run(client.receiver.answer(offer.sdp))
    client.send(protocol.RtcAnswer(sdp=answer))
    _, windows = client.negotiate()  # one offer with both new windows
    assert [w.name for w in windows.windows] == ["a", "b", "c"]


def test_late_joiners_and_viewers_get_their_own_negotiation(server: WebXRServer, clients: Callable[..., Client]):
    feed = server.video.add_window(config("cam", 64, 48))
    feed.update(solid(BLUE))
    operator = clients()
    operator.negotiate()
    viewer = clients(role="viewer")
    assert viewer.welcome.role == "viewer"
    _, windows = viewer.negotiate()
    assert by_name(windows)["cam"].track_id == "0"
    assert_color(mean_color(viewer.frame("0"), slice(None), slice(None)), BLUE)
    assert_color(mean_color(operator.frame("0"), slice(None), slice(None)), BLUE)
    assert server.video.peer_count == 2
    # one encoder serves both
    assert feed.subscriber_count == 2


def test_reconnect_gets_a_fresh_negotiation(server: WebXRServer, clients: Callable[..., Client]):
    server.video.add_window(config("cam", 64, 48)).update(solid(RED))
    first = clients()
    first.negotiate()
    first.frame("0")
    first.close()
    wait_until(lambda: server.video.peer_count == 0)
    second = clients()
    _, windows = second.negotiate()
    assert by_name(windows)["cam"].track_id == "0"
    assert_color(mean_color(second.frame("0"), slice(None), slice(None)), RED)


def test_no_offer_without_windows(server: WebXRServer, clients: Callable[..., Client]):
    client = clients()
    client.next(protocol.Status)
    with pytest.raises(TimeoutError):
        client.next(protocol.RtcOffer, timeout=0.5)
    server.video.add_window(config("cam", 64, 48))
    _, windows = client.negotiate()
    assert [w.name for w in windows.windows] == ["cam"]
    server.video.remove_window("cam")
    _, windows = client.negotiate()  # an offer with the transceiver inactive, and an empty list
    assert windows.windows == ()


def test_unexpected_signalling_is_ignored_and_input_keeps_working(
    server: WebXRServer, clients: Callable[..., Client], caplog: pytest.LogCaptureFixture
):
    received: list[protocol.Input] = []
    server.on_message(protocol.Input, lambda _client, msg: received.append(msg))
    assert server.video.peer_count == 0
    client = clients()
    client.send(protocol.RtcAnswer(sdp="v=0"))  # no offer
    client.send(protocol.RtcOffer(sdp="v=0"))  # the browser may not offer
    client.send(protocol.RtcCandidate(candidate="candidate:1", sdp_mid="0", sdp_mline_index=0))  # no connection
    server.video.add_window(config("cam", 64, 48))
    offer = client.next(protocol.RtcOffer)
    client.next(protocol.VideoWindows)
    client.send(protocol.RtcAnswer(sdp="v=0\r\nnot an answer\r\n"))  # broken: logged, the connection stays
    client.send(protocol.RtcCandidate(candidate="candidate:garbage", sdp_mid="0", sdp_mline_index=0))
    from rcs_webxr.testing import neutral_controller_data

    client.send(protocol.Input.from_controller_data(neutral_controller_data()))
    wait_until(lambda: received)
    messages = " ".join(r.getMessage() for r in caplog.records)
    assert "without an offer" in messages
    assert "makes the offers itself" in messages
    wait_until(lambda: "video negotiation failed" in " ".join(r.getMessage() for r in caplog.records))
    assert offer.sdp


def test_window_limits_and_names(server: WebXRServer):
    server.video.add_window(config("cam", 64, 48))
    with pytest.raises(ValueError, match="already"):
        server.video.add_window(config("cam", 64, 48))
    for i in range(MAX_WINDOWS - 1):
        server.video.add_window(config(f"w{i}", 16, 16))
    with pytest.raises(ValueError, match="at most"):
        server.video.add_window(config("one too many", 16, 16))
    with pytest.raises(KeyError):
        server.video.reconfigure_window(config("unknown", 16, 16))
    assert len(server.video.windows()) == MAX_WINDOWS


def test_windows_survive_a_restart_and_threads_end(
    make_server: Callable[..., WebXRServer], loop: LoopThread, caplog: pytest.LogCaptureFixture
):
    caplog.set_level(logging.INFO, logger="rcs_webxr")
    server = make_server()
    feed = server.video.add_window(config("cam", 64, 48))
    feed.update(solid(RED))
    client = Client(server, loop)
    try:
        client.negotiate()
        client.frame("0")
        assert any(t.name.startswith("rcs_webxr-video") for t in threading.enumerate())
    finally:
        server.stop()
        client.close()
    assert not any(t.name.startswith("rcs_webxr-video") for t in threading.enumerate())
    assert not feed.running
    server.start()
    client = Client(server, loop)
    try:
        _, windows = client.negotiate()
        assert [w.name for w in windows.windows] == ["cam"]
        client.frame("0")
    finally:
        client.close()


def test_windows_can_be_managed_while_the_server_is_stopped(make_server: Callable[..., WebXRServer]):
    server = make_server()
    hub = server.video
    server.stop()
    feed = hub.add_window(config("cam", 64, 48))
    feed.update(solid(RED))
    hub.remove_window("cam")
    hub.add_window(config("cam2", 64, 48))
    assert [w.name for w in hub.windows()] == ["cam2"]


def test_default_placements_form_a_row_facing_the_operator():
    placements = default_placements([(960, 540, False), (960, 540, True), (640, 480, False)])
    ys = [p.pos[1] for p in placements]
    assert ys[0] > ys[1] > ys[2]  # first window on the operator's left (+y)
    assert placements[1].width > placements[0].width  # stereo windows are larger
    assert all(p.rot == (0.0, 0.0, 0.0, 1.0) and p.pos[0] > 0 and p.pos[2] > 0 for p in placements)
    # centred: the outer edges are symmetric
    left_edge = ys[0] + placements[0].width / 2
    right_edge = ys[2] - placements[2].width / 2
    assert left_edge == pytest.approx(-right_edge)
    assert default_placements([]) == []


def test_window_sizes_are_after_scaling(server: WebXRServer):
    server.video.add_window(config("wrist", 1280, 720, max_width=960))
    server.video.add_window(config("head", 1280, 720, max_width=640, stereo=True))
    windows = {w.name: w for w in server.video.windows()}
    assert (windows["wrist"].width, windows["wrist"].height) == (960, 540)
    assert (windows["head"].width, windows["head"].height, windows["head"].stereo) == (640, 360, True)
    assert all(w.track_id is None for w in windows.values())


def test_rapid_changes_never_cross_offers_and_answers(
    server: WebXRServer, clients: Callable[..., Client], caplog: pytest.LogCaptureFixture
):
    """Windows added while an offer is being made wait for its answer; every answer matches its offer."""
    client = clients()
    stop = threading.Event()

    def add_windows() -> None:
        for i in range(8):
            server.video.add_window(config(f"w{i}", 64, 48))
            time.sleep(0.002 * (i % 3))
        stop.set()

    adder = threading.Thread(target=add_windows)
    adder.start()
    names: list[str] = []
    while not (stop.is_set() and len(names) == 8):
        _, windows = client.negotiate()
        names = [w.name for w in windows.windows]
        assert all(w.track_id is not None for w in windows.windows)  # only windows of this offer
    adder.join()
    assert names == [f"w{i}" for i in range(8)]
    with pytest.raises(TimeoutError):
        client.next(protocol.RtcOffer, timeout=0.3)
    messages = " ".join(r.getMessage() for r in caplog.records)
    assert "negotiation failed" not in messages
    assert "without an offer" not in messages
