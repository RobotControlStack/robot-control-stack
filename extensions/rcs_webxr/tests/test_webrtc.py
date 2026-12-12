"""Unit tests of the WebRTC video sender (rcs_webxr.webrtc), with an aiortc receiver in the same event loop."""

import asyncio
import threading
import time
from collections.abc import Awaitable, Callable
from typing import Any

import av
import numpy as np
import pytest
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from aiortc.mediastreams import MediaStreamError
from rcs_webxr import webrtc
from rcs_webxr.types import StreamConfig
from rcs_webxr.webrtc import (
    H264,
    VP8,
    EncodedVideoTrack,
    PeerSession,
    VideoEncoder,
    VideoFeed,
    compose_frame,
    default_stream_config,
    negotiated_codecs,
    output_size,
)

RED = (0, 0, 255)  # BGR
BLUE = (255, 0, 0)
GREEN = (0, 255, 0)
TIMEOUT = 20.0  # s; the first H.264 frame over a fresh connection takes about 0.1 to 1 s


def solid(color: tuple[int, int, int], width: int = 64, height: int = 48) -> np.ndarray:
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[:] = color
    return image


def quadrants(width: int = 320, height: int = 240) -> np.ndarray:
    """Red, green, blue and white quadrants (BGR): large flat regions survive lossy coding."""
    image = np.zeros((height, width, 3), dtype=np.uint8)
    h, w = height // 2, width // 2
    image[:h, :w] = RED
    image[:h, w:] = GREEN
    image[h:, :w] = BLUE
    image[h:, w:] = (255, 255, 255)
    return image


def mean_color(image: np.ndarray, rows: slice, cols: slice) -> np.ndarray:
    return image[rows, cols].reshape(-1, 3).mean(axis=0)


def assert_color(actual: np.ndarray, expected: tuple[int, int, int], tol: float = 30.0) -> None:
    assert np.all(np.abs(actual - np.asarray(expected)) < tol), f"{actual} is not {expected}"


def run(coro_fn: Callable[[], Awaitable[Any]], timeout: float = 60.0) -> Any:
    async def main() -> Any:
        return await asyncio.wait_for(coro_fn(), timeout)

    return asyncio.run(main())


def config(name: str = "cam", width: int = 64, height: int = 48, **changes: Any) -> StreamConfig:
    return default_stream_config(name, width, height, **changes)


# --- sizes and composition ------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("size", "max_width", "expected"),
    [
        ((1280, 720), 960, (960, 540)),
        ((1280, 720), 1280, (1280, 720)),
        ((640, 480), 960, (640, 480)),
        ((641, 481), 960, (640, 480)),  # even sizes for YUV 4:2:0
        ((1280, 721), 640, (640, 360)),
        ((3000, 1), 16, (16, 2)),  # at least 2
    ],
)
def test_output_size(size: tuple[int, int], max_width: int, expected: tuple[int, int]):
    assert output_size(*size, max_width) == expected


def test_output_size_rejects_empty_images():
    with pytest.raises(ValueError, match="positive"):
        output_size(0, 10, 100)


def test_compose_mono_scales_and_converts():
    frame = compose_frame([quadrants(320, 240)], (160, 120))
    assert (frame.width, frame.height, frame.format.name) == (160, 120, "yuv420p")
    back = frame.to_ndarray(format="bgr24")
    assert_color(mean_color(back, slice(10, 50), slice(10, 70)), RED)
    assert_color(mean_color(back, slice(70, 110), slice(90, 150)), (255, 255, 255))


def test_compose_stereo_side_by_side_left_in_left_half():
    frame = compose_frame([solid(RED, 64, 48), solid(BLUE, 64, 48)], (32, 24))
    assert (frame.width, frame.height) == (64, 24)
    back = frame.to_ndarray(format="bgr24")
    assert_color(mean_color(back, slice(None), slice(0, 28)), RED)
    assert_color(mean_color(back, slice(None), slice(36, 64)), BLUE)


def test_compose_stereo_scales_a_right_image_of_another_size():
    frame = compose_frame([solid(RED, 64, 48), solid(BLUE, 100, 30)], (64, 48))
    assert (frame.width, frame.height) == (128, 48)
    back = frame.to_ndarray(format="bgr24")
    assert_color(mean_color(back, slice(None), slice(70, 128)), BLUE)


def test_compose_rejects_three_images():
    with pytest.raises(ValueError, match="one or two"):
        compose_frame([solid(RED)] * 3, (64, 48))


# --- encoder ----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("codec", [H264, VP8])
def test_encoder_keyframes_size_changes_and_timestamps(codec: webrtc.Codec):
    encoder = VideoEncoder(codec, bitrate=500_000, rate=30.0)
    frame = compose_frame([quadrants(320, 240)], (320, 240))
    keys = []
    for i in range(5):
        frame.pts = 1000 + 3000 * i
        packets = encoder.encode(frame, keyframe=i == 3)
        assert len(packets) == 1  # zerolatency / realtime: one packet per frame, no delay
        assert packets[0].pts == frame.pts
        assert packets[0].time_base == webrtc.TIME_BASE
        keys.append(packets[0].is_keyframe)
    assert keys == [True, False, False, True, False]
    # a new size opens a new encoder context, which starts with a keyframe
    small = compose_frame([quadrants(320, 240)], (160, 120))
    small.pts = 20000
    assert encoder.encode(small)[0].is_keyframe
    assert encoder.frames == 6
    assert encoder.keyframes == 3
    assert encoder.last_encode_time > 0


def test_encoder_rejects_unknown_codec():
    with pytest.raises(ValueError, match="unsupported"):
        VideoEncoder("av1", 500_000, 30.0)  # type: ignore[arg-type]


def test_h264_stream_is_constrained_baseline():
    encoder = VideoEncoder(H264, bitrate=500_000, rate=30.0)
    frame = compose_frame([quadrants()], (320, 240))
    frame.pts = 0
    data = bytes(encoder.encode(frame)[0])
    sps = data.index(b"\x00\x00\x01\x67") + 4  # NAL type 7 after a start code
    profile_idc, constraints = data[sps], data[sps + 1]
    assert profile_idc == 66  # Baseline
    assert constraints & 0x40  # constraint_set1_flag: Constrained Baseline


def test_encoder_bitrate_is_bounded():
    rng = np.random.default_rng(1)
    noise = (rng.random((240, 320, 3)) * 255).astype(np.uint8)
    encoder = VideoEncoder(H264, bitrate=300_000, rate=30.0)
    total = 0
    for i in range(60):
        frame = compose_frame([np.roll(noise, 7 * i, axis=1)], (320, 240))
        frame.pts = 3000 * i
        total += sum(p.size for p in encoder.encode(frame))
    kbps = total * 8 / 2.0 / 1000  # 60 frames at 30 fps: 2 s
    assert kbps < 300 * 1.6, f"{kbps:.0f} kbit/s for a 300 kbit/s target"


# --- feed -------------------------------------------------------------------------------------------------------


def test_update_validates_and_copies():
    feed = VideoFeed(config())
    image = solid(RED)
    feed.update(image)
    image[:] = 0  # the caller may reuse its buffer
    assert feed._input is not None
    assert feed._input.images[0].max() == 255
    with pytest.raises(ValueError, match="BGR image"):
        feed.update(np.zeros((4, 4, 2), dtype=np.uint8))
    with pytest.raises(ValueError, match="mono"):
        feed.update_pair(solid(RED), solid(BLUE))
    feed.update(np.zeros((48, 64), dtype=np.uint8))  # gray: expanded to BGR
    feed.update(np.zeros((48, 64, 4), dtype=np.uint8))  # BGRA: alpha dropped
    feed.update(np.full((48, 64, 3), 300.0))  # float: clipped
    assert feed._input.images[0].dtype == np.uint8
    assert feed.images_received == 4
    assert feed.has_image


def test_update_keeps_only_the_newest_image():
    feed = VideoFeed(config())
    for color in (RED, GREEN, BLUE):
        feed.update(solid(color))
    assert feed._input is not None
    assert feed._input.seq == 3
    assert tuple(feed._input.images[0][0, 0]) == BLUE


def test_update_is_cheap_and_never_waits():
    feed = VideoFeed(config(width=1280, height=720))
    image = np.zeros((720, 1280, 3), dtype=np.uint8)
    times = []
    for _ in range(30):
        start = time.perf_counter()
        feed.update(image[:, :, ::-1])  # what QuestOperator passes: a reversed view
        times.append(time.perf_counter() - start)
    assert max(times) < 0.05


def test_stereo_feed_takes_pairs_and_mono_images():
    feed = VideoFeed(config(stereo=True))
    assert feed.stereo
    feed.update_pair(solid(RED), solid(BLUE))
    assert feed._input is not None and len(feed._input.images) == 2
    feed.update(solid(GREEN))  # one image for both eyes
    assert len(feed._input.images) == 2


def test_reconfigure_changes_size_and_drops_an_image_of_the_old_kind():
    feed = VideoFeed(config())
    feed.update(solid(RED))
    feed.reconfigure(config(width=1280, height=720, max_width=640))
    assert feed.size == (640, 360)
    assert feed.has_image
    feed.reconfigure(config(width=1280, height=720, stereo=True))
    assert not feed.has_image
    with pytest.raises(ValueError, match="rename"):
        feed.reconfigure(config(name="other"))


class Collector(EncodedVideoTrack):
    """A track that records what the feed delivers, with the time."""

    def __init__(self, feed: VideoFeed) -> None:
        super().__init__(feed)
        self.received: list[tuple[float, av.Packet]] = []

    def deliver(self, packets: Any) -> None:
        super().deliver(packets)
        while self._queue:
            self.received.append((time.monotonic(), self._queue.popleft()))


def test_feed_paces_at_max_rate_and_repeats_the_last_image():
    async def main() -> None:
        feed = VideoFeed(config(max_rate=20.0))
        track = Collector(feed)
        track.start(H264)
        assert feed.running
        await asyncio.sleep(0.2)
        assert track.received == []  # nothing before the first image
        feed.update(solid(RED))
        await asyncio.sleep(1.0)
        count = len(track.received)
        assert 14 <= count <= 22, count  # 20 fps, the same image repeated
        assert track.received[0][1].is_keyframe
        stamps = np.array([packet.pts for _, packet in track.received], dtype=np.int64)
        assert np.all(np.diff(stamps) > 0)
        gaps = np.diff(stamps) / webrtc.VIDEO_CLOCK_RATE
        assert 0.03 < float(np.median(gaps)) < 0.07
        assert count <= feed.frames_encoded <= count + 1  # one more may be on its way
        assert len(feed.encode_times) == feed.frames_encoded
        track.stop()
        await asyncio.sleep(0.1)
        assert not feed.running  # no receiver: no encoding
        await feed.aclose()

    run(main)


def test_feed_encodes_once_for_all_tracks_of_a_codec_and_keyframes_a_new_track():
    async def main() -> None:
        feed = VideoFeed(config(max_rate=30.0))
        feed.update(solid(RED))
        first = Collector(feed)
        first.start(H264)
        await asyncio.sleep(0.5)
        second = Collector(feed)
        second.start(H264)
        await asyncio.sleep(0.5)
        assert second.received[0][1].is_keyframe
        assert len(feed._encoders) == 1
        # the packets of the second are the very packets of the first (one encoder)
        shared = {id(p) for _, p in first.received} & {id(p) for _, p in second.received}
        assert len(shared) >= len(second.received) - 1
        vp8 = Collector(feed)
        vp8.start(VP8)
        await asyncio.sleep(0.5)
        assert vp8.received and vp8.received[0][1].is_keyframe
        assert set(feed._encoders) == {H264, VP8}
        vp8.stop()
        assert set(feed._encoders) == {H264}
        await feed.aclose()
        assert first.readyState == "ended"
        assert not feed.running

    run(main)


def test_track_skips_to_a_keyframe_when_it_falls_behind():
    async def main() -> None:
        feed = VideoFeed(config(max_rate=30.0))
        track = EncodedVideoTrack(feed)  # nobody calls recv(): a stalled sender
        feed.update(quadrants(64, 48))
        track.start(H264)
        await asyncio.sleep(1.0)
        assert track.packets_skipped > 0
        assert len(track._queue) <= webrtc.MAX_QUEUED_PACKETS
        # what is queued now starts with a keyframe, so the browser can decode it
        await asyncio.sleep(0)
        first = await asyncio.wait_for(track.recv(), 2.0)
        while not first.is_keyframe and track._queue:
            first = await asyncio.wait_for(track.recv(), 2.0)
        assert first.is_keyframe or track.wants_keyframe
        await feed.aclose()
        with pytest.raises(MediaStreamError):
            await track.recv()

    run(main)


def test_keyframe_requests_are_rate_limited():
    async def main() -> None:
        feed = VideoFeed(config(max_rate=30.0))
        track = Collector(feed)
        feed.update(solid(RED))
        track.start(H264)
        await asyncio.sleep(0.3)
        start = len(track.received)
        for _ in range(20):  # a burst of PLIs
            track.request_keyframe()
            await asyncio.sleep(0.02)
        await asyncio.sleep(0.3)
        keys = sum(1 for _, p in track.received[start:] if p.is_keyframe)
        assert 1 <= keys <= 4
        await feed.aclose()

    run(main)


def test_feed_survives_encoder_errors(caplog: pytest.LogCaptureFixture):
    async def main() -> None:
        feed = VideoFeed(config(max_rate=30.0))
        track = Collector(feed)
        track.start(H264)
        calls = 0
        original = webrtc.compose_frame

        def broken(images: Any, size: Any) -> Any:
            nonlocal calls
            calls += 1
            if calls <= 3:
                msg = "bad image"
                raise RuntimeError(msg)
            return original(images, size)

        webrtc.compose_frame = broken  # type: ignore[assignment]
        try:
            for _ in range(6):
                feed.update(solid(RED))
                await asyncio.sleep(0.05)
            await asyncio.sleep(0.3)
        finally:
            webrtc.compose_frame = original
        assert track.received
        await feed.aclose()

    run(main)
    assert sum("could not encode" in r.message for r in caplog.records) == 1  # logged once


def test_feed_warns_once_about_images_of_another_size(caplog: pytest.LogCaptureFixture):
    async def main() -> None:
        feed = VideoFeed(config(width=64, height=48, max_rate=30.0))
        track = Collector(feed)
        track.start(H264)
        for _ in range(3):
            feed.update(solid(RED, 100, 50))
            await asyncio.sleep(0.05)
        await asyncio.sleep(0.2)
        assert track.received
        await feed.aclose()

    run(main)
    assert sum("scaling them" in r.message for r in caplog.records) == 1


def test_subscribing_after_close_does_nothing():
    async def main() -> None:
        feed = VideoFeed(config())
        await feed.aclose()
        track = EncodedVideoTrack(feed)
        track.start(H264)
        assert not feed.running
        assert feed.subscriber_count == 0

    run(main)


# --- negotiation ------------------------------------------------------------------------------------------------


def test_codec_preferences_put_constrained_baseline_h264_first():
    prefs = webrtc.codec_preferences()
    names = [(c.mimeType, c.parameters.get("profile-level-id")) for c in prefs]
    assert names[0] == ("video/H264", "42e01f")
    assert names[1] == ("video/H264", "42001f")
    assert names[2][0] == "video/VP8"
    assert names[-1][0] == "video/rtx"


def drop_codec(sdp: str, name: str) -> str:
    """``sdp`` without the payload types of codec ``name`` (and their RTX)."""
    lines = sdp.splitlines()
    drop = {line.split()[0].split(":")[1] for line in lines if line.startswith("a=rtpmap:") and f" {name}/" in line}
    drop |= {
        line.split()[0].split(":")[1]
        for line in lines
        if line.startswith("a=fmtp:") and any(f"apt={pt}" in line for pt in list(drop))
    }
    kept = []
    for line in lines:
        if line.startswith("m=video"):
            parts = line.split()
            kept.append(" ".join(parts[:3] + [pt for pt in parts[3:] if pt not in drop]))
        elif not (line.startswith(("a=rtpmap:", "a=fmtp:", "a=rtcp-fb:")) and line.split()[0].split(":")[1] in drop):
            kept.append(line)
    return "\r\n".join(kept) + "\r\n"


class Receiver:
    """The browser's end, with aiortc: answers offers and decodes the tracks, by mid."""

    def __init__(self, codecs: str = "any") -> None:
        self.pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))  # no STUN: localhost only
        self.codecs = codecs
        self.frames: dict[str, list[np.ndarray]] = {}
        self.tasks: list[asyncio.Task[None]] = []

        @self.pc.on("track")
        def on_track(track: Any) -> None:
            mid = next(t.mid for t in self.pc.getTransceivers() if t.receiver.track is track)
            assert mid is not None
            self.tasks.append(asyncio.ensure_future(self._read(mid, track)))

    async def _read(self, mid: str, track: Any) -> None:
        while True:
            try:
                frame = await track.recv()
            except MediaStreamError:
                return
            self.frames.setdefault(mid, []).append(frame.to_ndarray(format="bgr24"))

    async def answer(self, offer: str, *, strip_candidates: bool = False) -> tuple[str, list[str]]:
        await self.pc.setRemoteDescription(RTCSessionDescription(sdp=offer, type="offer"))
        await self.pc.setLocalDescription(await self.pc.createAnswer())
        assert self.pc.localDescription is not None
        sdp = self.pc.localDescription.sdp
        if self.codecs == "vp8":  # like a browser without H.264
            sdp = drop_codec(sdp, "H264")
        if not strip_candidates:
            return sdp, []
        lines = sdp.splitlines()
        candidates = [line[2:] for line in lines if line.startswith("a=candidate:")]
        kept = [line for line in lines if not line.startswith(("a=candidate:", "a=end-of-candidates"))]
        return "\r\n".join(kept) + "\r\n", candidates

    async def wait_frames(self, mid: str, count: int = 1, timeout: float = TIMEOUT) -> np.ndarray:
        deadline = time.monotonic() + timeout
        while len(self.frames.get(mid, [])) < count:
            assert time.monotonic() < deadline, f"no video on mid {mid}"
            await asyncio.sleep(0.02)
        return self.frames[mid][-1]

    async def close(self) -> None:
        await self.pc.close()
        for task in self.tasks:
            task.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)


def test_peer_session_sends_a_mono_window_end_to_end():
    async def main() -> None:
        feed = VideoFeed(config("quad", 320, 240, max_rate=30.0))
        feed.update(quadrants(320, 240))
        session = PeerSession("test browser")
        receiver = Receiver()
        try:
            assert session.sync([feed])
            assert not session.sync([feed])
            assert session.mids() == {"quad": None}
            offer = await session.create_offer()
            assert "a=candidate:" in offer  # aiortc gathers before it returns
            assert "stun" not in offer.lower()
            mid = session.mids()["quad"]
            assert mid == "0"
            answer, candidates = await receiver.answer(offer, strip_candidates=True)
            assert candidates
            # trickled candidates may come before the answer is applied: they wait for it
            await session.add_candidate(candidates[0], mid, 0)
            codecs = await session.accept_answer(answer)
            assert codecs == {"quad": H264}
            for candidate in candidates[1:]:
                await session.add_candidate(candidate, None, None)
            await session.add_candidate("", None, None)  # end of candidates
            image = await receiver.wait_frames(mid, 3)
            assert image.shape == (240, 320, 3)
            assert_color(mean_color(image, slice(20, 100), slice(20, 140)), RED)
            assert_color(mean_color(image, slice(20, 100), slice(180, 300)), GREEN)
            assert_color(mean_color(image, slice(140, 220), slice(20, 140)), BLUE)
            assert_color(mean_color(image, slice(140, 220), slice(180, 300)), (255, 255, 255))
            assert session.track("quad") is not None
            assert session.windows == ["quad"]
            assert session.has_transceivers
        finally:
            await receiver.close()
            await session.close()
            await session.close()  # idempotent
            await feed.aclose()

    run(main)


def test_peer_session_adds_and_removes_windows_by_renegotiation():
    async def main() -> None:
        red = VideoFeed(config("red", 64, 48))
        blue = VideoFeed(config("blue", 64, 48, stereo=True))
        red.update(solid(RED))
        blue.update_pair(solid(RED), solid(BLUE))
        session = PeerSession()
        receiver = Receiver()
        try:
            session.sync([red])
            answer, _ = await receiver.answer(await session.create_offer())
            await session.accept_answer(answer)
            await receiver.wait_frames("0")

            assert session.sync([red, blue])
            answer, _ = await receiver.answer(await session.create_offer())
            assert await session.accept_answer(answer) == {"red": H264, "blue": H264}
            assert session.mids() == {"red": "0", "blue": "1"}
            stereo = await receiver.wait_frames("1")
            assert stereo.shape == (48, 128, 3)  # side by side
            assert_color(mean_color(stereo, slice(None), slice(0, 56)), RED)
            assert_color(mean_color(stereo, slice(None), slice(72, 128)), BLUE)
            before = len(receiver.frames["0"])
            await receiver.wait_frames("0", before + 3)  # the first window keeps going

            # remove the first: its transceiver goes inactive and its mid is not reused
            assert session.sync([blue])
            answer, _ = await receiver.answer(await session.create_offer())
            await session.accept_answer(answer)
            assert session.mids() == {"blue": "1"}
            assert red.subscriber_count == 0
            # and a window of the same name later gets a new transceiver
            red2 = VideoFeed(config("red", 64, 48))
            red2.update(solid(GREEN))
            session.sync([blue, red2])
            answer, _ = await receiver.answer(await session.create_offer())
            await session.accept_answer(answer)
            assert session.mids() == {"blue": "1", "red": "2"}
            green = await receiver.wait_frames("2")
            assert_color(mean_color(green, slice(None), slice(None)), GREEN)
            await red2.aclose()
        finally:
            await receiver.close()
            await session.close()
            await red.aclose()
            await blue.aclose()

    run(main)


def test_peer_session_falls_back_to_vp8(caplog: pytest.LogCaptureFixture):
    async def main() -> None:
        feed = VideoFeed(config("cam", 64, 48))
        feed.update(solid(BLUE))
        session = PeerSession("vp8 browser")
        receiver = Receiver(codecs="vp8")
        try:
            session.sync([feed])
            answer, _ = await receiver.answer(await session.create_offer())
            assert negotiated_codecs(answer) == {"0": VP8}
            assert await session.accept_answer(answer) == {"cam": VP8}
            image = await receiver.wait_frames("0", 2)
            assert_color(mean_color(image, slice(None), slice(None)), BLUE)
        finally:
            await receiver.close()
            await session.close()
            await feed.aclose()

    run(main)
    assert any("does not offer H.264" in r.message for r in caplog.records)


def test_negotiated_codecs_takes_the_answers_order_and_rejected_lines():
    sdp = "\r\n".join(
        [
            "v=0",
            "o=- 1 1 IN IP4 0.0.0.0",
            "s=-",
            "t=0 0",
            "m=video 9 UDP/TLS/RTP/SAVPF 97 99",
            "c=IN IP4 0.0.0.0",
            "a=mid:0",
            "a=rtpmap:97 VP8/90000",
            "a=rtpmap:99 H264/90000",
            "m=video 0 UDP/TLS/RTP/SAVPF 99",
            "c=IN IP4 0.0.0.0",
            "a=mid:1",
            "a=rtpmap:99 H264/90000",
            "m=video 9 UDP/TLS/RTP/SAVPF 100",
            "c=IN IP4 0.0.0.0",
            "a=mid:2",
            "a=rtpmap:100 AV1/90000",
            "",
        ]
    )
    assert negotiated_codecs(sdp) == {"0": VP8, "1": None, "2": None}


def test_answer_without_common_codec_is_refused():
    async def main() -> None:
        feed = VideoFeed(config("cam", 64, 48))
        session = PeerSession()
        receiver = Receiver()
        try:
            session.sync([feed])
            answer, _ = await receiver.answer(await session.create_offer())
            answer = answer.replace("H264/90000", "X264/90000").replace("VP8/90000", "XP8/90000")
            with pytest.raises(Exception):  # noqa: B017, PT011 - aiortc refuses an answer without common codecs
                await session.accept_answer(answer)
        finally:
            await receiver.close()
            await session.close()
            await feed.aclose()

    run(main)


def test_pli_from_the_browser_requests_a_keyframe():
    async def main() -> None:
        feed = VideoFeed(config("cam", 64, 48))
        session = PeerSession()
        session.sync([feed])
        track = session.track("cam")
        assert track is not None
        track.wants_keyframe = False
        feed._keyframe_requested = False
        sender = session.pc.getTransceivers()[0].sender
        sender._send_keyframe()  # what aiortc calls on RTCP PLI/FIR
        assert track.wants_keyframe
        assert feed._keyframe_requested
        await session.close()
        await feed.aclose()

    run(main)


def test_no_threads_left_after_close():
    before = set(threading.enumerate())

    async def main() -> None:
        feed = VideoFeed(config("cam", 64, 48))
        feed.update(solid(RED))
        session = PeerSession()
        receiver = Receiver()
        session.sync([feed])
        answer, _ = await receiver.answer(await session.create_offer())
        await session.accept_answer(answer)
        await receiver.wait_frames("0")
        await receiver.close()
        await session.close()
        await feed.aclose()
        loop = asyncio.get_running_loop()
        await loop.shutdown_default_executor()

    run(main)
    deadline = time.monotonic() + 5.0
    while set(threading.enumerate()) - before and time.monotonic() < deadline:
        time.sleep(0.05)
    assert not set(threading.enumerate()) - before
