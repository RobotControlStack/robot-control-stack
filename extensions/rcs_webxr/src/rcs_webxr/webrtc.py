"""Camera video over WebRTC with aiortc: image sources, encoding and one peer connection per browser.

The pieces, from the camera to the browser:

* :class:`VideoFeed` is one camera window. :meth:`VideoFeed.update` (or :meth:`VideoFeed.update_pair` for a
  stereo window) takes BGR images as OpenCV produces them, from any thread, and only keeps the newest one: the
  call copies the image and returns, it never waits for the network or the encoder.
* While at least one browser receives the window, the feed runs a pacing task on the event loop of the server.
  It ticks at ``StreamConfig.max_rate`` frames per second; on every tick it takes the newest image (or repeats
  the previous one if no new image arrived, so that the browser keeps a steady stream), scales it down to
  ``StreamConfig.max_width`` (per eye; a stereo window joins left and right side by side first), converts it to
  YUV 4:2:0 with PyAV and encodes it, all in a worker thread, so the event loop stays free for the input path.
  Timestamps are on the 90 kHz RTP video clock, from the wall clock time of the tick.
* The previous image is repeated for at most ``STALE_IMAGE_AFTER`` seconds (counted from when it arrived, or from
  when a browser started receiving, whichever is later). A camera that stops delivering therefore stops the
  stream, and the browser shows "no signal" for the window (after one second without frames) instead of a
  frozen picture that looks live. The next image starts the stream again, with a keyframe.
* The feed encodes **once per codec** for all browsers and hands the encoded packets to one
  :class:`EncodedVideoTrack` per browser; aiortc only packetizes and encrypts them. A browser that falls behind
  loses packets up to the next keyframe (and asks for one); it never slows down the feed or the other browsers.
* :class:`PeerSession` is the ``RTCPeerConnection`` of one browser connection: one send-only transceiver per
  window, created on the server's event loop. It makes the offers and takes the answers and ICE candidates
  that :mod:`rcs_webxr.video` exchanges over the WebSocket.

**Encoder.** aiortc 1.17 has no API to set a sender's bitrate: its own H.264 encoder starts at 1 Mbit/s and
follows the receiver's REMB estimate within 0.5 to 3 Mbit/s (module constants), with x264's default preset and
a fixed level 3.1. aiortc's supported way to control the encoding is to hand it pre-encoded frames: a track
whose ``recv()`` returns ``av.Packet`` is only packetized (``Encoder.pack``). So the feed encodes with PyAV
itself: libx264, Constrained Baseline profile (what browsers negotiate for WebRTC, and what the Quest decodes in
hardware), ``tune=zerolatency`` (no B-frames, no lookahead: one packet per frame), preset ``veryfast``, target
bitrate ``StreamConfig.bitrate`` with the same value as VBV maximum rate and half a second of buffer, so the
rate is bounded, and a keyframe at least every two seconds. Keyframes are also sent when a browser starts
receiving, when it fell behind and when it asks for one (RTCP PLI/FIR; this uses aiortc's ``_send_keyframe``
hook, without it the periodic keyframes still recover the picture). The encoder does not adapt the bitrate to
the link; choose ``bitrate`` for the Wi-Fi in use.

**Codecs.** Every offer lists H.264 first (Constrained Baseline ``42e01f``, then Baseline ``42001f``) and VP8
as fallback, via ``RTCRtpTransceiver.setCodecPreferences``. The browser's answer decides; a browser without
H.264 (some Chromium builds) gets VP8 (libvpx, realtime), which is logged.

**ICE.** The connection runs on the local network only: no STUN or TURN servers, host candidates only
(``RTCConfiguration(iceServers=[])``). aiortc gathers its candidates before it returns an offer, so they are in
the offer's SDP; browsers trickle theirs, including mDNS (``.local``) candidates, which aiortc resolves. The
PC and the headset must reach each other directly (same subnet, no client isolation on the Wi-Fi).
"""

import asyncio
import collections
import concurrent.futures
import fractions
import logging
import math
import threading
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass, replace
from typing import Any, Literal

import av
import numpy as np
from aiortc import (
    MediaStreamTrack,
    RTCConfiguration,
    RTCPeerConnection,
    RTCRtpCodecCapability,
    RTCRtpSender,
    RTCRtpTransceiver,
    RTCSessionDescription,
)
from aiortc.mediastreams import MediaStreamError
from aiortc.sdp import SessionDescription, candidate_from_sdp
from av.video.frame import PictureType
from rcs_webxr.types import StreamConfig

__all__ = [
    "H264",
    "VIDEO_CLOCK_RATE",
    "VP8",
    "Codec",
    "EncodedVideoTrack",
    "PeerSession",
    "VideoEncoder",
    "VideoFeed",
    "as_bgr",
    "codec_preferences",
    "compose_frame",
    "default_stream_config",
    "h264_level",
    "negotiated_codecs",
    "output_size",
]

logger = logging.getLogger(__name__)

Codec = Literal["h264", "vp8"]
H264: Codec = "h264"
VP8: Codec = "vp8"
#: The RTP clock rate of video (RFC 3551): timestamps count 1/90000 s.
VIDEO_CLOCK_RATE = 90_000
TIME_BASE = fractions.Fraction(1, VIDEO_CLOCK_RATE)
#: Seconds between keyframes at the latest.
KEYFRAME_INTERVAL = 2.0
#: Seconds between two keyframes that browsers asked for at most (a burst of PLIs gives one keyframe).
MIN_FORCED_KEYFRAME_INTERVAL = 0.25
#: Encoded frames a browser's track may have waiting; more means it fell behind and skips to the next keyframe.
MAX_QUEUED_PACKETS = 4
#: Threads of one x264 encoder (sliced threads with zerolatency: they add no latency).
ENCODER_THREADS = 2
#: H.264 levels (``level_idc``) with their largest frame and macroblock rate (ITU-T H.264, table A-1).
H264_LEVELS: dict[int, tuple[int, int]] = {
    30: (1_620, 40_500),
    31: (3_600, 108_000),
    32: (5_120, 216_000),
    40: (8_192, 245_760),
    42: (8_704, 522_240),
    50: (22_080, 589_824),
    51: (36_864, 983_040),
    52: (36_864, 2_073_600),
}
#: The highest H.264 level browsers say they can receive: Chromium answers ``profile-level-id=42e01f`` (Constrained
#: Baseline, level 3.1) whatever level an offer advertises, so a stream above it is outside what was negotiated.
BROWSER_H264_LEVEL = 31
#: Seconds the newest image is repeated when no new one arrives; then nothing is sent until the next image.
STALE_IMAGE_AFTER = 1.5


def output_size(width: int, height: int, max_width: int) -> tuple[int, int]:
    """The size an image of ``width`` x ``height`` is encoded at: at most ``max_width`` wide, the aspect ratio
    kept, both even (YUV 4:2:0 needs even sizes) and at least 2."""
    if width < 1 or height < 1:
        msg = f"image size must be positive, got {width}x{height}"
        raise ValueError(msg)
    if width > max_width:
        height = round(height * max_width / width)
        width = max_width
    return max(2, width - width % 2), max(2, height - height % 2)


def h264_level(width: int, height: int, rate: float) -> int:
    """The lowest H.264 level (``level_idc``, e.g. 31 for 3.1) whose frame size and macroblock rate fit a stream
    of ``width`` x ``height`` at ``rate`` frames per second (52 if none does). x264 writes the same level into
    the stream it encodes."""
    macroblocks = math.ceil(width / 16) * math.ceil(height / 16)
    for level, (max_frame, max_rate) in H264_LEVELS.items():
        if macroblocks <= max_frame and macroblocks * rate <= max_rate:
            return level
    return max(H264_LEVELS)


def as_bgr(image: Any) -> np.ndarray:
    """A C-contiguous ``uint8`` copy of a BGR (or gray, or BGRA) image, as ``(height, width, 3)``."""
    array = np.asarray(image)
    if array.ndim == 2:
        array = np.repeat(array[:, :, None], 3, axis=2)
    if array.ndim != 3 or array.shape[2] not in (3, 4) or array.shape[0] < 1 or array.shape[1] < 1:
        msg = f"expected a BGR image of shape (height, width, 3), got shape {array.shape}"
        raise ValueError(msg)
    if array.shape[2] == 4:
        array = array[:, :, :3]
    if array.dtype != np.uint8:
        array = np.clip(array, 0, 255).astype(np.uint8)
    return np.array(array, dtype=np.uint8, order="C", copy=True)


def _resize_bgr(image: np.ndarray, width: int, height: int) -> np.ndarray:
    frame = av.VideoFrame.from_ndarray(image, format="bgr24")
    return frame.reformat(width=width, height=height, format="bgr24").to_ndarray()


def compose_frame(images: Sequence[np.ndarray], size: tuple[int, int]) -> av.VideoFrame:
    """One YUV 4:2:0 frame from BGR images: a mono image scaled to ``size`` (per eye), or a stereo pair side by
    side (left image in the left half, ``2 * width`` x ``height`` in total). A right image of another size than
    the left one is scaled to the left one's size first."""
    width, height = size
    if len(images) == 1:
        source = images[0]
        out_width = width
    elif len(images) == 2:
        left, right = images
        if right.shape[:2] != left.shape[:2]:
            right = _resize_bgr(right, left.shape[1], left.shape[0])
        source = np.hstack((left, right))
        out_width = 2 * width
    else:
        msg = f"expected one or two images, got {len(images)}"
        raise ValueError(msg)
    frame = av.VideoFrame.from_ndarray(source, format="bgr24")
    return frame.reformat(width=out_width, height=height, format="yuv420p")


class VideoEncoder:
    """One PyAV encoder (libx264 or libvpx) with the settings described in the module documentation.

    The encoder context is created for the size of the first frame and again whenever the size changes (the
    first frame after that is a keyframe). Not thread-safe: one call at a time.
    """

    def __init__(self, codec: Codec, bitrate: int, rate: float) -> None:
        if codec not in (H264, VP8):
            msg = f"unsupported codec {codec!r}"
            raise ValueError(msg)
        self.codec = codec
        self.bitrate = bitrate
        self.rate = rate
        self._context: Any = None
        self._size: tuple[int, int] | None = None
        self.frames = 0
        self.keyframes = 0
        #: seconds the newest encode call took
        self.last_encode_time = 0.0

    def _open(self, width: int, height: int) -> Any:
        if self.codec == H264:
            level = h264_level(width, height, self.rate)
            if level > BROWSER_H264_LEVEL:
                logger.warning(
                    "%dx%d at %g fps needs H.264 level %d.%d, above the level %d.%d browsers negotiate; headset "
                    "decoders may refuse it, use a smaller max_width or max_rate",
                    width,
                    height,
                    self.rate,
                    *divmod(level, 10),
                    *divmod(BROWSER_H264_LEVEL, 10),
                )
            context = av.CodecContext.create("libx264", "w")
            context.profile = "Baseline"  # x264 writes constraint_set1: Constrained Baseline (42e0xx)
            options = {
                "preset": "veryfast",
                "tune": "zerolatency",
                "maxrate": str(self.bitrate),
                "bufsize": str(max(self.bitrate // 2, 10_000)),
                "forced-idr": "1",
                "threads": str(ENCODER_THREADS),
            }
        else:
            context = av.CodecContext.create("libvpx", "w")
            options = {
                "deadline": "realtime",
                "cpu-used": "8",
                "lag-in-frames": "0",
                "error-resilient": "1",
                "maxrate": str(self.bitrate),
                "bufsize": str(max(self.bitrate // 2, 10_000)),
                "threads": str(ENCODER_THREADS),
            }
        context.width = width
        context.height = height
        context.pix_fmt = "yuv420p"
        context.time_base = TIME_BASE
        context.framerate = fractions.Fraction(round(self.rate * 1000), 1000)
        context.bit_rate = self.bitrate
        context.gop_size = max(1, round(self.rate * KEYFRAME_INTERVAL))
        context.options = options
        context.open()
        return context

    def encode(self, frame: av.VideoFrame, keyframe: bool = False) -> list[av.Packet]:
        """Encodes ``frame`` (``pts`` in 1/90000 s); returns the packets, with ``pts`` and ``time_base`` set."""
        start = time.perf_counter()
        size = (frame.width, frame.height)
        if self._context is None or size != self._size:
            self._context = self._open(*size)
            self._size = size
            keyframe = True
        frame.pict_type = PictureType.I if keyframe else PictureType.NONE
        packets = list(self._context.encode(frame))
        for packet in packets:
            packet.time_base = TIME_BASE
            if packet.pts is None:  # pragma: no cover - the encoders above always set it
                packet.pts = frame.pts
            if packet.is_keyframe:
                self.keyframes += 1
        self.frames += 1
        self.last_encode_time = time.perf_counter() - start
        return packets


@dataclass(frozen=True, slots=True)
class _Input:
    images: tuple[np.ndarray, ...]
    seq: int
    time: float


class EncodedVideoTrack(MediaStreamTrack):
    """The video track of one window for one browser: hands the feed's encoded packets to aiortc.

    It receives packets once :meth:`start` has told it the negotiated codec. Packets wait in a short queue; if
    the queue is full (the sender fell behind) or the browser asked for a keyframe, the track skips packets up
    to the next keyframe, which it requests from the feed.
    """

    kind = "video"

    def __init__(self, feed: "VideoFeed") -> None:
        super().__init__()
        self.feed = feed
        self.codec: Codec | None = None
        self.wants_keyframe = True
        self.packets_sent = 0
        self.packets_skipped = 0
        self._queue: collections.deque[av.Packet] = collections.deque()
        self._ready = asyncio.Event()

    def start(self, codec: Codec) -> None:
        """Starts receiving packets of ``codec`` (again, after a codec change)."""
        if self.readyState != "live" or codec == self.codec:
            return
        if self.codec is not None:
            self.feed.unsubscribe(self)
        self.codec = codec
        self._queue.clear()
        self.wants_keyframe = True
        self.feed.subscribe(self)

    def request_keyframe(self) -> None:
        """Skips to the next keyframe and asks the feed for one (the browser lost packets)."""
        self.wants_keyframe = True
        self.feed.request_keyframe()

    def deliver(self, packets: Sequence[av.Packet]) -> None:
        """Queues the packets of one frame (called by the feed in the event loop)."""
        if self.readyState != "live" or not packets:
            return
        if self.wants_keyframe:
            if not any(packet.is_keyframe for packet in packets):
                self.packets_skipped += len(packets)
                return
            self.wants_keyframe = False
        if len(self._queue) + len(packets) > MAX_QUEUED_PACKETS:
            self.packets_skipped += len(self._queue) + len(packets)
            self._queue.clear()
            self.request_keyframe()
            return
        self._queue.extend(packets)
        self._ready.set()

    async def recv(self) -> av.Packet:
        while not self._queue:
            if self.readyState != "live":
                raise MediaStreamError
            self._ready.clear()
            await self._ready.wait()
        self.packets_sent += 1
        return self._queue.popleft()

    def stop(self) -> None:
        super().stop()
        self.feed.unsubscribe(self)
        self._queue.clear()
        self._ready.set()


class VideoFeed:
    """One camera window: the newest image, and the pacing and encoding while browsers receive it.

    Args:
        config: the stream's settings; ``config.name`` is the window name, ``width``/``height`` the size of one
            eye's image as captured (images of another size are scaled to it), ``stereo`` whether frames are
            left and right side by side.
        executor: where images are converted and encoded; by default the event loop's default executor.
        stale_after: seconds the newest image is repeated without a new one (see the module documentation).

    :meth:`update` and :meth:`update_pair` are thread-safe and cheap (one copy of the image). Everything else
    runs in the event loop of the server.
    """

    def __init__(
        self,
        config: StreamConfig,
        executor: Callable[[], concurrent.futures.Executor | None] | None = None,
        stale_after: float = STALE_IMAGE_AFTER,
    ) -> None:
        if stale_after <= 0:
            msg = f"stale_after must be positive, got {stale_after}"
            raise ValueError(msg)
        self.stale_after = stale_after
        self._lock = threading.Lock()
        self._config = config
        self._config_version = 0
        self._input: _Input | None = None
        self._seq = 0
        self._executor = executor or (lambda: None)
        self._subscribers: dict[Codec, list[EncodedVideoTrack]] = {}
        self._encoders: dict[Codec, VideoEncoder] = {}
        self._task: asyncio.Task[None] | None = None
        self._keyframe_requested = False
        self._last_forced_keyframe = -1e9
        self._last_pts = -1
        #: time.time() when a browser last started receiving; repeats count from here at the earliest
        self._subscribed_at = 0.0
        #: no frame is sent because the newest image is older than stale_after
        self.stalled = False
        self._closed = False
        self._errors_logged: set[str] = set()
        self._size_warned = False
        self._eye_size_warned = False
        #: frames encoded (per codec, counted once per tick) and images received
        self.frames_encoded = 0
        self.images_received = 0
        self.encode_times: collections.deque[float] = collections.deque(maxlen=300)

    # -- thread-safe ------------------------------------------------------------------------------------------

    @property
    def name(self) -> str:
        return self._config.name

    @property
    def config(self) -> StreamConfig:
        with self._lock:
            return self._config

    @property
    def stereo(self) -> bool:
        return self.config.stereo

    @property
    def size(self) -> tuple[int, int]:
        """The size of one eye's image as sent (after scaling down)."""
        config = self.config
        return output_size(config.width, config.height, config.max_width)

    def reconfigure(self, config: StreamConfig) -> None:
        """Changes the settings (size, stereo, limits); the next frame uses them. The name stays."""
        if config.name != self.name:
            msg = f"cannot rename window {self.name!r} to {config.name!r}"
            raise ValueError(msg)
        with self._lock:
            self._config = config
            self._config_version += 1
            if self._input is not None and len(self._input.images) != (2 if config.stereo else 1):
                self._input = None  # an image of the old kind cannot be shown

    def update(self, image: Any) -> None:
        """Sets the newest image (BGR, ``uint8``, ``(height, width, 3)``); of a stereo window, both eyes."""
        bgr = as_bgr(image)
        self._put((bgr, bgr) if self.stereo else (bgr,))

    def update_pair(self, left: Any, right: Any, *, copy: bool = True) -> None:
        """Sets the newest left and right image of a stereo window (taken at the same instant).

        ``copy=False`` takes images that :func:`as_bgr` returned as they are, without another copy.
        """
        if copy:
            left, right = as_bgr(left), as_bgr(right)
        self._put((left, right))

    def _put(self, images: tuple[np.ndarray, ...]) -> None:
        with self._lock:
            if len(images) != (2 if self._config.stereo else 1):
                kind = "stereo" if self._config.stereo else "mono"
                msg = f"window {self.name!r} is {kind}; got {len(images)} image(s)"
                raise ValueError(msg)
            self._seq += 1
            self._input = _Input(images=images, seq=self._seq, time=time.time())
            self.images_received += 1

    @property
    def has_image(self) -> bool:
        with self._lock:
            return self._input is not None

    # -- event loop -------------------------------------------------------------------------------------------

    @property
    def subscriber_count(self) -> int:
        return sum(len(tracks) for tracks in self._subscribers.values())

    @property
    def running(self) -> bool:
        return self._task is not None and not self._task.done()

    def subscribe(self, track: EncodedVideoTrack) -> None:
        """Starts sending to ``track`` (in the event loop); starts the pacing task if needed."""
        assert track.codec is not None
        if self._closed:
            return
        tracks = self._subscribers.setdefault(track.codec, [])
        if track not in tracks:
            tracks.append(track)
        self._keyframe_requested = True
        self._subscribed_at = time.time()
        if not self.running:
            self._task = asyncio.get_running_loop().create_task(self._run(), name=f"rcs_webxr-video-{self.name}")

    def unsubscribe(self, track: EncodedVideoTrack) -> None:
        for codec, tracks in list(self._subscribers.items()):
            if track in tracks:
                tracks.remove(track)
            if not tracks:
                del self._subscribers[codec]
                self._encoders.pop(codec, None)

    def request_keyframe(self) -> None:
        self._keyframe_requested = True

    async def aclose(self) -> None:
        """Stops sending for good: ends every track and the pacing task; later subscriptions are ignored."""
        self._closed = True
        await self.stop_sending()

    async def stop_sending(self) -> None:
        """Ends every track and the pacing task (the event loop is about to end); the feed can send again later."""
        for tracks in list(self._subscribers.values()):
            for track in list(tracks):
                track.stop()
        self._subscribers.clear()
        self._encoders.clear()
        task, self._task = self._task, None
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    def _next_pts(self) -> int:
        pts = int(time.time() * VIDEO_CLOCK_RATE) & 0xFFFFFFFF
        if self._last_pts >= 0 and (pts - self._last_pts) & 0xFFFFFFFF > 0x7FFFFFFF:
            pts = (self._last_pts + 1) & 0xFFFFFFFF  # the clock went backwards: stay monotonic
        self._last_pts = pts
        return pts

    async def _run(self) -> None:
        loop = asyncio.get_running_loop()
        next_tick = loop.time()
        frame: av.VideoFrame | None = None
        frame_key: tuple[int, int] | None = None
        while self._subscribers:
            config = self.config
            period = 1.0 / config.max_rate
            delay = next_tick - loop.time()
            if delay > 0:
                await asyncio.sleep(delay)
            next_tick += period
            now = loop.time()
            if next_tick < now:  # missed ticks are skipped, not caught up
                next_tick = now + period
            with self._lock:
                current = self._input
                version = self._config_version
            if current is None or not self._subscribers or self._is_stale(current):
                continue
            try:
                key = (current.seq, version)
                compose = key != frame_key or frame is None
                encoders = {codec: self._encoder(codec, config) for codec in self._subscribers}
                frame, packets = await loop.run_in_executor(
                    self._executor(), self._produce, current, config, encoders, frame if not compose else None
                )
                frame_key = key
            except Exception as e:  # never let a bad image or encoder error stop the window
                self._log_error(e)
                frame, frame_key = None, None
                continue
            for codec, codec_packets in packets.items():
                for track in list(self._subscribers.get(codec, ())):
                    track.deliver(codec_packets)
        self._task = None

    def _is_stale(self, current: _Input) -> bool:
        """Whether ``current`` is too old to be repeated (logs when the stream stops and starts again)."""
        stale = time.time() - max(current.time, self._subscribed_at) > self.stale_after
        if stale != self.stalled:
            self.stalled = stale
            if stale:
                logger.info(
                    "window %r: no new image for %.1f s; sending nothing until the next one",
                    self.name,
                    self.stale_after,
                )
            else:
                self._keyframe_requested = True  # the browser may have dropped its reference frames meanwhile
                logger.info("window %r: images arrive again", self.name)
        return stale

    def _encoder(self, codec: Codec, config: StreamConfig) -> VideoEncoder:
        encoder = self._encoders.get(codec)
        if encoder is None or encoder.bitrate != config.bitrate or encoder.rate != config.max_rate:
            encoder = self._encoders[codec] = VideoEncoder(codec, config.bitrate, config.max_rate)
        return encoder

    def _produce(
        self,
        current: _Input,
        config: StreamConfig,
        encoders: dict[Codec, VideoEncoder],
        frame: av.VideoFrame | None,
    ) -> tuple[av.VideoFrame, dict[Codec, list[av.Packet]]]:
        """Converts (unless ``frame`` is the converted image already) and encodes; in the worker thread."""
        if frame is None:
            size = output_size(config.width, config.height, config.max_width)
            first = current.images[0]
            if not self._size_warned and first.shape[:2] != (config.height, config.width):
                self._size_warned = True
                logger.warning(
                    "window %r: images are %dx%d, the stream was created for %dx%d; scaling them",
                    config.name,
                    first.shape[1],
                    first.shape[0],
                    config.width,
                    config.height,
                )
            if len(current.images) == 2 and current.images[1].shape != first.shape and not self._eye_size_warned:
                self._eye_size_warned = True
                logger.warning("window %r: the right image differs in size from the left; scaling it", self.name)
            frame = compose_frame(current.images, size)
        frame.pts = self._next_pts()
        frame.time_base = TIME_BASE
        now = time.monotonic()
        force = self._keyframe_requested and now - self._last_forced_keyframe >= MIN_FORCED_KEYFRAME_INTERVAL
        if force:
            self._keyframe_requested = False
            self._last_forced_keyframe = now
        start = time.perf_counter()
        packets: dict[Codec, list[av.Packet]] = {}
        for codec, encoder in encoders.items():
            packets[codec] = encoder.encode(frame, keyframe=force)
        self.encode_times.append(time.perf_counter() - start)
        self.frames_encoded += 1
        return frame, packets

    def _log_error(self, error: Exception) -> None:
        text = f"{type(error).__name__}: {error}"
        if text not in self._errors_logged:
            self._errors_logged.add(text)
            logger.error("window %r: could not encode an image: %s", self.name, text)


def codec_preferences() -> list[RTCRtpCodecCapability]:
    """H.264 (Constrained Baseline first, then Baseline), then VP8, each with RTX."""
    codecs = RTCRtpSender.getCapabilities("video").codecs

    def rank(codec: RTCRtpCodecCapability) -> int:
        if codec.mimeType.lower() == "video/h264":
            return 0 if str(codec.parameters.get("profile-level-id", "")).lower().startswith("42e0") else 1
        return 2

    preferred = sorted(
        (c for c in codecs if c.mimeType.lower() in ("video/h264", "video/vp8")),
        key=rank,
    )
    rtx = [c for c in codecs if c.mimeType.lower() == "video/rtx"]
    return preferred + rtx[:1]


def negotiated_codecs(answer_sdp: str) -> dict[str, Codec | None]:
    """The codec the sender uses per ``mid``, from an answer: the first codec it lists that we offer (aiortc
    takes the common codecs in the answer's order); ``None`` for a rejected m-line or no common codec."""
    description = SessionDescription.parse(answer_sdp)
    result: dict[str, Codec | None] = {}
    for media in description.media:
        mid = media.rtp.muxId
        if not mid or media.kind != "video":
            continue
        chosen: Codec | None = None
        if media.port != 0:
            for codec in media.rtp.codecs:
                name = codec.mimeType.lower()
                if name == "video/h264":
                    chosen = H264
                    break
                if name == "video/vp8":
                    chosen = VP8
                    break
        result[mid] = chosen
    return result


@dataclass(eq=False)
class _Entry:
    feed: VideoFeed
    transceiver: RTCRtpTransceiver
    track: EncodedVideoTrack
    active: bool = True


class PeerSession:
    """The ``RTCPeerConnection`` of one browser connection, with one send-only transceiver per window.

    Create and use it in the event loop. :meth:`sync` adds a transceiver for every new window and deactivates
    those of removed windows (a transceiver is never reused, so a window's ``mid`` stays fixed for the
    connection); :meth:`create_offer` makes the offer, :meth:`accept_answer` applies the browser's answer and
    starts the tracks with the negotiated codecs, :meth:`add_candidate` adds a trickled ICE candidate.

    Args:
        label: names the browser in log messages.
    """

    def __init__(self, label: str = "browser") -> None:
        self.label = label
        self.pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        self._entries: dict[str, _Entry] = {}
        self._vp8_logged = False
        self._has_remote = False
        self._pending_candidates: list[tuple[str, str | None, int | None]] = []
        self.closed = False

    def sync(self, feeds: Sequence[VideoFeed]) -> bool:
        """Matches the transceivers to ``feeds`` (in this order); returns whether anything changed."""
        changed = False
        wanted = {feed.name: feed for feed in feeds}
        for name, entry in list(self._entries.items()):
            if entry.active and wanted.get(name) is not entry.feed:
                self._deactivate(entry)
                del self._entries[name]
                changed = True
        for feed in feeds:
            if feed.name not in self._entries:
                self._entries[feed.name] = self._add(feed)
                changed = True
        return changed

    def _add(self, feed: VideoFeed) -> _Entry:
        track = EncodedVideoTrack(feed)
        transceiver = self.pc.addTransceiver(track, direction="sendonly")
        transceiver.setCodecPreferences(codec_preferences())
        _hook_keyframe_requests(transceiver.sender, track)
        return _Entry(feed=feed, transceiver=transceiver, track=track)

    @staticmethod
    def _deactivate(entry: _Entry) -> None:
        entry.active = False
        entry.track.stop()
        entry.transceiver.direction = "inactive"

    @property
    def windows(self) -> list[str]:
        return list(self._entries)

    def mids(self) -> dict[str, str | None]:
        """The ``mid`` of every window's transceiver (``None`` before the first offer)."""
        return {name: entry.transceiver.mid for name, entry in self._entries.items()}

    def track(self, name: str) -> EncodedVideoTrack | None:
        entry = self._entries.get(name)
        return entry.track if entry is not None else None

    @property
    def has_transceivers(self) -> bool:
        return bool(self.pc.getTransceivers())

    async def create_offer(self) -> str:
        """Creates the offer and sets it as the local description; returns its SDP (with all candidates)."""
        offer = await self.pc.createOffer()
        await self.pc.setLocalDescription(offer)
        description = self.pc.localDescription
        assert description is not None
        return description.sdp

    async def accept_answer(self, sdp: str) -> dict[str, Codec | None]:
        """Applies the browser's answer and starts every window's track; returns the codec per window."""
        await self.pc.setRemoteDescription(RTCSessionDescription(sdp=sdp, type="answer"))
        self._has_remote = True
        by_mid = negotiated_codecs(sdp)
        codecs: dict[str, Codec | None] = {}
        for name, entry in self._entries.items():
            codec = by_mid.get(entry.transceiver.mid or "")
            codecs[name] = codec
            if codec is None:
                logger.warning("%s: the answer has no common video codec for window %r", self.label, name)
                continue
            if codec == VP8 and not self._vp8_logged:
                self._vp8_logged = True
                logger.warning("%s does not offer H.264; sending VP8 (decoded in software)", self.label)
            entry.track.start(codec)
        pending, self._pending_candidates = self._pending_candidates, []
        for candidate in pending:
            await self.add_candidate(*candidate)
        return codecs

    async def add_candidate(self, candidate: str, sdp_mid: str | None, sdp_mline_index: int | None) -> None:
        """Adds a remote ICE candidate (``candidate`` as in ``RTCIceCandidate.candidate``); an empty one marks
        the end of candidates. Candidates that arrive before the answer wait for it."""
        if not self._has_remote:
            self._pending_candidates.append((candidate, sdp_mid, sdp_mline_index))
            return
        if not candidate:
            await self.pc.addIceCandidate(None)
            return
        text = candidate.split(":", 1)[1] if candidate.startswith("candidate:") else candidate
        parsed = candidate_from_sdp(text)
        parsed.sdpMid = sdp_mid
        parsed.sdpMLineIndex = sdp_mline_index
        if sdp_mid is None and sdp_mline_index is None:
            parsed.sdpMLineIndex = 0  # bundled: all windows share the first transport
        await self.pc.addIceCandidate(parsed)

    async def close(self) -> None:
        """Closes the connection and ends every track. Idempotent."""
        if self.closed:
            return
        self.closed = True
        for entry in self._entries.values():
            entry.track.stop()
        await self.pc.close()


def _hook_keyframe_requests(sender: RTCRtpSender, track: EncodedVideoTrack) -> None:
    """Passes RTCP PLI/FIR keyframe requests of the browser on to the feed.

    aiortc calls ``RTCRtpSender._send_keyframe`` for them, which only affects its own encoder; the feed encodes
    itself. This wraps that method if it exists (aiortc 1.4 to 1.17); without it the periodic keyframes remain.
    """
    original = getattr(sender, "_send_keyframe", None)
    if not callable(original):  # pragma: no cover - another aiortc version
        return

    def send_keyframe() -> None:
        original()
        track.request_keyframe()

    sender._send_keyframe = send_keyframe  # type: ignore[method-assign]


def default_stream_config(name: str, width: int, height: int, *, stereo: bool = False, **changes: Any) -> StreamConfig:
    """A :class:`StreamConfig` with ``changes`` applied (``None`` values are ignored)."""
    config = StreamConfig(name=name, width=width, height=height, stereo=stereo)
    changes = {key: value for key, value in changes.items() if value is not None}
    return replace(config, **changes) if changes else config
