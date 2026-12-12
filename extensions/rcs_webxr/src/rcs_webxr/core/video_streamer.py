"""Camera streams for the headset, with the interface of SimPublisher's ``simpub.core.video_streamer``.

``VideoStreamerManager(ip_addr).create_streamer(topic, width, height)`` and ``streamer.update_cv_image(image)``
work as in SimPublisher: every stream becomes a camera window in the headset, and ``update_cv_image`` takes a
BGR image as OpenCV produces it (``QuestOperator.set_camera`` converts the RGB camera frames with
``frame[:, :, ::-1]``). Behind that interface the windows are WebRTC video tracks of the process-wide
:class:`~rcs_webxr.server.WebXRServer` (``server.video``, see :mod:`rcs_webxr.video`). ``update_cv_image``
copies the image and returns; it never waits for the encoder or the network.

**Window names.** A topic ``<name>_camera`` (what ``QuestOperator`` makes of camera ``<name>``) becomes the
window ``<name>``; any other topic is used as it is. If that name is taken, the window is named after the topic.

**Settings per stream.** ``max_width`` (images are scaled down to it before encoding), ``max_rate`` (frames
per second) and ``bitrate`` (encoder target, bits per second) can be given to the manager (for all its streams)
and to ``create_streamer`` (for one). The defaults suit the cameras of the RCS teleop setups, 1280x720 at 30 Hz:

* 960 pixels wide: a window in the headset is about 0.4 m wide at 1 to 1.5 m, 15 to 22 degrees, which the
  Quest 3's roughly 25 pixels per degree resolve with 400 to 550 pixels. 960 keeps some margin for leaning in,
  and at a given bitrate a smaller picture is sharper than a 1280-wide one; it also needs about half the CPU.
* 30 frames per second, the rate of the RCS envs and cameras; fewer make hand-eye coordination visibly worse.
* 1.5 Mbit/s for a mono window, which H.264 needs for a clean 960x540 picture of a scene with motion.
"""

import logging
import threading
from typing import Any

from rcs_webxr.server import WebXRServer, get_server
from rcs_webxr.types import StreamConfig
from rcs_webxr.webrtc import VideoFeed, default_stream_config

__all__ = [
    "DEFAULT_BITRATE",
    "DEFAULT_MAX_RATE",
    "DEFAULT_MAX_WIDTH",
    "VideoStreamer",
    "VideoStreamerManager",
    "window_name",
]

logger = logging.getLogger(__name__)

#: Default maximum width (pixels per eye) of every stream.
DEFAULT_MAX_WIDTH = 960
#: Default maximum frame rate.
DEFAULT_MAX_RATE = 30.0
#: Default encoder target of a mono window, bits per second.
DEFAULT_BITRATE = 1_500_000

_CAMERA_SUFFIX = "_camera"


def window_name(topic: str) -> str:
    """The window a topic is shown in: ``<name>_camera`` is shown as ``<name>``."""
    if topic.endswith(_CAMERA_SUFFIX) and len(topic) > len(_CAMERA_SUFFIX):
        return topic[: -len(_CAMERA_SUFFIX)]
    return topic


class VideoStreamer:
    """One camera stream (SimPublisher's ``VideoStreamer``); made by :meth:`VideoStreamerManager.create_streamer`."""

    def __init__(self, manager: "VideoStreamerManager", video_source_topic: str, width: int, height: int) -> None:
        self.manager = manager
        self.video_source_topic = video_source_topic
        self.width = width
        self.height = height
        self.window = window_name(video_source_topic)
        self._feed: VideoFeed | None = None
        self._streaming = True

    @property
    def is_streaming(self) -> bool:
        return self._streaming

    @property
    def config(self) -> StreamConfig | None:
        """The settings of the stream's window."""
        return self._feed.config if self._feed is not None else None

    def update_cv_image(self, image: Any) -> None:
        """Shows ``image`` (BGR ``uint8``, ``(height, width, 3)``) in the window; the newest image wins."""
        if not self._streaming or self._feed is None:
            return
        self._feed.update(image)

    def stop_stream(self) -> None:
        """Removes the window from the headset; later images are ignored."""
        if not self._streaming:
            logger.info("video stream %r is not running", self.video_source_topic)
            return
        self._streaming = False
        self.manager._stop(self)


class VideoStreamerManager:
    """Creates camera streams (SimPublisher's ``VideoStreamerManager``); see the module documentation.

    Args:
        ip_addr: the address of this PC to serve on (SimPublisher's ``ip_addr``); only used if the process-wide
            server is not running yet.
        server: the server to stream on instead of the process-wide one.
        port, tls: for the process-wide server if it is created here (default 8443 with TLS).
        max_width, max_rate, bitrate: defaults for the streams of this manager; see the module documentation.
    """

    def __init__(
        self,
        ip_addr: str = "127.0.0.1",
        *,
        server: WebXRServer | None = None,
        port: int | None = None,
        tls: bool | None = None,
        max_width: int = DEFAULT_MAX_WIDTH,
        max_rate: float = DEFAULT_MAX_RATE,
        bitrate: int = DEFAULT_BITRATE,
    ) -> None:
        self.ip_addr = ip_addr
        self.server = server if server is not None else get_server(ip_addr, port, tls=tls)
        self.max_width = max_width
        self.max_rate = max_rate
        self.bitrate = bitrate
        self.streamers: dict[str, VideoStreamer] = {}
        self._lock = threading.RLock()
        self.server.announce()

    def create_streamer(
        self,
        video_source_topic: str,
        width: int,
        height: int,
        *,
        max_width: int | None = None,
        max_rate: float | None = None,
        bitrate: int | None = None,
    ) -> VideoStreamer:
        """The streamer of ``video_source_topic``, created (and its window shown) on the first call; later calls
        return the same streamer, as in SimPublisher."""
        with self._lock:
            existing = self.streamers.get(video_source_topic)
            if existing is not None:
                return existing
            streamer = VideoStreamer(self, video_source_topic, width, height)
            video = self.server.video
            if streamer.window != video_source_topic and video.feed(streamer.window) is not None:
                logger.warning(
                    "a window named %r exists already; showing stream %r under its topic name",
                    streamer.window,
                    video_source_topic,
                )
                streamer.window = video_source_topic
            config = default_stream_config(
                streamer.window,
                width,
                height,
                max_width=max_width or self.max_width,
                max_rate=max_rate or self.max_rate,
                bitrate=bitrate or self.bitrate,
            )
            streamer._feed = video.add_window(config)
            self.streamers[video_source_topic] = streamer
            logger.info("video stream %r shown as window %r", video_source_topic, streamer.window)
            return streamer

    def get_streamer(self, video_source_topic: str) -> VideoStreamer | None:
        with self._lock:
            return self.streamers.get(video_source_topic)

    def stop_all_streams(self) -> None:
        """Stops every stream of this manager (their windows disappear from the headset)."""
        with self._lock:
            streamers = list(self.streamers.values())
        for streamer in streamers:
            streamer.stop_stream()

    def _stop(self, streamer: VideoStreamer) -> None:
        with self._lock:
            if self.streamers.get(streamer.video_source_topic) is streamer:
                del self.streamers[streamer.video_source_topic]
        self.server.video.remove_window(streamer.window)
        logger.info("video stream %r stopped", streamer.video_source_topic)
