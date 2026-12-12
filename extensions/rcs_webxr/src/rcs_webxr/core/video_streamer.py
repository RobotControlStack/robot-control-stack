"""Camera streams for the headset, with the interface of SimPublisher's ``simpub.core.video_streamer``.

``VideoStreamerManager(ip_addr).create_streamer(topic, width, height)`` and ``streamer.update_cv_image(image)``
work as in SimPublisher: every stream becomes a camera window in the headset, and ``update_cv_image`` takes a
BGR image as OpenCV produces it (``QuestOperator.set_camera`` converts the RGB camera frames with
``frame[:, :, ::-1]``). Behind that interface the windows are WebRTC video tracks of the process-wide
:class:`~rcs_webxr.server.WebXRServer` (``server.video``, see :mod:`rcs_webxr.video`). ``update_cv_image``
copies the image and returns; it never waits for the encoder or the network.

**Window names.** A topic ``<name>_camera`` (what ``QuestOperator`` makes of camera ``<name>``) becomes the
window ``<name>``; any other topic is used as it is. If that name is taken, the window is named after the topic.

**Stereo.** The topics ``<name>_camera_left`` and ``<name>_camera_right`` (``QuestOperator``'s names for the
two eyes of camera ``<name>``, e.g. the ZED head camera with ``include_right``) form **one** stereo window
``<name>``: its video track carries the left and right image side by side, so both eyes always show the same
instant. The manager pairs the two images of one update (``QuestOperator`` passes left and right within one
``set_camera`` call, milliseconds apart):

* An image waits for the other eye's image for at most ``pair_timeout`` seconds (50 ms by default, more than
  the time between the two calls and less than two frames at 30 Hz). Two images further apart, or a second image
  of the same eye before the other eye's, are never paired: the unpaired image is dropped and the window keeps
  showing the previous pair (logged once per window).
* A right image of another size than the left one is scaled to the left one's size (logged once).
* While only one eye's stream exists, the window is a mono window showing that eye. When the other eye's stream
  is created, the window becomes stereo, and every browser gets a new offer and window list. When one eye's
  stream stops, the window becomes mono again.

Code that does not go through ``QuestOperator`` can use the explicit
``create_stereo_streamer(name, width, height).update_cv_images(left, right)``.

**Settings per stream.** ``max_width`` (images are scaled down to it before encoding; per eye), ``max_rate``
(frames per second) and ``bitrate`` (encoder target, bits per second) can be given to the manager (for all its
streams) and to ``create_streamer``/``create_stereo_streamer`` (for one window; for a stereo pair the first eye's
settings count). The defaults suit the cameras of the RCS teleop setups, 1280x720 at 30 Hz:

* 960 pixels wide for a mono window: a window in the headset is about 0.4 m wide at 1 to 1.5 m, 15 to 22 degrees,
  which the Quest 3's roughly 25 pixels per degree resolve with 400 to 550 pixels. 960 keeps some margin for
  leaning in, and at a given bitrate a smaller picture is sharper than a 1280-wide one; it also needs about half
  the CPU.
* 896 pixels wide per eye for a stereo window (896x504 for a 16:9 camera, 1792x504 in the track). Browsers
  declare in their SDP answer that they receive H.264 up to level 3.1 (Chromium answers ``profile-level-id``
  ``42e01f`` whatever the offer says), whose largest frame is 3600 macroblocks at up to 108000 macroblocks per
  second. Two 960x540 pictures side by side (1920x540, 4080 macroblocks) need level 3.2; 896 per eye is the
  widest 16:9 pair that stays within level 3.1 at 30 frames per second (see :func:`rcs_webxr.webrtc.h264_level`).
* 30 frames per second, the rate of the RCS envs and cameras; fewer make hand-eye coordination visibly worse.
* 1.5 Mbit/s for a mono window, which H.264 needs for a clean 960x540 picture of a scene with motion, and twice
  that, 3 Mbit/s, for a stereo window (two such pictures). Two wrist cameras and a stereo head camera use
  6 Mbit/s, comfortable for the 5 GHz Wi-Fi the Quest needs anyway.
"""

import logging
import threading
import time
from typing import Any, Literal

import numpy as np
from rcs_webxr.server import WebXRServer, get_server
from rcs_webxr.types import StreamConfig
from rcs_webxr.webrtc import VideoFeed, as_bgr, default_stream_config

__all__ = [
    "DEFAULT_BITRATE",
    "DEFAULT_MAX_RATE",
    "DEFAULT_MAX_WIDTH",
    "DEFAULT_PAIR_TIMEOUT",
    "DEFAULT_STEREO_BITRATE",
    "DEFAULT_STEREO_MAX_WIDTH",
    "StereoVideoStreamer",
    "VideoStreamer",
    "VideoStreamerManager",
    "stream_eye",
    "window_name",
]

logger = logging.getLogger(__name__)

#: Default maximum width (pixels) of a mono stream.
DEFAULT_MAX_WIDTH = 960
#: Default maximum width (pixels per eye) of a stereo stream: a 16:9 pair side by side stays within H.264 level 3.1.
DEFAULT_STEREO_MAX_WIDTH = 896
#: Default maximum frame rate.
DEFAULT_MAX_RATE = 30.0
#: Default encoder target of a mono window, bits per second.
DEFAULT_BITRATE = 1_500_000
#: Default encoder target of a stereo window (both eyes in one track), bits per second.
DEFAULT_STEREO_BITRATE = 3_000_000
#: Seconds the image of one eye waits for the other eye's.
DEFAULT_PAIR_TIMEOUT = 0.05

Eye = Literal["mono", "left", "right"]
_CAMERA_SUFFIX = "_camera"
_EYE_SUFFIXES: dict[Eye, str] = {"left": "_camera_left", "right": "_camera_right"}


def stream_eye(topic: str) -> tuple[str, Eye]:
    """The window a topic is shown in and which eye it is: ``<name>_camera_left`` is the left eye of ``<name>``,
    ``<name>_camera_right`` the right one, ``<name>_camera`` the mono window ``<name>``; other topics are mono
    windows named like the topic."""
    for eye, suffix in _EYE_SUFFIXES.items():
        if topic.endswith(suffix) and len(topic) > len(suffix):
            return topic[: -len(suffix)], eye
    if topic.endswith(_CAMERA_SUFFIX) and len(topic) > len(_CAMERA_SUFFIX):
        return topic[: -len(_CAMERA_SUFFIX)], "mono"
    return topic, "mono"


def window_name(topic: str) -> str:
    """The window a topic is shown in (see :func:`stream_eye`)."""
    return stream_eye(topic)[0]


class _Window:
    """One camera window and the streams that feed it: one mono stream, or the left and right eye of a camera.

    Pairs the images of the two eyes (see the module documentation); thread-safe.
    """

    def __init__(
        self,
        manager: "VideoStreamerManager",
        name: str,
        width: int,
        height: int,
        settings: dict[str, Any],
    ) -> None:
        self.manager = manager
        self.name = name
        self.width = width
        self.height = height
        self.settings = settings  # max_width, max_rate and bitrate as given to create_streamer (None: default)
        self.eyes: dict[Eye, "VideoStreamer"] = {}
        self.feed: VideoFeed | None = None
        self._lock = threading.Lock()
        self._pending: tuple[Eye, np.ndarray, float] | None = None
        self._unpaired_logged = False
        self.pairs = 0
        self.unpaired = 0

    @property
    def stereo(self) -> bool:
        return "left" in self.eyes and "right" in self.eyes

    def config(self) -> StreamConfig:
        stereo = self.stereo
        manager = self.manager
        return default_stream_config(
            self.name,
            self.width,
            self.height,
            stereo=stereo,
            max_width=self.settings.get("max_width") or (manager.stereo_max_width if stereo else manager.max_width),
            max_rate=self.settings.get("max_rate") or manager.max_rate,
            bitrate=self.settings.get("bitrate") or (manager.stereo_bitrate if stereo else manager.bitrate),
        )

    def submit(self, eye: Eye, image: Any) -> None:
        feed = self.feed
        if feed is None:  # pragma: no cover - set right after construction
            return
        if eye == "mono" or not self.stereo:
            feed.update(image)
            return
        bgr = as_bgr(image)
        now = time.monotonic()
        with self._lock:
            pending, self._pending = self._pending, None
            if pending is not None:
                other_eye, other, since = pending
                if other_eye != eye and now - since <= self.manager.pair_timeout:
                    left, right = (other, bgr) if other_eye == "left" else (bgr, other)
                    self.pairs += 1
                    feed.update_pair(left, right, copy=False)
                    return
                self._dropped(other_eye, "too late" if other_eye != eye else "no image of the other eye")
            self._pending = (eye, bgr, now)

    def _dropped(self, eye: Eye, why: str) -> None:
        self.unpaired += 1
        if not self._unpaired_logged:
            self._unpaired_logged = True
            other = "right" if eye == "left" else "left"
            logger.warning(
                "stereo window %r: a %s image found no %s image within %.0f ms (%s); keeping the previous pair",
                self.name,
                eye,
                other,
                1000 * self.manager.pair_timeout,
                why,
            )

    def reset_pairing(self) -> None:
        with self._lock:
            self._pending = None


class VideoStreamer:
    """One camera stream (SimPublisher's ``VideoStreamer``); made by :meth:`VideoStreamerManager.create_streamer`.

    ``eye`` is ``"left"`` or ``"right"`` for one eye of a stereo window, else ``"mono"``.
    """

    def __init__(self, manager: "VideoStreamerManager", video_source_topic: str, width: int, height: int) -> None:
        self.manager = manager
        self.video_source_topic = video_source_topic
        self.width = width
        self.height = height
        self.window, self.eye = stream_eye(video_source_topic)
        self._window: _Window | None = None
        self._streaming = True

    @property
    def is_streaming(self) -> bool:
        return self._streaming

    @property
    def config(self) -> StreamConfig | None:
        """The settings of the stream's window (a stereo window's for an eye of a pair)."""
        window = self._window
        return window.feed.config if window is not None and window.feed is not None else None

    def update_cv_image(self, image: Any) -> None:
        """Shows ``image`` (BGR ``uint8``, ``(height, width, 3)``) in the window; the newest image wins."""
        window = self._window
        if self._streaming and window is not None:
            window.submit(self.eye, image)

    def stop_stream(self) -> None:
        """Stops the stream: its window disappears (or a stereo window shows only the other eye)."""
        if not self._streaming:
            logger.info("video stream %r is not running", self.video_source_topic)
            return
        self._streaming = False
        self.manager._stop(self)


class StereoVideoStreamer:
    """A two-eyed camera stream shown in one stereo window; made by
    :meth:`VideoStreamerManager.create_stereo_streamer`."""

    def __init__(self, manager: "VideoStreamerManager", name: str, width: int, height: int) -> None:
        self.manager = manager
        self.name = name
        self.width = width
        self.height = height
        self._feed: VideoFeed | None = None
        self._streaming = True

    @property
    def is_streaming(self) -> bool:
        return self._streaming

    @property
    def config(self) -> StreamConfig | None:
        return self._feed.config if self._feed is not None else None

    def update_cv_images(self, left: Any, right: Any) -> None:
        """Shows a left and a right BGR image taken at the same instant; a right image of another size is
        scaled to the left one's."""
        if self._streaming and self._feed is not None:
            self._feed.update_pair(left, right)

    def stop_stream(self) -> None:
        if not self._streaming:
            return
        self._streaming = False
        self.manager._stop_stereo(self)


class VideoStreamerManager:
    """Creates camera streams (SimPublisher's ``VideoStreamerManager``); see the module documentation.

    Args:
        ip_addr: the address of this PC to serve on (SimPublisher's ``ip_addr``); only used if the process-wide
            server is not running yet.
        server: the server to stream on instead of the process-wide one.
        port, tls: for the process-wide server if it is created here (default 8443 with TLS).
        max_width, max_rate, bitrate, stereo_bitrate: defaults for the windows of this manager.
        stereo_max_width: default maximum width per eye of stereo windows (``max_width`` is for mono windows).
        pair_timeout: seconds an image of one eye waits for the other eye's image.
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
        stereo_bitrate: int = DEFAULT_STEREO_BITRATE,
        pair_timeout: float = DEFAULT_PAIR_TIMEOUT,
        stereo_max_width: int = DEFAULT_STEREO_MAX_WIDTH,
    ) -> None:
        self.ip_addr = ip_addr
        self.server = server if server is not None else get_server(ip_addr, port, tls=tls)
        self.max_width = max_width
        self.stereo_max_width = stereo_max_width
        self.max_rate = max_rate
        self.bitrate = bitrate
        self.stereo_bitrate = stereo_bitrate
        self.pair_timeout = pair_timeout
        self.streamers: dict[str, VideoStreamer] = {}
        self.stereo_streamers: dict[str, StereoVideoStreamer] = {}
        self._windows: dict[str, _Window] = {}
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
        return the same streamer, as in SimPublisher. ``<name>_camera_left``/``_right`` pair up (module docs)."""
        with self._lock:
            existing = self.streamers.get(video_source_topic)
            if existing is not None:
                return existing
            streamer = VideoStreamer(self, video_source_topic, width, height)
            video = self.server.video
            window = self._windows.get(streamer.window)
            if window is not None and streamer.eye != "mono" and set(window.eyes) == {_other(streamer.eye)}:
                # the second eye of a camera: the window becomes stereo
                window.eyes[streamer.eye] = streamer
                window.reset_pairing()
                video.reconfigure_window(window.config())
            else:
                if window is not None or video.feed(streamer.window) is not None:
                    logger.warning(
                        "a window named %r exists already; showing stream %r under its topic name",
                        streamer.window,
                        video_source_topic,
                    )
                    streamer.window, streamer.eye = video_source_topic, "mono"
                settings = {"max_width": max_width, "max_rate": max_rate, "bitrate": bitrate}
                window = _Window(self, streamer.window, width, height, settings)
                window.eyes[streamer.eye] = streamer
                window.feed = video.add_window(window.config())
                self._windows[window.name] = window
            streamer._window = window
            self.streamers[video_source_topic] = streamer
            role = f"{streamer.eye} eye of " if streamer.eye != "mono" else ""
            logger.info("video stream %r shown as %swindow %r", video_source_topic, role, streamer.window)
            return streamer

    def create_stereo_streamer(
        self,
        name: str,
        width: int,
        height: int,
        *,
        max_width: int | None = None,
        max_rate: float | None = None,
        bitrate: int | None = None,
    ) -> StereoVideoStreamer:
        """The stereo streamer of window ``name`` (``width`` x ``height`` per eye), created on the first call.

        Raises ``ValueError`` if another stream shows a window of that name.
        """
        with self._lock:
            existing = self.stereo_streamers.get(name)
            if existing is not None:
                return existing
            if name in self._windows:
                msg = f"a camera window named {name!r} exists already"
                raise ValueError(msg)
            streamer = StereoVideoStreamer(self, name, width, height)
            config = default_stream_config(
                name,
                width,
                height,
                stereo=True,
                max_width=max_width or self.stereo_max_width,
                max_rate=max_rate or self.max_rate,
                bitrate=bitrate or self.stereo_bitrate,
            )
            streamer._feed = self.server.video.add_window(config)
            self.stereo_streamers[name] = streamer
            logger.info("stereo video stream shown as window %r", name)
            return streamer

    def get_streamer(self, video_source_topic: str) -> VideoStreamer | None:
        with self._lock:
            return self.streamers.get(video_source_topic)

    def stop_all_streams(self) -> None:
        """Stops every stream of this manager (their windows disappear from the headset)."""
        with self._lock:
            streamers: list[VideoStreamer | StereoVideoStreamer] = [
                *self.streamers.values(),
                *self.stereo_streamers.values(),
            ]
        for streamer in streamers:
            streamer.stop_stream()

    def _stop(self, streamer: VideoStreamer) -> None:
        video = self.server.video
        with self._lock:
            if self.streamers.get(streamer.video_source_topic) is streamer:
                del self.streamers[streamer.video_source_topic]
            window = streamer._window
            if window is None or window.eyes.get(streamer.eye) is not streamer:  # pragma: no cover - defensive
                return
            del window.eyes[streamer.eye]
            if window.eyes:  # the other eye stays, as a mono window
                window.reset_pairing()
                video.reconfigure_window(window.config())
            else:
                self._windows.pop(window.name, None)
                video.remove_window(window.name)
        logger.info("video stream %r stopped", streamer.video_source_topic)

    def _stop_stereo(self, streamer: StereoVideoStreamer) -> None:
        with self._lock:
            if self.stereo_streamers.get(streamer.name) is streamer:
                del self.stereo_streamers[streamer.name]
        self.server.video.remove_window(streamer.name)
        logger.info("stereo video stream %r stopped", streamer.name)


def _other(eye: Eye) -> Eye:
    return "right" if eye == "left" else "left"
