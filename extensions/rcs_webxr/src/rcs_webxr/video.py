"""Camera windows of a :class:`~rcs_webxr.server.WebXRServer`: WebRTC video negotiated over the WebSocket.

:class:`VideoHub` is reached as ``server.video``. Its thread-safe API manages the windows::

    feed = server.video.add_window(StreamConfig(name="wrist", width=1280, height=720))
    feed.update(bgr_image)  # from any thread; the newest image wins
    server.video.remove_window("wrist")

and it does the signalling of protocol section 9 for every browser connection, viewers included:

1. When a browser has connected (and there are windows), or when windows are added, removed or changed, the
   server creates an offer with one send-only transceiver per window (:class:`~rcs_webxr.webrtc.PeerSession`)
   and sends ``rtc_offer``, then the end-of-candidates marker (``rtc_candidate`` with an empty ``candidate``;
   aiortc puts all its host candidates into the offer's SDP), then that browser's ``video_windows``, in which
   every window's ``track_id`` is the ``mid`` of its transceiver.
2. The browser answers with ``rtc_answer`` and trickles its candidates with ``rtc_candidate``. Changes while
   an offer waits for its answer are collected and offered once the answer is in.
3. A browser that connects later first gets the window list without track ids in its session state (right
   after ``status``), then its own offer and list. A reconnect is a new connection with a fresh negotiation.
   When a connection ends, its peer connection is closed.

All work with aiortc happens in the server's event loop, one operation per connection at a time; images are
converted and encoded in a small thread pool (``rcs_webxr-video-*`` threads) owned by the hub. Every handler
catches and logs its errors, so a broken video path never affects input or scene handling. The hub closes all
peer connections, pacing tasks and its threads when the server stops; windows survive a restart.

**Network.** WebRTC runs directly between the PC and the headset on the local network, without STUN or TURN
servers; see :mod:`rcs_webxr.webrtc`.
"""

import asyncio
import concurrent.futures
import contextlib
import logging
import threading
from collections.abc import Awaitable, Callable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from rcs_webxr import protocol
from rcs_webxr.types import StreamConfig, VideoWindow, WindowPlacement
from rcs_webxr.webrtc import PeerSession, VideoFeed, output_size

if TYPE_CHECKING:  # pragma: no cover
    from rcs_webxr.server import ClientInfo, WebXRServer

__all__ = ["MAX_WINDOWS", "VideoHub", "default_placements"]

logger = logging.getLogger(__name__)

#: At most this many windows (the protocol's limit of ``video_windows``).
MAX_WINDOWS = 64
#: Worker threads for converting and encoding images, shared by all windows.
ENCODER_WORKERS = 4
#: Seconds the server waits for peer connections to close when it stops.
CLOSE_TIMEOUT = 5.0

# Default layout: a row of windows above and behind the workspace, as seen by an operator who stands at -x and
# looks along +x (the robot's forward direction), like monitors behind the robot.
ROW_X = 0.9  # m in front of the robot base
ROW_Z = 0.9  # m above the robot base
MONO_WIDTH = 0.4  # m, width of a window's picture
STEREO_WIDTH = 0.5  # m, width of one eye's picture of a stereo window
GAP = 0.05  # m between windows


def default_placements(windows: list[tuple[int, int, bool]]) -> list[WindowPlacement]:
    """Default placements for windows given as ``(width, height, stereo)``: one row, centred on the robot's
    x axis, the first window on the operator's left (+y), every picture facing the operator."""
    widths = [STEREO_WIDTH if stereo else MONO_WIDTH for _, _, stereo in windows]
    total = sum(widths) + GAP * max(0, len(widths) - 1)
    left = total / 2  # +y is the operator's left
    placements = []
    for width in widths:
        centre = left - width / 2
        placements.append(WindowPlacement(pos=(ROW_X, centre, ROW_Z), rot=(0.0, 0.0, 0.0, 1.0), width=width))
        left -= width + GAP
    return placements


@dataclass(eq=False)
class _Peer:
    """The video state of one browser connection; only touched in the server thread."""

    client_id: int
    label: str
    ops: "asyncio.Queue[Callable[[], Awaitable[None]]]" = field(default_factory=asyncio.Queue)
    session: PeerSession | None = None
    worker: "asyncio.Task[None] | None" = None
    #: an offer is being made (between the start of _offer and sending it)
    offering: bool = False
    awaiting_answer: bool = False
    #: windows changed while an offer waited for its answer
    dirty: bool = False
    offer_queued: bool = False
    offers: int = 0


class VideoHub:
    """The camera windows of one server and their WebRTC connections; see the module documentation."""

    def __init__(self, server: "WebXRServer") -> None:
        self._server = server
        self._lock = threading.Lock()
        self._feeds: dict[str, VideoFeed] = {}
        self._peers: dict[int, _Peer] = {}  # server thread only
        self._tasks: set[asyncio.Task[None]] = set()  # server thread only
        self._executor: concurrent.futures.ThreadPoolExecutor | None = None
        server.on_connection(self._on_connection)
        server.on_message(protocol.RtcAnswer, self._on_answer)
        server.on_message(protocol.RtcCandidate, self._on_candidate)
        server.on_message(protocol.RtcOffer, self._on_offer)
        server.on_shutdown(self._shutdown)
        server.call_in_loop(self._adopt_connections)  # browsers that connected before the hub existed

    # -----------------------------------------------------------------------------------------------------------
    # windows (thread-safe)
    # -----------------------------------------------------------------------------------------------------------

    def add_window(self, config: StreamConfig) -> VideoFeed:
        """Adds the window ``config.name`` and offers it to every browser; returns its feed.

        Raises ``ValueError`` if a window of that name exists or there are :data:`MAX_WINDOWS` windows.
        """
        feed = VideoFeed(config, executor=self._get_executor)
        with self._lock:
            if config.name in self._feeds:
                msg = f"there is a camera window named {config.name!r} already"
                raise ValueError(msg)
            if len(self._feeds) >= MAX_WINDOWS:
                msg = f"at most {MAX_WINDOWS} camera windows"
                raise ValueError(msg)
            self._feeds[config.name] = feed
        logger.info("camera window %r (%s)", config.name, _describe(config))
        self._changed()
        return feed

    def reconfigure_window(self, config: StreamConfig) -> None:
        """Changes the settings of the window ``config.name`` (e.g. it became stereo); browsers get a new offer
        and window list. Raises ``KeyError`` for an unknown window."""
        with self._lock:
            feed = self._feeds[config.name]
        if feed.config == config:
            return
        feed.reconfigure(config)
        logger.info("camera window %r changed (%s)", config.name, _describe(config))
        self._changed()

    def remove_window(self, name: str) -> None:
        """Removes a window (a no-op for an unknown name); browsers get a new offer and window list."""
        with self._lock:
            feed = self._feeds.pop(name, None)
        if feed is None:
            return
        logger.info("camera window %r removed", name)
        self._changed()

        def close() -> None:
            self._spawn(feed.aclose())

        self._server.call_in_loop(close)

    def feed(self, name: str) -> VideoFeed | None:
        with self._lock:
            return self._feeds.get(name)

    @property
    def feeds(self) -> list[VideoFeed]:
        """All windows' feeds, in window order."""
        with self._lock:
            return list(self._feeds.values())

    def windows(
        self, mids: dict[str, str | None] | None = None, feeds: list[VideoFeed] | None = None
    ) -> tuple[VideoWindow, ...]:
        """The window list as sent in ``video_windows``: of ``feeds`` (all windows by default), with ``track_id``
        from ``mids`` (by window name)."""
        feeds = self.feeds if feeds is None else feeds
        shapes = [(*feed.size, feed.stereo) for feed in feeds]
        placements = default_placements(shapes)
        return tuple(
            VideoWindow(
                name=feed.name,
                width=width,
                height=height,
                stereo=stereo,
                track_id=(mids or {}).get(feed.name),
                placement=placement,
            )
            for feed, (width, height, stereo), placement in zip(feeds, shapes, placements, strict=True)
        )

    def _changed(self) -> None:
        # the list for browsers that connect later, then a new offer to every connected one
        self._server.publish_video_windows(self.windows(), send=False)
        self._server.call_in_loop(self._renegotiate_all)

    def _get_executor(self) -> concurrent.futures.Executor:
        with self._lock:
            if self._executor is None:
                self._executor = concurrent.futures.ThreadPoolExecutor(
                    max_workers=ENCODER_WORKERS, thread_name_prefix="rcs_webxr-video"
                )
            return self._executor

    # -----------------------------------------------------------------------------------------------------------
    # connections (server thread)
    # -----------------------------------------------------------------------------------------------------------

    @property
    def peer_count(self) -> int:
        return len(self._peers)

    def _spawn(self, coro: Awaitable[None]) -> None:
        async def guarded() -> None:
            try:
                await coro
            except asyncio.CancelledError:
                raise
            except Exception:
                logger.exception("video task failed")

        task = asyncio.get_running_loop().create_task(guarded())
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)

    def _adopt_connections(self) -> None:
        for client in self._server.clients():
            self._on_connection(client, True)

    def _on_connection(self, client: "ClientInfo", connected: bool) -> None:
        if connected:
            if client.client_id in self._peers:
                return
            peer = _Peer(client_id=client.client_id, label=f"client {client.client_id} ({client.role})")
            peer.worker = asyncio.get_running_loop().create_task(self._work(peer), name="rcs_webxr-video-peer")
            self._peers[client.client_id] = peer
            if self.feeds:
                self._request_offer(peer)
            return
        gone = self._peers.pop(client.client_id, None)
        if gone is not None:
            self._spawn(self._close_peer(gone))

    async def _work(self, peer: _Peer) -> None:
        while True:
            op = await peer.ops.get()
            try:
                await op()
            except Exception:
                logger.exception("%s: video negotiation failed", peer.label)

    async def _close_peer(self, peer: _Peer) -> None:
        if peer.worker is not None:
            peer.worker.cancel()
            await asyncio.gather(peer.worker, return_exceptions=True)
        if peer.session is not None:
            await peer.session.close()

    def _renegotiate_all(self) -> None:
        for peer in self._peers.values():
            self._request_offer(peer)

    def _request_offer(self, peer: _Peer) -> None:
        if peer.offering or peer.awaiting_answer:
            peer.dirty = True
        elif not peer.offer_queued:
            peer.offer_queued = True
            peer.ops.put_nowait(lambda: self._offer(peer))

    async def _offer(self, peer: _Peer) -> None:
        peer.offer_queued = False
        feeds = self.feeds
        if peer.session is None:
            if not feeds:
                return
            peer.session = PeerSession(peer.label)
        peer.offering = True  # changes from now on wait for the answer to this offer
        try:
            peer.session.sync(feeds)
            sdp = await peer.session.create_offer()
        finally:
            peer.offering = False
        if peer.client_id not in self._peers:
            return  # disconnected meanwhile
        peer.awaiting_answer = True
        peer.offers += 1
        send = self._server.send
        send(peer.client_id, protocol.RtcOffer(sdp=sdp))
        send(peer.client_id, protocol.RtcCandidate(candidate="", sdp_mid=None, sdp_mline_index=None))
        # exactly the windows of this offer: one added meanwhile follows with the next offer
        send(peer.client_id, protocol.VideoWindows(windows=self.windows(peer.session.mids(), feeds)))
        logger.debug("%s: sent video offer %d (%d windows)", peer.label, peer.offers, len(feeds))

    async def _answer(self, peer: _Peer, sdp: str) -> None:
        assert peer.session is not None
        try:
            codecs = await peer.session.accept_answer(sdp)
            logger.debug("%s: video answer applied, codecs %s", peer.label, codecs)
        finally:
            peer.awaiting_answer = False
            if peer.dirty:
                peer.dirty = False
                self._request_offer(peer)

    def _on_answer(self, client: "ClientInfo", msg: protocol.RtcAnswer) -> None:
        peer = self._peers.get(client.client_id)
        if peer is None or not peer.awaiting_answer:
            logger.warning("client %d sent an rtc_answer without an offer; ignored", client.client_id)
            return
        peer.ops.put_nowait(lambda: self._answer(peer, msg.sdp))

    def _on_candidate(self, client: "ClientInfo", msg: protocol.RtcCandidate) -> None:
        peer = self._peers.get(client.client_id)
        if peer is None or peer.session is None:
            logger.debug("client %d sent an ICE candidate without a video connection; ignored", client.client_id)
            return
        session = peer.session
        peer.ops.put_nowait(lambda: session.add_candidate(msg.candidate, msg.sdp_mid, msg.sdp_mline_index))

    def _on_offer(self, client: "ClientInfo", _msg: protocol.RtcOffer) -> None:
        logger.warning("client %d sent an rtc_offer; this server makes the offers itself, ignored", client.client_id)

    async def _shutdown(self) -> None:
        """Closes every peer connection, the pacing tasks and the worker threads (the server stops)."""
        peers, self._peers = list(self._peers.values()), {}
        await asyncio.gather(*(self._close_peer(peer) for peer in peers), return_exceptions=True)
        tasks = list(self._tasks)  # closing peers of connections that ended during shutdown, closing feeds
        if tasks:
            _, pending = await asyncio.wait(tasks, timeout=CLOSE_TIMEOUT)
            for task in pending:  # pragma: no cover - only if aiortc hangs
                task.cancel()
            await asyncio.gather(*pending, return_exceptions=True)
        for feed in self.feeds:
            await feed.stop_sending()
        with self._lock:
            executor, self._executor = self._executor, None
        if executor is not None:
            with contextlib.suppress(Exception):
                executor.shutdown(wait=True, cancel_futures=True)


def _describe(config: StreamConfig) -> str:
    width, height = output_size(config.width, config.height, config.max_width)
    eyes = "stereo, per eye " if config.stereo else ""
    return f"{eyes}{width}x{height} at up to {config.max_rate:g} fps, {config.bitrate / 1e6:g} Mbit/s"
