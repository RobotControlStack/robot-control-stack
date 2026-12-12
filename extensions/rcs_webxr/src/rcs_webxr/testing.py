"""Test helpers: a scripted headset that talks to the rcs_webxr server like the browser app does.

:class:`FakeHeadset` lets you test a teleoperation setup without a headset, a browser or a display. It
connects to a running :class:`~rcs_webxr.server.WebXRServer` (over TLS, accepting the self-signed certificate,
or plain WebSocket), performs the handshake as operator or viewer, and then

* sends ``input`` messages built from :class:`~rcs.operator.controller_data.ControllerData`: it keeps a current
  controller state that helpers change (hold or release a trigger, press a button, move a hand along a
  trajectory at a given rate) and send, with ``seq`` and the headset timestamp filled in;
* sends ``session`` events (enter or exit XR, open or close the menu, tracking reset and its acknowledgement)
  and ``alignment``;
* answers the server's pings, and measures the round-trip time with its own;
* records everything it receives, decoded: all messages in order, the scene it reconstructed from
  ``scene_begin``, the assets and ``scene_end`` (like the browser, it keeps assets across scenes and announces
  them as ``cached_assets`` when it reconnects), ``state`` frames, ``status``, ``haptic`` and ``video_windows``;
* with ``video=True``, receives the camera windows over WebRTC like the browser (aiortc as the client): it
  answers the server's offers, trickles its ICE candidates (``trickle=True``) and decodes the video tracks.
  :meth:`FakeHeadset.wait_video_frame` returns a window's decoded image (BGR) with its timing, and
  :attr:`FakeHeadset.video_frame_counts` counts frames per window.

Example::

    from rcs_webxr.server import WebXRServer
    from rcs_webxr.testing import FakeHeadset
    from rcs_webxr.xr_device.meta_quest3 import MetaQuest3

    with WebXRServer("127.0.0.1", 0) as server, FakeHeadset(server) as headset:
        device = MetaQuest3("RCSNode", server=server)
        headset.enter_xr()
        headset.hold_trigger("right")
        headset.move_hand("right", [(0.3, 0.0, 1.0 + 0.001 * i) for i in range(50)], rate=90)
        data = device.get_controller_data()

The public methods are meant to be called from one test thread. The connection runs in a private asyncio
event loop thread (so that all socket I/O, also TLS, happens in one thread); it records received messages,
and the ``wait_for`` methods block until something arrives.

Like the browser during an XR session, the headset can also send its current state continuously:
:meth:`FakeHeadset.start_streaming` sends ``input`` at a fixed rate from a background thread until
:meth:`FakeHeadset.stop_streaming` or :meth:`FakeHeadset.close`. Change the state meanwhile with ``send=False``
(``set_hand(..., send=False)``, ``set_buttons(..., send=False)``); the next message carries it. This is what a
reader that treats a pause in ``input`` as "no data" (``MetaQuest3`` after 0.2 s) needs.
"""

import asyncio
import concurrent.futures
import contextlib
import itertools
import logging
import ssl
import threading
import time
from collections.abc import Awaitable, Callable, Coroutine, Iterable, Sequence
from dataclasses import dataclass, replace
from typing import Any, TypeVar, cast
from urllib.parse import urlsplit, urlunsplit

from rcs.operator.controller_data import (
    Buttons,
    ControllerData,
    HandState,
    PoseData,
    Quat,
    Vec3,
)
from rcs_webxr import protocol
from rcs_webxr.types import (
    AlignmentInfo,
    AlignmentMethod,
    HapticCommand,
    MeshAsset,
    Role,
    SceneManifest,
    StateFrame,
    StatusInfo,
    TextureAsset,
    VideoWindow,
)
from websockets.asyncio.client import ClientConnection
from websockets.asyncio.client import connect as ws_connect
from websockets.exceptions import ConnectionClosed

__all__ = ["FakeHeadset", "HandshakeRejected", "VideoFrameInfo", "neutral_controller_data", "trajectory"]

logger = logging.getLogger(__name__)

M = TypeVar("M", bound=protocol.Message)
T = TypeVar("T")
HandName = str  # "left" or "right"
TriggerName = str  # "index_trigger" or "hand_trigger"

_ids = itertools.count(1)


class HandshakeRejected(ConnectionError):
    """The server closed the connection instead of answering ``hello`` with ``welcome``."""

    def __init__(self, code: int | None, reason: str) -> None:
        super().__init__(f"handshake rejected with close code {code}: {reason}")
        self.code = code
        self.reason = reason


def neutral_controller_data(timestamp: float = 0.0, seq: int = 0) -> ControllerData:
    """Both controllers tracked, triggers released, no button pressed; hands in front of the robot frame."""

    def hand(y: float) -> HandState:
        return HandState(
            pos=(0.3, y, 1.0),
            rot=(0.0, 0.0, 0.0, 1.0),
            vel=(0.0, 0.0, 0.0),
            ang_vel=(0.0, 0.0, 0.0),
            index_trigger=0.0,
            hand_trigger=0.0,
            tracked=True,
            thumbstick=(0.0, 0.0),
        )

    return ControllerData(
        left=hand(0.2),
        right=hand(-0.2),
        buttons=Buttons(A=False, B=False, X=False, Y=False),
        head=PoseData(pos=(0.0, 0.0, 1.6), rot=(0.0, 0.0, 0.0, 1.0)),
        timestamp=timestamp,
        seq=seq,
    )


@dataclass(frozen=True, slots=True)
class VideoFrameInfo:
    """A decoded video frame of a camera window, as :meth:`FakeHeadset.wait_video_frame` returns it."""

    window: str
    mid: str
    #: the picture, BGR ``uint8`` ``(height, width, 3)``; a stereo window's left and right image side by side
    image: Any
    #: frames received on this track so far, this one included
    index: int
    #: ``time.monotonic()`` when the frame was decoded
    received_at: float
    #: RTP timestamp of the frame (90 kHz)
    pts: int | None


@dataclass(eq=False)
class _Track:
    mid: str
    frames: int = 0
    frame: Any = None  # newest av.VideoFrame
    received_at: float = 0.0


def _ws_url(target: Any) -> str:
    """The WebSocket URL for a server, its page URL or a WebSocket URL."""
    if not isinstance(target, str):  # a WebXRServer
        scheme = "wss" if target.tls else "ws"
        host = target.host if target.host not in ("", "0.0.0.0", "::") else "127.0.0.1"
        host = f"[{host}]" if ":" in host else host
        return f"{scheme}://{host}:{target.port}/ws"
    parts = urlsplit(target)
    scheme = {"https": "wss", "http": "ws"}.get(parts.scheme, parts.scheme)
    path = parts.path if parts.scheme in ("ws", "wss") and parts.path not in ("", "/") else "/ws"
    return urlunsplit((scheme, parts.netloc, path, "", ""))


class FakeHeadset:
    """A scripted browser client for tests; see the module documentation.

    Args:
        target: a :class:`~rcs_webxr.server.WebXRServer`, the page URL it prints (``https://host:port/``) or a
            WebSocket URL (``wss://host:port/ws``).
        device_name, role, xr_available: the fields of ``hello``.
        cached_assets: asset ids announced in ``hello`` in addition to the assets this headset received on
            earlier connections.
        protocol_version: sent in ``hello``; another value than the server's tests the version check.
        ssl_context: TLS context for ``wss``; by default any certificate is accepted, like a user who clicked
            through the browser's warning.
        auto_pong: answer the server's pings.
        timeout: seconds to wait for the connection, ``welcome`` and in the ``wait_for`` methods.
        clock: the headset clock for timestamps (``time.time`` by default).
        connect: connect and perform the handshake in the constructor.
        video: receive the camera windows over WebRTC (answer offers, decode the tracks).
        trickle: send the ICE candidates as ``rtc_candidate`` messages after the answer, like a browser, instead
            of in the answer's SDP.
    """

    def __init__(
        self,
        target: Any,
        *,
        device_name: str = "RCSNode",
        role: Role = "operator",
        xr_available: bool = True,
        cached_assets: Iterable[str] = (),
        protocol_version: int = protocol.PROTOCOL_VERSION,
        ssl_context: ssl.SSLContext | None = None,
        auto_pong: bool = True,
        timeout: float = 5.0,
        clock: Callable[[], float] = time.time,
        connect: bool = True,
        video: bool = False,
        trickle: bool = True,
    ) -> None:
        self.url = _ws_url(target)
        self.device_name = device_name
        self.requested_role: Role = role
        self.xr_available = xr_available
        self.extra_cached_assets = tuple(cached_assets)
        self.protocol_version = protocol_version
        self.ssl_context = ssl_context
        self.auto_pong = auto_pong
        self.timeout = timeout
        self.clock = clock
        self.name = f"FakeHeadset-{next(_ids)}"
        self.video = video
        self.trickle = trickle

        self.controller = neutral_controller_data()
        # the connection lives in a private event loop thread, so that all socket I/O happens in one thread
        self._loop: asyncio.AbstractEventLoop | None = None
        self._loop_thread: threading.Thread | None = None
        self._ws: ClientConnection | None = None
        self._receiver: concurrent.futures.Future[None] | None = None
        self._reading: asyncio.Event | None = None
        self._cond = threading.Condition()
        self._input_seq = 0
        self._ping_seq = 0
        self._send_lock = threading.Lock()
        self._streamer: threading.Thread | None = None
        self._stop_streaming = threading.Event()

        # recorded, guarded by _cond
        self.welcome: protocol.Welcome | None = None
        self.messages: list[protocol.Message] = []
        self.statuses: list[StatusInfo] = []
        self.haptics: list[HapticCommand] = []
        self.states: list[StateFrame] = []
        self.video_windows: tuple[VideoWindow, ...] | None = None
        self.assets: dict[str, MeshAsset | TextureAsset] = {}
        self.scene: SceneManifest | None = None
        self.scenes: list[SceneManifest] = []
        self.pending_scene: SceneManifest | None = None
        self.cleared_scenes: list[int] = []
        self.rtts: list[float] = []
        self.errors: list[str] = []
        self.close_code: int | None = None
        self.close_reason: str = ""
        self._closed = threading.Event()
        self._closed.set()

        # WebRTC video (only with video=True); the peer connection lives in the connection's event loop
        self._pc: Any = None
        self._video_ops: asyncio.Queue[Callable[[], Awaitable[None]]] | None = None
        self._tracks: dict[str, _Track] = {}  # by mid, guarded by _cond
        self._video_tasks: list[asyncio.Task[None]] = []
        self.offers: list[str] = []
        self.video_errors: list[str] = []

        if connect:
            self.connect()

    # -----------------------------------------------------------------------------------------------------------
    # connection
    # -----------------------------------------------------------------------------------------------------------

    def _run(self, coro: Coroutine[Any, Any, T], timeout: float | None = None) -> T:
        """Runs ``coro`` in the connection's event loop and waits for its result."""
        loop = self._loop
        if loop is None:
            coro.close()
            msg = "the headset is not connected"
            raise RuntimeError(msg)
        future = asyncio.run_coroutine_threadsafe(coro, loop)
        try:
            return future.result(self.timeout + 1.0 if timeout is None else timeout)
        except concurrent.futures.TimeoutError:
            future.cancel()
            raise TimeoutError from None

    def _start_loop(self) -> None:
        loop = asyncio.new_event_loop()
        thread = threading.Thread(target=loop.run_forever, name=self.name, daemon=True)
        thread.start()
        self._loop, self._loop_thread = loop, thread

    def _stop_loop(self) -> None:
        loop, thread = self._loop, self._loop_thread
        if loop is None or thread is None:
            return

        async def cancel_tasks() -> None:
            tasks = [task for task in asyncio.all_tasks() if task is not asyncio.current_task()]
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)

        with contextlib.suppress(Exception):
            self._run(cancel_tasks(), self.timeout)
        loop.call_soon_threadsafe(loop.stop)
        thread.join(self.timeout)
        if not thread.is_alive():
            loop.close()
        self._loop, self._loop_thread = None, None

    def open(self) -> None:
        """Opens the WebSocket without sending anything (to test the handshake by hand with :meth:`send_raw`)."""
        if self._ws is not None:
            msg = "the headset is already connected; close() it first"
            raise RuntimeError(msg)
        context = None
        if self.url.startswith("wss:"):
            context = self.ssl_context or _accept_any_certificate()

        async def open_connection() -> ClientConnection:
            self._reading = asyncio.Event()
            self._reading.set()
            if self.video:
                self._video_ops = asyncio.Queue()
                self._video_tasks = [asyncio.get_running_loop().create_task(self._video_worker())]
            return await ws_connect(self.url, ssl=context, open_timeout=self.timeout, max_size=None, compression=None)

        self._start_loop()
        try:
            self._ws = self._run(open_connection())
        except BaseException:
            self._stop_loop()
            raise
        self._closed.clear()
        self.close_code, self.close_reason = None, ""
        self._input_seq = 0
        with self._cond:
            self._tracks = {}
            self.offers = []

    def connect(self) -> protocol.Welcome:
        """Opens the WebSocket, sends ``hello`` and waits for ``welcome``; then records in the background.

        Raises :class:`HandshakeRejected` if the server closes the connection instead.
        """
        self.open()
        hello = protocol.Hello(
            protocol_version=self.protocol_version,
            device_name=self.device_name,
            role=self.requested_role,
            xr_available=self.xr_available,
            cached_assets=self.cached_asset_ids(),
        )
        ws = self._require_ws()
        try:
            self.send(hello)
            frame = self._run(asyncio.wait_for(ws.recv(), self.timeout))
        except ConnectionClosed as e:
            self._record_close(e)
            self._finish()
            raise HandshakeRejected(self.close_code, self.close_reason) from None
        except TimeoutError:
            self.close()
            raise
        msg = protocol.decode(frame, direction="to_browser")
        if not isinstance(msg, protocol.Welcome):
            text = f"expected welcome, got {msg.TYPE}"
            self.close(protocol.CLOSE_PROTOCOL_ERROR, text)
            code: protocol.ErrorCode = "malformed"
            raise protocol.ProtocolError(code, text)
        with self._cond:
            self.welcome = msg
            self.messages.append(msg)
            self._cond.notify_all()
        self.start_receiving()
        return msg

    def start_receiving(self) -> None:
        """Starts recording incoming messages in the background (``connect`` does this)."""
        if self._receiver is not None or self._loop is None:
            return
        self._receiver = asyncio.run_coroutine_threadsafe(self._receive_loop(), self._loop)

    def close(self, code: int = 1000, reason: str = "") -> None:
        """Closes the connection and stops its thread (and streaming). Idempotent."""
        self.stop_streaming()
        ws = self._ws
        if ws is not None:
            with contextlib.suppress(Exception):
                self._run(ws.close(code, reason))
        self._finish()

    def _finish(self) -> None:
        self.resume_reading()
        receiver, self._receiver = self._receiver, None
        if receiver is not None:
            with contextlib.suppress(Exception):
                receiver.result(self.timeout)
        ws, self._ws = self._ws, None
        if ws is not None and self.close_code is None:
            self.close_code = ws.close_code
            self.close_reason = ws.close_reason or ""
        if self._loop is not None and (self._pc is not None or self._video_tasks):
            with contextlib.suppress(Exception):
                self._run(self._close_video(), self.timeout)
        self._stop_loop()
        self._closed.set()
        with self._cond:
            self._cond.notify_all()

    def reconnect(self) -> protocol.Welcome:
        """Closes and connects again, announcing every asset received so far as cached."""
        self.close()
        return self.connect()

    def __enter__(self) -> "FakeHeadset":
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    @property
    def connected(self) -> bool:
        return self._ws is not None and not self._closed.is_set()

    @property
    def role(self) -> Role | None:
        """The granted role."""
        return self.welcome.role if self.welcome is not None else None

    @property
    def client_id(self) -> int | None:
        return self.welcome.client_id if self.welcome is not None else None

    def wait_closed(self, timeout: float | None = None) -> tuple[int | None, str]:
        """Waits until the server closed the connection; returns the close code and reason."""
        if not self._closed.wait(self.timeout if timeout is None else timeout):
            msg = "the connection was not closed in time"
            raise TimeoutError(msg)
        return self.close_code, self.close_reason

    def cached_asset_ids(self) -> tuple[str, ...]:
        """What ``hello.cached_assets`` announces: received assets plus ``cached_assets``, at most 512."""
        with self._cond:
            ids = list(dict.fromkeys([*self.extra_cached_assets, *self.assets]))
        return tuple(ids[:512])

    def pause_reading(self) -> None:
        """Stops reading from the socket, so that the server sees a slow client."""
        if self._loop is not None and self._reading is not None:
            self._loop.call_soon_threadsafe(self._reading.clear)

    def resume_reading(self) -> None:
        if self._loop is not None and self._reading is not None:
            with contextlib.suppress(RuntimeError):  # the loop has stopped
                self._loop.call_soon_threadsafe(self._reading.set)

    def _require_ws(self) -> ClientConnection:
        if self._ws is None:
            msg = "the headset is not connected"
            raise RuntimeError(msg)
        return self._ws

    # -----------------------------------------------------------------------------------------------------------
    # receiving
    # -----------------------------------------------------------------------------------------------------------

    async def _receive_loop(self) -> None:
        ws = self._ws
        reading = self._reading
        assert ws is not None
        assert reading is not None
        try:
            while True:
                frame = await ws.recv()
                await reading.wait()  # while paused, frames queue up in the connection and then in the socket
                try:
                    msg = protocol.decode(frame, direction="to_browser")
                except protocol.ProtocolError as e:
                    # like the browser: report and close with 4000
                    with self._cond:
                        self.errors.append(str(e))
                        self._cond.notify_all()
                    await ws.close(protocol.CLOSE_PROTOCOL_ERROR, str(e)[:120])
                    continue
                reply = self._record(msg)
                if reply is not None:
                    with contextlib.suppress(ConnectionClosed):
                        await ws.send(protocol.encode(reply))
        except ConnectionClosed as e:
            self._record_close(e)
        finally:
            self._closed.set()
            with self._cond:
                self._cond.notify_all()

    def _record_close(self, e: ConnectionClosed) -> None:
        with self._cond:
            if e.rcvd is not None:
                self.close_code, self.close_reason = e.rcvd.code, e.rcvd.reason
            elif e.sent is not None:
                self.close_code, self.close_reason = e.sent.code, e.sent.reason
            else:
                self.close_code, self.close_reason = 1006, ""
            self._cond.notify_all()

    def _record(self, msg: protocol.Message) -> protocol.Message | None:
        """Records ``msg``; returns the answer to send (a ``pong``), if any."""
        reply: protocol.Message | None = None
        with self._cond:
            self.messages.append(msg)
            if isinstance(msg, protocol.Ping) and self.auto_pong:
                reply = protocol.Pong(seq=msg.seq, ping_time=msg.time, time=self.clock())
            elif isinstance(msg, protocol.Pong):
                self.rtts.append(max(0.0, self.clock() - msg.ping_time))
            elif isinstance(msg, protocol.Status):
                self.statuses.append(msg.status)
            elif isinstance(msg, protocol.Haptic):
                self.haptics.append(msg.haptic)
            elif isinstance(msg, protocol.VideoWindows):
                self.video_windows = msg.windows
            elif isinstance(msg, protocol.SceneBegin):
                self.pending_scene = msg.manifest
            elif isinstance(msg, protocol.Asset):
                self.assets[msg.asset.id] = msg.asset
            elif isinstance(msg, protocol.SceneEnd):
                self._complete_scene(msg.scene_id)
            elif isinstance(msg, protocol.SceneClear):
                self.cleared_scenes.append(msg.scene_id)
                if self.scene is not None and self.scene.scene_id == msg.scene_id:
                    self.scene = None
            elif isinstance(msg, protocol.State):
                self.states.append(msg.frame)
            elif isinstance(msg, protocol.RtcOffer):
                self.offers.append(msg.sdp)
            self._cond.notify_all()
        if self._video_ops is not None:
            if isinstance(msg, protocol.RtcOffer):
                sdp = msg.sdp
                self._video_ops.put_nowait(lambda: self._answer(sdp))
            elif isinstance(msg, protocol.RtcCandidate):
                candidate = msg
                self._video_ops.put_nowait(lambda: self._add_candidate(candidate))
        return reply

    def _complete_scene(self, scene_id: int) -> None:
        pending = self.pending_scene
        if pending is None or pending.scene_id != scene_id:
            self.errors.append(f"scene_end {scene_id} without a matching scene_begin")
            return
        missing = [asset_id for asset_id in pending.assets if asset_id not in self.assets]
        if missing:
            self.errors.append(f"scene {scene_id} is complete but assets are missing: {', '.join(missing)}")
            return
        self.scene = pending
        self.scenes.append(pending)
        self.pending_scene = None

    @property
    def status(self) -> StatusInfo | None:
        """The newest status."""
        with self._cond:
            return self.statuses[-1] if self.statuses else None

    @property
    def latest_state(self) -> StateFrame | None:
        with self._cond:
            return self.states[-1] if self.states else None

    def received(self, msg_type: type[M]) -> list[M]:
        """All received messages of ``msg_type``, in order."""
        with self._cond:
            return [msg for msg in self.messages if isinstance(msg, msg_type)]

    def mark(self) -> int:
        """The number of messages received so far, to pass as ``since`` to :meth:`wait_for`."""
        with self._cond:
            return len(self.messages)

    def wait_for(
        self,
        msg_type: type[M],
        where: Callable[[M], bool] | None = None,
        *,
        since: int = 0,
        timeout: float | None = None,
    ) -> M:
        """Waits for the first message of ``msg_type`` (with ``where(msg)`` true) at index ``since`` or later."""
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        with self._cond:
            index = since
            while True:
                for msg in self.messages[index:]:
                    if isinstance(msg, msg_type) and (where is None or where(msg)):
                        return msg
                index = len(self.messages)
                remaining = deadline - time.monotonic()
                if self._closed.is_set():
                    msg_text = f"no {msg_type.TYPE} message received before the connection closed"
                    raise ConnectionError(msg_text)
                if remaining <= 0:
                    msg_text = f"no {msg_type.TYPE} message received in time"
                    raise TimeoutError(msg_text)
                self._cond.wait(min(remaining, 0.05))

    def wait_until(self, predicate: Callable[["FakeHeadset"], Any], timeout: float | None = None) -> Any:
        """Waits until ``predicate(self)`` is true (checked whenever a message arrives) and returns its value."""
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        with self._cond:
            while True:
                result = predicate(self)
                if result:
                    return result
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    msg = "condition not met in time"
                    raise TimeoutError(msg)
                self._cond.wait(min(remaining, 0.05))

    def wait_for_scene(self, scene_id: int | None = None, timeout: float | None = None) -> SceneManifest:
        """Waits until a scene (with ``scene_id``) is complete and returns its manifest."""

        def done(h: "FakeHeadset") -> SceneManifest | None:
            if h.scene is not None and (scene_id is None or h.scene.scene_id == scene_id):
                return h.scene
            return None

        return cast(SceneManifest, self.wait_until(done, timeout))

    # -----------------------------------------------------------------------------------------------------------
    # video
    # -----------------------------------------------------------------------------------------------------------

    async def _video_worker(self) -> None:
        assert self._video_ops is not None
        while True:
            op = await self._video_ops.get()
            try:
                await op()
            except Exception as e:  # like the browser: report, keep the connection
                logger.exception("%s: video signalling failed", self.name)
                with self._cond:
                    self.video_errors.append(f"{type(e).__name__}: {e}")
                    self._cond.notify_all()

    def _peer_connection(self) -> Any:
        from aiortc import (  # only video needs aiortc
            RTCConfiguration,
            RTCPeerConnection,
        )

        if self._pc is None:
            pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))  # local network only, like the server

            @pc.on("track")
            def on_track(track: Any) -> None:
                mid = next((t.mid for t in pc.getTransceivers() if t.receiver.track is track), None)
                if mid is None:  # pragma: no cover - aiortc sets the mid before the event
                    return
                task = asyncio.get_running_loop().create_task(self._read_track(mid, track))
                self._video_tasks.append(task)

            self._pc = pc
        return self._pc

    async def _answer(self, offer: str) -> None:
        from aiortc import RTCSessionDescription

        pc = self._peer_connection()
        await pc.setRemoteDescription(RTCSessionDescription(sdp=offer, type="offer"))
        await pc.setLocalDescription(await pc.createAnswer())
        sdp = pc.localDescription.sdp
        candidates: list[str] = []
        if self.trickle:
            lines = sdp.splitlines()
            candidates = [line[2:] for line in lines if line.startswith("a=candidate:")]
            sdp = "\r\n".join(line for line in lines if not line.startswith(("a=candidate:", "a=end-of-candidates")))
            sdp += "\r\n"
        ws = self._require_ws()
        await ws.send(protocol.encode(protocol.RtcAnswer(sdp=sdp)))
        if self.trickle:
            mid = next((t.mid for t in pc.getTransceivers() if t.mid is not None), None)
            for candidate in candidates:
                await ws.send(
                    protocol.encode(protocol.RtcCandidate(candidate=candidate, sdp_mid=mid, sdp_mline_index=0))
                )
            await ws.send(protocol.encode(protocol.RtcCandidate(candidate="", sdp_mid=None, sdp_mline_index=None)))

    async def _add_candidate(self, msg: protocol.RtcCandidate) -> None:
        from aiortc.sdp import candidate_from_sdp

        pc = self._pc
        if pc is None:
            return  # candidates before any offer: nothing to add them to
        if not msg.candidate:
            await pc.addIceCandidate(None)
            return
        text = msg.candidate.split(":", 1)[1] if msg.candidate.startswith("candidate:") else msg.candidate
        candidate = candidate_from_sdp(text)
        candidate.sdpMid = msg.sdp_mid
        candidate.sdpMLineIndex = msg.sdp_mline_index if msg.sdp_mid is not None else 0
        await pc.addIceCandidate(candidate)

    async def _read_track(self, mid: str, track: Any) -> None:
        from aiortc.mediastreams import MediaStreamError

        while True:
            try:
                frame = await track.recv()
            except MediaStreamError:
                return
            with self._cond:
                state = self._tracks.setdefault(mid, _Track(mid))
                state.frames += 1
                state.frame = frame
                state.received_at = time.monotonic()
                self._cond.notify_all()

    async def _close_video(self) -> None:
        pc, self._pc = self._pc, None
        if pc is not None:
            await pc.close()
        tasks, self._video_tasks = self._video_tasks, []
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        self._video_ops = None

    def window_mid(self, window: str) -> str | None:
        """The mid of a window's track, from the newest ``video_windows``."""
        with self._cond:
            for w in self.video_windows or ():
                if w.name == window:
                    return w.track_id
        return None

    @property
    def video_frame_counts(self) -> dict[str, int]:
        """Frames received per window (by the newest ``video_windows``), on this connection."""
        with self._cond:
            windows = {w.track_id: w.name for w in self.video_windows or () if w.track_id is not None}
            return {windows[mid]: track.frames for mid, track in self._tracks.items() if mid in windows}

    def wait_video_frame(self, window: str, timeout: float | None = None, *, new: bool = True) -> VideoFrameInfo:
        """Waits for a decoded frame of ``window`` and returns it.

        With ``new`` (the default) the frame must have been received after this call; else the newest frame
        received so far is returned at once if there is one. Raises ``TimeoutError``.
        """
        if not self.video:
            msg = "this FakeHeadset does not receive video; create it with video=True"
            raise RuntimeError(msg)
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        seen: dict[str, int] = {}
        if new:
            with self._cond:
                seen = {mid: track.frames for mid, track in self._tracks.items()}
        with self._cond:
            while True:
                mid = None
                for w in self.video_windows or ():
                    if w.name == window:
                        mid = w.track_id
                track = self._tracks.get(mid) if mid is not None else None
                if track is not None and track.frame is not None and track.frames > seen.get(track.mid, 0):
                    frame, index, received_at = track.frame, track.frames, track.received_at
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    msg = f"no video frame of window {window!r} received in time"
                    raise TimeoutError(msg)
                self._cond.wait(min(remaining, 0.05))
        image = frame.to_ndarray(format="bgr24")
        return VideoFrameInfo(
            window=window, mid=track.mid, image=image, index=index, received_at=received_at, pts=frame.pts
        )

    # -----------------------------------------------------------------------------------------------------------
    # sending
    # -----------------------------------------------------------------------------------------------------------

    def send(self, msg: protocol.Message) -> None:
        self.send_raw(protocol.encode(msg))

    def send_raw(self, frame: str | bytes) -> None:
        """Sends a frame as it is (for malformed messages)."""
        ws = self._require_ws()
        self._run(ws.send(frame))

    def ping(self) -> None:
        """Sends a ``ping``; the round-trip time of the answer is appended to :attr:`rtts`."""
        self.send(protocol.Ping(seq=self._ping_seq, time=self.clock()))
        self._ping_seq = (self._ping_seq + 1) & protocol.UINT32_MAX

    def send_input(self, data: ControllerData | None = None) -> ControllerData:
        """Sends ``data`` (default: the current controller state) as ``input``, with this connection's next
        ``seq`` and the current headset time. Returns what was sent."""
        with self._send_lock:
            source = self.controller if data is None else data
            sent = replace(source, timestamp=self.clock(), seq=self._input_seq)
            self.send(protocol.Input.from_controller_data(sent))
            self._input_seq += 1
        return sent

    def start_streaming(self, rate: float = 72.0) -> None:
        """Sends the current controller state at ``rate`` Hz from a background thread (see the module docs).

        Ends with :meth:`stop_streaming`, :meth:`close` or when the connection closes.
        """
        if rate <= 0:
            msg = f"rate must be positive, got {rate}"
            raise ValueError(msg)
        self._require_ws()
        self.stop_streaming()
        self._stop_streaming.clear()
        period = 1.0 / rate

        def run() -> None:
            next_time = time.monotonic()
            while not self._stop_streaming.is_set():
                try:
                    self.send_input()
                except Exception:  # the connection is gone (closed, timed out, loop stopped)
                    return
                next_time += period
                self._stop_streaming.wait(max(0.0, next_time - time.monotonic()))

        self._streamer = threading.Thread(target=run, name=f"{self.name}-stream", daemon=True)
        self._streamer.start()

    def stop_streaming(self) -> None:
        """Stops :meth:`start_streaming`; a no-op if it is not running."""
        streamer, self._streamer = self._streamer, None
        if streamer is not None:
            self._stop_streaming.set()
            streamer.join(self.timeout)

    @property
    def streaming(self) -> bool:
        return self._streamer is not None and self._streamer.is_alive()

    def wait_inputs(self, count: int = 1, timeout: float | None = None) -> None:
        """Waits until ``count`` more ``input`` messages have been sent (by the streaming thread)."""
        with self._send_lock:
            target = self._input_seq + count
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            with self._send_lock:
                if self._input_seq >= target:
                    return
            if time.monotonic() > deadline:
                msg = f"{count} input messages were not sent in time"
                raise TimeoutError(msg)
            time.sleep(0.002)

    def set_hand(self, hand: HandName, *, send: bool = True, **fields: Any) -> ControllerData:
        """Changes fields of one hand of the current state (``pos``, ``rot``, ``index_trigger``, ``tracked``, ...)
        and sends it unless ``send`` is false."""
        state = replace(self.controller.hand(hand), **fields)
        if hand == "left":
            self.controller = replace(self.controller, left=state)
        else:
            self.controller = replace(self.controller, right=state)
        if send:
            self.send_input()
        return self.controller

    def set_buttons(self, *, send: bool = True, **pressed: bool) -> ControllerData:
        """Sets buttons (``A=True``, ...) of the current state and sends it unless ``send`` is false."""
        self.controller = replace(self.controller, buttons=replace(self.controller.buttons, **pressed))
        if send:
            self.send_input()
        return self.controller

    def hold_trigger(
        self, hand: HandName, trigger: TriggerName = "index_trigger", value: float = 1.0, *, send: bool = True
    ) -> ControllerData:
        """Pulls a trigger (``index_trigger`` or ``hand_trigger``) and keeps it there."""
        return self.set_hand(hand, send=send, **{trigger: value})

    def release_trigger(
        self, hand: HandName, trigger: TriggerName = "index_trigger", *, send: bool = True
    ) -> ControllerData:
        return self.set_hand(hand, send=send, **{trigger: 0.0})

    def press_button(self, name: str, *, frames: int = 2, rate: float = 72.0) -> None:
        """Presses a button for ``frames`` input messages, then releases it (one more message)."""
        period = 1.0 / rate
        self.set_buttons(send=False, **{name: True})
        for _ in range(frames):
            self.send_input()
            time.sleep(period)
        self.set_buttons(**{name: False})

    def move_hand(
        self,
        hand: HandName,
        positions: Iterable[Vec3 | tuple[Vec3, Quat]],
        *,
        rate: float = 72.0,
    ) -> ControllerData:
        """Moves a hand through ``positions`` (positions, or ``(pos, rot)`` pairs), sending one ``input`` per
        point at ``rate`` Hz; velocities are left as they are. Returns the last state sent."""
        period = 1.0 / rate
        next_time = time.monotonic()
        for point in positions:
            if len(point) == 2:
                pos, rot = cast(tuple[Vec3, Quat], point)
                self.set_hand(hand, pos=pos, rot=rot)
            else:
                self.set_hand(hand, pos=cast(Vec3, point))
            next_time += period
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        return self.controller

    def stream(self, duration: float, *, rate: float = 72.0) -> int:
        """Sends the current state at ``rate`` Hz for ``duration`` seconds; returns the number of messages."""
        period = 1.0 / rate
        start = next_time = time.monotonic()
        count = 0
        while time.monotonic() - start < duration:
            self.send_input()
            count += 1
            next_time += period
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        return count

    # -- session and alignment ---------------------------------------------------------------------------------

    def session(self, event: protocol.SessionEvent, reset_answer: protocol.ResetAnswer | None = None) -> None:
        self.send(protocol.Session(event=event, reset_answer=reset_answer, timestamp=self.clock()))

    def enter_xr(self) -> None:
        self.session("xr_entered")

    def exit_xr(self) -> None:
        self.session("xr_exited")

    def hide(self) -> None:
        self.session("hidden")

    def show(self) -> None:
        self.session("visible")

    def open_menu(self) -> None:
        self.session("menu_opened")

    def close_menu(self) -> None:
        self.session("menu_closed")

    def tracking_reset(self) -> None:
        self.session("tracking_reset")

    def acknowledge_reset(self, answer: protocol.ResetAnswer = "frame_ok") -> None:
        self.session("reset_acknowledged", answer)

    def send_alignment(
        self,
        robot_pose: PoseData | None = None,
        *,
        method: AlignmentMethod = "manual",
        persistent: bool = True,
    ) -> None:
        info = AlignmentInfo(
            robot_pose=robot_pose or PoseData.identity(),
            method=method,
            persistent=persistent,
            timestamp=self.clock(),
        )
        self.send(protocol.Alignment(alignment=info))


def _accept_any_certificate() -> ssl.SSLContext:
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    return context


def trajectory(start: Sequence[float], end: Sequence[float], steps: int) -> list[Vec3]:
    """``steps`` positions from ``start`` to ``end`` (both included), for :meth:`FakeHeadset.move_hand`."""
    if steps < 2:
        msg = f"a trajectory needs at least 2 steps, got {steps}"
        raise ValueError(msg)
    return [
        cast(Vec3, tuple(a + (b - a) * i / (steps - 1) for a, b in zip(start, end, strict=True))) for i in range(steps)
    ]
