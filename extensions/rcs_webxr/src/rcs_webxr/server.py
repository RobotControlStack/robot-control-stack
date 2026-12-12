"""WebSocket and HTTPS server between RCS and the browser app.

:class:`WebXRServer` runs an asyncio event loop in a background thread. One port serves the static browser
bundle (``index.html`` at ``/``) and the WebSocket endpoint ``/ws``, over HTTPS with a self-signed certificate
(:mod:`rcs_webxr.tls`) or, with ``tls=False``, over plain HTTP. The wire protocol is specified in
``extensions/rcs_webxr/protocol/README.md``; this module implements its server side:

* the handshake (``hello`` within ``hello_timeout``, version check, ``welcome``) with the close codes 4000
  and 4001, the size limit for frames from the browser, and ``ping``/``pong`` in both directions;
* the roles: one operator per device name, takeover by a new connection of the same device (close code
  4002), everyone else is a viewer whose ``input`` and ``alignment`` are ignored;
* per connection, an outgoing queue that keeps every message in order, except ``state`` frames, of which only
  the newest unsent one is kept. A slow browser therefore never blocks the caller, the simulation or the other
  browsers; it only misses intermediate states;
* the *session state* that a browser joining late is brought up to date with, right after ``welcome`` and in
  the order the protocol prescribes: ``status``, ``video_windows`` (if there are windows), the scene transfer
  (``scene_begin``, the assets this connection does not hold yet, ``scene_end``) and the newest ``state``.

The public methods are thread-safe and do not block: they validate and encode in the calling thread and hand
the frame to the event loop. Message handlers (:meth:`WebXRServer.on_message`) and connection listeners
(:meth:`WebXRServer.on_connection`) are called in the server thread and must return quickly.

Camera windows (WebRTC video, negotiated over the WebSocket) are handled by :attr:`WebXRServer.video`, a
:class:`rcs_webxr.video.VideoHub` that is created on first use; it plugs into the server only through the public
hooks below (message handlers, connection listeners, :meth:`WebXRServer.call_in_loop` and
:meth:`WebXRServer.on_shutdown`), so an error in the video path cannot disturb input or scene handling.

Normally a process has one server, shared by the device, the scene publisher and the video streamer:
:func:`get_server` creates and starts it on first use and returns the same instance afterwards;
:func:`reset_server` stops it (for tests).
"""

import asyncio
import atexit
import collections
import contextlib
import http
import itertools
import logging
import mimetypes
import posixpath
import socket
import ssl
import sys
import threading
import time
from collections.abc import Awaitable, Callable, Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, TextIO, TypeVar
from urllib.parse import unquote, urlsplit

import rcs_webxr
from rcs_webxr import protocol, tls
from rcs_webxr.types import (
    MeshAsset,
    Mode,
    Role,
    SceneManifest,
    ServerSettings,
    StateFrame,
    StatusInfo,
    TextureAsset,
    VideoWindow,
)
from websockets.asyncio.server import Server, ServerConnection, serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Request, Response

if TYPE_CHECKING:  # pragma: no cover
    from rcs_webxr.video import VideoHub

__all__ = [
    "DEFAULT_PORT",
    "WS_PATH",
    "ClientInfo",
    "WebXRServer",
    "get_server",
    "reset_server",
    "shared_server",
]

logger = logging.getLogger(__name__)

DEFAULT_PORT = 8443
WS_PATH = "/ws"
#: Seconds a browser has to send ``hello`` after the socket opened.
HELLO_TIMEOUT = 5.0
#: Close reasons are limited to 123 UTF-8 bytes by the WebSocket protocol.
MAX_CLOSE_REASON_BYTES = 123

M = TypeVar("M", bound=protocol.Message)
Handler = Callable[["ClientInfo", Any], None]
ConnectionListener = Callable[["ClientInfo", bool], None]
ShutdownHook = Callable[[], Awaitable[None]]

_CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json",
    ".map": "application/json",
    ".webmanifest": "application/manifest+json",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".jpg": "image/jpeg",
    ".jpeg": "image/jpeg",
    ".gif": "image/gif",
    ".webp": "image/webp",
    ".ico": "image/x-icon",
    ".wasm": "application/wasm",
    ".txt": "text/plain; charset=utf-8",
    ".woff": "font/woff",
    ".woff2": "font/woff2",
    ".glb": "model/gltf-binary",
    ".gltf": "model/gltf+json",
    ".ktx2": "image/ktx2",
}
_WILDCARD_HOSTS = frozenset({"", "0.0.0.0", "::"})


def content_type(path: str | Path) -> str:
    """Content type of a static file, by its suffix."""
    suffix = Path(path).suffix.lower()
    if suffix in _CONTENT_TYPES:
        return _CONTENT_TYPES[suffix]
    guessed, _ = mimetypes.guess_type(str(path))
    return guessed or "application/octet-stream"


def close_reason(text: str) -> str:
    """``text`` truncated to the 123 UTF-8 bytes a close frame can carry, without splitting a character."""
    data = text.encode("utf-8")
    if len(data) <= MAX_CLOSE_REASON_BYTES:
        return text
    return data[:MAX_CLOSE_REASON_BYTES].decode("utf-8", errors="ignore")


@dataclass(frozen=True, slots=True)
class ClientInfo:
    """A snapshot of one browser connection."""

    client_id: int
    role: Role
    device_name: str
    remote_address: str
    xr_available: bool
    connected_at: float  # time.time() of the welcome
    rtt: float | None = None  # s, from the newest pong
    state_frames_sent: int = 0
    state_frames_dropped: int = 0


@dataclass(eq=False)
class _Connection:
    """Per-connection state; only touched in the server thread."""

    ws: ServerConnection
    client_id: int
    role: Role
    device_name: str
    remote_address: str
    xr_available: bool
    held_assets: set[str]
    connected_at: float = field(default_factory=time.time)
    ordered: collections.deque[str | bytes] = field(default_factory=collections.deque)
    pending_state: bytes | None = None
    wakeup: asyncio.Event = field(default_factory=asyncio.Event)
    rtt: float | None = None
    ping_seq: int = 0
    state_sent: int = 0
    state_dropped: int = 0
    #: set when another connection took over its operator role; it is closed and ignored from then on
    replaced: bool = False
    announced: bool = False
    tasks: list["asyncio.Task[None]"] = field(default_factory=list)

    def info(self) -> ClientInfo:
        return ClientInfo(
            client_id=self.client_id,
            role=self.role,
            device_name=self.device_name,
            remote_address=self.remote_address,
            xr_available=self.xr_available,
            connected_at=self.connected_at,
            rtt=self.rtt,
            state_frames_sent=self.state_sent,
            state_frames_dropped=self.state_dropped,
        )

    def push(self, frame: str | bytes) -> None:
        self.ordered.append(frame)
        self.wakeup.set()

    def push_state(self, frame: bytes) -> None:
        if self.pending_state is not None:
            self.state_dropped += 1
        self.pending_state = frame
        self.wakeup.set()

    def drop_state(self) -> None:
        if self.pending_state is not None:
            self.state_dropped += 1
            self.pending_state = None


@dataclass(frozen=True, slots=True)
class _Scene:
    manifest: SceneManifest
    begin: str
    end: str
    #: encoded asset frames by id, in the order of manifest.assets
    assets: tuple[tuple[str, bytes], ...]


def _encode_text(msg: protocol.Message) -> str:
    frame = protocol.encode(msg)
    assert isinstance(frame, str)
    if len(frame) > protocol.MAX_TEXT_FRAME_BYTES // 4 and len(frame.encode()) > protocol.MAX_TEXT_FRAME_BYTES:
        msg_text = f"{msg.TYPE} message is larger than {protocol.MAX_TEXT_FRAME_BYTES} bytes"
        raise ValueError(msg_text)
    return frame


def _encode(msg: protocol.Message) -> str | bytes:
    if isinstance(msg, protocol.State | protocol.Asset):
        return protocol.encode(msg)
    return _encode_text(msg)


class WebXRServer:
    """Serves the browser app and talks to the browsers over WebSocket; see the module documentation.

    Args:
        host: interface to bind; ``0.0.0.0`` for all.
        port: TCP port for the page and the WebSocket; 0 picks a free one (see :attr:`port` after start).
        tls: HTTPS and WSS with a self-signed certificate; off for plain HTTP (e.g. with ``adb reverse``).
        stale_input_timeout, state_rate, ping_interval: the :class:`~rcs_webxr.types.ServerSettings` sent to
            the browser in ``welcome``.
        mode: ``"simulation"`` or ``"hardware"`` for ``welcome.mode``; by default ``"simulation"`` while a scene
            is published, else ``"hardware"``.
        web_root: directory of the browser bundle, :func:`rcs_webxr.web_dist_path` by default.
        cert_dir: where the certificate is cached, see :func:`rcs_webxr.tls.ensure_certificate`.
        hello_timeout: seconds a browser has to send ``hello``.
    """

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = DEFAULT_PORT,
        *,
        tls: bool = True,
        stale_input_timeout: float = 0.2,
        state_rate: float = 60.0,
        ping_interval: float = 1.0,
        mode: Mode | None = None,
        web_root: Path | str | None = None,
        cert_dir: Path | str | None = None,
        hello_timeout: float = HELLO_TIMEOUT,
    ) -> None:
        if not 0 <= port <= 65535:
            msg = f"port must be within 0..65535, got {port}"
            raise ValueError(msg)
        self.host = host
        self.tls = tls
        self._requested_port = port
        self._port: int | None = None
        # validates the values; the port is replaced by the bound one on start
        self._settings = ServerSettings(
            host=host,
            port=port or DEFAULT_PORT,
            tls=tls,
            stale_input_timeout=stale_input_timeout,
            state_rate=state_rate,
            ping_interval=ping_interval,
        )
        self._mode = mode
        self.web_root = Path(web_root) if web_root is not None else rcs_webxr.web_dist_path()
        self.cert_dir = cert_dir
        self.hello_timeout = hello_timeout

        self._lifecycle = threading.Lock()
        self._stopping = False
        self._thread: threading.Thread | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._stop_event: asyncio.Event | None = None
        self._start_error: BaseException | None = None
        self._web_root_resolved: Path | None = None
        self._announced = False

        # session state; guarded by _state_lock, changed only in the server thread while it runs
        self._state_lock = threading.RLock()
        self._connections: dict[int, _Connection] = {}
        self._operator: _Connection | None = None
        self._status = StatusInfo(recording=False, last_command=None, text="")
        self._windows: tuple[VideoWindow, ...] = ()
        self._scene: _Scene | None = None
        self._state_frame: bytes | None = None
        self._last_alignment: protocol.Alignment | None = None
        self._client_ids = itertools.count(1)
        self._device_names: dict[str, int] = {}

        # what callers published, for validation in the calling thread
        self._published_lock = threading.Lock()
        self._published_scene: SceneManifest | None = None
        self._last_scene_id: int | None = None

        self._background: set[asyncio.Task[None]] = set()

        self._handlers_lock = threading.Lock()
        self._handlers: dict[type[protocol.Message], list[Handler]] = {}
        self._connection_listeners: list[ConnectionListener] = []
        self._shutdown_hooks: list[ShutdownHook] = []
        self._video: "VideoHub | None" = None
        self._video_lock = threading.Lock()

    # -----------------------------------------------------------------------------------------------------------
    # lifecycle
    # -----------------------------------------------------------------------------------------------------------

    def start(self) -> "WebXRServer":
        """Binds the port and starts the server thread; returns ``self``. Calling it again does nothing."""
        with self._lifecycle:
            if self._thread is not None:
                return self
            ssl_context = (
                tls.server_ssl_context([self.host], self.cert_dir) if self.tls else None
            )  # in the caller's thread, so that certificate errors raise here
            self._web_root_resolved = self.web_root.resolve()
            if not (self._web_root_resolved / "index.html").is_file():
                logger.warning("no browser bundle in %s; build it with `npm run build` in web/", self.web_root)
            ready = threading.Event()
            self._start_error = None
            thread = threading.Thread(target=self._run, args=(ready, ssl_context), name="rcs_webxr-server", daemon=True)
            self._thread = thread
            thread.start()
            ready.wait()
            if self._start_error is not None:
                thread.join()
                self._thread = None
                error = self._start_error
                self._start_error = None
                raise error
        logger.info("rcs_webxr server listening, open %s in the headset browser", self.url)
        return self

    def stop(self, timeout: float = 10.0) -> None:
        """Closes all connections (code 1001), stops the server thread and waits for it. Idempotent."""
        with self._lifecycle:
            thread, loop, stop_event = self._thread, self._loop, self._stop_event
            if thread is None or self._stopping:
                return
            self._stopping = True
        try:
            if loop is not None and stop_event is not None:
                with contextlib.suppress(RuntimeError):  # the loop has closed on its own
                    loop.call_soon_threadsafe(stop_event.set)
            # not under the lifecycle lock: handlers that run during shutdown may still call the server
            thread.join(timeout)
            if thread.is_alive():  # pragma: no cover - only if a handler hangs
                logger.error("the rcs_webxr server thread did not stop within %s s", timeout)
        finally:
            with self._lifecycle:
                self._thread = None
                self._loop = None
                self._stop_event = None
                self._port = None
                self._stopping = False
                self._announced = False

    def __enter__(self) -> "WebXRServer":
        return self.start()

    def __exit__(self, *_exc: object) -> None:
        self.stop()

    @property
    def running(self) -> bool:
        return self._thread is not None

    @property
    def port(self) -> int:
        """The bound port (the requested one before start)."""
        return self._port if self._port is not None else self._requested_port

    @property
    def settings(self) -> ServerSettings:
        """The settings sent in ``welcome``, with the bound port."""
        if self._port is None or self._port == self._settings.port:
            return self._settings
        return ServerSettings(
            host=self._settings.host,
            port=self._port,
            tls=self._settings.tls,
            stale_input_timeout=self._settings.stale_input_timeout,
            state_rate=self._settings.state_rate,
            ping_interval=self._settings.ping_interval,
        )

    @property
    def mode(self) -> Mode:
        if self._mode is not None:
            return self._mode
        return "simulation" if self._scene is not None else "hardware"

    @property
    def urls(self) -> list[str]:
        """Every URL the page can be opened at; the LAN addresses first."""
        scheme = "https" if self.tls else "http"
        if self.host in _WILDCARD_HOSTS:
            hosts = [*tls.local_ipv4_addresses(), "localhost"]
        else:
            hosts = [f"[{self.host}]" if ":" in self.host else self.host]
        return [f"{scheme}://{host}:{self.port}/" for host in hosts]

    @property
    def url(self) -> str:
        """The URL to open in the headset browser."""
        return self.urls[0]

    def announce(self, file: TextIO | None = None, *, force: bool = False) -> bool:
        """Prints the URL to open in the headset browser (and the other URLs), once per start of the server.

        The device, the scene publisher and the command line all call this; only the first call prints, unless
        ``force``. Returns whether it printed.
        """
        with self._lifecycle:
            if self._announced and not force:
                return False
            self._announced = True
        urls = self.urls
        lines = [f"Open {urls[0]} in the headset browser."]
        lines.extend(f"  also reachable at {url}" for url in urls[1:])
        if self.tls:
            lines.append("  The certificate is self-signed: accept the browser's warning once.")
        print("\n".join(lines), file=file if file is not None else sys.stdout, flush=True)
        return True

    def _run(self, ready: threading.Event, ssl_context: ssl.SSLContext | None) -> None:
        loop = asyncio.new_event_loop()
        self._loop = loop
        try:
            loop.run_until_complete(self._main(ready, ssl_context))
        finally:
            ready.set()
            loop.close()

    async def _main(self, ready: threading.Event, ssl_context: ssl.SSLContext | None) -> None:
        self._stop_event = asyncio.Event()
        try:
            ws_server = await serve(
                self._handle,
                self.host,
                self._requested_port,
                ssl=ssl_context,
                process_request=self._process_request,
                max_size=protocol.MAX_TO_SERVER_FRAME_BYTES,
                compression=None,
                logger=logging.getLogger(f"{__name__}.websockets"),
            )
        except BaseException as e:
            self._start_error = e
            ready.set()
            return
        self._port = _bound_port(ws_server)
        ready.set()
        await self._stop_event.wait()
        ws_server.close(close_connections=True, code=1001, reason="server shuts down")
        await ws_server.wait_closed()
        with self._handlers_lock:
            hooks = list(self._shutdown_hooks)
        for hook in hooks:
            try:
                await hook()
            except Exception:
                logger.exception("shutdown hook %r failed", hook)
        # tasks that libraries left behind (e.g. aiortc's connection attempts) would be destroyed while pending
        leftovers = [task for task in asyncio.all_tasks() if task is not asyncio.current_task()]
        for task in leftovers:
            task.cancel()
        await asyncio.gather(*leftovers, return_exceptions=True)

    # -----------------------------------------------------------------------------------------------------------
    # handlers
    # -----------------------------------------------------------------------------------------------------------

    def on_message(self, msg_type: type[M], handler: Callable[[ClientInfo, M], None]) -> Callable[[], None]:
        """Calls ``handler(client, msg)`` in the server thread for every ``msg_type`` message that is used.

        ``input``, ``session`` and ``alignment`` are only passed on from the operator; WebRTC messages from
        every connection; ``hello``, ``ping`` and ``pong`` are handled by the server. Returns a function that
        removes the handler.
        """
        with self._handlers_lock:
            self._handlers.setdefault(msg_type, []).append(handler)

        def remove() -> None:
            with self._handlers_lock:
                handlers = self._handlers.get(msg_type, [])
                if handler in handlers:
                    handlers.remove(handler)

        return remove

    def on_connection(self, listener: ConnectionListener) -> Callable[[], None]:
        """Calls ``listener(client, connected)`` in the server thread after ``welcome`` and when a connection
        ends (for an operator that was taken over: when it is replaced). Returns a function that removes it."""
        with self._handlers_lock:
            self._connection_listeners.append(listener)

        def remove() -> None:
            with self._handlers_lock:
                if listener in self._connection_listeners:
                    self._connection_listeners.remove(listener)

        return remove

    def on_shutdown(self, hook: ShutdownHook) -> Callable[[], None]:
        """Awaits ``hook()`` in the server thread when the server stops, after every connection has closed and
        before the event loop ends (to close what was opened on the loop). Returns a function that removes it."""
        with self._handlers_lock:
            self._shutdown_hooks.append(hook)

        def remove() -> None:
            with self._handlers_lock:
                if hook in self._shutdown_hooks:
                    self._shutdown_hooks.remove(hook)

        return remove

    def call_in_loop(self, fn: Callable[[], None]) -> bool:
        """Calls ``fn()`` soon in the server thread, where it may create asyncio tasks; returns ``False`` (and does
        not call it) if the server is not running. Exceptions of ``fn`` are logged."""

        def call() -> None:
            try:
                fn()
            except Exception:
                logger.exception("callback %r failed", fn)

        with self._lifecycle:
            loop = self._loop
            if loop is None or self._stopping:
                return False
            try:
                loop.call_soon_threadsafe(call)
            except RuntimeError:  # the loop has closed during stop()
                return False
        return True

    @property
    def video(self) -> "VideoHub":
        """The camera windows of this server (WebRTC video); see :mod:`rcs_webxr.video`. Created on first use."""
        with self._video_lock:
            if self._video is None:
                from rcs_webxr.video import (
                    VideoHub,  # imports aiortc, which only video needs
                )

                self._video = VideoHub(self)
            return self._video

    def _dispatch(self, conn: _Connection, msg: protocol.Message) -> None:
        with self._handlers_lock:
            handlers = list(self._handlers.get(type(msg), ()))
        info = conn.info()
        for handler in handlers:
            try:
                handler(info, msg)
            except Exception:
                logger.exception("message handler %r failed for %s", handler, msg.TYPE)

    def _announce(self, conn: _Connection, connected: bool) -> None:
        if conn.announced != connected:
            conn.announced = connected
        else:
            return
        with self._handlers_lock:
            listeners = list(self._connection_listeners)
        info = conn.info()
        for listener in listeners:
            try:
                listener(info, connected)
            except Exception:
                logger.exception("connection listener %r failed", listener)

    # -----------------------------------------------------------------------------------------------------------
    # devices and roles
    # -----------------------------------------------------------------------------------------------------------

    def register_device(self, device_name: str) -> None:
        """Declares the device name that may hold the operator role (``MetaQuest3(device_name)``).

        Without a registered device every name may become operator. A server serves one device: registering a
        second, different name raises ``ValueError``; registering the same name again is counted.
        """
        with self._state_lock:
            others = [name for name in self._device_names if name != device_name]
            if others:
                msg = f"the rcs_webxr server already serves device {others[0]!r}, cannot add {device_name!r}"
                raise ValueError(msg)
            self._device_names[device_name] = self._device_names.get(device_name, 0) + 1

    def unregister_device(self, device_name: str) -> None:
        """Undoes one :meth:`register_device`."""
        with self._state_lock:
            count = self._device_names.get(device_name, 0)
            if count <= 1:
                self._device_names.pop(device_name, None)
            else:
                self._device_names[device_name] = count - 1

    @property
    def device_name(self) -> str | None:
        with self._state_lock:
            return next(iter(self._device_names), None)

    @property
    def operator(self) -> ClientInfo | None:
        """The connection that holds the operator role, if any."""
        with self._state_lock:
            return self._operator.info() if self._operator is not None else None

    def clients(self) -> list[ClientInfo]:
        """Snapshots of all connections that completed the handshake."""
        with self._state_lock:
            return [conn.info() for conn in self._connections.values()]

    @property
    def last_alignment(self) -> protocol.Alignment | None:
        """The newest ``alignment`` of an operator (for diagnostics; it has no effect on control)."""
        with self._state_lock:
            return self._last_alignment

    def _grant_role(self, hello: protocol.Hello) -> tuple[Role, _Connection | None]:
        """Returns the role for ``hello`` and the operator connection it takes over (section 4.2)."""
        if hello.role != "operator":
            return "viewer", None
        device = self.device_name
        if device is not None and device != hello.device_name:
            return "viewer", None
        current = self._operator
        if current is None:
            return "operator", None
        if current.device_name == hello.device_name:
            return "operator", current
        return "viewer", None

    # -----------------------------------------------------------------------------------------------------------
    # HTTP
    # -----------------------------------------------------------------------------------------------------------

    async def _process_request(self, connection: ServerConnection, request: Request) -> Response | None:
        path = urlsplit(request.path).path
        if path == WS_PATH:
            return None  # WebSocket handshake
        file = self.resolve_static(path)
        if file is None:
            return _response(http.HTTPStatus.NOT_FOUND, b"404 not found\n", "text/plain; charset=utf-8")
        try:
            body = await asyncio.to_thread(file.read_bytes)
        except OSError:
            return _response(http.HTTPStatus.NOT_FOUND, b"404 not found\n", "text/plain; charset=utf-8")
        return _response(http.HTTPStatus.OK, body, content_type(file))

    def resolve_static(self, url_path: str) -> Path | None:
        """The file of the browser bundle at ``url_path``, or ``None`` if there is none (404).

        ``/`` is ``index.html``. Paths with ``..`` segments, backslashes, NUL bytes, or that lead out of the
        bundle directory (also through symbolic links) are refused.
        """
        root = self._web_root_resolved or self.web_root.resolve()
        path = unquote(url_path)
        if "\x00" in path or "\\" in path or not path.startswith("/"):
            return None
        parts = [part for part in path.split("/") if part not in ("", ".")]
        if any(part == ".." for part in parts):
            return None
        if not parts:
            parts = ["index.html"]
        candidate = posixpath.join(*parts)
        try:
            file = (root / candidate).resolve()
        except (OSError, RuntimeError):
            return None
        if not file.is_relative_to(root) or not file.is_file():
            return None
        return file

    # -----------------------------------------------------------------------------------------------------------
    # WebSocket connections
    # -----------------------------------------------------------------------------------------------------------

    async def _handle(self, ws: ServerConnection) -> None:
        _set_nodelay(ws)
        hello = await self._handshake(ws)
        if hello is None:
            return
        conn = self._admit(ws, hello)
        try:
            await self._read_loop(conn)
        finally:
            for task in conn.tasks:
                task.cancel()
            await asyncio.gather(*conn.tasks, return_exceptions=True)
            self._remove(conn)

    async def _handshake(self, ws: ServerConnection) -> protocol.Hello | None:
        """Receives ``hello``; on any problem closes the connection and returns ``None``."""
        try:
            async with asyncio.timeout(self.hello_timeout):
                frame = await ws.recv()
        except TimeoutError:
            await self._close(ws, protocol.CLOSE_PROTOCOL_ERROR, f"timeout: no hello within {self.hello_timeout} s")
            return None
        except ConnectionClosed:
            return None
        try:
            msg = protocol.decode(frame, direction="to_server")
        except protocol.ProtocolVersionError as e:
            reason = protocol.version_mismatch_reason(protocol.PROTOCOL_VERSION, e.remote_version)
            await self._close(ws, protocol.CLOSE_VERSION_MISMATCH, reason)
            return None
        except protocol.ProtocolError as e:
            await self._close(ws, protocol.CLOSE_PROTOCOL_ERROR, str(e))
            return None
        if not isinstance(msg, protocol.Hello):
            await self._close(ws, protocol.CLOSE_PROTOCOL_ERROR, f"out_of_sequence: {msg.TYPE} before hello")
            return None
        return msg

    @staticmethod
    async def _close(ws: ServerConnection, code: int, reason: str) -> None:
        logger.info("closing connection from %s: %d %s", _peer(ws), code, reason)
        await ws.close(code, close_reason(reason))

    def _admit(self, ws: ServerConnection, hello: protocol.Hello) -> _Connection:
        """Grants a role, sends ``welcome`` and the session state, and starts the connection's tasks."""
        with self._state_lock:
            role, replaced = self._grant_role(hello)
            conn = _Connection(
                ws=ws,
                client_id=next(self._client_ids) & protocol.UINT32_MAX,
                role=role,
                device_name=hello.device_name,
                remote_address=_peer(ws),
                xr_available=hello.xr_available,
                held_assets=set(hello.cached_assets),
            )
            self._connections[conn.client_id] = conn
            if replaced is not None:
                replaced.replaced = True
                replaced.ordered.clear()
                replaced.drop_state()
                closing = asyncio.create_task(
                    self._close(replaced.ws, protocol.CLOSE_REPLACED, f"replaced by client {conn.client_id}")
                )
                self._background.add(closing)
                closing.add_done_callback(self._background.discard)
            if role == "operator":
                self._operator = conn
            welcome = protocol.Welcome(
                protocol_version=protocol.PROTOCOL_VERSION,
                role=role,
                mode=self.mode,
                client_id=conn.client_id,
                server_version=rcs_webxr.__version__,
                settings=self.settings,
            )
            conn.push(_encode_text(welcome))
            self._replay(conn)
        conn.tasks.append(asyncio.create_task(self._writer(conn)))
        conn.tasks.append(asyncio.create_task(self._pinger(conn)))
        logger.info(
            "client %d (%s, device %r) connected from %s%s",
            conn.client_id,
            role,
            hello.device_name,
            conn.remote_address,
            f", replacing client {replaced.client_id}" if replaced is not None else "",
        )
        if replaced is not None:
            self._announce(replaced, False)
        self._announce(conn, True)
        return conn

    def _replay(self, conn: _Connection) -> None:
        """Queues the session state for a connection that just got ``welcome`` (section 4.1, step 4)."""
        conn.push(_encode_text(protocol.Status(status=self._status)))
        if self._windows:
            conn.push(_encode_text(protocol.VideoWindows(windows=self._windows)))
        if self._scene is not None:
            self._push_scene(conn, self._scene)
            if self._state_frame is not None:
                conn.push_state(self._state_frame)

    def _remove(self, conn: _Connection) -> None:
        with self._state_lock:
            self._connections.pop(conn.client_id, None)
            if self._operator is conn:
                self._operator = None
        code = conn.ws.close_code
        logger.info("client %d disconnected (%s %s)", conn.client_id, code, conn.ws.close_reason or "")
        self._announce(conn, False)

    async def _read_loop(self, conn: _Connection) -> None:
        try:
            async for frame in conn.ws:
                try:
                    msg = protocol.decode(frame, direction="to_server")
                except protocol.ProtocolError as e:
                    await self._close(conn.ws, protocol.CLOSE_PROTOCOL_ERROR, str(e))
                    return
                if isinstance(msg, protocol.Hello):
                    await self._close(conn.ws, protocol.CLOSE_PROTOCOL_ERROR, "out_of_sequence: a second hello")
                    return
                self._on_message(conn, msg)
        except ConnectionClosed:
            pass

    def _on_message(self, conn: _Connection, msg: protocol.Message) -> None:
        if isinstance(msg, protocol.Ping):
            with self._state_lock:
                conn.push(_encode_text(protocol.Pong(seq=msg.seq, ping_time=msg.time, time=time.time())))
            return
        if isinstance(msg, protocol.Pong):
            conn.rtt = max(0.0, time.time() - msg.ping_time)
            logger.debug("client %d rtt %.1f ms", conn.client_id, 1000 * conn.rtt)
            return
        if conn.replaced:
            return
        is_operator = conn is self._operator
        if isinstance(msg, protocol.Input | protocol.Alignment) and not is_operator:
            return  # viewers' input and alignment are ignored (not an error)
        if isinstance(msg, protocol.Session):
            level = logging.DEBUG if is_operator else logging.INFO
            logger.log(level, "session event %s from client %d (%s)", msg.event, conn.client_id, conn.role)
            if not is_operator:
                return
        if isinstance(msg, protocol.Alignment):
            logger.info(
                "client %d set the robot frame (%s, persistent=%s)",
                conn.client_id,
                msg.alignment.method,
                msg.alignment.persistent,
            )
            with self._state_lock:
                self._last_alignment = msg
        self._dispatch(conn, msg)

    async def _writer(self, conn: _Connection) -> None:
        """Sends the connection's queue in order; ``state`` frames only when nothing else is waiting."""
        try:
            while True:
                await conn.wakeup.wait()
                conn.wakeup.clear()
                while True:
                    if conn.ordered:
                        await conn.ws.send(conn.ordered.popleft())
                    elif conn.pending_state is not None:
                        frame, conn.pending_state = conn.pending_state, None
                        await conn.ws.send(frame)
                        conn.state_sent += 1
                    else:
                        break
        except ConnectionClosed:
            pass

    async def _pinger(self, conn: _Connection) -> None:
        interval = self._settings.ping_interval
        while True:
            await asyncio.sleep(interval)
            with self._state_lock:
                ping = protocol.Ping(seq=conn.ping_seq, time=time.time())
                conn.ping_seq = (conn.ping_seq + 1) & protocol.UINT32_MAX
                conn.push(_encode_text(ping))

    # -----------------------------------------------------------------------------------------------------------
    # sending (thread-safe)
    # -----------------------------------------------------------------------------------------------------------

    def _submit(self, fn: Callable[[], None]) -> None:
        """Runs ``fn`` in the server thread, or right here if the server is not running."""
        with self._lifecycle:
            loop = self._loop
            if loop is not None:
                try:
                    loop.call_soon_threadsafe(self._locked, fn)
                    return
                except RuntimeError:  # the loop has closed during stop()
                    pass
        self._locked(fn)

    def _locked(self, fn: Callable[[], None]) -> None:
        with self._state_lock:
            fn()

    def send(self, client_id: int, msg: protocol.Message) -> None:
        """Sends ``msg`` to one connection (in order; ``state`` is droppable). Unknown ids are ignored."""
        frame = _encode(msg)

        def apply() -> None:
            conn = self._connections.get(client_id)
            if conn is not None and not conn.replaced:
                self._push(conn, frame, isinstance(msg, protocol.State))

        self._submit(apply)

    def broadcast(self, msg: protocol.Message, *, role: Role | None = None) -> None:
        """Sends ``msg`` to every connection, or to those with ``role``.

        This does not change the session state that late joiners get; use the ``publish_*`` methods for that.
        """
        frame = _encode(msg)

        def apply() -> None:
            for conn in self._connections.values():
                if not conn.replaced and (role is None or conn.role == role):
                    self._push(conn, frame, isinstance(msg, protocol.State))

        self._submit(apply)

    @staticmethod
    def _push(conn: _Connection, frame: str | bytes, droppable: bool) -> None:
        if droppable:
            assert isinstance(frame, bytes)
            conn.push_state(frame)
        else:
            conn.push(frame)

    def send_haptic(self, msg: protocol.Haptic) -> None:
        """Sends a vibration to the operator only (not replayed)."""
        frame = _encode_text(msg)

        def apply() -> None:
            if self._operator is not None and not self._operator.replaced:
                self._operator.push(frame)

        self._submit(apply)

    @property
    def status(self) -> StatusInfo:
        with self._state_lock:
            return self._status

    def publish_status(self, status: StatusInfo) -> None:
        """Sends ``status`` to every browser and keeps it for browsers that connect later."""
        frame = _encode_text(protocol.Status(status=status))

        def apply() -> None:
            self._status = status
            for conn in self._connections.values():
                conn.push(frame)

        self._submit(apply)

    def publish_video_windows(self, windows: Iterable[VideoWindow], *, send: bool = True) -> None:
        """Sends the complete list of camera windows and keeps it for browsers that connect later.

        With ``send=False`` only browsers that connect later get it (in the session state after ``welcome``);
        :attr:`video` uses this and sends each connected browser its own list after a new offer.
        """
        msg = protocol.VideoWindows(windows=tuple(windows))
        frame = _encode_text(msg)

        def apply() -> None:
            self._windows = msg.windows
            if not send:
                return
            for conn in self._connections.values():
                conn.push(frame)

        self._submit(apply)

    # -- scene -----------------------------------------------------------------------------------------------

    def next_scene_id(self) -> int:
        """A scene id that differs from the one of the current scene, for a new :class:`SceneManifest`."""
        with self._published_lock:
            return 1 if self._last_scene_id is None else (self._last_scene_id + 1) & protocol.UINT32_MAX

    def publish_scene(self, manifest: SceneManifest, assets: Mapping[str, MeshAsset | TextureAsset]) -> None:
        """Makes ``manifest`` the current scene and transfers it to every browser (protocol section 6).

        ``assets`` must hold every id of ``manifest.assets`` (more are allowed). Each browser gets
        ``scene_begin``, the assets it does not hold yet (announced in ``hello.cached_assets`` or sent on this
        connection), in the order of ``manifest.assets``, and ``scene_end``; browsers that connect later get the
        same after ``welcome``. Asset frames are encoded once and shared. ``manifest.scene_id`` must differ from
        the current scene's id (:meth:`next_scene_id`). Queued ``state`` frames of the old scene are dropped.
        """
        missing = [asset_id for asset_id in manifest.assets if asset_id not in assets]
        if missing:
            msg = f"publish_scene: no asset for id(s) {', '.join(missing[:3])}"
            raise ValueError(msg)
        for asset_id in manifest.assets:
            if assets[asset_id].id != asset_id:
                msg = f"publish_scene: the asset given for id {asset_id} has id {assets[asset_id].id}"
                raise ValueError(msg)
        with self._published_lock:
            if self._last_scene_id == manifest.scene_id:
                msg = f"publish_scene: scene id {manifest.scene_id} is the id of the current scene"
                raise ValueError(msg)
            scene = _Scene(
                manifest=manifest,
                begin=_encode_text(protocol.SceneBegin(manifest=manifest)),
                end=_encode_text(protocol.SceneEnd(scene_id=manifest.scene_id)),
                assets=tuple(
                    (asset_id, _as_bytes(protocol.encode(protocol.Asset(asset=assets[asset_id]))))
                    for asset_id in manifest.assets
                ),
            )
            self._published_scene = manifest
            self._last_scene_id = manifest.scene_id

            def apply() -> None:
                self._scene = scene
                self._state_frame = None
                for conn in self._connections.values():
                    if not conn.replaced:
                        self._push_scene(conn, scene)

            self._submit(apply)

    def _push_scene(self, conn: _Connection, scene: _Scene) -> None:
        conn.drop_state()
        conn.push(scene.begin)
        for asset_id, frame in scene.assets:
            if asset_id not in conn.held_assets:
                conn.push(frame)
                conn.held_assets.add(asset_id)
        conn.push(scene.end)

    def clear_scene(self) -> None:
        """Removes the current scene from every browser (``scene_clear``); a no-op without a scene."""
        with self._published_lock:
            manifest = self._published_scene
            if manifest is None:
                return
            self._published_scene = None
            frame = _encode_text(protocol.SceneClear(scene_id=manifest.scene_id))

            def apply() -> None:
                self._scene = None
                self._state_frame = None
                for conn in self._connections.values():
                    if not conn.replaced:
                        conn.drop_state()
                        conn.push(frame)

            self._submit(apply)

    @property
    def scene(self) -> SceneManifest | None:
        """The current scene, as published."""
        with self._published_lock:
            return self._published_scene

    def publish_state(self, frame: StateFrame) -> None:
        """Sends the body poses of the current scene to every browser; droppable (protocol section 7).

        Raises ``ValueError`` if there is no scene, ``frame.scene_id`` is not the current scene's id or the row
        count differs from the scene's body count.
        """
        with self._published_lock:
            manifest = self._published_scene
        if manifest is None:
            msg = "publish_state: no scene is published"
            raise ValueError(msg)
        if frame.scene_id != manifest.scene_id:
            msg = f"publish_state: frame of scene {frame.scene_id}, the current scene is {manifest.scene_id}"
            raise ValueError(msg)
        if len(frame.poses) != len(manifest.bodies):
            msg = f"publish_state: {len(frame.poses)} rows, the scene has {len(manifest.bodies)} bodies"
            raise ValueError(msg)
        data = _as_bytes(protocol.encode(protocol.State(frame=frame)))

        def apply() -> None:
            if self._scene is None or self._scene.manifest.scene_id != frame.scene_id:
                return  # the scene was replaced or cleared in the meantime
            self._state_frame = data
            for conn in self._connections.values():
                if not conn.replaced:
                    conn.push_state(data)

        self._submit(apply)


def _as_bytes(frame: str | bytes) -> bytes:
    assert isinstance(frame, bytes)
    return frame


def _response(status: http.HTTPStatus, body: bytes, ctype: str) -> Response:
    headers = Headers()
    headers["Content-Type"] = ctype
    headers["Content-Length"] = str(len(body))
    headers["Cache-Control"] = "no-cache"
    headers["X-Content-Type-Options"] = "nosniff"
    headers["Connection"] = "close"
    return Response(status.value, status.phrase, headers, body)


def _peer(ws: ServerConnection) -> str:
    try:
        address = ws.remote_address
    except (AttributeError, OSError):  # pragma: no cover - transport already gone
        return "?"
    if isinstance(address, tuple) and len(address) >= 2:
        return f"{address[0]}:{address[1]}"
    return str(address)  # pragma: no cover - unix sockets are not used


def _set_nodelay(ws: ServerConnection) -> None:
    sock = ws.transport.get_extra_info("socket")
    if sock is None:  # pragma: no cover - always a TCP socket here
        return
    with contextlib.suppress(OSError):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


def _bound_port(ws_server: Server) -> int:
    sockets = list(ws_server.sockets)
    return int(sockets[0].getsockname()[1])


# ---------------------------------------------------------------------------------------------------------------
# one server per process
# ---------------------------------------------------------------------------------------------------------------

_shared_lock = threading.Lock()
_shared: WebXRServer | None = None


def get_server(
    host: str | None = None,
    port: int | None = None,
    *,
    tls: bool | None = None,
    **kwargs: Any,
) -> WebXRServer:
    """The process-wide server: the first call creates and starts it, later calls return the same one.

    ``host``, ``port`` and ``tls`` (and the other keyword arguments of :class:`WebXRServer`) only take effect on
    the first call; ``None`` means the default. A later call that asks for another host, port or TLS setting
    gets the running server and a warning.
    """
    global _shared  # noqa: PLW0603
    with _shared_lock:
        if _shared is not None:
            wanted = {"host": host, "port": port, "tls": tls}
            have = {"host": _shared.host, "port": _shared._requested_port, "tls": _shared.tls}
            conflicts = [f"{k}={v!r}" for k, v in wanted.items() if v is not None and v != have[k]]
            if conflicts or kwargs:
                logger.warning(
                    "the rcs_webxr server already runs at %s; ignoring %s",
                    _shared.url,
                    ", ".join(conflicts + [f"{k}={v!r}" for k, v in kwargs.items()]),
                )
            return _shared
        server = WebXRServer(
            host if host is not None else "0.0.0.0",
            port if port is not None else DEFAULT_PORT,
            tls=tls if tls is not None else True,
            **kwargs,
        )
        server.start()
        _shared = server
        return server


def shared_server() -> WebXRServer | None:
    """The process-wide server if :func:`get_server` created one, without creating it."""
    return _shared


def reset_server() -> None:
    """Stops the process-wide server and forgets it, so that the next :func:`get_server` creates a new one."""
    global _shared
    with _shared_lock:
        server, _shared = _shared, None
    if server is not None:
        server.stop()


atexit.register(reset_server)
