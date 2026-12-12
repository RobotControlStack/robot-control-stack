"""Helpers for the server tests: a raw WebSocket client and polling."""

import ssl
import time
from collections.abc import Callable
from typing import Any

import pytest
from rcs_webxr import protocol
from rcs_webxr.server import WebXRServer
from websockets.sync.client import ClientConnection, connect


def insecure_client_context() -> ssl.SSLContext:
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    return context


def ws_url(server: WebXRServer) -> str:
    return f"{'wss' if server.tls else 'ws'}://127.0.0.1:{server.port}/ws"


def connect_raw(server: WebXRServer) -> ClientConnection:
    # entering the context returns the connection with websockets 13 to 17; use it with `with` to close it
    return connect(
        ws_url(server),
        ssl=insecure_client_context() if server.tls else None,
        open_timeout=5,
        max_size=None,
        compression=None,
    ).__enter__()


def hello(**changes: Any) -> str:
    fields: dict[str, Any] = {
        "protocol_version": protocol.PROTOCOL_VERSION,
        "device_name": "RCSNode",
        "role": "operator",
        "xr_available": True,
        "cached_assets": (),
    }
    fields.update(changes)
    frame = protocol.encode(protocol.Hello(**fields))
    assert isinstance(frame, str)
    return frame


def recv(ws: ClientConnection, timeout: float = 5.0, *, skip_pings: bool = True) -> protocol.Message:
    """Receives the next message (answering and skipping the server's pings by default)."""
    deadline = time.monotonic() + timeout
    while True:
        msg = protocol.decode(ws.recv(max(0.0, deadline - time.monotonic())), direction="to_browser")
        if skip_pings and isinstance(msg, protocol.Ping):
            continue
        return msg


def join(server: WebXRServer, **changes: Any) -> tuple[ClientConnection, protocol.Welcome]:
    """Connects, sends hello and returns the connection and the welcome."""
    ws = connect_raw(server)
    ws.send(hello(**changes))
    welcome = recv(ws)
    assert isinstance(welcome, protocol.Welcome)
    return ws, welcome


def wait_until(predicate: Callable[[], Any], timeout: float = 5.0) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(0.005)
    pytest.fail("condition not met in time")
