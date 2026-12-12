import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import pytest
from rcs_webxr.server import WebXRServer, reset_server

INDEX_HTML = "<!doctype html><title>RCS WebXR</title>"


def _server_threads() -> set[threading.Thread]:
    return {t for t in threading.enumerate() if t.name.startswith(("rcs_webxr", "FakeHeadset"))}


@pytest.fixture(autouse=True, scope="session")
def _mesh_cache_in_tmp(tmp_path_factory: pytest.TempPathFactory) -> Iterator[None]:
    """Keeps the simplified-mesh cache of every test out of the user's home directory."""
    patch = pytest.MonkeyPatch()
    patch.setenv("RCS_WEBXR_MESH_CACHE", str(tmp_path_factory.mktemp("mesh_cache")))
    yield
    patch.undo()


@pytest.fixture(autouse=True)
def _no_leaked_threads() -> Iterator[None]:
    """Fails a test that leaves a server or FakeHeadset thread running."""
    before = _server_threads()
    yield
    reset_server()
    deadline = time.monotonic() + 5.0
    while _server_threads() - before and time.monotonic() < deadline:
        time.sleep(0.01)
    leaked = _server_threads() - before
    assert not leaked, f"threads left running: {leaked}"


@pytest.fixture()
def web_root(tmp_path: Path) -> Path:
    """A small browser bundle, plus a secret file next to it that must never be served."""
    root = tmp_path / "web_dist"
    (root / "assets").mkdir(parents=True)
    (root / "index.html").write_text(INDEX_HTML)
    (root / "assets" / "app-1234.js").write_text("console.log('app');")
    (root / "assets" / "style.css").write_text("body {}")
    (root / "assets" / "blob.unknownext").write_bytes(b"\x00\x01")
    (tmp_path / "secret.txt").write_text("secret")
    return root


@pytest.fixture()
def cert_dir(tmp_path: Path) -> Path:
    return tmp_path / "certs"


@pytest.fixture()
def make_server(web_root: Path, cert_dir: Path) -> Iterator[Callable[..., WebXRServer]]:
    """Creates started servers on 127.0.0.1 and an ephemeral port; stops them after the test."""
    servers: list[WebXRServer] = []

    def make(**kwargs: Any) -> WebXRServer:
        kwargs.setdefault("tls", False)
        kwargs.setdefault("web_root", web_root)
        kwargs.setdefault("cert_dir", cert_dir)
        server = WebXRServer("127.0.0.1", 0, **kwargs)
        servers.append(server)
        return server.start()

    yield make
    for server in servers:
        server.stop()
