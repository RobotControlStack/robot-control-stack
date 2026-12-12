"""The backend of the browser end-to-end tests (``e2e_backend/backend.py``): its control channel and lifetime.

The Playwright tests depend on it starting quickly, answering every request exactly once, never writing
anything but control lines to stdout, and ending (with its server) when stdin closes, on SIGTERM and on the
``shutdown`` command, so that no Python process outlives a test run.
"""

import json
import os
import signal
import subprocess
import sys
import urllib.request
from collections.abc import Iterator
from pathlib import Path
from typing import IO, Any

import pytest

BACKEND = Path(__file__).resolve().parent / "e2e_backend" / "backend.py"
TIMEOUT = 60.0


class Backend:
    def __init__(self, web_root: Path, scratch: Path, *args: str) -> None:
        env = {**os.environ, "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl"), "PYTHONUNBUFFERED": "1"}
        self.proc = subprocess.Popen(
            [sys.executable, str(BACKEND), "--web-root", str(web_root), "--scratch", str(scratch), *args],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
        )
        self.ready = self._line()
        self._id = 0

    @property
    def stdin(self) -> IO[str]:
        assert self.proc.stdin is not None
        return self.proc.stdin

    def _line(self) -> dict[str, Any]:
        assert self.proc.stdout is not None
        line = self.proc.stdout.readline()
        assert line, f"backend ended: {self.stderr()}"
        result: dict[str, Any] = json.loads(line)
        return result

    def stderr(self) -> str:
        if self.proc.poll() is None:
            return "(running)"
        assert self.proc.stderr is not None
        return self.proc.stderr.read()

    def request(self, cmd: str, **args: Any) -> dict[str, Any]:
        self._id += 1
        self.stdin.write(json.dumps({"id": self._id, "cmd": cmd, "args": args}) + "\n")
        self.stdin.flush()
        reply = self._line()
        assert reply["id"] == self._id
        return reply

    def wait(self) -> int:
        return self.proc.wait(TIMEOUT)


@pytest.fixture()
def backends() -> Iterator[list[Backend]]:
    started: list[Backend] = []
    yield started
    for backend in started:
        if backend.proc.poll() is None:
            backend.proc.kill()
            backend.proc.wait(TIMEOUT)


def start(backends: list[Backend], web_root: Path, scratch: Path, *args: str) -> Backend:
    backend = Backend(web_root, scratch, *args)
    backends.append(backend)
    return backend


def test_ready_line_requests_and_end_of_stdin(backends: list[Backend], web_root: Path, tmp_path: Path):
    backend = start(backends, web_root, tmp_path / "scratch", "--device", "RCSNode")
    ready = backend.ready
    assert ready["event"] == "ready"
    assert ready["url"] == f"http://127.0.0.1:{ready['port']}/"
    with urllib.request.urlopen(ready["url"], timeout=10) as response:  # localhost
        assert response.read().decode() == "<!doctype html><title>RCS WebXR</title>"
    info = backend.request("info")
    assert info["ok"] and info["result"]["device_name"] == "RCSNode" and info["result"]["operator"] is None
    reading = backend.request("controller")["result"]
    assert reading == {"data": None, "hold": "no XR session", "connected": False, "input_count": 0}
    failed = backend.request("no_such_command")
    assert not failed["ok"] and "unknown command" in failed["error"]
    failed = backend.request("drop_operator")
    assert not failed["ok"] and "no operator connected" in failed["error"]
    backend.stdin.close()  # the test ended (or its process died)
    assert backend.wait() == 0
    assert "backend stopped" in backend.stderr()


def test_shutdown_command_and_sigterm_end_it(backends: list[Backend], web_root: Path, tmp_path: Path):
    first = start(backends, web_root, tmp_path / "a")
    assert first.request("shutdown") == {"id": 1, "ok": True, "result": None}
    assert first.wait() == 0
    second = start(backends, web_root, tmp_path / "b")
    second.proc.send_signal(signal.SIGTERM)
    assert second.wait() == 0


def test_tls_certificate_goes_to_the_scratch_directory(backends: list[Backend], web_root: Path, tmp_path: Path):
    scratch = tmp_path / "scratch"
    backend = start(backends, web_root, scratch, "--tls")
    assert backend.ready["url"].startswith("https://127.0.0.1:")
    assert any((scratch / "certs").iterdir())
    backend.stdin.close()
    assert backend.wait() == 0
