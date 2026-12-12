"""``python -m rcs_webxr monitor`` with a FakeHeadset."""

import dataclasses
import io
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
from rcs_webxr import __main__ as cli
from rcs_webxr.testing import FakeHeadset, neutral_controller_data


class Output(io.StringIO):
    """A StringIO that can be read while another thread writes to it."""

    def __init__(self) -> None:
        super().__init__()
        self.lock = threading.Lock()

    def write(self, s: str) -> int:
        with self.lock:
            return super().write(s)

    def text(self) -> str:
        with self.lock:
            return self.getvalue()

    def wait_for(self, pattern: str, timeout: float = 5.0) -> re.Match[str]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            match = re.search(pattern, self.text())
            if match:
                return match
            time.sleep(0.01)
        pytest.fail(f"{pattern!r} not printed; output:\n{self.text()}")


def start_monitor(*extra: str) -> tuple[Output, threading.Event, threading.Thread]:
    args = cli.build_parser().parse_args(["monitor", "--host", "127.0.0.1", "--port", "0", "--rate", "50", *extra])
    out = Output()
    stop = threading.Event()
    result: list[int] = []
    thread = threading.Thread(target=lambda: result.append(cli.run_monitor(args, out, stop)), name="rcs_webxr-cli")
    thread.start()
    return out, stop, thread


@pytest.mark.parametrize("tls", [False, True])
def test_monitor_prints_url_and_controller_data(tls: bool, cert_dir: Path):
    extra = ["--cert-dir", str(cert_dir)] if tls else ["--no-tls"]
    out, stop, thread = start_monitor("--device", "Quest", *extra)
    try:
        match = out.wait_for(r"Open (https?)://127\.0\.0\.1:(\d+)/ in the headset browser\.")
        assert match.group(1) == ("https" if tls else "http")
        port = int(match.group(2))
        out.wait_for(r"waiting for the headset \(device name 'Quest'\)")
        scheme = "wss" if tls else "ws"
        with FakeHeadset(f"{scheme}://127.0.0.1:{port}/ws", device_name="Quest") as headset:
            out.wait_for("connected, no input")
            headset.send_input()
            out.wait_for("holding: no XR session")
            headset.enter_xr()
            headset.set_hand("right", pos=(0.5, -0.25, 1.125), index_trigger=1.0, tracked=True)
            headset.set_buttons(A=True, Y=True)
            out.wait_for("streaming")
            line = out.wait_for(r"#\d+ +L pos .* index 1\.00 .*buttons A Y").group(0)
            assert "R pos +0.500 -0.250 +1.125 rot +0.000 +0.000 +0.000 +1.000 index 1.00 grip 0.00" in line
        out.wait_for("waiting for the headset", timeout=5)
    finally:
        stop.set()
        thread.join(10)
    assert not thread.is_alive()
    if tls:
        assert "self-signed" in out.text()
        assert (cert_dir / "cert.pem").is_file()


def test_monitor_stops_after_duration():
    args = cli.build_parser().parse_args(
        ["monitor", "--host", "127.0.0.1", "--port", "0", "--no-tls", "--duration", "0.05"]
    )
    out = Output()
    assert cli.run_monitor(args, out) == 0
    assert "Open http://127.0.0.1:" in out.text()


def test_monitor_lists_other_urls_for_wildcard_host(monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(cli.WebXRServer, "urls", property(lambda s: [f"http://10.0.0.5:{s.port}/", "http://x/"]))
    args = cli.build_parser().parse_args(["monitor", "--port", "0", "--no-tls", "--host", "127.0.0.1"])
    args.duration = 0.01
    out = Output()
    cli.run_monitor(args, out)
    assert "Open http://10.0.0.5:" in out.text()
    assert "  also reachable at http://x/" in out.text()


def test_monitor_rejects_bad_rate():
    args = cli.build_parser().parse_args(["monitor", "--rate", "0"])
    out = Output()
    assert cli.run_monitor(args, out) == 2
    assert "--rate" in out.text()


def test_monitor_ends_on_ctrl_c(monkeypatch: pytest.MonkeyPatch):
    def interrupt(*_args: object) -> None:
        raise KeyboardInterrupt

    monkeypatch.setattr(cli, "_monitor_loop", interrupt)
    assert cli.main(["monitor", "--host", "127.0.0.1", "--port", "0", "--no-tls"]) == 0


def test_main_needs_a_command(capsys: pytest.CaptureFixture[str]):
    with pytest.raises(SystemExit) as info:
        cli.main([])
    assert info.value.code == 2
    assert "command" in capsys.readouterr().err


def test_format_controller_data():
    data = neutral_controller_data(seq=42)
    line = cli.format_controller_data(data)
    assert line.startswith("#42 ")
    assert "L pos +0.300 +0.200 +1.000" in line
    assert line.endswith("buttons -")
    untracked = cli.format_controller_data(
        dataclasses.replace(data, left=dataclasses.replace(data.left, tracked=False))
    )
    assert "untracked" in untracked


def test_module_entry_point():
    result = subprocess.run(
        [sys.executable, "-m", "rcs_webxr", "monitor", "--help"], capture_output=True, text=True, check=False
    )
    assert result.returncode == 0
    assert "--no-tls" in result.stdout
    assert "--device" in result.stdout
