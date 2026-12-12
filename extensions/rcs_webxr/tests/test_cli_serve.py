"""``python -m rcs_webxr serve`` with a FakeHeadset."""

import argparse
import subprocess
import sys
import threading
from pathlib import Path

import numpy as np
import pytest
from rcs_webxr import __main__ as cli
from rcs_webxr import protocol
from rcs_webxr.testing import FakeHeadset
from test_cli import Output

XML = """
<mujoco model="drop">
  <option timestep="0.002"/>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 0.1" group="0"/>
    <body name="ball" pos="0 0 1">
      <freejoint/>
      <geom name="ball" type="sphere" size="0.05" group="1"/>
      <geom name="ball_collision" type="sphere" size="0.06" group="3"/>
    </body>
  </worldbody>
  <keyframe>
    <key name="high" qpos="0 0 2 1 0 0 0"/>
  </keyframe>
</mujoco>
"""


@pytest.fixture()
def scene_file(tmp_path: Path) -> Path:
    path = tmp_path / "drop.xml"
    path.write_text(XML)
    return path


def start_serve(*argv: str) -> tuple[Output, threading.Event, threading.Thread, list[int]]:
    args = cli.build_parser().parse_args(["serve", "--host", "127.0.0.1", "--port", "0", "--no-tls", *argv])
    out = Output()
    stop = threading.Event()
    result: list[int] = []
    thread = threading.Thread(target=lambda: result.append(cli.run_serve(args, out, stop)), name="rcs_webxr-cli")
    thread.start()
    return out, stop, thread, result


def ball_z(frame: protocol.State) -> float:
    return float(frame.frame.poses[1, 2])


@pytest.mark.parametrize("animate", [False, True])
def test_serve_publishes_the_model(scene_file: Path, animate: bool):
    extra = ["--animate"] if animate else []
    out, stop, thread, result = start_serve("--scene", str(scene_file), "--groups", "1,2", "--fps", "100", *extra)
    try:
        port = int(out.wait_for(r"Open http://127\.0\.0\.1:(\d+)/ in the headset browser\.").group(1))
        assert "Serving drop.xml: 2 bodies, 1 geoms" in out.text()
        assert ("animated in real time" in out.text()) == animate
        with FakeHeadset(f"ws://127.0.0.1:{port}/ws") as headset:
            manifest = headset.wait_for_scene()
            assert [g.name for g in manifest.geoms] == ["ball"]
            first = headset.wait_for(protocol.State)
            if animate:  # the ball falls under gravity
                headset.wait_for(protocol.State, lambda m: ball_z(m) < ball_z(first) - 0.05)
            else:
                mark = headset.mark()
                headset.wait_for(protocol.State, lambda m: m.frame.seq > first.frame.seq + 5, since=mark)
                zs = [ball_z(m) for m in headset.received(protocol.State)]
                np.testing.assert_allclose(zs, 1.0)
    finally:
        stop.set()
        thread.join(10)
    assert not thread.is_alive()
    assert result == [0]


def test_serve_keyframe_and_duration(scene_file: Path):
    args = cli.build_parser().parse_args(
        ["serve", "--scene", str(scene_file), "--host", "127.0.0.1", "--port", "0", "--no-tls", "--keyframe", "0"]
    )
    args.duration, args.animate = 0.2, True
    out = Output()
    assert cli.run_serve(args, out) == 0
    assert "Open http://127.0.0.1:" in out.text()


def test_serve_without_tls_flag_uses_https(scene_file: Path, tmp_path: Path):
    certs = str(tmp_path / "certs")
    argv = ["serve", "--scene", str(scene_file), "--host", "127.0.0.1", "--port", "0", "--cert-dir", certs]
    args = cli.build_parser().parse_args(argv)
    args.duration = 0.05
    out = Output()
    assert cli.run_serve(args, out) == 0
    assert "Open https://127.0.0.1:" in out.text()
    assert "self-signed" in out.text()


@pytest.mark.parametrize(
    ("argv", "message"),
    [
        (["--scene", "missing.xml"], "cannot load missing.xml"),
        (["--fps", "0"], "--fps must be positive"),
        (["--keyframe", "3"], "--keyframe 3: the model has 1 keyframes"),
    ],
)
def test_serve_rejects_bad_arguments(scene_file: Path, argv: list[str], message: str):
    full = ["serve", "--scene", str(scene_file), "--host", "127.0.0.1", "--port", "0", "--no-tls", *argv]
    args = cli.build_parser().parse_args(full)
    out = Output()
    assert cli.run_serve(args, out) == 2
    assert message in out.text()


def test_serve_warns_about_export_problems(tmp_path: Path):
    path = tmp_path / "hfield.xml"
    path.write_text(
        """<mujoco><asset><hfield name="h" nrow="2" ncol="2" size="1 1 0.1 0.1"/></asset>
        <worldbody><geom type="hfield" hfield="h"/></worldbody></mujoco>"""
    )
    args = cli.build_parser().parse_args(
        ["serve", "--scene", str(path), "--host", "127.0.0.1", "--port", "0", "--no-tls", "--duration", "0.01"]
    )
    out = Output()
    assert cli.run_serve(args, out) == 0
    assert "  warning:" in out.text()


def test_serve_ends_on_ctrl_c(scene_file: Path, monkeypatch: pytest.MonkeyPatch):
    def interrupt(*_args: object) -> None:
        raise KeyboardInterrupt

    monkeypatch.setattr(cli, "_serve_loop", interrupt)
    assert cli.main(["serve", "--scene", str(scene_file), "--host", "127.0.0.1", "--port", "0", "--no-tls"]) == 0


def test_animation_slows_down_instead_of_falling_behind(scene_file: Path, monkeypatch: pytest.MonkeyPatch):
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(scene_file))
    data = mujoco.MjData(model)
    clock = [0.0]
    monkeypatch.setattr(cli.time, "monotonic", lambda: clock[0])
    stop = threading.Event()
    waits: list[float] = []

    def fake_wait(timeout: float) -> bool:
        waits.append(timeout)
        clock[0] += 1.0  # every iteration takes a second of wall time
        if len(waits) >= 3:
            stop.set()
        return stop.is_set()

    monkeypatch.setattr(stop, "wait", fake_wait)
    cli._serve_loop(model, data, True, stop, None)
    # 3 iterations of 1 s each, but at most 0.1 s of simulated time is caught up per iteration
    assert data.time == pytest.approx(0.2, abs=0.01)


@pytest.mark.parametrize(("text", "groups"), [("0,1,2", [0, 1, 2]), ("3", [3]), (" 1, 2 ,", [1, 2])])
def test_parse_groups(text: str, groups: list[int]):
    assert cli.parse_groups(text) == groups


@pytest.mark.parametrize("text", ["", "a", "1,6", "-1"])
def test_parse_groups_rejects(text: str):
    with pytest.raises(argparse.ArgumentTypeError):
        cli.parse_groups(text)


def test_serve_help():
    result = subprocess.run(
        [sys.executable, "-m", "rcs_webxr", "serve", "--help"], capture_output=True, text=True, check=False
    )
    assert result.returncode == 0
    assert "--animate" in result.stdout
    assert "--scene" in result.stdout
