"""Command line of rcs_webxr: ``python -m rcs_webxr <command>``.

Commands:

``monitor``
    Starts the server, prints the URL to open in the headset and then the operator's controller data a few
    times per second, with the hold rules applied (what ``QuestOperator`` would see). Use it to check the
    connection, the axes and the buttons without a robot.

``serve --scene <model.xml>``
    Serves any MuJoCo model (MJCF) for a quick look in AR: exports it like ``MujocoPublisher`` does, prints the
    URL and keeps the scene published. By default the model stands still at its initial pose (keyframe
    ``--keyframe`` if given, else ``qpos0``), which is what a look at the geometry, materials and scale needs
    and works for any model. With ``--animate`` the simulation is stepped in real time without control
    input, so free bodies fall and passive joints swing.
"""

import argparse
import contextlib
import sys
import threading
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import TextIO

import mujoco
from rcs.operator.controller_data import ControllerData, HandState
from rcs_webxr.scene import DEFAULT_VISIBLE_GEOM_GROUPS
from rcs_webxr.server import DEFAULT_PORT, WebXRServer
from rcs_webxr.sim.mj_publisher import MujocoPublisher
from rcs_webxr.xr_device.meta_quest3 import MetaQuest3

__all__ = ["build_parser", "format_controller_data", "main", "parse_groups", "run_monitor", "run_serve"]


def _vec(values: Sequence[float]) -> str:
    return " ".join(f"{v:+.3f}" for v in values)


def _hand(name: str, hand: HandState) -> str:
    tracked = "" if hand.tracked else " untracked"
    return (
        f"{name} pos {_vec(hand.pos)} rot {_vec(hand.rot)} "
        f"index {hand.index_trigger:.2f} grip {hand.hand_trigger:.2f}{tracked}"
    )


def format_controller_data(data: ControllerData) -> str:
    """One line per sample: both hands (position m, rotation xyzw, triggers) and the pressed buttons."""
    pressed = " ".join(name for name in ("A", "B", "X", "Y") if data.buttons.pressed(name)) or "-"
    return f"#{data.seq:<6d} {_hand('L', data.left)} | {_hand('R', data.right)} | buttons {pressed}"


def _add_server_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--host", default="0.0.0.0", help="interface to serve on (default: all, 0.0.0.0)")
    parser.add_argument(
        "--port", type=int, default=DEFAULT_PORT, help=f"port for the page and the WebSocket (default {DEFAULT_PORT})"
    )
    parser.add_argument(
        "--no-tls", action="store_true", help="serve plain HTTP, e.g. through `adb reverse` (default: HTTPS)"
    )
    parser.add_argument(
        "--cert-dir", type=Path, default=None, help="where the self-signed certificate is kept (default ~/.rcs/webxr)"
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m rcs_webxr", description="RCS WebXR teleoperation app.")
    commands = parser.add_subparsers(dest="command", required=True, metavar="command")
    monitor = commands.add_parser(
        "monitor",
        help="serve the app and print the controller data of the headset",
        description="Serves the app and prints the controller data of the operator's headset.",
    )
    _add_server_arguments(monitor)
    monitor.add_argument("--device", default="RCSNode", help="device name of the headset page (default RCSNode)")
    monitor.add_argument("--rate", type=float, default=5.0, help="lines per second (default 5)")
    monitor.add_argument("--duration", type=float, default=None, help="stop after this many seconds")
    monitor.set_defaults(func=run_monitor)

    serve = commands.add_parser(
        "serve",
        help="serve a MuJoCo model for a look in AR",
        description="Serves the app with a MuJoCo model as the scene. The model stands still unless --animate.",
    )
    _add_server_arguments(serve)
    serve.add_argument("--scene", type=Path, required=True, help="the MJCF file (.xml) to show")
    default_groups = ",".join(str(g) for g in DEFAULT_VISIBLE_GEOM_GROUPS)
    serve.add_argument(
        "--groups",
        type=parse_groups,
        default=None,
        help=f"comma-separated geom groups to show (default {default_groups}, as SimPublisher)",
    )
    serve.add_argument("--fps", type=float, default=60.0, help="state frames per second (default 60)")
    serve.add_argument(
        "--animate", action="store_true", help="step the simulation in real time (default: hold the initial pose)"
    )
    serve.add_argument("--keyframe", type=int, default=None, help="start from this keyframe of the model")
    serve.add_argument("--duration", type=float, default=None, help="stop after this many seconds")
    serve.set_defaults(func=run_serve)
    return parser


def parse_groups(text: str) -> list[int]:
    """``"0,1,2"`` -> ``[0, 1, 2]``; geom groups are 0..5 in MuJoCo."""
    try:
        groups = [int(part) for part in text.split(",") if part.strip()]
    except ValueError:
        msg = f"expected comma-separated integers, got {text!r}"
        raise argparse.ArgumentTypeError(msg) from None
    if not groups or any(not 0 <= g <= 5 for g in groups):
        msg = f"expected geom groups between 0 and 5, got {text!r}"
        raise argparse.ArgumentTypeError(msg)
    return groups


def run_monitor(args: argparse.Namespace, out: TextIO | None = None, stop: threading.Event | None = None) -> int:
    """Runs ``monitor`` until Ctrl-C, ``args.duration`` or ``stop`` is set."""
    stream = out if out is not None else sys.stdout
    stop_event = stop if stop is not None else threading.Event()

    def say(text: str) -> None:
        print(text, file=stream, flush=True)

    if args.rate <= 0:
        say("--rate must be positive")
        return 2
    server = WebXRServer(args.host, args.port, tls=not args.no_tls, cert_dir=args.cert_dir)
    with server:
        device = MetaQuest3(args.device, server=server)
        server.announce(stream, force=True)
        deadline = time.monotonic() + args.duration if args.duration is not None else None
        try:
            _monitor_loop(device, say, stop_event, 1.0 / args.rate, deadline)
        except KeyboardInterrupt:
            pass
        finally:
            device.disconnect()
    return 0


def run_serve(args: argparse.Namespace, out: TextIO | None = None, stop: threading.Event | None = None) -> int:
    """Runs ``serve`` until Ctrl-C, ``args.duration`` or ``stop`` is set."""
    stream = out if out is not None else sys.stdout
    stop_event = stop if stop is not None else threading.Event()

    def say(text: str) -> None:
        print(text, file=stream, flush=True)

    if args.fps <= 0:
        say("--fps must be positive")
        return 2
    try:
        model = mujoco.MjModel.from_xml_path(str(args.scene))
    except (ValueError, OSError) as e:
        say(f"cannot load {args.scene}: {e}")
        return 2
    data = mujoco.MjData(model)
    if args.keyframe is not None:
        if not 0 <= args.keyframe < model.nkey:
            say(f"--keyframe {args.keyframe}: the model has {model.nkey} keyframes")
            return 2
        mujoco.mj_resetDataKeyframe(model, data, args.keyframe)
    mujoco.mj_forward(model, data)

    server = WebXRServer(args.host, args.port, tls=not args.no_tls, cert_dir=args.cert_dir)
    with server:
        publisher = MujocoPublisher(model, data, server=server, visible_geoms_groups=args.groups, fps=args.fps)
        try:
            report = publisher.export.report
            say(
                f"Serving {args.scene.name}: {report.bodies} bodies, {report.geoms} geoms, {report.triangles} "
                f"triangles, {report.texture_bytes} texture bytes"
                + (", animated in real time" if args.animate else ", holding the initial pose")
            )
            for warning in report.warnings:
                say(f"  warning: {warning}")
            server.announce(stream, force=True)
            deadline = time.monotonic() + args.duration if args.duration is not None else None
            with contextlib.suppress(KeyboardInterrupt):
                _serve_loop(model, data, args.animate, stop_event, deadline)
        finally:
            publisher.close()
    return 0


#: at most this much simulated time is caught up per loop iteration, so a slow model slows down instead of
#: falling ever further behind
_MAX_CATCH_UP = 0.1


def _serve_loop(
    model: mujoco.MjModel, data: mujoco.MjData, animate: bool, stop: threading.Event, deadline: float | None
) -> None:
    wall_start = time.monotonic()
    sim_start = data.time
    while not stop.is_set() and (deadline is None or time.monotonic() < deadline):
        if not animate:
            stop.wait(0.05 if deadline is None else max(0.0, min(0.05, deadline - time.monotonic())))
            continue
        target = time.monotonic() - wall_start
        behind = target - (data.time - sim_start)
        if behind > _MAX_CATCH_UP:  # the model is slower than real time: let it slow down
            wall_start += behind - _MAX_CATCH_UP
        while data.time - sim_start < time.monotonic() - wall_start:
            mujoco.mj_step(model, data)
        stop.wait(min(model.opt.timestep, 0.01))


def _monitor_loop(
    device: MetaQuest3, say: Callable[[str], None], stop: threading.Event, period: float, deadline: float | None
) -> None:
    last_state = ""
    while not stop.is_set() and (deadline is None or time.monotonic() < deadline):
        data = device.get_controller_data()
        if not device.connected:
            state = f"waiting for the headset (device name {device.device_name!r}) ..."
        elif data is None:
            state = "connected, no input (enter AR in the headset)"
        else:
            reason = device.hold_reason()
            state = f"holding: {reason.value}" if reason is not None else "streaming"
        if state != last_state:
            say(state)
            last_state = state
        if data is not None:
            say(format_controller_data(data))
        stop.wait(period)


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    func: Callable[[argparse.Namespace], int] = args.func
    return func(args)


if __name__ == "__main__":
    sys.exit(main())
