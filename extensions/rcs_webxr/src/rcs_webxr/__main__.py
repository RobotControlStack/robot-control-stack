"""Command line of rcs_webxr: ``python -m rcs_webxr <command>``.

Commands:

``monitor``
    Starts the server, prints the URL to open in the headset and then the operator's controller data a few
    times per second, with the hold rules applied (what ``QuestOperator`` would see). Use it to check the
    connection, the axes and the buttons without a robot.
"""

import argparse
import sys
import threading
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import TextIO

from rcs.operator.controller_data import ControllerData, HandState
from rcs_webxr.server import DEFAULT_PORT, WebXRServer
from rcs_webxr.xr_device.meta_quest3 import MetaQuest3

__all__ = ["build_parser", "format_controller_data", "main", "run_monitor"]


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
    return parser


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
        say(f"Open {server.url} in the headset browser.")
        for url in server.urls[1:]:
            say(f"  also reachable at {url}")
        if server.tls:
            say("  The certificate is self-signed: accept the browser's warning once.")
        deadline = time.monotonic() + args.duration if args.duration is not None else None
        try:
            _monitor_loop(device, say, stop_event, 1.0 / args.rate, deadline)
        except KeyboardInterrupt:
            pass
        finally:
            device.disconnect()
    return 0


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
