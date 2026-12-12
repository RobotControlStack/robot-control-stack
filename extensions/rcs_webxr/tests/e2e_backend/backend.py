"""The Python "backend under test" of the browser end-to-end tests (``web/tests/e2e/real/*.spec.ts``).

Playwright starts this script once per test (``web/tests/e2e/helpers/backend.ts``). It runs the real
:class:`~rcs_webxr.server.WebXRServer` on an ephemeral port, serving the built browser bundle, plus whatever the test
asks for: a :class:`~rcs_webxr.xr_device.meta_quest3.MetaQuest3`, a :class:`~rcs_webxr.sim.mj_publisher.MujocoPublisher`
with a small MJCF or the FR3 duo, camera streams through :class:`~rcs_webxr.core.video_streamer.VideoStreamerManager`,
or the whole teleop loop (``QuestOperator`` + ``TeleopLoop`` + ``EmptyWorldFR3Duo``, lockstepped as in
``teleop_session.py``).

**Control channel.** JSON lines on stdin and stdout. Once the server listens, the script writes
``{"event": "ready", "port": ..., "url": ..., "lan_address": ...}``. Every request is one line
``{"id": <int>, "cmd": <name>, "args": {...}}`` and gets exactly one answer line ``{"id": <int>, "ok": true,
"result": ...}`` or ``{"id": <int>, "ok": false, "error": "..."}``; requests run in their own threads, so a
slow one does not hold up the others. Nothing else is written to stdout (``print`` and the server's URL
announcement go to stderr, which is the log). The commands are the ``cmd_*`` methods of :class:`Backend`.

**Lifetime.** The script ends when stdin reaches end of file (the test closed it, or the test process died and
the pipe closed), on SIGTERM/SIGINT, on the ``shutdown`` command, and, on Linux, when its parent process dies
(``PR_SET_PDEATHSIG``). It never writes to the home directory: the certificate and the mesh cache go to
``--scratch`` (a temporary directory by default).
"""

from __future__ import annotations

import argparse
import contextlib
import ctypes
import dataclasses
import json
import logging
import math
import os
import signal
import sys
import tempfile
import threading
import time
import traceback
from collections import deque
from collections.abc import Callable
from pathlib import Path
from typing import Any, TextIO

HERE = Path(__file__).resolve().parent
TESTS = HERE.parent  # extensions/rcs_webxr/tests: teleop_session.py
FIXTURES = HERE.parents[1] / "web" / "tests" / "fixtures"  # generate_scene_fixtures.py
for _path in (TESTS, FIXTURES):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from rcs_webxr import protocol, tls  # noqa: E402
from rcs_webxr.server import (  # noqa: E402
    ClientInfo,
    WebXRServer,
    get_server,
    reset_server,
)
from rcs_webxr.types import StatusInfo  # noqa: E402

logger = logging.getLogger("e2e_backend")

#: inputs kept for the tests (about 4 minutes at 90 Hz)
MAX_INPUTS = 20_000
#: geoms whose poses the scene tests compare (evenly spaced over all geoms)
CHECKED_GEOMS = 40


def _jsonable(value: Any) -> Any:
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {f.name: _jsonable(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, list | tuple):
        return [_jsonable(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def _message_dict(msg: protocol.Message) -> dict[str, Any]:
    frame = protocol.encode(msg)
    assert isinstance(frame, str)
    result: dict[str, Any] = json.loads(frame)
    return result


class FrameCounter:
    """Counts the frames the server sends per connection, by message type (test-only instrumentation).

    Wraps ``ServerConnection.send`` of websockets, so it sees exactly what goes on the wire.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.by_ws: dict[int, dict[str, int]] = {}
        from websockets.asyncio.server import ServerConnection

        original = ServerConnection.send
        counter = self

        async def send(self: Any, message: Any, *args: Any, **kwargs: Any) -> None:
            counter.count(self, message)
            await original(self, message, *args, **kwargs)

        ServerConnection.send = send  # type: ignore[method-assign]

    def count(self, ws: Any, message: Any) -> None:
        if isinstance(message, bytes | bytearray | memoryview):
            data = bytes(message[:4])
            kind = {1: "state", 2: "mesh", 3: "texture"}.get(data[2] if len(data) > 2 else -1, "binary")
        elif isinstance(message, str):
            try:
                kind = str(json.loads(message).get("type", "?"))
            except ValueError:
                kind = "invalid"
        else:
            kind = "other"
        with self._lock:
            counts = self.by_ws.setdefault(id(ws), {})
            counts[kind] = counts.get(kind, 0) + 1

    def for_ws(self, ws: Any) -> dict[str, int]:
        with self._lock:
            return dict(self.by_ws.get(id(ws), {}))


class Backend:
    """The server and everything the tests ask for; each ``cmd_<name>`` method is a command."""

    def __init__(self, args: argparse.Namespace, scratch: Path) -> None:
        self.args = args
        self.scratch = scratch
        self.frames = FrameCounter()
        self.lock = threading.Lock()
        self.inputs: deque[dict[str, Any]] = deque(maxlen=MAX_INPUTS)
        self.input_count = 0
        self.sessions: list[dict[str, Any]] = []
        self.alignments: list[dict[str, Any]] = []
        self.connections: list[dict[str, Any]] = []
        self.callbacks: list[dict[str, Any]] = []
        self.device: Any = None
        self.publisher: Any = None
        self.scene_model: mujoco.MjModel | None = None
        self.scene_data: mujoco.MjData | None = None
        self.scene_ids: list[int] = []
        self.video_manager: Any = None
        self.video_pumps: dict[str, _Pump] = {}
        self.teleop: Any = None
        self.server: WebXRServer = get_server(
            args.host,
            0,
            tls=args.tls,
            web_root=args.web_root,
            cert_dir=scratch / "certs",
            stale_input_timeout=args.stale_input_timeout,
        )
        self.server.on_message(protocol.Input, self._on_input)
        self.server.on_message(protocol.Session, self._on_session)
        self.server.on_message(protocol.Alignment, self._on_alignment)
        self.server.on_connection(self._on_connection)
        if args.device is not None:
            self.cmd_device({"name": args.device})

    # -- recording --------------------------------------------------------------------------------------------

    def _on_input(self, client: ClientInfo, msg: protocol.Input) -> None:
        item = _message_dict(msg)
        item["client_id"] = client.client_id
        item["arrival"] = time.monotonic()
        with self.lock:
            item["index"] = self.input_count
            self.input_count += 1
            self.inputs.append(item)

    def _on_session(self, client: ClientInfo, msg: protocol.Session) -> None:
        with self.lock:
            self.sessions.append(
                {
                    "client_id": client.client_id,
                    "event": msg.event,
                    "answer": msg.reset_answer,
                    "time": time.monotonic(),
                }
            )

    def _on_alignment(self, client: ClientInfo, msg: protocol.Alignment) -> None:
        with self.lock:
            self.alignments.append({"client_id": client.client_id, **_message_dict(msg)["alignment"]})

    def _on_connection(self, client: ClientInfo, connected: bool) -> None:
        with self.lock:
            self.connections.append({**_jsonable(client), "connected": connected, "time": time.monotonic()})

    def _callback(self, kind: str, **fields: Any) -> Callable[[], None]:
        def fire() -> None:
            with self.lock:
                self.callbacks.append({"kind": kind, **fields, "input_index": self.input_count - 1})

        return fire

    # -- commands: inspection ---------------------------------------------------------------------------------

    def cmd_info(self, _args: dict[str, Any]) -> dict[str, Any]:
        operator = self.server.operator
        return {
            "port": self.server.port,
            "tls": self.server.tls,
            "mode": self.server.mode,
            "device_name": self.server.device_name,
            "operator": _jsonable(operator),
            "clients": _jsonable(self.server.clients()),
            "status": _jsonable(self.server.status),
            "last_alignment": _jsonable(self.server.last_alignment),
        }

    def cmd_device(self, args: dict[str, Any]) -> dict[str, Any]:
        """Creates the MetaQuest3 (``name``), with a callback for every button and trigger edge."""
        from rcs_webxr.xr_device.meta_quest3 import TRIGGER_NAMES, MetaQuest3

        if self.device is not None:
            msg = "the device exists already"
            raise RuntimeError(msg)
        device = MetaQuest3(args.get("name", "RCSNode"), server=self.server)
        for button in ("A", "B", "X", "Y"):
            device.register_button_press_event(button, self._callback("button", button=button))
        for hand in ("left", "right"):
            for trigger in TRIGGER_NAMES:
                device.register_trigger_press_event(trigger, hand, self._callback("press", hand=hand, trigger=trigger))
                device.register_trigger_release_event(
                    trigger, hand, self._callback("release", hand=hand, trigger=trigger)
                )
        self.device = device
        return {"name": device.device_name}

    def cmd_controller(self, _args: dict[str, Any]) -> dict[str, Any]:
        """What ``MetaQuest3.get_controller_data()`` returns now (with its side effects), and the hold reason."""
        device = self.device
        if device is None:
            msg = "no device; start the backend with --device"
            raise RuntimeError(msg)
        data = device.get_controller_data()
        reason = device.hold_reason()
        return {
            "data": _jsonable(data),
            "hold": reason.value if reason is not None else None,
            "connected": device.connected,
            "input_count": self.input_count,
        }

    def cmd_hold(self, _args: dict[str, Any]) -> dict[str, Any]:
        """The device's hold reason and connection, without calling ``get_controller_data()`` (which would
        consume the "released once after a hold" sample)."""
        reason = self.device.hold_reason()
        with self.lock:
            count = self.input_count
        return {
            "hold": reason.value if reason is not None else None,
            "connected": self.device.connected,
            "input_count": count,
        }

    def cmd_inputs(self, args: dict[str, Any]) -> dict[str, Any]:
        """Inputs the server received from the operator with index >= ``from`` (and the next index)."""
        start = int(args.get("from", 0))
        with self.lock:
            items = [item for item in self.inputs if item["index"] >= start]
            return {"next": self.input_count, "items": items}

    def cmd_input_count(self, _args: dict[str, Any]) -> int:
        with self.lock:
            return self.input_count

    def cmd_events(self, _args: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            return {
                "sessions": list(self.sessions),
                "alignments": list(self.alignments),
                "connections": list(self.connections),
                "callbacks": list(self.callbacks),
            }

    def cmd_input_rate(self, args: dict[str, Any]) -> dict[str, Any]:
        """Inputs per second over the last ``window`` seconds, from the arrival times on the server."""
        window = float(args.get("window", 1.0))
        now = time.monotonic()
        with self.lock:
            recent = [item["arrival"] for item in self.inputs if now - item["arrival"] <= window]
        rate = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 and recent[-1] > recent[0] else 0.0
        return {"rate": rate, "count": len(recent)}

    def cmd_frames(self, _args: dict[str, Any]) -> list[dict[str, Any]]:
        """Frames sent per connected client, by type (``mesh``/``texture`` for assets)."""
        connections = list(self.server._connections.values())
        return [{"client_id": c.client_id, "role": c.role, "sent": self.frames.for_ws(c.ws)} for c in connections]

    # -- commands: feedback and connections -------------------------------------------------------------------

    def cmd_report(self, args: dict[str, Any]) -> None:
        self.device.report(
            recording=args.get("recording"),
            command=args.get("command"),
            text=args.get("text"),
            haptic=args.get("haptic", True),
        )

    def cmd_vibrate(self, args: dict[str, Any]) -> None:
        self.device.vibrate(**args)

    def cmd_publish_status(self, args: dict[str, Any]) -> None:
        self.server.publish_status(StatusInfo(**args))

    def cmd_drop_operator(self, args: dict[str, Any]) -> int:
        """Drops the operator's connection: ``abort`` (default) cuts the TCP connection like a lost Wi-Fi link,
        ``close`` closes it with ``code`` (default 1001)."""
        mode = args.get("mode", "abort")
        operator = self.server._operator
        if operator is None:
            msg = "no operator connected"
            raise RuntimeError(msg)
        ws = operator.ws
        loop = self.server._loop
        assert loop is not None
        if mode == "abort":
            loop.call_soon_threadsafe(ws.transport.abort)
        else:
            code = int(args.get("code", 1001))

            async def close() -> None:
                await ws.close(code, "closed by the test")

            loop.call_soon_threadsafe(lambda: loop.create_task(close()))
        return operator.client_id

    # -- commands: scene --------------------------------------------------------------------------------------

    def cmd_scene(self, args: dict[str, Any]) -> dict[str, Any]:
        """Publishes ``model`` ("small" or "fr3") with MujocoPublisher; returns the manifest summary and MuJoCo's
        world poses of the checked geoms (``expected``)."""
        from generate_scene_fixtures import fr3_model, match_geoms, small_model
        from rcs_webxr.sim.mj_publisher import MujocoPublisher

        name = args.get("model", "small")
        if self.publisher is not None:
            self.publisher.close()
            self.publisher = None
        model = small_model() if name == "small" else fr3_model()
        groups = [0, 1, 2] if name == "small" else [1, 2]
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        kwargs: dict[str, Any] = {}
        if args.get("simplify") is False:
            kwargs.update(simplify=False, max_triangles=None)
        else:
            kwargs.update(mesh_cache_dir=self.mesh_cache)
        publisher = MujocoPublisher(
            model, data, server=self.server, visible_geoms_groups=groups, fps=float(args.get("fps", 60.0)), **kwargs
        )
        self.publisher, self.scene_model, self.scene_data = publisher, model, data
        manifest = publisher.manifest
        self.scene_ids = match_geoms(model, manifest, groups)
        report = publisher.export.report
        return {
            "scene_id": manifest.scene_id,
            "name": manifest.name,
            "bodies": len(manifest.bodies),
            "geoms": len(manifest.geoms),
            "assets": list(manifest.assets),
            "rendered_triangles": report.rendered_triangles,
            "max_triangles": report.max_triangles,
            "expected": self._geom_poses(),
        }

    @property
    def mesh_cache(self) -> Path:
        return Path(os.environ.get("RCS_WEBXR_MESH_CACHE", str(self.scratch / "mesh_cache")))

    def _geom_poses(self) -> list[dict[str, Any]]:
        from generate_scene_fixtures import geom_world

        assert self.scene_data is not None and self.publisher is not None
        n = len(self.scene_ids)
        indices = (
            sorted({round(i * (n - 1) / (CHECKED_GEOMS - 1)) for i in range(CHECKED_GEOMS)})
            if n > CHECKED_GEOMS
            else range(n)
        )
        geoms = self.publisher.manifest.geoms
        return [{"index": i, "name": geoms[i].name, **geom_world(self.scene_data, self.scene_ids[i])} for i in indices]

    def cmd_scene_move(self, args: dict[str, Any]) -> list[dict[str, Any]]:
        """Moves every hinge and slide joint to random values (``seed``; 0: back to qpos0), runs ``mj_forward``;
        returns the new expected geom poses. The publisher's thread sends the new poses."""
        from generate_scene_fixtures import moved_data

        model, data = self.scene_model, self.scene_data
        assert model is not None and data is not None
        seed = int(args.get("seed", 0))
        source = moved_data(model, seed) if seed else mujoco.MjData(model)
        data.qpos[:] = source.qpos
        mujoco.mj_forward(model, data)
        return self._geom_poses()

    def cmd_scene_close(self, _args: dict[str, Any]) -> None:
        if self.publisher is not None:
            self.publisher.close()
            self.publisher = None

    # -- commands: video --------------------------------------------------------------------------------------

    def _manager(self) -> Any:
        from rcs_webxr.core.video_streamer import VideoStreamerManager

        if self.video_manager is None:
            self.video_manager = VideoStreamerManager(server=self.server)
        return self.video_manager

    def cmd_video_add(self, args: dict[str, Any]) -> dict[str, Any]:
        """A camera window ``name``: ``mono`` (quadrants: red, green / blue, white) or ``stereo`` (left red, right
        blue; through the ``<name>_camera_left/_right`` pair, as QuestOperator names them). Images are pushed at
        ``rate`` Hz by a thread until ``video_pause``."""
        name = args["name"]
        kind = args.get("kind", "mono")
        width, height = int(args.get("width", 640)), int(args.get("height", 360))
        rate = float(args.get("rate", 30.0))
        manager = self._manager()
        if kind == "mono":
            streamer = manager.create_streamer(f"{name}_camera", width, height)
            image = _quadrants(width, height)
            pump = _Pump(rate, lambda: streamer.update_cv_image(image))
        else:
            left = manager.create_streamer(f"{name}_camera_left", width, height)
            right = manager.create_streamer(f"{name}_camera_right", width, height)
            red, blue = _solid((0, 0, 255), width, height), _solid((255, 0, 0), width, height)

            def update() -> None:
                left.update_cv_image(red)
                right.update_cv_image(blue)

            pump = _Pump(rate, update)
        self.video_pumps[name] = pump
        pump.start()
        feed = self.server.video.feed(name)
        return {"name": name, "config": _jsonable(feed.config if feed is not None else None)}

    def cmd_video_pause(self, args: dict[str, Any]) -> None:
        self.video_pumps[args["name"]].paused.set()

    def cmd_video_resume(self, args: dict[str, Any]) -> None:
        self.video_pumps[args["name"]].paused.clear()

    def cmd_video_remove(self, args: dict[str, Any]) -> None:
        name = args["name"]
        pump = self.video_pumps.pop(name)
        pump.stop()
        manager = self._manager()
        for topic in (f"{name}_camera", f"{name}_camera_left", f"{name}_camera_right"):
            streamer = manager.get_streamer(topic)
            if streamer is not None:
                streamer.stop_stream()

    def cmd_video_stats(self, _args: dict[str, Any]) -> dict[str, Any]:
        """Per window: frames encoded, browsers receiving it and the codec each one negotiated."""
        video = self.server.video
        peers = {}
        for client_id, peer in list(video._peers.items()):
            session = peer.session
            tracks = {}
            if session is not None:
                for name in session.windows:
                    track = session.track(name)
                    tracks[name] = {
                        "codec": track.codec if track is not None else None,
                        "packets_sent": track.packets_sent if track is not None else 0,
                    }
            peers[str(client_id)] = {"offers": peer.offers, "tracks": tracks}
        feeds = {
            feed.name: {
                "frames_encoded": feed.frames_encoded,
                "subscribers": feed.subscriber_count,
                "stereo": feed.stereo,
            }
            for feed in video.feeds
        }
        return {"feeds": feeds, "peers": peers}

    # -- commands: teleop loop --------------------------------------------------------------------------------

    def cmd_teleop_start(self, args: dict[str, Any]) -> dict[str, Any]:
        """Starts the teleop loop of ``teleop_session.py`` (FR3 duo, QuestOperator, TeleopLoop, storage)."""
        from teleop_session import start_session

        if self.teleop is not None:
            msg = "the teleop session runs already"
            raise RuntimeError(msg)
        data_dir = self.scratch / "dataset"
        self.teleop = start_session(self.server, data_dir, simplify=bool(args.get("simplify", True)))
        r2s = self.teleop.robot_to_shared_base_frame["right"]
        return {"robot_to_shared_right": [*r2s.translation(), *r2s.rotation_q()], "state": self.cmd_teleop_state({})}

    def cmd_teleop_run(self, args: dict[str, Any]) -> dict[str, Any]:
        self.teleop.gate.run(int(args.get("steps", 1)))
        return self.cmd_teleop_state({})

    def cmd_teleop_wait(self, args: dict[str, Any]) -> dict[str, Any]:
        """Waits until QuestOperator has processed a sample of input ``seq`` or later; returns that sample."""
        seq = int(args["seq"])
        data = self.teleop.wait_operator(lambda d: d.seq >= seq, timeout=float(args.get("timeout", 10.0)))
        return _jsonable(data)

    def cmd_teleop_state(self, _args: dict[str, Any]) -> dict[str, Any]:
        session = self.teleop
        gate = session.gate
        tcp = {
            robot: [*session.tcp(robot).translation(), *session.tcp(robot).rotation_q()] for robot in ("left", "right")
        }
        return {
            "tcp": tcp,
            "gripper": {robot: session.gripper(robot) for robot in ("left", "right")},
            "observations": len(gate.observations),
            "steps": gate.steps_done,
            "resets": gate.resets,
        }

    def cmd_teleop_positions(self, args: dict[str, Any]) -> list[list[float]]:
        """TCP positions of ``robot`` after every observation from index ``since`` on."""
        return self.teleop.tcp_positions(int(args.get("since", 0)), args.get("robot", "right")).tolist()

    def cmd_teleop_actions(self, args: dict[str, Any]) -> list[Any]:
        return _jsonable(self.teleop.gate.actions[int(args.get("since", 0)) :])

    def cmd_teleop_stop(self, _args: dict[str, Any]) -> dict[str, Any]:
        """Stops the loop and returns the recorded episodes: per episode the (step, success) rows."""
        import pyarrow.dataset as ds

        session, self.teleop = self.teleop, None
        session.stop()
        episodes: dict[str, list[tuple[int, bool]]] = {}
        if session.data_dir.exists() and any(session.data_dir.rglob("*.parquet")):
            table = ds.dataset(str(session.data_dir), format="parquet").to_table(columns=["uuid", "step", "success"])
            columns = (table.column(c).to_pylist() for c in ("uuid", "step", "success"))
            for uuid, step, success in zip(*columns, strict=True):
                episodes.setdefault(str(uuid), []).append((int(step), bool(success)))
        return {"episodes": [sorted(rows) for rows in episodes.values()]}

    # -- lifecycle --------------------------------------------------------------------------------------------

    def close(self) -> None:
        for pump in self.video_pumps.values():
            pump.stop()
        if self.teleop is not None:
            with contextlib.suppress(Exception):
                self.teleop.stop()
        if self.publisher is not None:
            with contextlib.suppress(Exception):
                self.publisher.close()
        if self.device is not None:
            self.device.disconnect()
        reset_server()


class _Pump:
    """Calls ``update`` ``rate`` times per second in a thread, except while ``paused`` is set."""

    def __init__(self, rate: float, update: Callable[[], None]) -> None:
        self.period = 1.0 / rate
        self.update = update
        self.paused = threading.Event()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="e2e-video-pump", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(self.period):
            if not self.paused.is_set():
                self.update()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(5.0)


def _solid(bgr: tuple[int, int, int], width: int, height: int) -> np.ndarray:
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[:] = bgr
    return image


def _quadrants(width: int, height: int) -> np.ndarray:
    """Red, green / blue, white quadrants (BGR), as the browser tests' mono pattern."""
    image = np.zeros((height, width, 3), dtype=np.uint8)
    h, w = height // 2, width // 2
    image[:h, :w] = (0, 0, 255)
    image[:h, w:] = (0, 255, 0)
    image[h:, :w] = (255, 0, 0)
    image[h:, w:] = (255, 255, 255)
    return image


def _die_with_parent() -> None:
    """On Linux: SIGTERM when the parent process (the Playwright worker) dies."""
    if not sys.platform.startswith("linux"):
        return
    with contextlib.suppress(OSError, AttributeError):
        libc = ctypes.CDLL("libc.so.6", use_errno=True)
        pr_set_pdeathsig = 1
        libc.prctl(pr_set_pdeathsig, signal.SIGTERM)
        if os.getppid() == 1:  # the parent died before prctl
            os._exit(1)


def serve(backend: Backend, control_in: TextIO, control_out: TextIO) -> None:
    """Reads requests until end of file; answers each in its own thread."""
    write_lock = threading.Lock()

    def answer(reply: dict[str, Any]) -> None:
        line = json.dumps(_jsonable(reply))
        with write_lock:
            control_out.write(line + "\n")
            control_out.flush()

    def run(request: dict[str, Any]) -> None:
        rid = request.get("id")
        cmd = str(request.get("cmd"))
        try:
            if cmd == "shutdown":
                answer({"id": rid, "ok": True, "result": None})
                os.kill(os.getpid(), signal.SIGTERM)  # ends the read loop in the main thread
                return
            handler = getattr(backend, f"cmd_{cmd}", None)
            if handler is None:
                msg = f"unknown command {cmd!r}"
                raise ValueError(msg)
            result = handler(request.get("args") or {})
            answer({"id": rid, "ok": True, "result": result})
        except BaseException as e:  # every failure goes back to the test
            logger.exception("command %s failed", cmd)
            answer({"id": rid, "ok": False, "error": f"{type(e).__name__}: {e}", "traceback": traceback.format_exc()})

    with contextlib.suppress(OSError, ValueError):
        for line in control_in:
            if not line.strip():
                continue
            request = json.loads(line)
            threading.Thread(target=run, args=(request,), name=f"e2e-cmd-{request.get('cmd')}", daemon=True).start()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0] if __doc__ else None)
    parser.add_argument(
        "--host", default="127.0.0.1", help="interface to serve on; 'lan' for this machine's LAN address"
    )
    parser.add_argument("--tls", action="store_true", help="HTTPS/WSS with a self-signed certificate (in --scratch)")
    parser.add_argument("--web-root", type=Path, required=True, help="the built browser bundle (web_dist)")
    parser.add_argument("--device", default=None, help="create MetaQuest3 with this device name")
    parser.add_argument("--scratch", type=Path, default=None, help="certificates, mesh cache, dataset (temp dir)")
    parser.add_argument("--stale-input-timeout", type=float, default=0.2)
    parser.add_argument("--scene", choices=("small", "fr3"), default=None, help="publish this scene at start")
    parser.add_argument("--teleop", action="store_true", help="start the teleop loop at start")
    parser.add_argument("--log-level", default="INFO")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    # stdout is the control channel: keep it for that and send everything else (print, announce) to stderr
    control_out = os.fdopen(os.dup(1), "w", encoding="utf-8")
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    logging.basicConfig(
        level=args.log_level, stream=sys.stderr, format="%(asctime)s %(levelname)s %(name)s: %(message)s"
    )
    logging.getLogger("aioice").setLevel(logging.WARNING)
    logging.getLogger("aiortc").setLevel(logging.WARNING)
    _die_with_parent()
    if args.host == "lan":
        lan = tls.local_ipv4_addresses()
        if not lan:
            control_out.write(
                json.dumps({"event": "error", "error": "this machine has no non-loopback IPv4 address"}) + "\n"
            )
            control_out.flush()
            return 3
        args.host = lan[0]
    with contextlib.ExitStack() as stack:
        scratch = args.scratch or Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="rcs-webxr-e2e-")))
        scratch.mkdir(parents=True, exist_ok=True)
        os.environ.setdefault("RCS_WEBXR_MESH_CACHE", str(scratch / "mesh_cache"))
        backend = Backend(args, scratch)
        stopping = threading.Event()

        def on_signal(_signum: int, _frame: Any) -> None:
            stopping.set()
            with contextlib.suppress(OSError):
                os.close(0)

        signal.signal(signal.SIGTERM, on_signal)
        signal.signal(signal.SIGINT, on_signal)
        try:
            if args.scene is not None:
                backend.cmd_scene({"model": args.scene})
            if args.teleop:
                backend.cmd_teleop_start({})
            scheme = "https" if args.tls else "http"
            host = f"[{args.host}]" if ":" in args.host else args.host
            ready = {
                "event": "ready",
                "port": backend.server.port,
                "url": f"{scheme}://{host}:{backend.server.port}/",
                "lan_addresses": tls.local_ipv4_addresses(),
                "pid": os.getpid(),
            }
            control_out.write(json.dumps(ready) + "\n")
            control_out.flush()
            serve(backend, sys.stdin, control_out)
        finally:
            backend.close()
    logger.info("backend stopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
