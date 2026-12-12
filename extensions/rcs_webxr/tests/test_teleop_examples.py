"""The teleop examples ``examples/teleop/{franka,yam,rizon}.py`` run on rcs_webxr in simulation.

Each script is imported from its file and its simulation setup (``get_env()``) runs as ``main()`` runs it: the
env with ``StorageWrapper``, the ``MujocoPublisher`` and ``QuestOperator``, and ``TeleopLoop`` in a thread. Only
the scripts' module-level settings are changed, never their code: simulation instead of hardware, no viewer
window (``HEADLESS``), the server on 127.0.0.1 with an ephemeral port and without TLS, and the dataset in a
temporary directory. A :class:`~rcs_webxr.testing.FakeHeadset` plays the operator: it receives the scene, enters
XR, clutches both controllers and moves them 3 cm forward, and starts a recording with A. No hardware extension
is installed or imported; the hardware branches of the scripts are not run.
"""

import copy
import dataclasses
import functools
import importlib.util
import logging
import os
import sys
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from types import ModuleType
from typing import Any

import gymnasium as gym
import numpy as np
import pytest
from rcs._core.common import RobotPlatform
from rcs.operator.controller_data import ControllerData
from rcs.operator.interface import TeleopLoop
from rcs_webxr import protocol
from rcs_webxr.server import WebXRServer, shared_server
from rcs_webxr.testing import FakeHeadset

EXAMPLES = Path(__file__).resolve().parents[3] / "examples" / "teleop"
SCRIPTS = ("franka", "yam", "rizon")
#: The first export simplifies the meshes of the robot (cached afterwards for the test session).
START_TIMEOUT = 180.0
TIMEOUT = 20.0
MOVE = (0.03, 0.0, 0.0)


def load_example(name: str) -> ModuleType:
    """Imports ``examples/teleop/<name>.py`` as a fresh module."""
    path = EXAMPLES / f"{name}.py"
    module_name = f"_rcs_teleop_example_{name}"
    spec = importlib.util.spec_from_file_location(module_name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    try:
        spec.loader.exec_module(module)
    except BaseException:
        sys.modules.pop(module_name, None)
        raise
    return module


def configure_for_test(module: ModuleType, dataset: Path) -> None:
    """Sets the script's module-level settings for a headless simulation on localhost, as a user would edit them."""
    settings: dict[str, Any] = {
        "ROBOT_INSTANCE": RobotPlatform.SIMULATION,
        "HEADLESS": True,
        "MQ3_ADDR": "127.0.0.1",
        "WEBXR_PORT": 0,  # ephemeral
        "WEBXR_TLS": False,
        "DATASET_PATH": str(dataset),
    }
    for name, value in settings.items():
        assert hasattr(module, name), f"{module.__file__} has no setting {name}"
        setattr(module, name, value)
    # the config is built from the settings when the script is imported
    config = dataclasses.replace(
        module.__dict__["config"],
        mq3_addr=settings["MQ3_ADDR"],
        port=settings["WEBXR_PORT"],
        tls=settings["WEBXR_TLS"],
        simulation=True,
        display_cameras=False,
    )
    module.__dict__["config"] = config
    if os.environ.get("RCS_WEBXR_TEST_FULL_FR3") != "1":
        # simplifying the FR3 meshes takes about 25 s on the first export; test_scene_fr3_simplified.py covers it
        # (opt-in with RCS_WEBXR_TEST_FULL_FR3=1, which also runs it here)
        module.__dict__["MujocoPublisher"] = functools.partial(module.__dict__["MujocoPublisher"], simplify=False)


class StepCounter(gym.Wrapper):
    """Counts env steps and keeps the actions, for the test to wait on."""

    def __init__(self, env: gym.Env) -> None:
        super().__init__(env)
        self.cond = threading.Condition()
        self.actions: list[dict[str, Any]] = []

    def step(self, action: Any) -> Any:
        sent = copy.deepcopy(action)  # MultiRobotWrapper converts the action dict in place
        result = self.env.step(action)
        with self.cond:
            self.actions.append(sent)
            self.cond.notify_all()
        return result

    @property
    def steps(self) -> int:
        with self.cond:
            return len(self.actions)

    def wait_steps(self, count: int, timeout: float = TIMEOUT) -> None:
        """Waits until ``count`` more steps have run."""
        with self.cond:
            target = len(self.actions) + count
            if not self.cond.wait_for(lambda: len(self.actions) >= target, timeout):
                msg = f"the teleop loop did not run {count} steps in time"
                raise TimeoutError(msg)

    def wait_action(self, predicate: Callable[[dict[str, Any]], bool], timeout: float = TIMEOUT) -> dict[str, Any]:
        with self.cond:
            if not self.cond.wait_for(lambda: bool(self.actions) and predicate(self.actions[-1]), timeout):
                msg = f"no action as expected in time, last: {self.actions[-1] if self.actions else None}"
                raise TimeoutError(msg)
            return self.actions[-1]


class ExampleRun:
    """``main()`` of an example script, in a thread: ``get_env()``, ``reset()`` and ``TeleopLoop``.

    The env is created in the loop thread, because ``MultiRobotWrapper`` drives the robots with greenlets that
    are bound to the thread that created the env.
    """

    def __init__(self, module: ModuleType) -> None:
        self.module = module
        self.env: StepCounter | None = None
        self.operator: Any = None
        self.loop: TeleopLoop | None = None
        self.error: BaseException | None = None
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._run, name="example-teleop-loop", daemon=True)

    def _run(self) -> None:
        try:
            env_rel, self.operator = self.module.get_env()
            env_rel.reset()
            self.env = StepCounter(env_rel)
            self.loop = TeleopLoop(
                self.env, self.operator, env_frequency=self.module.RECORD_FPS, robot_platform=RobotPlatform.SIMULATION
            )
        except BaseException as e:
            self.error = e
            self.ready.set()
            return
        self.ready.set()
        try:
            with env_rel, self.loop:
                self.loop.environment_step_loop()
        except BaseException as e:
            self.error = e

    def wait_operator(self, predicate: Callable[[ControllerData], bool], timeout: float = TIMEOUT) -> None:
        """Waits until ``QuestOperator`` has processed a sample for which ``predicate`` holds."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            data = self.operator._prev_data
            if data is not None and predicate(data):
                return
            time.sleep(0.002)
        msg = "QuestOperator did not process the expected controller state in time"
        raise TimeoutError(msg)

    def start(self) -> "ExampleRun":
        self.thread.start()
        if not self.ready.wait(START_TIMEOUT):
            msg = "the example did not start in time"
            raise TimeoutError(msg)
        if self.error is not None:
            raise self.error
        return self

    def stop(self) -> None:
        if self.loop is not None:
            self.loop._exit_requested = True
        self.thread.join(TIMEOUT)
        assert not self.thread.is_alive(), "the teleop loop did not stop"
        if self.operator is not None:
            assert not self.operator.is_alive(), "QuestOperator's thread did not stop"
        if self.error is not None:
            raise self.error


@pytest.fixture(params=SCRIPTS)
def example(request: pytest.FixtureRequest, tmp_path: Path) -> Iterator[ExampleRun]:
    module = load_example(request.param)
    configure_for_test(module, tmp_path / "dataset")
    assert shared_server() is None, "a server from another test is still running"
    run = ExampleRun(module)
    try:
        yield run.start()
    finally:
        try:
            run.stop()
        finally:
            sys.modules.pop(module.__name__, None)


def driven_robots(action: dict[str, Any], robots: list[str]) -> dict[str, np.ndarray]:
    return {name: np.asarray(action[name]["tquat"], dtype=float) for name in robots if name in action}


def test_example_runs_in_simulation(example: ExampleRun, caplog: pytest.LogCaptureFixture) -> None:
    caplog.set_level(logging.WARNING, logger="rcs_webxr.server")
    server = shared_server()
    assert isinstance(server, WebXRServer)
    # the settings of the script reach the server; publisher and operator agree on them
    assert (server.host, server.tls, server.mode) == ("127.0.0.1", False, "simulation")
    assert server.port != 0
    assert not [r for r in caplog.records if "already runs" in r.getMessage()]
    assert example.env is not None
    robots = list(example.env.get_wrapper_attr("envs"))

    headset = FakeHeadset(server)
    try:
        # the scene of the script's env arrives and moves
        manifest = headset.wait_for_scene()
        assert manifest == server.scene
        headset.wait_for(protocol.State)

        headset.enter_xr()
        headset.start_streaming(rate=90)
        example.env.wait_steps(3)

        # clutch both controllers (yam swaps the hands) and move them 3 cm forward: the arms are commanded 3 cm
        for hand in ("left", "right"):
            headset.hold_trigger(hand, send=False)
        example.wait_operator(lambda d: d.left.index_trigger == 1.0 and d.right.index_trigger == 1.0)
        for hand in ("left", "right"):
            pos = np.asarray(headset.controller.hand(hand).pos) + MOVE
            headset.set_hand(hand, send=False, pos=(float(pos[0]), float(pos[1]), float(pos[2])))

        def moved(action: dict[str, Any]) -> bool:
            tquats = driven_robots(action, robots)
            return bool(tquats) and all(np.allclose(t[:3], MOVE, atol=1e-6) for t in tquats.values())

        action = example.env.wait_action(moved)
        assert set(driven_robots(action, robots)) == set(robots)

        # A starts the recording, which the headset shows
        mark = headset.mark()
        headset.set_buttons(send=False, A=True)
        status = headset.wait_for(protocol.Status, lambda m: m.status.recording, since=mark, timeout=TIMEOUT)
        assert status.status.last_command == "start"
        headset.set_buttons(send=False, A=False)
        for hand in ("left", "right"):
            headset.release_trigger(hand, send=False)
        example.env.wait_steps(3)
    finally:
        headset.close()
    assert example.error is None


def test_examples_do_not_import_hardware_extensions() -> None:
    """Importing a script and building its simulation config must not need rcs_fr3, rcs_yam or rcs_flexiv."""
    for name in SCRIPTS:
        before = set(sys.modules)
        module = load_example(name)
        try:
            loaded = {m.split(".")[0] for m in set(sys.modules) - before}
            assert not loaded & {"rcs_fr3", "rcs_yam", "rcs_flexiv", "rcs_realsense", "rcs_zed", "simpub"}, name
            assert module.MujocoPublisher.__module__ == "rcs_webxr.sim.mj_publisher"
            assert shared_server() is None
        finally:
            sys.modules.pop(module.__name__, None)
