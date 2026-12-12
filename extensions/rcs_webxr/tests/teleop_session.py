"""Test harness: the teleop loop of ``examples/teleop/franka.py`` (simulation branch) driven by a FakeHeadset.

The whole stack is real: ``EmptyWorldFR3Duo`` with ``PickTaskConfig`` on the right arm, ``MujocoPublisher``,
``QuestOperator`` on rcs_webxr's ``MetaQuest3``, ``StorageWrapper`` and ``TeleopLoop`` in a background thread.
Only two things differ from the example, both to make the test deterministic and fast:

* ``SimConfig(realtime=False)``: an env step advances the simulation by 1/30 s without waiting for the wall
  clock. ``TeleopLoop`` itself is unchanged; it never looked at the clock, the realtime pacing lives in
  ``SimEnv.step_sim``.
* a :class:`Lockstep` wrapper on top of the env makes ``env.step`` wait until the test grants it. The test can
  therefore change the controller state, wait until ``QuestOperator`` has processed it, and then let a known
  number of steps run. Because ``TeleopLoop`` computes the action (and consumes the commands) *before* it calls
  ``env.step``, a granted step executes the action computed after the previous step: everything the test does
  takes effect from the second granted step on.

The env is created in the loop thread because ``MultiRobotWrapper`` drives the robots with greenlets that are
bound to the thread that created the env.
"""

import copy
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import gymnasium as gym
import numpy as np
from rcs._core.common import Pose, RobotPlatform
from rcs._core.sim import SimConfig
from rcs.envs.base import RelativeTo
from rcs.envs.configs import EmptyWorldFR3Duo
from rcs.envs.storage_wrapper import StorageWrapper
from rcs.envs.tasks import PickTaskConfig
from rcs.operator.controller_data import ControllerData
from rcs.operator.interface import TeleopLoop
from rcs.operator.quest import QuestConfig, QuestOperator
from rcs_webxr.server import WebXRServer
from rcs_webxr.sim.mj_publisher import MujocoPublisher

RECORD_FPS = 30
TIMEOUT = 10.0


class Lockstep(gym.Wrapper):
    """Lets ``step`` run only when the test grants it; records what every step returned."""

    def __init__(self, env: gym.Env) -> None:
        super().__init__(env)
        self._cond = threading.Condition()
        self._granted = 0
        self._done = 0
        self._blocked = False
        self._free = False
        self.observations: list[dict[str, Any]] = []
        self.infos: list[dict[str, Any]] = []
        self.actions: list[dict[str, Any]] = []
        self.resets = 0

    def step(self, action: Any) -> Any:
        with self._cond:
            self._blocked = True
            self._cond.notify_all()
            while not self._free and self._granted <= self._done:
                self._cond.wait()
            self._blocked = False
        sent = copy.deepcopy(action)  # MultiRobotWrapper converts the action dict in place
        result = self.env.step(action)
        with self._cond:
            self.actions.append(sent)
            self.observations.append(result[0])
            self.infos.append(result[4])
            self._done += 1
            self._cond.notify_all()
        return result

    def reset(self, **kwargs: Any) -> Any:
        result = self.env.reset(**kwargs)
        with self._cond:
            self.resets += 1
            self.observations.append(result[0])
            self.infos.append(result[1])
            self._cond.notify_all()
        return result

    def wait_blocked(self, timeout: float = TIMEOUT) -> None:
        """Waits until the loop waits in ``step`` for the next grant."""
        with self._cond:
            if not self._cond.wait_for(lambda: self._blocked and self._granted <= self._done, timeout):
                msg = "the teleop loop did not come back to env.step in time"
                raise TimeoutError(msg)

    def run(self, steps: int = 1, timeout: float = TIMEOUT) -> None:
        """Grants ``steps`` env steps, one after the other, and waits until the loop waits for the next one."""
        for _ in range(steps):
            self.wait_blocked(timeout)
            with self._cond:
                self._granted += 1
                target = self._granted
                self._cond.notify_all()
                if not self._cond.wait_for(self._finished(target), timeout):
                    msg = "a granted env step did not finish in time"
                    raise TimeoutError(msg)
            self.wait_blocked(timeout)

    def _finished(self, target: int) -> Callable[[], bool]:
        return lambda: self._done >= target

    def release(self) -> None:
        """Lets every further step run without a grant (to shut the loop down)."""
        with self._cond:
            self._free = True
            self._cond.notify_all()

    @property
    def steps_done(self) -> int:
        with self._cond:
            return self._done


@dataclass(repr=False)
class TeleopSession:
    """The running teleop loop; built by :func:`start_session`, stopped by :meth:`stop`."""

    server: WebXRServer
    data_dir: Path
    env: Lockstep | None = None
    storage: StorageWrapper | None = None
    operator: QuestOperator | None = None
    publisher: MujocoPublisher | None = None
    loop: TeleopLoop | None = None
    thread: threading.Thread | None = None
    error: BaseException | None = None
    ready: threading.Event = field(default_factory=threading.Event)
    robot_to_shared_base_frame: dict[str, Pose] = field(default_factory=dict)

    # -- state of the simulated robot -------------------------------------------------------------------------

    @property
    def gate(self) -> Lockstep:
        assert self.env is not None
        return self.env

    def obs(self, robot: str = "right") -> dict[str, Any]:
        """The newest observation of ``robot`` (shared base frame)."""
        return self.gate.observations[-1][robot]

    def tcp(self, robot: str = "right") -> Pose:
        """TCP pose of ``robot`` in the shared base frame (the frame the operator's actions are in)."""
        tquat = np.asarray(self.obs(robot)["tquat"], dtype=float)
        return Pose(translation=tquat[:3], quaternion=tquat[3:])

    def tcp_positions(self, since: int, robot: str = "right") -> np.ndarray:
        """TCP positions after every env step from step index ``since`` on (rows of observations)."""
        return np.array([obs[robot]["tquat"][:3] for obs in self.gate.observations[since:]], dtype=float)

    def gripper(self, robot: str = "right") -> float:
        return float(np.asarray(self.obs(robot)["gripper"]).reshape(-1)[0])

    # -- operator ---------------------------------------------------------------------------------------------

    def wait_operator(self, predicate: Callable[[ControllerData], bool], timeout: float = TIMEOUT) -> ControllerData:
        """Waits until ``QuestOperator`` has processed a sample for which ``predicate`` holds."""
        assert self.operator is not None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            data = self.operator._prev_data
            if data is not None and predicate(data):
                return data
            time.sleep(0.002)
        msg = "QuestOperator did not process the expected controller state in time"
        raise TimeoutError(msg)

    # -- lifecycle --------------------------------------------------------------------------------------------

    def stop(self) -> None:
        if self.loop is not None:
            self.loop._exit_requested = True
        if self.env is not None:
            self.env.release()
        if self.thread is not None:
            self.thread.join(TIMEOUT)
            assert not self.thread.is_alive(), "the teleop loop did not stop"
        if self.publisher is not None:
            self.publisher.close()
        if self.error is not None:
            raise self.error


def start_session(
    server: WebXRServer, data_dir: Path, *, read_frequency: int = 200, simplify: bool = False
) -> TeleopSession:
    """Builds the env, publisher, operator and storage like ``franka.py`` and runs ``TeleopLoop`` in a thread.

    ``simplify`` publishes the scene with the exporter's mesh simplification, as ``franka.py`` does; the pytest
    session leaves it off (not under test there), the browser end-to-end tests turn it on.
    """
    session = TeleopSession(server=server, data_dir=data_dir)

    def run() -> None:
        try:
            scene = EmptyWorldFR3Duo()
            cfg = scene.config()
            cfg.sim_cfg = SimConfig(async_control=True, realtime=False, frequency=RECORD_FPS, max_convergence_steps=500)
            cfg.relative_to = RelativeTo.CONFIGURED_ORIGIN
            cfg.wrapper_cfg.include_depth = False
            cfg.camera_cfgs = None  # no rendering: faster, and nothing to show without display_cameras
            cfg.headless = True
            cfg.task_cfg = PickTaskConfig(robot_name="right")
            assert cfg.robot_to_shared_base_frame is not None
            session.robot_to_shared_base_frame = dict(cfg.robot_to_shared_base_frame)
            env = scene.create_env(cfg)

            sim = env.get_wrapper_attr("sim")
            session.publisher = MujocoPublisher(
                sim.model, sim.data, server.host, visible_geoms_groups=[1, 2], simplify=simplify
            )
            # the shared server runs already (the test started it); these only matter when it does not
            config = QuestConfig(
                mq3_addr=server.host,
                port=0,
                tls=server.tls,
                simulation=True,
                switched_left_right=False,
                display_cameras=False,
                read_frequency=read_frequency,
            )
            session.operator = QuestOperator(config, sim)
            session.storage = StorageWrapper(
                env, str(data_dir), "pick up cube", batch_size=32, max_rows_per_group=100, max_rows_per_file=1000
            )
            session.env = Lockstep(session.storage)
            session.loop = TeleopLoop(
                session.env, session.operator, env_frequency=RECORD_FPS, robot_platform=RobotPlatform.SIMULATION
            )
        except BaseException as e:
            session.error = e
            session.ready.set()
            return
        session.ready.set()
        try:
            with session.loop:
                session.loop.environment_step_loop()
        except BaseException as e:
            session.error = e
        finally:
            session.storage.close()

    session.thread = threading.Thread(target=run, name="teleop-loop", daemon=True)
    session.thread.start()
    if not session.ready.wait(60):
        msg = "the teleop session did not start"
        raise TimeoutError(msg)
    if session.error is not None:
        raise session.error
    session.gate.wait_blocked()
    return session
