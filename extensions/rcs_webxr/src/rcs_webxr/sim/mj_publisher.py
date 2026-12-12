"""Publishes a MuJoCo simulation to the headset, with the interface of SimPublisher's ``MujocoPublisher``.

``MujocoPublisher(mj_model, mj_data, host, no_rendered_objects, no_tracked_objects, visible_geoms_groups)``
works as in SimPublisher: creating it shows the scene in every connected browser (and in browsers that connect
later) and keeps it moving with the simulation until :meth:`MujocoPublisher.close` or the end of the process.

Behind that interface:

* it attaches to the process-wide :class:`~rcs_webxr.server.WebXRServer` (:func:`~rcs_webxr.server.get_server`,
  ``host`` is the address to serve on), or to the ``server`` passed in;
* the model is exported once (:func:`~rcs_webxr.scene.export_scene`) and published as the current scene
  (:meth:`~rcs_webxr.server.WebXRServer.publish_scene`), which transfers the manifest and the assets the
  browser does not hold yet;
* a daemon thread packs the body poses of ``mj_data`` (:class:`~rcs_webxr.scene.StatePacker`) ``fps`` times per
  second and hands them to :meth:`~rcs_webxr.server.WebXRServer.publish_state`. The rate does not drift (each
  tick is scheduled from the first, missed ticks are skipped, not caught up), and publishing never blocks: a
  slow browser only misses frames. The thread ends when the scene is replaced or cleared by someone else, or
  when the server stops.
* ``mj_data`` does not need ``mj_forward`` first: the initial poses are computed from its ``qpos`` on a copy,
  and state frames start once the simulation has computed body poses (as an env does on reset).

**Thread safety.** As in SimPublisher, the thread reads ``mj_data.xpos``/``xquat`` while the simulation may be
stepping in another thread, without a lock. Each frame is taken in one vectorised copy of the two arrays right
after another, so a frame is at worst a mix of two consecutive simulation steps, which is invisible at 60 Hz.
Code that needs exact frames can pass ``fps=0`` (no thread) and call :meth:`MujocoPublisher.publish` itself
after each step.
"""

import logging
import threading
import time
from collections.abc import Iterable
from typing import Any

import mujoco
from rcs_webxr import protocol
from rcs_webxr.scene import (
    DEFAULT_VISIBLE_GEOM_GROUPS,
    SceneExport,
    StatePacker,
    export_scene,
)
from rcs_webxr.server import WebXRServer, get_server
from rcs_webxr.types import SceneManifest

__all__ = ["MujocoPublisher"]

logger = logging.getLogger(__name__)


class MujocoPublisher:
    """Shows a MuJoCo model in the headset and streams its body poses; see the module documentation.

    Args:
        mj_model: the model to show.
        mj_data: the data the poses are read from (``xpos``/``xquat``, i.e. after ``mj_forward``/``mj_step``).
        host: the address of this PC to serve on (SimPublisher's ``host``); only used if the process-wide server
            is not running yet. ``0.0.0.0`` serves on all interfaces.
        no_rendered_objects: names of bodies whose geoms are not shown.
        no_tracked_objects: names of bodies that keep their initial pose.
        visible_geoms_groups: geom groups to show; SimPublisher's default is groups 0 to 4.
        fps: state frames per second; 0 starts no thread (call :meth:`publish` yourself).
        server: the server to publish on instead of the process-wide one.
        port, tls: for the process-wide server if it is created here (default 8443 with TLS).
        **export_kwargs: further keyword arguments of :func:`~rcs_webxr.scene.export_scene`, e.g.
            ``max_texture_size`` or ``max_triangles``.
    """

    def __init__(
        self,
        mj_model: mujoco.MjModel,
        mj_data: mujoco.MjData,
        host: str = "127.0.0.1",
        no_rendered_objects: Iterable[str] | None = None,
        no_tracked_objects: Iterable[str] | None = None,
        visible_geoms_groups: Iterable[int] | None = None,
        *,
        fps: float = 60.0,
        server: WebXRServer | None = None,
        port: int | None = None,
        tls: bool | None = None,
        **export_kwargs: Any,
    ) -> None:
        if fps < 0:
            msg = f"fps must not be negative, got {fps}"
            raise ValueError(msg)
        self.mj_model = mj_model
        self.mj_data = mj_data
        self.host = host
        self.fps = fps
        self.no_rendered_objects = list(no_rendered_objects or [])
        self.no_tracked_objects = list(no_tracked_objects or [])
        self.visible_geoms_groups = list(
            visible_geoms_groups if visible_geoms_groups is not None else DEFAULT_VISIBLE_GEOM_GROUPS
        )
        self.server = server if server is not None else get_server(host, port, tls=tls)

        self.export: SceneExport = export_scene(
            mj_model,
            _kinematics_snapshot(mj_model, mj_data),
            visible_geom_groups=self.visible_geoms_groups,
            no_rendered_objects=self.no_rendered_objects,
            scene_id=self.server.next_scene_id(),
            **export_kwargs,
        )
        logger.debug("exported scene %r:\n%s", self.manifest.name, self.export.report.summary())
        self._packer = StatePacker(self.manifest, no_tracked_objects=self.no_tracked_objects)
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._closed = False
        self.server.publish_scene(self.manifest, {asset.id: asset for asset in self.export.assets})
        self.publish()
        logger.info(
            "publishing scene %r (%d bodies, %d geoms, %d assets) at %s fps",
            self.manifest.name,
            len(self.manifest.bodies),
            len(self.manifest.geoms),
            len(self.manifest.assets),
            fps,
        )
        self.server.announce()

        self._thread: threading.Thread | None = None
        if fps > 0:
            self._thread = threading.Thread(target=self._run, name="rcs_webxr-mj-publisher", daemon=True)
            self._thread.start()

    @property
    def manifest(self) -> SceneManifest:
        """The published scene."""
        return self.export.manifest

    @property
    def scene_id(self) -> int:
        return self.manifest.scene_id

    @property
    def running(self) -> bool:
        """Whether the update thread runs."""
        return self._thread is not None and self._thread.is_alive()

    def publish(self) -> bool:
        """Sends the current body poses of ``mj_data`` once; ``False`` if the scene is no longer current.

        The update thread calls this ``fps`` times per second; call it yourself when ``fps`` is 0.
        """
        with self._lock:
            if self._closed:
                return False
            if not self.mj_data.xquat[0].any():
                return True  # mj_forward has not run yet (all quaternions are zero): nothing to show
            if not self.server.running:
                logger.warning("the rcs_webxr server has stopped; scene %r is no longer updated", self.manifest.name)
                return False
            frame = self._packer.pack(self.mj_data, seq=self._seq)
            self._seq = (self._seq + 1) & protocol.UINT32_MAX
        try:
            self.server.publish_state(frame)
        except ValueError as e:  # another scene was published or the scene was cleared
            logger.warning("scene %r is no longer published (%s); stopping its updates", self.manifest.name, e)
            return False
        return True

    def _run(self) -> None:
        period = 1.0 / self.fps
        next_tick = time.monotonic() + period
        while not self._stop.wait(max(0.0, next_tick - time.monotonic())):
            if not self.publish():
                return
            next_tick += period
            now = time.monotonic()
            if next_tick < now:  # fell behind (e.g. the process was suspended): skip, do not burst
                next_tick = now + period - (now - next_tick) % period

    def close(self) -> None:
        """Stops the updates and removes the scene from the browsers (if it is still the current one).

        Idempotent; the server keeps running.
        """
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join()
        current = self.server.scene
        if current is not None and current.scene_id == self.scene_id:
            self.server.clear_scene()
        logger.info("stopped publishing scene %r", self.manifest.name)

    shutdown = close

    def __enter__(self) -> "MujocoPublisher":
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()


def _kinematics_snapshot(model: mujoco.MjModel, data: mujoco.MjData) -> mujoco.MjData:
    """A copy of ``data``'s configuration with the body poses computed.

    The scene is often published right after the env is created, before anything called ``mj_forward``, when
    ``xpos``/``xquat`` are still zero. Computing the kinematics on a copy gives the initial poses of the current
    ``qpos`` without touching the simulation's data.
    """
    snapshot = mujoco.MjData(model)
    snapshot.qpos[:] = data.qpos
    snapshot.mocap_pos[:] = data.mocap_pos
    snapshot.mocap_quat[:] = data.mocap_quat
    mujoco.mj_kinematics(model, snapshot)
    return snapshot
