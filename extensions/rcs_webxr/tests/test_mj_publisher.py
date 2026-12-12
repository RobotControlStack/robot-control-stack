"""MujocoPublisher with a real server and FakeHeadset clients."""

import inspect
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path

import mujoco
import numpy as np
import pytest
from rcs_webxr import protocol
from rcs_webxr.scene import DEFAULT_VISIBLE_GEOM_GROUPS, export_scene
from rcs_webxr.server import WebXRServer, get_server, reset_server
from rcs_webxr.sim.mj_publisher import MujocoPublisher
from rcs_webxr.testing import FakeHeadset
from rcs_webxr.types import MeshAsset, StateFrame, TextureAsset

MakeServer = Callable[..., WebXRServer]

XML = """
<mujoco model="publisher">
  <asset>
    <mesh name="tet" vertex="0 0 0  0.1 0 0  0 0.1 0  0 0 0.1"/>
    <texture name="checker" type="2d" builtin="checker" width="32" height="32" rgb1="1 1 1" rgb2="0 0 0"/>
    <material name="grid" texture="checker" texrepeat="2 2"/>
  </asset>
  <worldbody>
    <light name="sun" pos="0 0 2" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="1 1 0.1" material="grid" group="0"/>
    <body name="box" pos="0.3 0 0.2">
      <freejoint/>
      <geom name="box" type="box" size="0.05 0.05 0.05" group="1"/>
      <geom name="tet" type="mesh" mesh="tet" group="2"/>
      <geom name="collision" type="sphere" size="0.08" group="3"/>
    </body>
    <body name="frozen" pos="-0.3 0 0.2">
      <freejoint/>
      <geom type="sphere" size="0.05" group="1"/>
    </body>
    <body name="hidden" pos="0 0.3 0.2">
      <freejoint/>
      <geom type="capsule" size="0.02 0.05" group="1"/>
    </body>
  </worldbody>
</mujoco>
"""


@pytest.fixture()
def sim() -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def body_id(model: mujoco.MjModel, name: str) -> int:
    return int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name))


def move_body(model: mujoco.MjModel, data: mujoco.MjData, name: str, pos: tuple[float, float, float]) -> None:
    adr = int(model.jnt_qposadr[model.body_jntadr[body_id(model, name)]])
    data.qpos[adr : adr + 3] = pos
    mujoco.mj_forward(model, data)


def assert_same_asset(got: MeshAsset | TextureAsset, want: MeshAsset | TextureAsset) -> None:
    assert type(got) is type(want)
    assert got.id == want.id
    if isinstance(want, MeshAsset):
        assert isinstance(got, MeshAsset)
        np.testing.assert_array_equal(got.vertices, want.vertices)
        np.testing.assert_array_equal(got.faces, want.faces)
        for a, b in ((got.normals, want.normals), (got.uvs, want.uvs)):
            assert (a is None) == (b is None)
            if a is not None:
                np.testing.assert_array_equal(a, b)
    else:
        assert isinstance(got, TextureAsset)
        assert (got.format, got.width, got.height, got.data) == (want.format, want.width, want.height, want.data)


def wait_state(headset: FakeHeadset, where: Callable[[StateFrame], bool], timeout: float = 5.0) -> StateFrame:
    return headset.wait_for(protocol.State, lambda m: where(m.frame), timeout=timeout).frame


def body_at_x(body: int, x: float) -> Callable[[StateFrame], bool]:
    return lambda f: abs(float(f.poses[body, 0]) - x) < 1e-6


@pytest.fixture()
def publishers() -> Iterator[list[MujocoPublisher]]:
    made: list[MujocoPublisher] = []
    yield made
    for publisher in made:
        publisher.close()


def test_signature_is_simpub_compatible():
    params = list(inspect.signature(MujocoPublisher).parameters.values())
    positional = [p.name for p in params if p.kind is inspect.Parameter.POSITIONAL_OR_KEYWORD]
    assert positional == [
        "mj_model",
        "mj_data",
        "host",
        "no_rendered_objects",
        "no_tracked_objects",
        "visible_geoms_groups",
    ]
    assert inspect.signature(MujocoPublisher).parameters["host"].default == "127.0.0.1"


def test_example_script_call(sim, web_root: Path, cert_dir: Path, capsys: pytest.CaptureFixture[str]):
    """franka.py, yam.py and rizon.py: ``MujocoPublisher(sim.model, sim.data, MQ3_ADDR, visible_geoms_groups=...)``
    without keeping the object; the shared server is created on ``MQ3_ADDR`` and the scene keeps updating."""
    model, data = sim
    get_server("127.0.0.1", 0, tls=False, web_root=web_root, cert_dir=cert_dir)
    MujocoPublisher(model, data, "127.0.0.1", visible_geoms_groups=list(range(1, 3)))
    server = get_server()
    assert server.host == "127.0.0.1"
    out = capsys.readouterr().out
    assert out.count(f"Open {server.url} in the headset browser.") == 1
    with FakeHeadset(server) as headset:
        manifest = headset.wait_for_scene()
        assert {"box", "tet"} <= {g.name for g in manifest.geoms}
        assert not {"floor", "collision"} & {g.name for g in manifest.geoms}
        move_body(model, data, "box", (0.5, 0.0, 0.2))
        frame = wait_state(headset, lambda f: abs(f.poses[body_id(model, "box"), 0] - 0.5) < 1e-6)
        assert frame.scene_id == manifest.scene_id
    # the next publisher on the same server does not print the URL again
    publisher = MujocoPublisher(model, data, "127.0.0.1", fps=0)
    assert capsys.readouterr().out == ""
    publisher.close()
    reset_server()  # stops the orphaned publisher's thread: its scene is gone, so it ends on its own
    deadline = time.monotonic() + 5
    while any(t.name == "rcs_webxr-mj-publisher" for t in threading.enumerate()) and time.monotonic() < deadline:
        time.sleep(0.01)
    assert not any(t.name == "rcs_webxr-mj-publisher" for t in threading.enumerate())


def test_client_reconstructs_manifest_and_assets(sim, make_server: MakeServer, publishers):
    model, data = sim
    server = make_server()
    with FakeHeadset(server) as early:
        publisher = MujocoPublisher(model, data, server=server, max_texture_size=16)
        publishers.append(publisher)
        expected = export_scene(
            model,
            data,
            visible_geom_groups=DEFAULT_VISIBLE_GEOM_GROUPS,
            scene_id=publisher.scene_id,
            max_texture_size=16,
        )
        assert publisher.visible_geoms_groups == [0, 1, 2, 3, 4]
        for headset in (early, FakeHeadset(server)):  # connected before and after publishing
            with headset:
                manifest = headset.wait_for_scene(publisher.scene_id)
                assert manifest == expected.manifest == publisher.manifest
                assert len(expected.assets) == 2  # the mesh and the (downsampled) texture
                for asset in expected.assets:
                    assert_same_asset(headset.assets[asset.id], asset)
                wait_state(headset, lambda f: f.scene_id == publisher.scene_id)
                assert not headset.errors
        assert server.mode == "simulation"


def test_state_follows_bodies_and_respects_no_tracked_objects(sim, make_server: MakeServer, publishers):
    model, data = sim
    server = make_server()
    publisher = MujocoPublisher(
        model,
        data,
        "127.0.0.1",
        ["hidden"],
        ["frozen"],
        [1],
        fps=200,
        server=server,
    )
    publishers.append(publisher)
    box, frozen, hidden = (body_id(model, n) for n in ("box", "frozen", "hidden"))
    with FakeHeadset(server) as headset:
        manifest = headset.wait_for_scene()
        assert [b.name for b in manifest.bodies] == ["world", "box", "frozen", "hidden"]
        assert {g.body for g in manifest.geoms} == {box, frozen}  # "hidden" has no geoms, group 2/3 are filtered
        initial_frozen = manifest.bodies[frozen].pos
        for x in (0.4, 0.6):
            move_body(model, data, "box", (x, 0.1, 0.25))
            move_body(model, data, "frozen", (x, -0.5, 0.25))
            frame = wait_state(headset, body_at_x(box, x))
            np.testing.assert_allclose(frame.poses[box, :3], (x, 0.1, 0.25), atol=1e-6)
            np.testing.assert_allclose(frame.poses[box, 3:], (0.0, 0.0, 0.0, 1.0), atol=1e-6)
            np.testing.assert_allclose(frame.poses[frozen, :3], initial_frozen, atol=1e-6)
            np.testing.assert_allclose(frame.poses[hidden, :3], data.xpos[hidden], atol=1e-6)
        seqs = [m.frame.seq for m in headset.received(protocol.State)]
        assert seqs == sorted(seqs)


def test_rate_is_close_to_fps(sim, make_server: MakeServer, publishers):
    model, data = sim
    server = make_server()
    published: list[float] = []
    original = server.publish_state

    def record(frame: StateFrame) -> None:
        published.append(time.monotonic())
        original(frame)

    server.publish_state = record  # type: ignore[method-assign]
    publisher = MujocoPublisher(model, data, server=server, fps=50)
    publishers.append(publisher)
    time.sleep(0.5)
    publisher.close()
    count = len(published)
    assert 15 <= count <= 30  # 1 at construction + ~25 ticks in 0.5 s, with slack for a loaded machine
    gaps = np.diff(published[1:])
    assert abs(float(np.mean(gaps)) - 0.02) < 0.006


def test_reconnect_with_cached_assets_gets_no_asset_frames(sim, make_server: MakeServer, publishers):
    model, data = sim
    server = make_server()
    publishers.append(MujocoPublisher(model, data, server=server))
    with FakeHeadset(server) as headset:
        headset.wait_for_scene()
        assert len(headset.received(protocol.Asset)) == 2
        mark = headset.mark()
        headset.reconnect()
        assert len(headset.cached_asset_ids()) == 2
        headset.wait_for(protocol.SceneEnd, since=mark)
        headset.wait_for(protocol.State, since=mark)
        new = headset.messages[mark:]
        assert not [m for m in new if isinstance(m, protocol.Asset)]
        assert [type(m) for m in new if not isinstance(m, protocol.State | protocol.Ping)][:4] == [
            protocol.Welcome,
            protocol.Status,
            protocol.SceneBegin,
            protocol.SceneEnd,
        ]


def test_close_stops_frames_and_clears_scene(sim, make_server: MakeServer):
    model, data = sim
    server = make_server()
    with FakeHeadset(server) as headset:
        with MujocoPublisher(model, data, server=server, fps=100) as publisher:
            assert publisher.running
            manifest = headset.wait_for_scene()
            headset.wait_for(protocol.State)
        assert not publisher.running
        headset.wait_for(protocol.SceneClear, lambda m: m.scene_id == manifest.scene_id)
        assert server.scene is None
        count = len(headset.received(protocol.State))
        time.sleep(0.1)
        assert len(headset.received(protocol.State)) == count
        publisher.close()  # idempotent
        assert headset.cleared_scenes == [manifest.scene_id]
        assert publisher.publish() is False


def test_close_does_not_clear_a_newer_scene(sim, make_server: MakeServer, publishers, caplog):
    model, data = sim
    server = make_server()
    first = MujocoPublisher(model, data, server=server, fps=100)
    second = MujocoPublisher(model, data, server=server, fps=0)
    publishers.append(second)
    assert second.scene_id != first.scene_id
    deadline = time.monotonic() + 5
    while first.running and time.monotonic() < deadline:  # its scene was replaced: the thread ends by itself
        time.sleep(0.01)
    assert not first.running
    assert "no longer published" in caplog.text
    first.close()
    assert server.scene == second.manifest
    assert second.publish() is True


def test_manual_publish_without_thread(sim, make_server: MakeServer, publishers):
    model, data = sim
    server = make_server()
    publisher = MujocoPublisher(model, data, server=server, fps=0)
    publishers.append(publisher)
    assert not publisher.running
    with FakeHeadset(server) as headset:
        headset.wait_for_scene()
        first = headset.wait_for(protocol.State).frame
        move_body(model, data, "box", (0.7, 0.0, 0.2))
        assert publisher.publish()
        frame = wait_state(headset, lambda f: f.seq > first.seq)
        assert frame.poses[body_id(model, "box"), 0] == pytest.approx(0.7)


def test_close_from_the_publisher_thread(sim, make_server: MakeServer):
    model, data = sim
    server = make_server()
    publisher = MujocoPublisher(model, data, server=server, fps=0)
    thread = threading.Thread(target=publisher.close, name="rcs_webxr-test-close")
    publisher._thread = thread  # close() called from its own update thread must not join itself
    thread.start()
    thread.join(5)
    assert not thread.is_alive()
    assert server.scene is None


def test_invalid_fps(sim, make_server: MakeServer):
    model, data = sim
    with pytest.raises(ValueError, match="fps"):
        MujocoPublisher(model, data, server=make_server(), fps=-1)


def test_data_before_mj_forward(make_server: MakeServer, publishers):
    """As in franka.py: published right after the env is created, before anything ran mj_forward."""
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    move_body(model, data, "box", (0.4, 0.0, 0.2))
    data.xpos[:] = 0.0
    data.xquat[:] = 0.0  # what a fresh, never stepped MjData holds
    server = make_server()
    publisher = MujocoPublisher(model, data, server=server, fps=0)
    publishers.append(publisher)
    box = body_id(model, "box")
    assert publisher.manifest.bodies[box].pos == pytest.approx((0.4, 0.0, 0.2))
    assert publisher.manifest.bodies[box].rot == pytest.approx((0.0, 0.0, 0.0, 1.0))
    assert not data.xquat.any()  # the simulation's data is not touched
    with FakeHeadset(server) as headset:
        headset.wait_for_scene()
        assert publisher.publish()  # nothing to send yet
        mujoco.mj_forward(model, data)
        assert publisher.publish()
        frame = headset.wait_for(protocol.State).frame
        assert frame.seq == 0
        np.testing.assert_allclose(frame.poses[box, :3], (0.4, 0.0, 0.2), atol=1e-6)
