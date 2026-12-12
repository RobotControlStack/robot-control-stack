"""The real server over TLS with FakeHeadset clients and a MetaQuest3 device."""

import http.client
import threading
import time
from collections.abc import Callable, Iterator

import numpy as np
import pytest
from rcs.operator.controller_data import ControllerData
from rcs_webxr import _examples, protocol
from rcs_webxr.server import WebXRServer
from rcs_webxr.testing import FakeHeadset, HandshakeRejected
from rcs_webxr.types import (
    BodySpec,
    MeshAsset,
    SceneManifest,
    StateFrame,
    StatusInfo,
    TextureAsset,
)
from rcs_webxr.xr_device.meta_quest3 import COMMAND_HAPTICS, MetaQuest3
from webxr_helpers import insecure_client_context

MakeServer = Callable[..., WebXRServer]


@pytest.fixture()
def server(make_server: MakeServer) -> WebXRServer:
    return make_server(tls=True)


@pytest.fixture()
def device(server: WebXRServer) -> Iterator[MetaQuest3]:
    quest = MetaQuest3("RCSNode", server=server)
    yield quest
    quest.disconnect()


def poll(fn: Callable[[], object], timeout: float = 5.0) -> object:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = fn()
        if value:
            return value
        time.sleep(0.002)
    pytest.fail("condition not met in time")


def read_data(device: MetaQuest3, where: Callable[[ControllerData], bool]) -> ControllerData:
    def check() -> ControllerData | None:
        data = device.get_controller_data()
        return data if data is not None and where(data) else None

    result = poll(check)
    assert isinstance(result, ControllerData)
    return result


def latest(device: MetaQuest3) -> ControllerData:
    """The next controller data the device returns (waiting while it returns None)."""
    result = poll(device.get_controller_data)
    assert isinstance(result, ControllerData)
    return result


def scene_assets() -> dict[str, MeshAsset | TextureAsset]:
    assets: list[MeshAsset | TextureAsset] = [_examples.mesh_tetrahedron(), _examples.texture_png()]
    return {asset.id: asset for asset in assets}


# ---------------------------------------------------------------------------------------------------------------
# handshake and roles
# ---------------------------------------------------------------------------------------------------------------


def test_handshake_and_controller_data(server: WebXRServer, device: MetaQuest3):
    with FakeHeadset(server) as headset:
        assert headset.url.startswith("wss://")
        assert headset.role == "operator"
        assert device.wait_for_connection(5)
        headset.enter_xr()
        headset.hold_trigger("right")
        first = latest(device)
        assert first.right.index_trigger == 0.0  # released once after the hold of "not connected"
        headset.move_hand("right", [(0.3, -0.2, 1.0 + 0.01 * i) for i in range(10)], rate=200)
        data = read_data(device, lambda d: d.right.pos[2] > 1.085)
        assert data.right.index_trigger == 1.0
        assert data.right.pos == pytest.approx((0.3, -0.2, 1.09))
        assert data.seq >= 10


def test_version_mismatch_closes_with_4001(server: WebXRServer):
    headset = FakeHeadset(server, protocol_version=protocol.PROTOCOL_VERSION + 1, connect=False)
    with pytest.raises(HandshakeRejected) as info:
        headset.connect()
    assert info.value.code == protocol.CLOSE_VERSION_MISMATCH
    assert info.value.reason == protocol.version_mismatch_reason(
        protocol.PROTOCOL_VERSION, protocol.PROTOCOL_VERSION + 1
    )


@pytest.mark.parametrize(
    "first",
    [
        protocol.encode(protocol.Ping(seq=0, time=0.0)),
        '{"type":"hello","protocol_version":1}',
        "[]",
        b"\x00\x01",
    ],
)
def test_bad_first_message_closes_with_4000(server: WebXRServer, device: MetaQuest3, first: str | bytes):
    headset = FakeHeadset(server, connect=False)
    headset.open()
    headset.start_receiving()
    try:
        headset.send_raw(first)
        code, _ = headset.wait_closed()
        assert code == protocol.CLOSE_PROTOCOL_ERROR
        assert not device.connected
    finally:
        headset.close()


def test_roles_and_takeover(server: WebXRServer, device: MetaQuest3):
    with (
        FakeHeadset(server, device_name="Quest2") as other,
        FakeHeadset(server, role="viewer") as viewer,
        FakeHeadset(server) as first,
    ):
        assert (other.role, viewer.role, first.role) == ("viewer", "viewer", "operator")
        assert device.wait_for_connection(5)
        first.enter_xr()
        first.set_hand("left", pos=(0.1, 0.1, 0.1))
        read_data(device, lambda d: d.left.pos == (0.1, 0.1, 0.1))
        # viewers' input is ignored
        for viewer_like in (other, viewer):
            viewer_like.set_hand("left", pos=(0.9, 0.9, 0.9))
            viewer_like.ping()
            viewer_like.wait_until(lambda h: h.rtts)
        data = device.get_controller_data()
        assert data is not None
        assert data.left.pos == (0.1, 0.1, 0.1)
        # a reloaded page of the same device takes over
        with FakeHeadset(server) as second:
            assert second.role == "operator"
            assert first.wait_closed() == (protocol.CLOSE_REPLACED, f"replaced by client {second.client_id}")
            assert device.connected
            assert device.get_controller_data() is None  # the new page has sent nothing yet
            second.enter_xr()
            second.set_hand("left", pos=(0.2, 0.2, 0.2))
            read_data(device, lambda d: d.left.pos == (0.2, 0.2, 0.2))
        poll(lambda: not device.connected)
        assert device.get_controller_data() is None
        assert viewer.connected  # viewers are not promoted and stay connected
        assert other.connected


def test_reconnect_and_disconnect_mid_motion(server: WebXRServer, device: MetaQuest3):
    headset = FakeHeadset(server)
    try:
        assert device.wait_for_connection(5)
        headset.enter_xr()
        headset.hold_trigger("right")
        headset.hold_trigger("right")
        read_data(device, lambda d: d.right.index_trigger == 1.0)
        headset.close()  # the connection drops while the trigger is held
        poll(lambda: not device.connected)
        assert device.get_controller_data() is None
        headset.reconnect()
        assert device.wait_for_connection(5)
        headset.enter_xr()
        headset.move_hand("right", [(0.5, 0.0, 1.0), (0.5, 0.0, 1.01)], rate=200)
        jumped = latest(device)
        assert jumped.right.index_trigger == 0.0  # the robot does not jump to the new pose
        read_data(device, lambda d: d.right.index_trigger == 1.0)
    finally:
        headset.close()


def test_stale_input_and_menu_hold(server: WebXRServer, device: MetaQuest3):
    with FakeHeadset(server) as headset:
        device.wait_for_connection(5)
        headset.enter_xr()
        headset.hold_trigger("left")
        headset.hold_trigger("left")
        read_data(device, lambda d: d.left.index_trigger == 1.0)
        time.sleep(device.stale_input_timeout + 0.1)
        assert device.get_controller_data() is None
        headset.send_input()
        assert latest(device).left.index_trigger == 0.0
        assert latest(device).left.index_trigger == 1.0
        headset.open_menu()
        poll(lambda: device.hold_reason() is not None)
        assert latest(device).left.index_trigger == 0.0
        headset.send_input()
        assert latest(device).left.index_trigger == 0.0
        headset.close_menu()
        poll(lambda: device.hold_reason() is None)
        headset.send_input()
        assert latest(device).left.index_trigger == 0.0
        assert latest(device).left.index_trigger == 1.0


def test_report_reaches_operator_and_viewers(server: WebXRServer, device: MetaQuest3):
    with FakeHeadset(server) as operator, FakeHeadset(server, role="viewer") as viewer:
        device.wait_for_connection(5)
        device.report(recording=True, command="start", text="episode 1")
        expected = StatusInfo(recording=True, last_command="start", text="episode 1")
        for headset in (operator, viewer):
            headset.wait_until(lambda h: h.status == expected)
        operator.wait_until(lambda h: h.haptics)
        assert operator.haptics == [COMMAND_HAPTICS["start"]]
        device.report(recording=False, command="success")
        operator.wait_until(lambda h: len(h.haptics) == 2)
        assert operator.haptics[1].pulses == 2
        viewer.ping()
        viewer.wait_until(lambda h: h.rtts and h.status is not None and not h.status.recording)
        assert viewer.haptics == []


# ---------------------------------------------------------------------------------------------------------------
# static files over HTTPS
# ---------------------------------------------------------------------------------------------------------------


def https_get(server: WebXRServer, path: str) -> tuple[int, str, bytes]:
    conn = http.client.HTTPSConnection("127.0.0.1", server.port, context=insecure_client_context(), timeout=5)
    try:
        conn.request("GET", path)
        response = conn.getresponse()
        return response.status, response.getheader("Content-Type") or "", response.read()
    finally:
        conn.close()


def test_static_files_over_https(server: WebXRServer):
    status, ctype, body = https_get(server, "/")
    assert (status, ctype) == (200, "text/html; charset=utf-8")
    assert b"RCS WebXR" in body
    assert https_get(server, "/assets/app-1234.js")[:2] == (200, "text/javascript; charset=utf-8")
    for path in ("/../secret.txt", "/assets/%2e%2e/%2e%2e/secret.txt", "/%2e%2e%2fsecret.txt", "/nope.js"):
        status, _, body = https_get(server, path)
        assert status == 404
        assert b"secret" not in body


# ---------------------------------------------------------------------------------------------------------------
# scene state for late joiners and slow clients
# ---------------------------------------------------------------------------------------------------------------


def test_late_joiner_gets_status_windows_scene_and_state_in_order(server: WebXRServer):
    manifest = _examples.manifest()
    windows = _examples.example_messages()["video_windows"]
    assert isinstance(windows, protocol.VideoWindows)
    status = StatusInfo(recording=True, last_command="start", text="")
    server.publish_status(status)
    server.publish_video_windows(windows.windows)
    server.publish_scene(manifest, scene_assets())
    frame = _examples.state_frame()
    server.publish_state(frame)
    with FakeHeadset(server, role="viewer") as headset:
        headset.wait_for_scene(manifest.scene_id)
        headset.wait_for(protocol.State)
        types = [msg.TYPE for msg in headset.messages if not isinstance(msg, protocol.Ping)]
        assert types == ["welcome", "status", "video_windows", "scene_begin", "asset", "asset", "scene_end", "state"]
        assert headset.welcome is not None
        assert headset.welcome.mode == "simulation"
        assert headset.status == status
        assert headset.video_windows == windows.windows
        assert headset.scene == manifest
        assert headset.assets == scene_assets()
        assert headset.latest_state == frame


def big_manifest(bodies: int) -> SceneManifest:
    specs = [BodySpec(name="world", parent=-1, pos=(0, 0, 0), rot=(0, 0, 0, 1))]
    specs += [BodySpec(name=f"b{i}", parent=0, pos=(0, 0, 0), rot=(0, 0, 0, 1)) for i in range(1, bodies)]
    return SceneManifest(
        scene_id=1,
        name="big",
        center=(0, 0, 0),
        extent=1.0,
        bodies=tuple(specs),
        geoms=(),
        materials=(),
        lights=(),
        assets=(),
    )


def test_slow_client_drops_state_and_never_blocks(server: WebXRServer, device: MetaQuest3):
    """A viewer that stops reading misses state frames; the sender and the operator's input do not wait."""
    manifest = big_manifest(2000)  # 56 kB per state frame
    server.publish_scene(manifest, {})
    latencies: list[float] = []
    server.on_message(protocol.Input, lambda _c, m: latencies.append(time.time() - m.timestamp))
    poses = np.zeros((2000, 7), dtype=np.float32)
    poses[:, 6] = 1.0
    with FakeHeadset(server) as operator, FakeHeadset(server, role="viewer") as slow:
        slow.wait_for_scene(1)
        operator.wait_for_scene(1)
        device.wait_for_connection(5)
        operator.enter_xr()
        slow.pause_reading()
        stop = threading.Event()
        publish_times: list[float] = []

        def simulate() -> None:
            seq = 0
            while not stop.is_set():
                start = time.perf_counter()
                server.publish_state(StateFrame(scene_id=1, seq=seq, sim_time=seq / 500, poses=poses))
                publish_times.append(time.perf_counter() - start)
                seq += 1
                time.sleep(0.002)

        sim = threading.Thread(target=simulate, name="rcs_webxr-test-sim")
        sim.start()
        try:
            sent = operator.stream(1.0, rate=90)
        finally:
            stop.set()
            sim.join()
        poll(lambda: len(latencies) >= sent)
        info = {c.client_id: c for c in server.clients()}
        slow_info = info[slow.client_id]  # type: ignore[index]
        total = len(publish_times)
        assert total > 100
        assert slow_info.state_frames_dropped > total / 2  # most frames were dropped for the slow viewer
        # generous bounds for a loaded machine: blocking on the slow viewer would take seconds
        assert max(publish_times) < 0.1  # the simulation never waits for a browser
        latencies.sort()
        assert latencies[len(latencies) // 2] < 0.05  # median input latency
        assert latencies[-1] < 0.5  # and the worst case is bounded
        operator.wait_until(lambda h: h.latest_state is not None and h.latest_state.seq == total - 1)
        slow.resume_reading()
        last = total - 1
        slow.wait_until(lambda h: h.latest_state is not None and h.latest_state.seq == last, timeout=10)
        seqs = [frame.seq for frame in slow.states]
        assert seqs == sorted(seqs)
        assert len(seqs) < total / 2
