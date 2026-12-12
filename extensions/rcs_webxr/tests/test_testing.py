"""FakeHeadset against the real server."""

import dataclasses
import itertools
import threading
from collections.abc import Callable, Iterator

import pytest
from rcs.operator.controller_data import ControllerData, PoseData
from rcs_webxr import _examples, protocol
from rcs_webxr.server import ClientInfo, WebXRServer
from rcs_webxr.testing import (
    FakeHeadset,
    HandshakeRejected,
    _ws_url,
    neutral_controller_data,
    trajectory,
)
from rcs_webxr.types import MeshAsset, StatusInfo, TextureAsset
from websockets.sync.server import ServerConnection, serve
from webxr_helpers import wait_until

MakeServer = Callable[..., WebXRServer]


def scene_assets() -> dict[str, MeshAsset | TextureAsset]:
    assets: list[MeshAsset | TextureAsset] = [_examples.mesh_tetrahedron(), _examples.texture_png()]
    return {asset.id: asset for asset in assets}


@pytest.fixture()
def tls_server(make_server: MakeServer) -> WebXRServer:
    return make_server(tls=True)


def collect(server: WebXRServer, msg_type: type[protocol.Message]) -> list[protocol.Message]:
    got: list[protocol.Message] = []
    server.on_message(msg_type, lambda _c, m: got.append(m))
    return got


def test_handshake_over_tls(tls_server: WebXRServer):
    with FakeHeadset(tls_server) as headset:
        assert headset.url == f"wss://127.0.0.1:{tls_server.port}/ws"
        assert headset.connected
        assert headset.role == "operator"
        assert headset.welcome is not None
        assert headset.client_id == headset.welcome.client_id
        status = headset.wait_for(protocol.Status)
        assert status.status == StatusInfo(recording=False, last_command=None, text="")
        assert headset.status == status.status
    assert not headset.connected
    assert headset.close_code == 1000


def test_viewer_and_page_url(make_server: MakeServer):
    server = make_server()
    with FakeHeadset(server.url, role="viewer", device_name="Desk", xr_available=False) as headset:
        assert headset.role == "viewer"
        info = server.clients()[0]
        assert (info.device_name, info.xr_available) == ("Desk", False)


def test_ws_url_variants():
    assert _ws_url("https://10.0.0.2:8443/") == "wss://10.0.0.2:8443/ws"
    assert _ws_url("http://localhost:9000") == "ws://localhost:9000/ws"
    assert _ws_url("ws://localhost:9000/ws?x=1") == "ws://localhost:9000/ws"
    assert _ws_url("wss://h:1") == "wss://h:1/ws"
    server = WebXRServer("0.0.0.0", 8443)
    assert _ws_url(server) == "wss://127.0.0.1:8443/ws"
    assert _ws_url(WebXRServer("::1", 8000, tls=False)) == "ws://[::1]:8000/ws"


def test_version_mismatch_is_rejected(make_server: MakeServer):
    server = make_server()
    headset = FakeHeadset(server, protocol_version=protocol.PROTOCOL_VERSION + 1, connect=False)
    with pytest.raises(HandshakeRejected) as info:
        headset.connect()
    assert info.value.code == protocol.CLOSE_VERSION_MISMATCH
    assert "protocol version mismatch" in info.value.reason
    assert not headset.connected
    assert headset.close_code == protocol.CLOSE_VERSION_MISMATCH


def test_open_and_send_raw(make_server: MakeServer):
    server = make_server()
    headset = FakeHeadset(server, connect=False)
    headset.open()
    with pytest.raises(RuntimeError, match="already connected"):
        headset.open()
    headset.start_receiving()
    headset.start_receiving()  # once is enough
    headset.send_raw("{}")
    assert headset.wait_closed() == (protocol.CLOSE_PROTOCOL_ERROR, "missing_field: message: missing field 'type'")
    with pytest.raises(ConnectionError, match="closed"):
        headset.wait_for(protocol.Status, timeout=0.1)
    headset.close()
    with pytest.raises(RuntimeError, match="not connected"):
        headset.send_raw("{}")


def test_wait_closed_times_out(make_server: MakeServer):
    server = make_server()
    with FakeHeadset(server) as headset:
        with pytest.raises(TimeoutError):
            headset.wait_closed(0.05)
        with pytest.raises(TimeoutError):
            headset.wait_for(protocol.Haptic, timeout=0.05)
        with pytest.raises(TimeoutError):
            headset.wait_until(lambda h: h.haptics, timeout=0.05)


def test_records_status_haptic_windows_scene_and_state(tls_server: WebXRServer):
    server = tls_server
    manifest = _examples.manifest()
    with FakeHeadset(server) as headset:
        headset.wait_for(protocol.Status)
        status = StatusInfo(recording=True, last_command="start", text="recording")
        server.publish_status(status)
        haptic = _examples.example_messages()["haptic"]
        assert isinstance(haptic, protocol.Haptic)
        server.send_haptic(haptic)
        windows = _examples.example_messages()["video_windows"]
        assert isinstance(windows, protocol.VideoWindows)
        server.publish_video_windows(windows.windows)
        server.publish_scene(manifest, scene_assets())
        frame = _examples.state_frame()
        server.publish_state(frame)
        assert headset.wait_for_scene(7) == manifest
        headset.wait_until(lambda h: h.latest_state is not None)
        assert headset.latest_state == frame
        assert headset.status == status
        assert headset.haptics == [haptic.haptic]
        assert headset.video_windows == windows.windows
        assert set(headset.assets) == set(manifest.assets)
        assert headset.assets == scene_assets()
        assert headset.scenes == [manifest]
        server.clear_scene()
        headset.wait_until(lambda h: h.cleared_scenes)
        assert headset.scene is None
        assert [m.TYPE for m in headset.received(protocol.Message)][:3] == ["welcome", "status", "status"]
        assert headset.errors == []


def test_reconnect_announces_cached_assets(make_server: MakeServer):
    server = make_server()
    manifest = _examples.manifest()
    server.publish_scene(manifest, scene_assets())
    with FakeHeadset(server, cached_assets=["0" * 64]) as headset:
        headset.wait_for_scene()
        assert len(headset.received(protocol.Asset)) == 2
        assert headset.cached_asset_ids() == ("0" * 64, *manifest.assets)
        old_client = headset.client_id
        mark = headset.mark()
        headset.reconnect()
        assert headset.client_id != old_client
        headset.wait_for(protocol.SceneEnd, since=mark)
        assert len(headset.received(protocol.Asset)) == 2  # nothing sent again


def test_auto_pong_and_own_ping(make_server: MakeServer):
    server = make_server(ping_interval=0.02)
    with FakeHeadset(server) as headset:
        headset.wait_for(protocol.Ping)
        wait_until(lambda: server.clients()[0].rtt is not None)
        headset.ping()
        headset.ping()
        headset.wait_until(lambda h: len(h.rtts) == 2)
        pongs = headset.received(protocol.Pong)
        assert [p.seq for p in pongs] == [0, 1]


def test_without_auto_pong_server_measures_nothing(make_server: MakeServer):
    server = make_server(ping_interval=0.02)
    with FakeHeadset(server, auto_pong=False) as headset:
        headset.wait_until(lambda h: len(h.received(protocol.Ping)) >= 3)
        assert server.clients()[0].rtt is None


def test_input_helpers(make_server: MakeServer):
    server = make_server()
    inputs = collect(server, protocol.Input)
    times = iter(float(t) for t in range(1000, 2000))
    with FakeHeadset(server, clock=lambda: next(times)) as headset:
        sent = headset.send_input()
        assert sent.seq == 0
        assert sent == dataclasses.replace(neutral_controller_data(), timestamp=sent.timestamp)
        headset.hold_trigger("right")
        headset.hold_trigger("left", "hand_trigger", 0.5)
        headset.release_trigger("right")
        headset.set_hand("left", tracked=False, send=False)
        headset.press_button("A", frames=2, rate=500)
        headset.set_buttons(X=True)
        last = headset.move_hand("right", trajectory((0.3, -0.2, 1.0), (0.4, -0.2, 1.0), 3), rate=500)
        headset.move_hand("left", [((0.1, 0.1, 0.1), (0.0, 0.0, 1.0, 0.0))], rate=500)
        count = headset.stream(0.02, rate=500)
        custom = dataclasses.replace(neutral_controller_data(), seq=99)
        headset.send_input(custom)
        total = 1 + 3 + 3 + 1 + 3 + 1 + count + 1
        wait_until(lambda: len(inputs) == total)
    datas = [m.to_controller_data() for m in inputs if isinstance(m, protocol.Input)]
    assert [d.seq for d in datas] == list(range(total))
    assert all(a.timestamp < b.timestamp for a, b in itertools.pairwise(datas))
    assert datas[1].right.index_trigger == 1.0
    assert datas[2].left.hand_trigger == 0.5
    assert datas[3].right.index_trigger == 0.0
    assert [d.buttons.A for d in datas[4:7]] == [True, True, False]
    assert not datas[4].left.tracked
    assert datas[7].buttons.X
    assert [d.right.pos for d in datas[8:11]] == [(0.3, -0.2, 1.0), (0.35, -0.2, 1.0), (0.4, -0.2, 1.0)]
    assert last.right.pos == (0.4, -0.2, 1.0)
    assert datas[11].left.pos == (0.1, 0.1, 0.1)
    assert datas[11].left.rot == (0.0, 0.0, 1.0, 0.0)
    assert isinstance(datas[-1], ControllerData)
    assert datas[-1].seq == total - 1  # the seq of the connection, not of the data passed in


def test_session_and_alignment_helpers(make_server: MakeServer):
    server = make_server()
    sessions = collect(server, protocol.Session)
    alignments = collect(server, protocol.Alignment)
    with FakeHeadset(server) as headset:
        headset.enter_xr()
        headset.hide()
        headset.show()
        headset.open_menu()
        headset.close_menu()
        headset.tracking_reset()
        headset.acknowledge_reset("realign")
        headset.exit_xr()
        headset.send_alignment(PoseData(pos=(1, 2, 3), rot=(0, 0, 0, 1)), method="offset", persistent=False)
        wait_until(lambda: len(sessions) == 8 and alignments)
    events = [m.event for m in sessions if isinstance(m, protocol.Session)]
    assert events == [
        "xr_entered",
        "hidden",
        "visible",
        "menu_opened",
        "menu_closed",
        "tracking_reset",
        "reset_acknowledged",
        "xr_exited",
    ]
    ack = sessions[6]
    assert isinstance(ack, protocol.Session)
    assert ack.reset_answer == "realign"
    alignment = alignments[0]
    assert isinstance(alignment, protocol.Alignment)
    assert alignment.alignment.robot_pose.pos == (1.0, 2.0, 3.0)
    assert alignment.alignment.method == "offset"
    assert alignment.alignment.persistent is False


def test_server_side_close_is_recorded(make_server: MakeServer):
    server = make_server()
    first = FakeHeadset(server)
    second = FakeHeadset(server)
    try:
        assert first.wait_closed() == (protocol.CLOSE_REPLACED, f"replaced by client {second.client_id}")
        assert not first.connected
    finally:
        first.close()
        second.close()


def test_pause_reading(make_server: MakeServer):
    server = make_server()
    with FakeHeadset(server) as headset:
        headset.wait_for(protocol.Status)
        headset.pause_reading()
        server.publish_status(StatusInfo(recording=False, last_command=None, text="later"))
        with pytest.raises(TimeoutError):
            headset.wait_until(lambda h: len(h.statuses) == 2, timeout=0.1)
        headset.resume_reading()
        headset.wait_until(lambda h: len(h.statuses) == 2)


def test_trajectory():
    assert trajectory((0, 0, 0), (1, 2, 3), 2) == [(0, 0, 0), (1, 2, 3)]
    with pytest.raises(ValueError, match="at least 2"):
        trajectory((0, 0, 0), (1, 1, 1), 1)


@pytest.fixture()
def scripted_server() -> Iterator[Callable[[list[str | bytes]], str]]:
    """A bare WebSocket server that answers hello with the given frames, for misbehaving servers."""
    servers = []

    def make(frames: list[str | bytes]) -> str:
        def handler(ws: ServerConnection) -> None:
            ws.recv()
            for frame in frames:
                ws.send(frame)
            ws.recv()  # until the client closes

        server = serve(handler, "127.0.0.1", 0)
        thread = threading.Thread(target=server.serve_forever, name="rcs_webxr-test-scripted")
        thread.start()
        servers.append((server, thread))
        return f"ws://127.0.0.1:{server.socket.getsockname()[1]}/ws"

    yield make
    for server, thread in servers:
        server.shutdown()
        thread.join(5)


def welcome_frame() -> str:
    msg = _examples.example_messages()["welcome"]
    frame = protocol.encode(msg)
    assert isinstance(frame, str)
    return frame


def test_server_not_sending_welcome_first(scripted_server: Callable[[list[str | bytes]], str]):
    url = scripted_server(['{"type":"scene_end","scene_id":1}'])
    headset = FakeHeadset(url, connect=False)
    with pytest.raises(protocol.ProtocolError, match="expected welcome, got scene_end"):
        headset.connect()
    assert not headset.connected


def test_invalid_frame_from_server_is_reported(scripted_server: Callable[[list[str | bytes]], str]):
    url = scripted_server([welcome_frame(), "not json"])
    with FakeHeadset(url) as headset:
        code, reason = headset.wait_closed()
        assert code == protocol.CLOSE_PROTOCOL_ERROR
        assert reason.startswith("malformed")
        assert headset.errors and headset.errors[0].startswith("malformed")


def test_incomplete_scene_is_reported(scripted_server: Callable[[list[str | bytes]], str]):
    manifest = _examples.manifest()
    begin = protocol.encode(protocol.SceneBegin(manifest=manifest))
    end = protocol.encode(protocol.SceneEnd(scene_id=manifest.scene_id))
    other_end = protocol.encode(protocol.SceneEnd(scene_id=99))
    url = scripted_server([welcome_frame(), other_end, begin, end])
    with FakeHeadset(url) as headset:
        headset.wait_until(lambda h: len(h.errors) == 2)
        assert headset.errors[0] == "scene_end 99 without a matching scene_begin"
        assert "assets are missing" in headset.errors[1]
        assert headset.scene is None


def test_handshake_timeout(scripted_server: Callable[[list[str | bytes]], str]):
    url = scripted_server([])
    headset = FakeHeadset(url, connect=False, timeout=0.1)
    with pytest.raises(TimeoutError):
        headset.connect()
    assert not headset.connected


def test_received_info_matches_server(make_server: MakeServer):
    server = make_server()
    infos: list[ClientInfo] = []
    server.on_connection(lambda c, connected: infos.append(c) if connected else None)
    with FakeHeadset(server) as headset:
        wait_until(lambda: infos)
        assert infos[0].client_id == headset.client_id


def test_streaming_sends_the_current_state_continuously(make_server: MakeServer):
    server = make_server()
    inputs = collect(server, protocol.Input)
    with FakeHeadset(server) as headset:
        with pytest.raises(ValueError, match="rate"):
            headset.start_streaming(0)
        headset.start_streaming(rate=500)
        assert headset.streaming
        headset.wait_inputs(5)
        headset.set_hand("right", send=False, index_trigger=1.0)
        headset.wait_inputs(3)
        headset.send_input()  # from the test thread at the same time: seq stays consistent
        headset.start_streaming(rate=500)  # restarting replaces the running stream
        headset.wait_inputs(3)
        headset.stop_streaming()
        assert not headset.streaming
        headset.stop_streaming()  # no-op
        count = headset._input_seq
        wait_until(lambda: len(inputs) == count)
        headset.start_streaming(rate=500)
        headset.wait_inputs(2)
    assert not headset.streaming  # close() stopped it
    datas = [m.to_controller_data() for m in inputs if isinstance(m, protocol.Input)]
    assert [d.seq for d in datas[:count]] == list(range(count))
    assert datas[0].right.index_trigger == 0.0
    assert datas[count - 1].right.index_trigger == 1.0


def test_streaming_ends_when_the_server_closes_the_connection(make_server: MakeServer):
    server = make_server()
    headset = FakeHeadset(server)
    headset.start_streaming(rate=200)
    headset.wait_inputs(2)
    server.stop()
    headset.wait_closed()
    wait_until(lambda: not headset.streaming)
    with pytest.raises(TimeoutError):
        headset.wait_inputs(1, timeout=0.05)
    headset.close()
    with pytest.raises(RuntimeError, match="not connected"):
        headset.start_streaming()
