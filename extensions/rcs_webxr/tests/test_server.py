import dataclasses
import http.client
import io
import logging
import socket
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
from rcs_webxr import _examples, protocol
from rcs_webxr import server as server_mod
from rcs_webxr.server import (
    ClientInfo,
    WebXRServer,
    close_reason,
    content_type,
    get_server,
    reset_server,
)
from rcs_webxr.types import (
    MeshAsset,
    StateFrame,
    StatusInfo,
    TextureAsset,
    VideoWindow,
    WindowPlacement,
)
from websockets.exceptions import ConnectionClosed
from webxr_helpers import (
    connect_raw,
    hello,
    insecure_client_context,
    join,
    recv,
    wait_until,
)

MakeServer = Callable[..., WebXRServer]


def http_get(server: WebXRServer, path: str) -> tuple[int, dict[str, str], bytes]:
    if server.tls:
        conn: http.client.HTTPConnection = http.client.HTTPSConnection(
            "127.0.0.1", server.port, context=insecure_client_context(), timeout=5
        )
    else:
        conn = http.client.HTTPConnection("127.0.0.1", server.port, timeout=5)
    try:
        conn.request("GET", path)
        response = conn.getresponse()
        return response.status, {k.lower(): v for k, v in response.getheaders()}, response.read()
    finally:
        conn.close()


def closed_with(ws, timeout: float = 5.0) -> tuple[int | None, str]:
    """Reads until the server closes the connection; returns the close code and reason."""
    deadline = time.monotonic() + timeout
    try:
        while True:
            ws.recv(max(0.0, deadline - time.monotonic()))
    except ConnectionClosed as e:
        rcvd = e.rcvd
    else:  # pragma: no cover - recv only ends with an exception
        pytest.fail("the connection was not closed")
    return (rcvd.code, rcvd.reason) if rcvd is not None else (None, "")


def window(name: str = "wrist") -> VideoWindow:
    return VideoWindow(
        name=name,
        width=640,
        height=480,
        stereo=False,
        track_id=None,
        placement=WindowPlacement(pos=(0.5, 0.0, 1.0), rot=(0, 0, 0, 1), width=0.4),
    )


def scene_assets() -> dict[str, MeshAsset | TextureAsset]:
    assets: list[MeshAsset | TextureAsset] = [_examples.mesh_tetrahedron(), _examples.texture_png()]
    return {asset.id: asset for asset in assets}


# ---------------------------------------------------------------------------------------------------------------
# lifecycle
# ---------------------------------------------------------------------------------------------------------------


def test_start_binds_ephemeral_port_and_stops(make_server: MakeServer):
    server = make_server()
    assert server.running
    assert server.port > 0
    assert server.settings.port == server.port
    assert server.url == f"http://127.0.0.1:{server.port}/"
    assert server.start() is server  # idempotent
    server.stop()
    assert not server.running
    server.stop()  # idempotent


def test_context_manager_and_restart(web_root: Path):
    with WebXRServer("127.0.0.1", 0, tls=False, web_root=web_root) as server:
        port = server.port
        assert http_get(server, "/")[0] == 200
    assert not server.running
    assert server.port == 0
    with server:
        assert server.running
        assert http_get(server, "/")[0] == 200
    del port


def test_start_error_is_raised(make_server: MakeServer, web_root: Path):
    first = make_server()
    second = WebXRServer("127.0.0.1", first.port, tls=False, web_root=web_root)
    with pytest.raises(OSError, match="ddress already in use"):
        second.start()
    assert not second.running


def test_invalid_settings_are_rejected():
    with pytest.raises(ValueError, match="port"):
        WebXRServer(port=70000)
    with pytest.raises(protocol.ProtocolError):
        WebXRServer(stale_input_timeout=0)


def test_urls_for_wildcard_host(monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(server_mod.tls, "local_ipv4_addresses", lambda: ["192.168.1.20"])
    server = WebXRServer("0.0.0.0", 8443)
    assert server.urls == ["https://192.168.1.20:8443/", "https://localhost:8443/"]
    assert server.url == "https://192.168.1.20:8443/"
    assert WebXRServer("::1", 9000, tls=False).url == "http://[::1]:9000/"


def test_settings_and_mode(make_server: MakeServer):
    server = make_server(stale_input_timeout=0.5, state_rate=30.0, ping_interval=2.0)
    ws, welcome = join(server)
    with ws:
        assert welcome.mode == "hardware"
        assert welcome.settings.port == server.port
        assert welcome.settings.stale_input_timeout == 0.5
        assert welcome.settings.state_rate == 30.0
        assert welcome.settings.ping_interval == 2.0
        assert welcome.settings.tls is False
        assert welcome.server_version == server_mod.rcs_webxr.__version__
    assert WebXRServer(mode="simulation").mode == "simulation"


def test_missing_bundle_is_reported(make_server: MakeServer, tmp_path: Path, caplog: pytest.LogCaptureFixture):
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.server"):
        server = make_server(web_root=tmp_path / "nothing")
    assert "no browser bundle" in caplog.text
    assert http_get(server, "/")[0] == 404


# ---------------------------------------------------------------------------------------------------------------
# static files
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("tls", [False, True])
def test_static_files(make_server: MakeServer, tls: bool):
    server = make_server(tls=tls)
    status, headers, body = http_get(server, "/")
    assert status == 200
    assert headers["content-type"] == "text/html; charset=utf-8"
    assert body.decode() == "<!doctype html><title>RCS WebXR</title>"
    assert int(headers["content-length"]) == len(body)
    status, headers, body = http_get(server, "/index.html?reload=1")
    assert status == 200
    assert headers["content-type"].startswith("text/html")
    status, headers, body = http_get(server, "/assets/app-1234.js")
    assert (status, headers["content-type"], body) == (200, "text/javascript; charset=utf-8", b"console.log('app');")
    assert http_get(server, "/assets/style.css")[1]["content-type"] == "text/css; charset=utf-8"
    assert http_get(server, "/assets/blob.unknownext")[1]["content-type"] == "application/octet-stream"
    assert http_get(server, "/./assets//style.css")[0] == 200


@pytest.mark.parametrize(
    "path",
    [
        "/missing.html",
        "/assets",
        "/assets/",
        "/../secret.txt",
        "/assets/../../secret.txt",
        "/%2e%2e/secret.txt",
        "/%2E%2E%2Fsecret.txt",
        "/assets/%2e%2e/%2e%2e/secret.txt",
        "/..%5csecret.txt",
        "/assets%5c..%5c..%5csecret.txt",
        "/index.html%00.js",
        "//etc/passwd",
        "/link/secret.txt",
        "/secretlink",
    ],
)
def test_static_files_refuse_missing_files_and_traversal(make_server: MakeServer, web_root: Path, path: str):
    (web_root / "link").symlink_to(web_root.parent)
    (web_root / "secretlink").symlink_to(web_root.parent / "secret.txt")
    server = make_server()
    status, _, body = http_get(server, path)
    assert status == 404
    assert b"secret" not in body


def test_resolve_static_rejects_relative_paths(make_server: MakeServer):
    server = make_server()
    assert server.resolve_static("index.html") is None
    assert server.resolve_static("/") == (server.web_root / "index.html").resolve()


def test_websocket_path_needs_upgrade(make_server: MakeServer):
    server = make_server()
    status, _, _ = http_get(server, "/ws")
    assert status == 426


def test_content_types():
    assert content_type("a/b.MJS") == "text/javascript; charset=utf-8"
    assert content_type("x.wasm") == "application/wasm"
    assert content_type("x.mp4") == "video/mp4"


# ---------------------------------------------------------------------------------------------------------------
# handshake
# ---------------------------------------------------------------------------------------------------------------


def test_handshake_welcome_then_status(make_server: MakeServer):
    server = make_server()
    ws, welcome = join(server)
    with ws:
        assert welcome.protocol_version == protocol.PROTOCOL_VERSION
        assert welcome.role == "operator"
        assert welcome.client_id >= 1
        status = recv(ws)
        assert status == protocol.Status(status=StatusInfo(recording=False, last_command=None, text=""))
        clients = server.clients()
        assert [c.client_id for c in clients] == [welcome.client_id]
        assert clients[0].device_name == "RCSNode"
        assert clients[0].xr_available is True
        assert clients[0].remote_address.startswith("127.0.0.1:")


def test_version_mismatch_closes_with_4001(make_server: MakeServer):
    server = make_server()
    with connect_raw(server) as ws:
        ws.send(hello(protocol_version=protocol.PROTOCOL_VERSION + 1))
        code, reason = closed_with(ws)
    assert code == protocol.CLOSE_VERSION_MISMATCH
    assert reason == protocol.version_mismatch_reason(protocol.PROTOCOL_VERSION, protocol.PROTOCOL_VERSION + 1)


@pytest.mark.parametrize(
    ("first", "reason_start"),
    [
        ('{"type":"ping","seq":1,"time":0}', "out_of_sequence: ping before hello"),
        ("not json", "malformed:"),
        ('{"type":"hello"}', "missing_field:"),
        ('{"type":"welcome","protocol_version":1}', "wrong_direction:"),
        (b"RX\x01\x01", "wrong_direction:"),
    ],
)
def test_bad_first_message_closes_with_4000(make_server: MakeServer, first: str | bytes, reason_start: str):
    server = make_server()
    with connect_raw(server) as ws:
        ws.send(first)
        code, reason = closed_with(ws)
    assert code == protocol.CLOSE_PROTOCOL_ERROR
    assert reason.startswith(reason_start)
    assert server.clients() == []


def test_no_hello_in_time_closes_with_4000(make_server: MakeServer):
    server = make_server(hello_timeout=0.1)
    with connect_raw(server) as ws:
        code, reason = closed_with(ws)
    assert code == protocol.CLOSE_PROTOCOL_ERROR
    assert reason.startswith("timeout:")


def test_client_closing_during_handshake(make_server: MakeServer):
    server = make_server()
    ws = connect_raw(server)
    ws.close()
    time.sleep(0.05)
    assert server.clients() == []


def test_frame_too_large_closes_with_1009(make_server: MakeServer):
    server = make_server()
    ws, _ = join(server)
    with ws:
        ws.send("x" * (protocol.MAX_TO_SERVER_FRAME_BYTES + 1))
        code, _ = closed_with(ws)
    assert code == 1009


def test_invalid_message_after_welcome_closes_with_4000(make_server: MakeServer):
    server = make_server()
    ws, _ = join(server)
    with ws:
        ws.send('{"type":"input"}')
        code, reason = closed_with(ws)
    assert code == protocol.CLOSE_PROTOCOL_ERROR
    assert reason.startswith("missing_field:")
    wait_until(lambda: server.clients() == [])


def test_second_hello_closes_with_4000(make_server: MakeServer):
    server = make_server()
    ws, _ = join(server)
    with ws:
        ws.send(hello())
        code, reason = closed_with(ws)
    assert code == protocol.CLOSE_PROTOCOL_ERROR
    assert "second hello" in reason


def test_close_reason_is_truncated_to_123_bytes():
    assert close_reason("short") == "short"
    long = "ä" * 100
    truncated = close_reason(long)
    assert len(truncated.encode()) <= 123
    assert long.startswith(truncated)
    assert len(truncated) == 61


def test_stop_closes_clients_with_1001(make_server: MakeServer):
    server = make_server()
    ws, _ = join(server)
    with ws:
        server.stop()
        code, _ = closed_with(ws)
    assert code == 1001


def test_tcp_nodelay_is_set(make_server: MakeServer):
    server = make_server()
    ws, welcome = join(server)
    with ws:
        conn = server._connections[welcome.client_id]
        sock = conn.ws.transport.get_extra_info("socket")
        assert sock.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY) != 0


# ---------------------------------------------------------------------------------------------------------------
# ping and pong
# ---------------------------------------------------------------------------------------------------------------


def test_server_pings_and_measures_rtt(make_server: MakeServer):
    server = make_server(ping_interval=0.05)
    ws, welcome = join(server)
    with ws:
        recv(ws)  # status
        pings: list[protocol.Ping] = []
        while len(pings) < 2:
            msg = recv(ws, skip_pings=False)
            assert isinstance(msg, protocol.Ping)
            pings.append(msg)
            frame = protocol.encode(protocol.Pong(seq=msg.seq, ping_time=msg.time, time=123.0))
            ws.send(frame)
        assert pings[1].seq == pings[0].seq + 1
        rtt = wait_until(lambda: server.clients()[0].rtt)
        assert 0 <= rtt < 1


def test_server_answers_ping(make_server: MakeServer):
    server = make_server()
    ws, _ = join(server)
    with ws:
        recv(ws)  # status
        before = time.time()
        ws.send(protocol.encode(protocol.Ping(seq=42, time=17.5)))
        pong = recv(ws)
        assert isinstance(pong, protocol.Pong)
        assert (pong.seq, pong.ping_time) == (42, 17.5)
        assert before <= pong.time <= time.time()


# ---------------------------------------------------------------------------------------------------------------
# sending
# ---------------------------------------------------------------------------------------------------------------


def test_send_and_broadcast_keep_order(make_server: MakeServer):
    server = make_server()
    a, wa = join(server)
    b, wb = join(server, role="viewer")
    with a, b:
        recv(a), recv(b)  # status
        texts = [f"m{i}" for i in range(50)]
        for text in texts:
            server.broadcast(protocol.Status(status=StatusInfo(recording=False, last_command=None, text=text)))
        server.send(wb.client_id, protocol.Haptic(haptic=_examples.example_messages()["haptic"].haptic))  # type: ignore[attr-defined]
        server.broadcast(protocol.SceneClear(scene_id=3), role="operator")
        server.send(999, protocol.SceneClear(scene_id=4))  # unknown id: ignored
        for ws in (a, b):
            got = [recv(ws) for _ in texts]
            assert [m.status.text for m in got] == texts  # type: ignore[attr-defined]
        assert isinstance(recv(b), protocol.Haptic)
        assert recv(a) == protocol.SceneClear(scene_id=3)
        assert server.status.text == ""  # broadcast does not change the session state


def test_send_haptic_goes_to_operator_only(make_server: MakeServer):
    server = make_server()
    op, _ = join(server)
    viewer, _ = join(server, role="viewer")
    with op, viewer:
        recv(op), recv(viewer)
        haptic = protocol.Haptic(haptic=_examples.example_messages()["haptic"].haptic)  # type: ignore[attr-defined]
        server.send_haptic(haptic)
        server.publish_status(StatusInfo(recording=True, last_command="start", text="rec"))
        assert recv(op) == haptic
        assert isinstance(recv(op), protocol.Status)
        assert isinstance(recv(viewer), protocol.Status)


def test_send_rejects_oversized_text(make_server: MakeServer, monkeypatch: pytest.MonkeyPatch):
    server = make_server()
    monkeypatch.setattr(protocol, "MAX_TEXT_FRAME_BYTES", 40)
    with pytest.raises(ValueError, match="larger than"):
        server.broadcast(protocol.Status(status=StatusInfo(recording=False, last_command=None, text="x" * 50)))


def test_publish_while_stopped_is_replayed_later(web_root: Path):
    server = WebXRServer("127.0.0.1", 0, tls=False, web_root=web_root)
    status = StatusInfo(recording=True, last_command="start", text="before start")
    server.publish_status(status)
    server.publish_video_windows([window()])
    server.send_haptic(protocol.Haptic(haptic=_examples.example_messages()["haptic"].haptic))  # type: ignore[attr-defined]
    with server:
        ws, _ = join(server)
        with ws:
            assert recv(ws) == protocol.Status(status=status)
            assert recv(ws) == protocol.VideoWindows(windows=(window(),))


# ---------------------------------------------------------------------------------------------------------------
# session state and late joiners
# ---------------------------------------------------------------------------------------------------------------


def test_late_joiner_gets_session_state_in_order(make_server: MakeServer):
    server = make_server()
    manifest = _examples.manifest()
    status = StatusInfo(recording=True, last_command="success", text="ok")
    server.publish_status(status)
    server.publish_video_windows([window("left"), window("right")])
    server.publish_scene(manifest, scene_assets())
    frame = _examples.state_frame()
    server.publish_state(frame)
    ws, welcome = join(server, role="viewer")
    with ws:
        assert welcome.mode == "simulation"
        assert recv(ws) == protocol.Status(status=status)
        assert recv(ws) == protocol.VideoWindows(windows=(window("left"), window("right")))
        assert recv(ws) == protocol.SceneBegin(manifest=manifest)
        ids = [recv(ws).asset.id for _ in manifest.assets]  # type: ignore[attr-defined]
        assert ids == list(manifest.assets)
        assert recv(ws) == protocol.SceneEnd(scene_id=manifest.scene_id)
        assert recv(ws) == protocol.State(frame=frame)


def test_late_joiner_without_windows_or_scene(make_server: MakeServer):
    server = make_server()
    server.publish_video_windows([])
    ws, welcome = join(server)
    with ws:
        assert welcome.mode == "hardware"
        assert isinstance(recv(ws), protocol.Status)
        ws.send(protocol.encode(protocol.Ping(seq=1, time=0.0)))
        assert isinstance(recv(ws), protocol.Pong)  # nothing else was queued


def test_cached_assets_are_not_sent_again(make_server: MakeServer):
    server = make_server()
    manifest = _examples.manifest()
    server.publish_scene(manifest, scene_assets())
    ws, _ = join(server, cached_assets=(manifest.assets[0],))
    with ws:
        recv(ws), recv(ws)  # status, scene_begin
        asset = recv(ws)
        assert isinstance(asset, protocol.Asset)
        assert asset.asset.id == manifest.assets[1]
        assert recv(ws) == protocol.SceneEnd(scene_id=manifest.scene_id)
        # a new scene with the same assets: no asset frames at all
        second = dataclasses.replace(manifest, scene_id=server.next_scene_id())
        server.publish_scene(second, scene_assets())
        assert recv(ws) == protocol.SceneBegin(manifest=second)
        assert recv(ws) == protocol.SceneEnd(scene_id=second.scene_id)


def test_scene_is_sent_to_connected_clients(make_server: MakeServer):
    server = make_server()
    ws, _ = join(server)
    with ws:
        recv(ws)
        manifest = _examples.manifest()
        server.publish_scene(manifest, scene_assets())
        assert recv(ws) == protocol.SceneBegin(manifest=manifest)
        assert isinstance(recv(ws), protocol.Asset)
        assert isinstance(recv(ws), protocol.Asset)
        assert recv(ws) == protocol.SceneEnd(scene_id=7)
        assert server.scene == manifest
        server.clear_scene()
        assert recv(ws) == protocol.SceneClear(scene_id=7)
        assert server.scene is None
        server.clear_scene()  # no-op
        with pytest.raises(ValueError, match="no scene"):
            server.publish_state(_examples.state_frame())


def test_publish_scene_validates(make_server: MakeServer):
    server = make_server()
    manifest = _examples.manifest()
    with pytest.raises(ValueError, match="no asset"):
        server.publish_scene(manifest, {})
    assets = scene_assets()
    wrong = {manifest.assets[0]: _examples.texture_png(), manifest.assets[1]: _examples.texture_png()}
    with pytest.raises(ValueError, match="has id"):
        server.publish_scene(manifest, wrong)
    server.publish_scene(manifest, assets)
    with pytest.raises(ValueError, match="current scene"):
        server.publish_scene(manifest, assets)
    assert server.next_scene_id() == manifest.scene_id + 1


def test_publish_state_validates(make_server: MakeServer):
    server = make_server()
    manifest = _examples.manifest()
    server.publish_scene(manifest, scene_assets())
    frame = _examples.state_frame()
    with pytest.raises(ValueError, match="current scene is 7"):
        server.publish_state(dataclasses.replace(frame, scene_id=8))
    with pytest.raises(ValueError, match="2 rows"):
        server.publish_state(StateFrame(scene_id=7, seq=0, sim_time=0.0, poses=frame.poses[:2].copy()))


def test_state_frames_are_dropped_for_a_slow_client(make_server: MakeServer):
    server = make_server()
    manifest = _examples.manifest()
    server.publish_scene(manifest, scene_assets())
    ws, _ = join(server)
    with ws:
        for _ in range(4):  # status, scene_begin, 2 assets
            recv(ws)
        assert isinstance(recv(ws), protocol.SceneEnd)
        # the client does not read: frames pile up only in the socket buffers, then are dropped
        poses = np.tile(np.array([0, 0, 0, 0, 0, 0, 1], dtype=np.float32), (3, 1))
        start = time.monotonic()
        for seq in range(3000):
            server.publish_state(StateFrame(scene_id=7, seq=seq, sim_time=seq / 60, poses=poses))
        assert time.monotonic() - start < 2.0  # never blocks
        server.publish_status(StatusInfo(recording=False, last_command=None, text="after"))
        # the status is never dropped and the newest frame is never lost
        seqs: list[int] = []
        got_status = False
        while not (got_status and seqs and seqs[-1] == 2999):
            msg = recv(ws)
            if isinstance(msg, protocol.Status):
                got_status = True
                continue
            assert isinstance(msg, protocol.State)
            seqs.append(msg.frame.seq)
        assert seqs == sorted(seqs)
        assert len(seqs) < 3000
        # the server counts a frame as sent when ws.send returns, which can be after the client has it
        info = wait_until(lambda: (c := server.clients()[0]).state_frames_sent + c.state_frames_dropped == 3000 and c)
        assert info.state_frames_dropped > 0


def test_new_scene_drops_queued_state_of_old_scene(make_server: MakeServer):
    server = make_server()
    manifest = _examples.manifest()
    server.publish_scene(manifest, scene_assets())
    server.publish_state(_examples.state_frame())
    second = dataclasses.replace(manifest, scene_id=8)
    # nothing is sent before hello, so the late joiner's queue holds the old state when the new scene comes
    ws = connect_raw(server)
    with ws:
        server.publish_scene(second, scene_assets())
        ws.send(hello())
        msgs = [recv(ws) for _ in range(5)]
        assert [m.TYPE for m in msgs] == ["welcome", "status", "scene_begin", "asset", "asset"]
        assert msgs[2] == protocol.SceneBegin(manifest=second)
        assert recv(ws) == protocol.SceneEnd(scene_id=8)
        ws.send(protocol.encode(protocol.Ping(seq=1, time=0.0)))
        assert isinstance(recv(ws), protocol.Pong)  # the state of scene 7 was not replayed


# ---------------------------------------------------------------------------------------------------------------
# handlers
# ---------------------------------------------------------------------------------------------------------------


def test_message_handlers_and_connection_listeners(make_server: MakeServer, caplog: pytest.LogCaptureFixture):
    server = make_server()
    received: list[tuple[ClientInfo, protocol.Message]] = []
    events: list[tuple[int, bool]] = []

    def failing(_client: ClientInfo, _msg: protocol.Message) -> None:
        msg = "handler bug"
        raise RuntimeError(msg)

    def failing_listener(_client: ClientInfo, _connected: bool) -> None:
        msg = "listener bug"
        raise RuntimeError(msg)

    server.on_message(protocol.RtcAnswer, failing)
    remove = server.on_message(protocol.RtcAnswer, lambda c, m: received.append((c, m)))
    server.on_connection(lambda c, connected: events.append((c.client_id, connected)))
    remove_listener = server.on_connection(failing_listener)
    answer = protocol.RtcAnswer(sdp="v=0")
    with caplog.at_level(logging.ERROR, logger="rcs_webxr.server"):
        ws, welcome = join(server, role="viewer")
        with ws:
            ws.send(protocol.encode(answer))
            wait_until(lambda: received)
            assert received[0][0].client_id == welcome.client_id
            assert received[0][1] == answer
            remove()
            remove()  # twice is fine
            remove_listener()
            remove_listener()
            ws.send(protocol.encode(answer))
            ws.send(protocol.encode(protocol.Ping(seq=1, time=0.0)))
            recv(ws), recv(ws)  # status, pong: the second answer was handled by now
            assert len(received) == 1
    wait_until(lambda: len(events) == 2)
    assert events == [(welcome.client_id, True), (welcome.client_id, False)]
    assert "handler bug" in caplog.text
    assert "listener bug" in caplog.text


# ---------------------------------------------------------------------------------------------------------------
# one server per process
# ---------------------------------------------------------------------------------------------------------------


def test_get_server_is_shared(web_root: Path, cert_dir: Path, caplog: pytest.LogCaptureFixture):
    assert server_mod.shared_server() is None
    first = get_server("127.0.0.1", 0, tls=False, web_root=web_root, cert_dir=cert_dir)
    try:
        assert first.running
        assert server_mod.shared_server() is first
        assert get_server() is first
        with caplog.at_level(logging.WARNING, logger="rcs_webxr.server"):
            assert get_server("10.0.0.1", tls=True, state_rate=1.0) is first
        assert "ignoring host='10.0.0.1', tls=True, state_rate=1.0" in caplog.text
    finally:
        reset_server()
    assert not first.running
    assert server_mod.shared_server() is None
    reset_server()  # no-op


def test_get_server_with_tls_creates_certificate(web_root: Path, cert_dir: Path):
    server = get_server("127.0.0.1", 0, web_root=web_root, cert_dir=cert_dir)
    assert server.tls
    assert (cert_dir / "cert.pem").is_file()
    assert server.url.startswith("https://127.0.0.1:")
    assert http_get(server, "/")[0] == 200
    reset_server()


def test_only_operator_input_session_and_alignment_are_used(make_server: MakeServer):
    server = make_server()
    got: list[tuple[int, str]] = []

    def record(client: ClientInfo, msg: protocol.Message) -> None:
        got.append((client.client_id, msg.TYPE))

    server.on_message(protocol.Input, record)
    server.on_message(protocol.Session, record)
    server.on_message(protocol.Alignment, record)
    examples = _examples.example_messages()
    op, op_welcome = join(server)
    viewer, viewer_welcome = join(server, role="operator", device_name="Other")
    with op, viewer:
        assert op_welcome.role == "operator"
        assert viewer_welcome.role == "viewer"
        assert server.operator is not None
        assert server.operator.client_id == op_welcome.client_id
        for ws in (viewer, op):
            for name in ("input", "session_xr_entered", "alignment"):
                ws.send(protocol.encode(examples[name]))
            ws.send(protocol.encode(protocol.Ping(seq=9, time=0.0)))
            recv(ws)  # status
            assert isinstance(recv(ws), protocol.Pong)  # all three were handled by now
        assert got == [
            (op_welcome.client_id, "input"),
            (op_welcome.client_id, "session"),
            (op_welcome.client_id, "alignment"),
        ]
        assert server.last_alignment == examples["alignment"]
    wait_until(lambda: server.operator is None)


def test_announce_prints_the_url_once_per_start(web_root: Path):
    server = WebXRServer("127.0.0.1", 0, tls=False, web_root=web_root)
    out = io.StringIO()
    with server:
        assert server.announce(out)
        assert not server.announce(out)
        assert server.announce(out, force=True)
        assert out.getvalue().count(f"Open {server.url} in the headset browser.") == 2
        assert "self-signed" not in out.getvalue()
    with server:  # a new start (maybe on another port) prints again
        assert server.announce(out)
