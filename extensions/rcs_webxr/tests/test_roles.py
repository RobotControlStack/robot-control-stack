"""Operator and viewer roles, protocol README section 4.2."""

from collections.abc import Callable

import pytest
from rcs_webxr import _examples, protocol
from rcs_webxr.server import ClientInfo, WebXRServer
from websockets.exceptions import ConnectionClosed
from webxr_helpers import join, recv, wait_until

MakeServer = Callable[..., WebXRServer]


def close_code(ws) -> int | None:
    try:
        while True:
            ws.recv(5)
    except ConnectionClosed as e:
        return e.rcvd.code if e.rcvd is not None else None


def test_viewer_request_is_granted_viewer(make_server: MakeServer):
    server = make_server()
    ws, welcome = join(server, role="viewer")
    with ws:
        assert welcome.role == "viewer"
        assert server.operator is None


def test_without_device_any_name_may_operate(make_server: MakeServer):
    server = make_server()
    assert server.device_name is None
    ws, welcome = join(server, device_name="Quest2")
    with ws:
        assert welcome.role == "operator"
        assert server.operator is not None
        assert server.operator.device_name == "Quest2"


def test_operator_needs_the_registered_device_name(make_server: MakeServer):
    server = make_server()
    server.register_device("RCSNode")
    other, other_welcome = join(server, device_name="Quest2")
    mine, mine_welcome = join(server, device_name="RCSNode")
    with other, mine:
        assert other_welcome.role == "viewer"
        assert mine_welcome.role == "operator"


def test_other_device_while_operator_connected_becomes_viewer(make_server: MakeServer):
    server = make_server()
    first, first_welcome = join(server, device_name="A")
    second, second_welcome = join(server, device_name="B")
    with first, second:
        assert first_welcome.role == "operator"
        assert second_welcome.role == "viewer"
        assert server.operator is not None
        assert server.operator.client_id == first_welcome.client_id


def test_takeover_closes_old_operator_with_4002(make_server: MakeServer):
    server = make_server()
    server.register_device("RCSNode")
    events: list[tuple[int, str, bool]] = []
    server.on_connection(lambda c, connected: events.append((c.client_id, c.role, connected)))
    inputs: list[int] = []
    server.on_message(protocol.Input, lambda c, _m: inputs.append(c.client_id))
    old, old_welcome = join(server)
    with old:
        recv(old)  # status
        new, new_welcome = join(server)
        with new:
            assert new_welcome.role == "operator"
            assert close_code(old) == protocol.CLOSE_REPLACED
            assert server.operator is not None
            assert server.operator.client_id == new_welcome.client_id
            assert events[:3] == [
                (old_welcome.client_id, "operator", True),
                (old_welcome.client_id, "operator", False),
                (new_welcome.client_id, "operator", True),
            ]
            new.send(protocol.encode(_examples.example_messages()["input"]))
            wait_until(lambda: inputs)
            assert inputs == [new_welcome.client_id]
            haptic = _examples.example_messages()["haptic"]
            assert isinstance(haptic, protocol.Haptic)
            server.send_haptic(haptic)
            assert recv(new) == protocol.Status(status=server.status)
            assert recv(new) == haptic
            wait_until(lambda: len(server.clients()) == 1)
    wait_until(lambda: len(events) == 4)
    assert events[3] == (new_welcome.client_id, "operator", False)  # the replaced one is not announced twice


def test_replaced_operator_is_ignored_until_closed(make_server: MakeServer):
    server = make_server()
    inputs: list[ClientInfo] = []
    server.on_message(protocol.Input, lambda c, _m: inputs.append(c))
    old, _ = join(server)
    with old:
        conn = next(iter(server._connections.values()))
        new, _ = join(server)
        with new:
            assert conn.replaced
            server._on_message(conn, _examples.example_messages()["input"])  # arrives after the takeover
            server.broadcast(protocol.SceneClear(scene_id=1))
            assert conn.pending_state is None
            assert not any(isinstance(f, str) and "scene_clear" in f for f in conn.ordered)
            assert inputs == []


def test_operator_disconnect_frees_role_and_viewers_are_not_promoted(make_server: MakeServer):
    server = make_server()
    server.register_device("RCSNode")
    viewer, _ = join(server, role="viewer")
    with viewer:
        op, op_welcome = join(server)
        with op:
            assert op_welcome.role == "operator"
        wait_until(lambda: server.operator is None)
        assert [c.role for c in server.clients()] == ["viewer"]
        again, again_welcome = join(server)
        with again:
            assert again_welcome.role == "operator"
            assert again_welcome.client_id != op_welcome.client_id


def test_register_device(make_server: MakeServer):
    server = make_server()
    server.register_device("RCSNode")
    server.register_device("RCSNode")
    with pytest.raises(ValueError, match="already serves device 'RCSNode'"):
        server.register_device("Other")
    server.unregister_device("RCSNode")
    assert server.device_name == "RCSNode"
    server.unregister_device("RCSNode")
    assert server.device_name is None
    server.unregister_device("RCSNode")  # no-op
    server.register_device("Other")
    assert server.device_name == "Other"
