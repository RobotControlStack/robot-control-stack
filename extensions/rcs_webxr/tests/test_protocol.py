import hashlib
import json
import math
import struct

import numpy as np
import pytest
from rcs.operator.controller_data import Buttons, ControllerData, HandState, PoseData
from rcs_webxr import _examples, protocol
from rcs_webxr._schema import dump_json, js_number
from rcs_webxr.protocol import ProtocolError, decode, encode
from rcs_webxr.types import MeshAsset, StateFrame, TextureAsset

EXAMPLES = _examples.example_messages()
INVALID = _examples.invalid_examples()


def test_every_message_type_has_an_example():
    assert {m.TYPE for m in EXAMPLES.values()} == set(protocol.MESSAGE_TYPES)
    assert list(protocol.MESSAGE_TYPES) == [
        "hello",
        "welcome",
        "input",
        "session",
        "alignment",
        "scene_begin",
        "asset",
        "scene_end",
        "state",
        "scene_clear",
        "video_windows",
        "rtc_offer",
        "rtc_answer",
        "rtc_candidate",
        "status",
        "haptic",
        "ping",
        "pong",
    ]


@pytest.mark.parametrize("name", sorted(EXAMPLES))
def test_round_trip(name: str):
    msg = EXAMPLES[name]
    data = encode(msg)
    assert isinstance(data, bytes if msg.BINARY else str)
    decoded = decode(data)
    assert type(decoded) is type(msg)
    assert decoded == msg
    assert encode(decoded) == data
    direction: protocol.Direction = "to_browser" if msg.DIRECTION != "to_server" else "to_server"
    assert decode(data, direction=direction) == msg


@pytest.mark.parametrize("name", sorted(EXAMPLES))
def test_round_trip_from_bytearray_and_memoryview(name: str):
    data = encode(EXAMPLES[name])
    if isinstance(data, bytes):
        assert decode(bytearray(data)) == EXAMPLES[name]
        assert decode(memoryview(data)) == EXAMPLES[name]


@pytest.mark.parametrize("case", INVALID, ids=[c["name"] for c in INVALID])
def test_invalid_examples_are_rejected(case: dict):
    data = case["text"] if "text" in case else case["binary"]
    with pytest.raises(ProtocolError) as info:
        decode(data, direction=case.get("direction"))
    assert info.value.code == case["code"], str(info.value)
    assert str(info.value).startswith(case["code"] + ": ")


def test_invalid_example_names_are_unique():
    names = [c["name"] for c in INVALID]
    assert len(names) == len(set(names))
    assert {c["code"] for c in INVALID} == set(protocol.ERROR_CODES) - {"too_large"}


# ---------------------------------------------------------------------------------------------------------------
# exact encodings
# ---------------------------------------------------------------------------------------------------------------


def test_json_layout_is_exact():
    assert encode(protocol.Ping(seq=3, time=1.5)) == '{"type":"ping","seq":3,"time":1.5}'
    assert encode(protocol.Pong(seq=3, ping_time=1.0, time=2e-7)) == '{"type":"pong","seq":3,"ping_time":1,"time":2e-7}'
    assert encode(EXAMPLES["hello_viewer"]) == (
        '{"type":"hello","protocol_version":1,"device_name":"Desktop viewer","role":"viewer","xr_available":false,'
        '"cached_assets":[]}'
    )
    assert encode(EXAMPLES["rtc_candidate_end"]) == (
        '{"type":"rtc_candidate","candidate":"","sdp_mid":null,"sdp_mline_index":null}'
    )
    assert encode(EXAMPLES["session_reset_acknowledged"]) == (
        '{"type":"session","event":"reset_acknowledged","reset_answer":"frame_ok","timestamp":1765540804.75}'
    )


def test_input_fields_use_controller_data_names():
    obj = json.loads(encode(EXAMPLES["input"]))  # type: ignore[arg-type]
    assert list(obj) == ["type", "left", "right", "buttons", "head", "timestamp", "seq"]
    assert list(obj["left"]) == [
        "pos",
        "rot",
        "vel",
        "ang_vel",
        "index_trigger",
        "hand_trigger",
        "tracked",
        "thumbstick",
    ]
    assert list(obj["buttons"]) == ["A", "B", "X", "Y"]
    assert list(obj["head"]) == ["pos", "rot"]


def test_state_layout_is_exact():
    frame = StateFrame(scene_id=5, seq=258, sim_time=0.5, poses=np.array([[1, 2, 3, 0, 0, 0, 1]], dtype=np.float32))
    data = encode(protocol.State(frame=frame))
    expected = bytes.fromhex(
        "5258"  # magic "RX"
        "01"  # kind state
        "01"  # version
        "05000000"  # scene_id
        "02010000"  # seq 258
        "01000000"  # body count
        "000000000000e03f"  # sim_time 0.5 (f64)
        "0000803f"
        "00000040"
        "00004040"  # x y z
        "00000000"
        "00000000"
        "00000000"
        "0000803f"  # qx qy qz qw
    )
    assert data == expected
    assert len(data) == protocol.STATE_HEADER.size + 28 == 52


def test_mesh_layout_is_exact():
    mesh = MeshAsset(
        vertices=np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], dtype=np.float32),
        faces=np.array([[0, 1, 2]], dtype=np.uint32),
        normals=None,
        uvs=np.array([[0, 0], [1, 0], [0, 1]], dtype=np.float32),
    )
    data = encode(protocol.Asset(asset=mesh))
    tail = bytes.fromhex(
        "03000000"  # vertex count
        "01000000"  # face count
        "02000000" + "00000000" * 3 + "0000803f00000000"  # flags: uvs
        "00000000" + "000000000000803f00000000" + "000000000100000002000000" + "0000000000000000"  # faces
        "0000803f00000000"
        "000000000000803f"  # uvs
    )
    digest = hashlib.sha256(tail).digest()
    assert data == b"RX\x02\x01" + digest + tail
    assert mesh.id == digest.hex()
    assert len(data) == 48 + 36 + 12 + 24


def test_texture_layout_is_exact():
    image = b"\x89PNG\r\n\x1a\nxyz"
    tex = TextureAsset(format="png", width=3, height=2, data=image)
    data = encode(protocol.Asset(asset=tex))
    tail = bytes.fromhex("03000000" "02000000" "02" "000000" "0b000000") + image
    assert data == b"RX\x03\x01" + hashlib.sha256(tail).digest() + tail
    assert tex.id == hashlib.sha256(tail).hexdigest()
    jpeg = TextureAsset(format="jpeg", width=1, height=1, data=b"\xff\xd8\xff\xd9")
    assert encode(protocol.Asset(asset=jpeg))[44] == 1


def test_binary_offsets_are_aligned():
    assert protocol.STATE_HEADER.size == 24
    assert protocol.MESH_HEADER.size == 48
    assert protocol.TEXTURE_HEADER.size == 52
    data = encode(EXAMPLES["asset_mesh"])
    assert isinstance(data, bytes)
    # every array section of a mesh starts at a multiple of 4
    v, f = struct.unpack_from("<II", data, 36)
    for offset in (48, 48 + 12 * v, 48 + 12 * v + 12 * f, 48 + 24 * v + 12 * f):
        assert offset % 4 == 0


def test_decoded_state_is_a_view_of_the_frame():
    data = encode(EXAMPLES["state"])
    assert isinstance(data, bytes)
    msg = decode(data)
    assert isinstance(msg, protocol.State)
    assert msg.frame.poses.dtype == np.float32
    assert msg.frame.poses.shape == (3, 7)
    assert not msg.frame.poses.flags.owndata


# ---------------------------------------------------------------------------------------------------------------
# decoder behaviour
# ---------------------------------------------------------------------------------------------------------------


def test_version_mismatch_reports_remote_version():
    with pytest.raises(protocol.ProtocolVersionError) as info:
        decode('{"type":"hello","protocol_version":9}')
    assert info.value.remote_version == 9
    assert info.value.code == "version_mismatch"
    assert protocol.version_mismatch_reason(1, 9) == "protocol version mismatch: server 1, client 9"
    assert len(protocol.version_mismatch_reason(2**32 - 1, 2**32 - 1).encode()) <= 123
    assert protocol.CLOSE_VERSION_MISMATCH == 4001


def test_direction_rules():
    to_server = {t for t, c in protocol.MESSAGE_TYPES.items() if c.DIRECTION == "to_server"}
    both = {t for t, c in protocol.MESSAGE_TYPES.items() if c.DIRECTION == "both"}
    assert to_server == {"hello", "input", "session", "alignment"}
    assert both == {"rtc_offer", "rtc_answer", "rtc_candidate", "ping", "pong"}
    for msg in EXAMPLES.values():
        data = encode(msg)
        directions: tuple[protocol.Direction, ...] = ("to_server", "to_browser")
        for direction in directions:
            if msg.DIRECTION in ("both", direction):
                assert decode(data, direction=direction) == msg
            else:
                with pytest.raises(ProtocolError, match="wrong_direction"):
                    decode(data, direction=direction)


def test_size_limits():
    big = '{"type":"rtc_offer","sdp":"' + "x" * protocol.MAX_TO_SERVER_FRAME_BYTES + '"}'
    with pytest.raises(ProtocolError) as info:
        decode(big, direction="to_server")
    assert info.value.code == "too_large"
    # multi-byte characters count with their UTF-8 size
    wide = '{"type":"rtc_offer","sdp":"' + "ä" * (protocol.MAX_TO_SERVER_FRAME_BYTES // 2) + '"}'
    with pytest.raises(ProtocolError, match="too_large"):
        decode(wide, direction="to_server")
    # the same frame is fine towards the browser except for the sdp length limit
    with pytest.raises(ProtocolError, match="invalid_value"):
        decode(big, direction="to_browser")


def test_binary_size_limit(monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(protocol, "MAX_BINARY_FRAME_BYTES", 30)
    with pytest.raises(ProtocolError, match="too_large"):
        decode(encode(EXAMPLES["state"]))
    monkeypatch.setattr(protocol, "MAX_TEXT_FRAME_BYTES", 10)
    with pytest.raises(ProtocolError, match="too_large"):
        decode(encode(EXAMPLES["ping"]))


def test_decode_rejects_other_payload_types():
    with pytest.raises(ProtocolError, match="malformed"):
        decode(42)  # type: ignore[arg-type]


def test_encode_rejects_non_messages():
    with pytest.raises(TypeError, match="cannot encode"):
        encode("hello")  # type: ignore[arg-type]


def test_integral_float_is_accepted_for_int_fields():
    assert decode('{"type":"ping","seq":3.0,"time":1}') == protocol.Ping(seq=3, time=1.0)


def test_error_paths_name_the_field():
    with pytest.raises(ProtocolError, match=r"input\.right\.index_trigger"):
        decode(next(c["text"] for c in INVALID if c["name"] == "input_trigger_above_one"))
    with pytest.raises(ProtocolError, match=r"scene_begin\.manifest\.geoms\[0\]\.type"):
        decode(next(c["text"] for c in INVALID if c["name"] == "scene_geom_unknown_type"))


# ---------------------------------------------------------------------------------------------------------------
# message classes
# ---------------------------------------------------------------------------------------------------------------


def test_input_and_controller_data_convert_both_ways():
    msg = EXAMPLES["input"]
    assert isinstance(msg, protocol.Input)
    data = msg.to_controller_data()
    assert isinstance(data, ControllerData)
    assert data.right.index_trigger == 0.75
    assert protocol.Input.from_controller_data(data) == msg


def test_input_checks_wire_constraints_of_core_types():
    bad = HandState(
        pos=(0, 0, 0),
        rot=(0, 0, 0, 2),
        vel=(0, 0, 0),
        ang_vel=(0, 0, 0),
        index_trigger=0,
        hand_trigger=0,
        tracked=True,
        thumbstick=(0, 0),
    )
    good = _examples.hand(1)
    with pytest.raises(ProtocolError, match=r"input\.left\.rot"):
        protocol.Input(
            left=bad,
            right=good,
            buttons=Buttons(A=False, B=False, X=False, Y=False),
            head=PoseData.identity(),
            timestamp=0,
            seq=0,
        )
    with pytest.raises(ProtocolError, match="wrong_type"):
        protocol.Input(
            left=good,
            right=good,
            buttons={"A": False},  # type: ignore[arg-type]
            head=PoseData.identity(),
            timestamp=0,
            seq=0,
        )


def test_message_construction_validates():
    with pytest.raises(ProtocolError, match="invalid_value"):
        protocol.Hello(protocol_version=1, device_name="", role="operator", xr_available=True, cached_assets=())
    with pytest.raises(ProtocolError, match="wrong_type"):
        protocol.Ping(seq="1", time=0)  # type: ignore[arg-type]
    with pytest.raises(ProtocolError, match="reset_answer"):
        protocol.Session(event="tracking_reset", reset_answer="realign", timestamp=0)
    # a hello of another version can be built (to test servers) but not decoded
    other = protocol.Hello(protocol_version=2, device_name="x", role="viewer", xr_available=False, cached_assets=())
    with pytest.raises(protocol.ProtocolVersionError):
        decode(encode(other))


def test_messages_are_frozen():
    msg = protocol.Ping(seq=1, time=0)
    with pytest.raises(AttributeError):
        msg.seq = 2  # type: ignore[misc]


def test_float_fields_are_floats_after_decoding():
    msg = decode('{"type":"pong","seq":1,"ping_time":1,"time":2}')
    assert isinstance(msg, protocol.Pong)
    assert isinstance(msg.ping_time, float)
    assert isinstance(msg.time, float)


# ---------------------------------------------------------------------------------------------------------------
# canonical JSON
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("value", "text"),
    [
        (0.0, "0"),
        (-0.0, "0"),
        (1.0, "1"),
        (-2.5, "-2.5"),
        (0.1, "0.1"),
        (1e-7, "1e-7"),
        (1.5e-6, "0.0000015"),
        (1e-6, "0.000001"),
        (123.456, "123.456"),
        (1e20, "100000000000000000000"),
        (1e21, "1e+21"),
        (1.2345e25, "1.2345e+25"),
        (5e-324, "5e-324"),
        (0.30000000000000004, "0.30000000000000004"),
        (1765540800.0125, "1765540800.0125"),
    ],
)
def test_js_number(value: float, text: str):
    assert js_number(value) == text
    assert float(text) == value


def test_js_number_rejects_non_finite():
    with pytest.raises(ValueError, match="non-finite"):
        js_number(math.inf)


def test_dump_json_matches_json_module_for_strings_and_structure():
    for s in ["", 'a"b\\c', "\n\r\t\b\f\x00\x1f\x7f", "\u00e4 \u2013 \u2713 \U0001f600", "\u2028"]:
        assert dump_json(s) == json.dumps(s, ensure_ascii=False)
    data = {"a": [1, True, False, None, "x"], "b": {"c": 1.5}}
    assert dump_json(data) == json.dumps(data, separators=(",", ":"))
    with pytest.raises(TypeError, match="cannot encode"):
        dump_json(object())
