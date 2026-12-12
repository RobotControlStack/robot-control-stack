"""Example messages: the source of the golden fixtures in ``protocol/fixtures`` and of protocol tests.

Every message type has at least one example; the values are deterministic and chosen to exercise the
encoding (fractions, negative numbers, optional fields set and unset, every geom type).
"""

import copy
import hashlib
import json
import math
import struct
import zlib
from typing import Any

import numpy as np
from rcs.operator.controller_data import Buttons, HandState, PoseData
from rcs_webxr import protocol as p
from rcs_webxr._schema import dump_json
from rcs_webxr.types import (
    AlignmentInfo,
    BodySpec,
    GeomSpec,
    HapticCommand,
    LightSpec,
    MaterialSpec,
    MeshAsset,
    SceneManifest,
    ServerSettings,
    StateFrame,
    StatusInfo,
    TextureAsset,
    VideoWindow,
    WindowPlacement,
)

# a 2x2 RGB JPEG (red, green, blue, white)
JPEG_2X2 = bytes.fromhex(
    "ffd8ffe000104a46494600010100000100010000ffdb004300100b0c0e0c0a100e0d0e1211101318281a181616183123251d283a333d"
    "3c3933383740485c4e404457453738506d51575f626768673e4d71797064785c656763ffdb0043011112121815182f1a1a2f634238"
    "426363636363636363636363636363636363636363636363636363636363636363636363636363636363636363636363636363ffc0"
    "0011080002000203012200021101031101ffc4001500010100000000000000000000000000000006ffc4001a10000203010100000000"
    "0000000000000001020003040512ffc40014010100000000000000000000000000000005ffc400191100020301000000000000000000"
    "000000000102033271ffda000c03010002110311003f00ace2e5cefc4c0cf454ccd9ab24940493e444443a7a61366df4ffd9"
)

H = math.sqrt(0.5)


def png_rgba(width: int, height: int, pixels: bytes) -> bytes:
    """A minimal, deterministic RGBA PNG (stored deflate blocks)."""

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    rows = b"".join(b"\0" + pixels[y * width * 4 : (y + 1) * width * 4] for y in range(height))
    header = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 0)) + chunk(b"IEND", b"")


def mesh_tetrahedron(with_normals: bool = True, with_uvs: bool = True) -> MeshAsset:
    vertices = np.array([[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]], dtype=np.float32)
    faces = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]], dtype=np.uint32)
    normals = None
    uvs = None
    if with_normals:
        s = np.float32(1 / math.sqrt(3))
        normals = np.array([[-s, -s, -s], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=np.float32)
    if with_uvs:
        uvs = np.array([[0, 0], [1, 0], [0, 1], [0.5, 0.5]], dtype=np.float32)
    return MeshAsset(vertices=vertices, faces=faces, normals=normals, uvs=uvs)


def texture_png() -> TextureAsset:
    pixels = bytes([255, 0, 0, 255, 0, 255, 0, 128, 0, 0, 255, 255, 255, 255, 255, 0])
    return TextureAsset(format="png", width=2, height=2, data=png_rgba(2, 2, pixels))


def texture_jpeg() -> TextureAsset:
    return TextureAsset(format="jpeg", width=2, height=2, data=JPEG_2X2)


def hand(side: int) -> HandState:
    return HandState(
        pos=(0.45 * side, 0.2 - 0.05 * side, 1.125),
        rot=(0.0, 0.0, side * 0.6, 0.8),
        vel=(0.01, -0.25, 0.5),
        ang_vel=(-0.125, 0.0, 1.5),
        index_trigger=0.75 if side > 0 else 0.0,
        hand_trigger=0.3125,
        tracked=True,
        thumbstick=(-0.5, 1.0) if side > 0 else (0.0, 0.0),
    )


def manifest() -> SceneManifest:
    mesh = mesh_tetrahedron()
    tex = texture_png()
    bodies = (
        BodySpec(name="world", parent=-1, pos=(0, 0, 0), rot=(0, 0, 0, 1)),
        BodySpec(name="base", parent=0, pos=(0.1, -0.2, 0.0), rot=(0, 0, H, H)),
        BodySpec(name="link1", parent=1, pos=(0.1, -0.2, 0.333), rot=(0, 0, 0, 1)),
    )
    common: dict[str, Any] = {
        "pos": (0.0, 0.0, 0.05),
        "rot": (0.0, 0.0, 0.0, 1.0),
        "rgba": (0.5, 0.5, 0.5, 1.0),
        "group": 2,
    }
    geoms = (
        GeomSpec(name="floor", body=0, type="plane", size=(0, 0, 0.05), material=0, mesh=None, **common),
        GeomSpec(name="box", body=1, type="box", size=(0.1, 0.2, 0.3), material=None, mesh=None, **common),
        GeomSpec(name="", body=1, type="sphere", size=(0.05, 0, 0), material=None, mesh=None, **common),
        GeomSpec(name="cap", body=2, type="capsule", size=(0.04, 0.1, 0), material=1, mesh=None, **common),
        GeomSpec(name="ell", body=2, type="ellipsoid", size=(0.1, 0.05, 0.02), material=None, mesh=None, **common),
        GeomSpec(name="cyl", body=2, type="cylinder", size=(0.03, 0.2, 0), material=None, mesh=None, **common),
        GeomSpec(name="link1_visual", body=2, type="mesh", size=(0, 0, 0), material=1, mesh=mesh.id, **common),
    )
    materials = (
        MaterialSpec(
            name="grid",
            rgba=(1, 1, 1, 1),
            specular=0.5,
            shininess=0.5,
            reflectance=0.2,
            emission=0,
            texture=tex.id,
            texrepeat=(4, 4),
            texuniform=True,
        ),
        MaterialSpec(
            name="white",
            rgba=(0.9, 0.9, 0.9, 1),
            specular=0.3,
            shininess=0.1,
            reflectance=0,
            emission=0.25,
            texture=None,
            texrepeat=(1, 1),
            texuniform=False,
        ),
    )
    lights = (
        LightSpec(
            name="top",
            body=0,
            type="directional",
            pos=(0, 0, 3),
            dir=(0, 0, -1),
            diffuse=(0.8, 0.8, 0.8),
            ambient=(0.1, 0.1, 0.1),
            specular=(0.3, 0.3, 0.3),
            attenuation=(1, 0, 0),
            cutoff=45,
            exponent=10,
            castshadow=True,
            active=True,
        ),
        LightSpec(
            name="",
            body=2,
            type="spot",
            pos=(0, 0, 0.5),
            dir=(0, H, -H),
            diffuse=(0.5, 0.5, 0.5),
            ambient=(0, 0, 0),
            specular=(0.3, 0.3, 0.3),
            attenuation=(1, 0.01, 0),
            cutoff=30.5,
            exponent=2,
            castshadow=False,
            active=True,
        ),
    )
    return SceneManifest(
        scene_id=7,
        name="example scene",
        center=(0.1, 0.0, 0.4),
        extent=1.5,
        bodies=bodies,
        geoms=geoms,
        materials=materials,
        lights=lights,
        assets=(mesh.id, tex.id),
    )


def state_frame() -> StateFrame:
    poses = np.array(
        [
            [0, 0, 0, 0, 0, 0, 1],
            [0.1, -0.2, 0.0, 0, 0, H, H],
            [0.1, -0.2, 0.333, 0.5, -0.5, 0.5, 0.5],
        ],
        dtype=np.float32,
    )
    return StateFrame(scene_id=7, seq=1234, sim_time=12.5, poses=poses)


def example_messages() -> dict[str, p.Message]:
    """Named example messages; every message type occurs at least once."""
    untracked = HandState(
        pos=(0, 0, 0),
        rot=(0, 0, 0, 1),
        vel=(0, 0, 0),
        ang_vel=(0, 0, 0),
        index_trigger=0,
        hand_trigger=0,
        tracked=False,
        thumbstick=(0, 0),
    )
    head = PoseData(pos=(-0.3, 0.05, 1.6), rot=(0, 0.0998334, 0, 0.9950042))
    return {
        "hello": p.Hello(
            protocol_version=p.PROTOCOL_VERSION,
            device_name="RCSNode",
            role="operator",
            xr_available=True,
            cached_assets=(mesh_tetrahedron().id,),
        ),
        "hello_viewer": p.Hello(
            protocol_version=p.PROTOCOL_VERSION,
            device_name="Desktop viewer",
            role="viewer",
            xr_available=False,
            cached_assets=(),
        ),
        "welcome": p.Welcome(
            protocol_version=p.PROTOCOL_VERSION,
            role="operator",
            mode="simulation",
            client_id=3,
            server_version="0.7.4",
            settings=ServerSettings(),
        ),
        "input": p.Input(
            left=hand(-1),
            right=hand(1),
            buttons=Buttons(A=True, B=False, X=False, Y=True),
            head=head,
            timestamp=1765540800.0125,
            seq=42,
        ),
        "input_untracked": p.Input(
            left=untracked,
            right=hand(1),
            buttons=Buttons(A=False, B=False, X=False, Y=False),
            head=PoseData.identity(),
            timestamp=1765540800.5,
            seq=0,
        ),
        "session_xr_entered": p.Session(event="xr_entered", reset_answer=None, timestamp=1765540801.0),
        "session_menu_opened": p.Session(event="menu_opened", reset_answer=None, timestamp=1765540802.25),
        "session_tracking_reset": p.Session(event="tracking_reset", reset_answer=None, timestamp=1765540803.5),
        "session_reset_acknowledged": p.Session(
            event="reset_acknowledged", reset_answer="frame_ok", timestamp=1765540804.75
        ),
        "alignment": p.Alignment(
            alignment=AlignmentInfo(
                robot_pose=PoseData(pos=(1.2, -0.4, 0.0), rot=(0, 0, 0.258819, 0.9659258)),
                method="manual",
                persistent=True,
                timestamp=1765540805.0,
            )
        ),
        "scene_begin": p.SceneBegin(manifest=manifest()),
        "asset_mesh": p.Asset(asset=mesh_tetrahedron()),
        "asset_mesh_plain": p.Asset(asset=mesh_tetrahedron(with_normals=False, with_uvs=False)),
        "asset_texture_png": p.Asset(asset=texture_png()),
        "asset_texture_jpeg": p.Asset(asset=texture_jpeg()),
        "scene_end": p.SceneEnd(scene_id=7),
        "state": p.State(frame=state_frame()),
        "state_empty": p.State(frame=StateFrame(scene_id=0, seq=0, sim_time=0, poses=np.zeros((0, 7), np.float32))),
        "scene_clear": p.SceneClear(scene_id=7),
        "video_windows": p.VideoWindows(
            windows=(
                VideoWindow(
                    name="wrist",
                    width=640,
                    height=480,
                    stereo=False,
                    track_id="0",
                    placement=WindowPlacement(pos=(0.6, 0.4, 0.8), rot=(0, 0, 0, 1), width=0.4),
                ),
                VideoWindow(
                    name="head",
                    width=1280,
                    height=720,
                    stereo=True,
                    track_id=None,
                    placement=WindowPlacement(pos=(0.6, 0.0, 0.8), rot=(0, 0, 0, 1), width=0.6),
                ),
            )
        ),
        "video_windows_empty": p.VideoWindows(windows=()),
        "rtc_offer": p.RtcOffer(sdp="v=0\r\no=- 1 1 IN IP4 127.0.0.1\r\ns=-\r\nt=0 0\r\n"),
        "rtc_answer": p.RtcAnswer(sdp="v=0\r\no=- 2 1 IN IP4 127.0.0.1\r\ns=-\r\nt=0 0\r\n"),
        "rtc_candidate": p.RtcCandidate(
            candidate="candidate:1 1 udp 2130706431 192.168.1.20 54321 typ host",
            sdp_mid="0",
            sdp_mline_index=0,
        ),
        "rtc_candidate_end": p.RtcCandidate(candidate="", sdp_mid=None, sdp_mline_index=None),
        "status": p.Status(status=StatusInfo(recording=True, last_command="start", text="recording episode 3")),
        "status_idle": p.Status(status=StatusInfo(recording=False, last_command=None, text="")),
        "status_unicode": p.Status(
            status=StatusInfo(
                recording=False, last_command="failure", text='Fehler: "Greifer" \\ 3 \u2013 \u2713\n\x01'
            )
        ),
        "haptic": p.Haptic(haptic=HapticCommand(hand="right", strength=0.8, duration=0.1, pulses=2, gap=0.05)),
        "ping": p.Ping(seq=17, time=1765540806.125),
        "pong": p.Pong(seq=17, ping_time=1765540806.125, time=1765540806.1375),
    }


def _json(data: dict) -> str:
    return dump_json(data)


def _replace(frame: bytes, offset: int, value: bytes) -> bytes:
    return frame[:offset] + value + frame[offset + len(value) :]


def _with_id(frame: bytes) -> bytes:
    """Sets the asset id of a hand-made asset frame to the hash of its content."""
    return frame[:4] + hashlib.sha256(frame[36:]).digest() + frame[36:]


def invalid_examples() -> list[dict[str, Any]]:
    """Malformed frames that both codecs must reject with the given error code.

    Each entry has ``name``, ``code``, either ``text`` (a text frame) or ``binary`` (bytes), and optionally
    ``direction`` (the direction the decoder is told to expect).
    """
    msgs = example_messages()
    ping = {"type": "ping", "seq": 1, "time": 2.5}
    hello = json.loads(p.encode(msgs["hello"]))  # type: ignore[arg-type]
    welcome = json.loads(p.encode(msgs["welcome"]))  # type: ignore[arg-type]
    inp = json.loads(p.encode(msgs["input"]))  # type: ignore[arg-type]
    scene = json.loads(p.encode(msgs["scene_begin"]))  # type: ignore[arg-type]
    windows = json.loads(p.encode(msgs["video_windows"]))  # type: ignore[arg-type]

    def patched(base: dict[str, Any], path: tuple[Any, ...], value: Any, delete: bool = False) -> str:
        data = copy.deepcopy(base)
        target = data
        for key in path[:-1]:
            target = target[key]
        if delete:
            del target[path[-1]]
        else:
            target[path[-1]] = value
        return _json(data)

    text: list[tuple[str, str, str]] = [
        ("not_json", "{", "malformed"),
        ("not_an_object", "[1,2]", "malformed"),
        ("nan_literal", '{"type":"ping","seq":1,"time":NaN}', "malformed"),
        ("number_overflow", '{"type":"ping","seq":1,"time":1e400}', "invalid_value"),
        ("missing_type", '{"seq":1,"time":2.5}', "missing_field"),
        ("type_not_string", '{"type":5}', "wrong_type"),
        ("unknown_type", '{"type":"teleport"}', "unknown_type"),
        ("binary_type_as_json", '{"type":"state"}', "malformed"),
        ("unknown_field", patched(ping, ("extra",), 1), "unknown_field"),
        ("missing_field", patched(ping, ("time",), None, delete=True), "missing_field"),
        ("int_as_string", patched(ping, ("seq",), "1"), "wrong_type"),
        ("fractional_int", patched(ping, ("seq",), 1.5), "wrong_type"),
        ("bool_as_number", patched(ping, ("time",), True), "wrong_type"),
        ("null_not_optional", patched(ping, ("time",), None), "wrong_type"),
        ("negative_uint", patched(ping, ("seq",), -1), "invalid_value"),
        ("uint_overflow", patched(ping, ("seq",), 2**32), "invalid_value"),
        ("hello_version_mismatch", patched({**hello, "future_field": 1}, ("protocol_version",), 2), "version_mismatch"),
        (
            "hello_version_float",
            '{"type":"hello","protocol_version":2.0,"device_name":"RCSNode","role":"viewer","xr_available":false,'
            '"cached_assets":[]}',
            "version_mismatch",
        ),
        (
            "hello_version_fraction",
            '{"type":"hello","protocol_version":1.5,"device_name":"RCSNode","role":"viewer","xr_available":false,'
            '"cached_assets":[]}',
            "wrong_type",
        ),
        ("hello_version_wrong_type", patched(hello, ("protocol_version",), "1"), "wrong_type"),
        ("hello_empty_device_name", patched(hello, ("device_name",), ""), "invalid_value"),
        ("hello_long_device_name", patched(hello, ("device_name",), "x" * 65), "invalid_value"),
        ("hello_unknown_role", patched(hello, ("role",), "admin"), "invalid_value"),
        (
            "hello_lone_surrogate",
            '{"type":"hello","protocol_version":1,"device_name":"\\ud800","role":"viewer",'
            '"xr_available":false,"cached_assets":[]}',
            "invalid_value",
        ),
        ("welcome_version_mismatch", patched(welcome, ("protocol_version",), 0), "version_mismatch"),
        ("welcome_port_out_of_range", patched(welcome, ("settings", "port"), 70000), "invalid_value"),
        ("input_trigger_above_one", patched(inp, ("right", "index_trigger"), 1.5), "invalid_value"),
        ("input_thumbstick_below_minus_one", patched(inp, ("left", "thumbstick"), [-1.5, 0]), "invalid_value"),
        ("input_rot_not_unit", patched(inp, ("left", "rot"), [0, 0, 0, 2]), "invalid_value"),
        ("input_pos_wrong_length", patched(inp, ("head", "pos"), [0, 0]), "invalid_value"),
        ("input_vector_not_array", patched(inp, ("left", "vel"), {"x": 0}), "wrong_type"),
        ("input_nested_unknown_field", patched(inp, ("left", "grip"), 0.5), "unknown_field"),
        ("input_nested_missing_field", patched(inp, ("buttons", "Y"), None, delete=True), "missing_field"),
        ("input_hand_not_object", patched(inp, ("left",), []), "wrong_type"),
        ("input_tracked_not_bool", patched(inp, ("left", "tracked"), 1), "wrong_type"),
        ("input_negative_seq", patched(inp, ("seq",), -1), "invalid_value"),
        (
            "session_answer_without_ack",
            '{"type":"session","event":"menu_opened","reset_answer":"realign","timestamp":1}',
            "invalid_value",
        ),
        (
            "session_ack_without_answer",
            '{"type":"session","event":"reset_acknowledged","reset_answer":null,"timestamp":1}',
            "invalid_value",
        ),
        (
            "session_unknown_event",
            '{"type":"session","event":"paused","reset_answer":null,"timestamp":1}',
            "invalid_value",
        ),
        ("scene_root_with_parent", patched(scene, ("manifest", "bodies", 0, "parent"), 0), "invalid_value"),
        ("scene_parent_after_child", patched(scene, ("manifest", "bodies", 1, "parent"), 2), "invalid_value"),
        ("scene_no_bodies", patched(scene, ("manifest", "bodies"), []), "invalid_value"),
        ("scene_geom_body_out_of_range", patched(scene, ("manifest", "geoms", 0, "body"), 3), "invalid_value"),
        ("scene_geom_material_out_of_range", patched(scene, ("manifest", "geoms", 0, "material"), 2), "invalid_value"),
        ("scene_geom_unknown_type", patched(scene, ("manifest", "geoms", 0, "type"), "hfield"), "invalid_value"),
        ("scene_mesh_geom_without_mesh", patched(scene, ("manifest", "geoms", 6, "mesh"), None), "invalid_value"),
        ("scene_mesh_not_in_assets", patched(scene, ("manifest", "geoms", 6, "mesh"), "a" * 64), "invalid_value"),
        ("scene_asset_id_uppercase", patched(scene, ("manifest", "assets", 0), "A" * 64), "invalid_value"),
        (
            "scene_duplicate_asset",
            patched(scene, ("manifest", "assets", 1), scene["manifest"]["assets"][0]),
            "invalid_value",
        ),
        (
            "scene_texture_not_in_assets",
            patched(scene, ("manifest", "materials", 0, "texture"), "b" * 64),
            "invalid_value",
        ),
        ("scene_light_body_out_of_range", patched(scene, ("manifest", "lights", 1, "body"), 3), "invalid_value"),
        ("scene_rgba_above_one", patched(scene, ("manifest", "geoms", 1, "rgba"), [1, 1, 1.5, 1]), "invalid_value"),
        ("video_windows_duplicate_name", patched(windows, ("windows", 1, "name"), "wrist"), "invalid_value"),
        ("video_windows_duplicate_track", patched(windows, ("windows", 1, "track_id"), "0"), "invalid_value"),
        (
            "haptic_zero_duration",
            '{"type":"haptic","haptic":{"hand":"left","strength":1,"duration":0,"pulses":1,"gap":0}}',
            "invalid_value",
        ),
        (
            "status_text_too_long",
            '{"type":"status","status":{"recording":false,"last_command":null,"text":"' + "x" * 201 + '"}}',
            "invalid_value",
        ),
    ]
    out: list[dict[str, Any]] = [{"name": n, "code": c, "text": t} for n, t, c in text]
    out.append(
        {
            "name": "wrong_direction_text",
            "code": "wrong_direction",
            "text": p.encode(msgs["welcome"]),
            "direction": "to_server",
        }
    )
    out.append(
        {
            "name": "wrong_direction_input",
            "code": "wrong_direction",
            "text": p.encode(msgs["input"]),
            "direction": "to_browser",
        }
    )

    state = p.encode(msgs["state"])
    mesh = p.encode(msgs["asset_mesh"])
    texture = p.encode(msgs["asset_texture_png"])
    assert isinstance(state, bytes) and isinstance(mesh, bytes) and isinstance(texture, bytes)
    nan = struct.pack("<f", float("nan"))
    binary: list[tuple[str, bytes, str]] = [
        ("binary_empty", b"", "bad_binary"),
        ("binary_shorter_than_common_header", b"RX\x01", "bad_binary"),
        ("binary_bad_magic", _replace(state, 0, b"XR"), "bad_binary"),
        ("binary_version_mismatch", _replace(state, 3, b"\x02"), "version_mismatch"),
        ("binary_unknown_kind", _replace(state, 2, b"\x09"), "bad_binary"),
        ("state_header_truncated", state[:20], "bad_binary"),
        ("state_truncated", state[:-1], "bad_binary"),
        ("state_trailing_bytes", state + b"\0\0\0\0", "bad_binary"),
        ("state_count_too_large", _replace(state, 12, struct.pack("<I", 4)), "bad_binary"),
        ("state_nan_pose", _replace(state, 24 + 28, nan), "invalid_value"),
        ("state_nan_sim_time", _replace(state, 16, struct.pack("<d", float("inf"))), "invalid_value"),
        ("mesh_header_truncated", mesh[:40], "bad_binary"),
        ("mesh_truncated", mesh[:-4], "bad_binary"),
        ("mesh_unknown_flags", _with_id(_replace(mesh, 44, struct.pack("<I", 7))), "bad_binary"),
        ("mesh_no_vertices", _with_id(mesh[:36] + struct.pack("<III", 0, 0, 0)), "invalid_value"),
        ("mesh_face_index_out_of_range", _with_id(_replace(mesh, 48 + 48, struct.pack("<I", 4))), "invalid_value"),
        ("mesh_nan_vertex", _with_id(_replace(mesh, 48, nan)), "invalid_value"),
        ("mesh_id_mismatch", _replace(mesh, 4, b"\0" * 32), "invalid_value"),
        ("texture_header_truncated", texture[:51], "bad_binary"),
        ("texture_unknown_format", _with_id(_replace(texture, 44, b"\x03")), "bad_binary"),
        ("texture_reserved_not_zero", _with_id(_replace(texture, 45, b"\x01")), "bad_binary"),
        ("texture_length_mismatch", _with_id(texture + b"\0"), "bad_binary"),
        ("texture_zero_width", _with_id(_replace(texture, 36, struct.pack("<I", 0))), "invalid_value"),
        ("texture_wrong_signature", _with_id(_replace(texture, 52, b"\xff\xd8\xff\xe0")), "invalid_value"),
        ("texture_id_mismatch", _replace(texture, 4, b"\1" * 32), "invalid_value"),
    ]
    out += [{"name": n, "code": c, "binary": b} for n, b, c in binary]
    out.append({"name": "wrong_direction_binary", "code": "wrong_direction", "binary": state, "direction": "to_server"})
    return out
