"""WebSocket protocol between the rcs_webxr server and the browser app.

One dataclass per message type; :func:`encode` turns a message into a WebSocket frame payload (``str`` for a
JSON text frame, ``bytes`` for a binary frame) and :func:`decode` turns a payload back into a message. The
decoder is strict: unknown types, unknown, missing or wrongly typed fields, out-of-range values, non-finite
numbers, a wrong protocol version and truncated or inconsistent binary frames all raise
:class:`ProtocolError`, whose ``code`` says which kind of error it is. No code after the decoder sees a
dictionary.

The wire format is specified in ``extensions/rcs_webxr/protocol/README.md``; the TypeScript codec in
``web/src/protocol/codec.ts`` implements the same rules and both are tested against the golden fixtures in
``protocol/fixtures``.
"""

import math
import struct
from dataclasses import dataclass, field
from typing import Any, ClassVar, Literal

import numpy as np
from rcs.operator.controller_data import Buttons, ControllerData, HandState, PoseData
from rcs_webxr._schema import (
    ERROR_CODES,
    UINT32_MAX,
    ErrorCode,
    ProtocolError,
    dataclass_to_json,
    dump_json,
    from_json,
    json_loader,
    register,
    validate_fields,
    wire,
)
from rcs_webxr.types import (
    ASSET_ID_PATTERN,
    AlignmentInfo,
    HapticCommand,
    MeshAsset,
    Mode,
    Role,
    SceneManifest,
    ServerSettings,
    StateFrame,
    StatusInfo,
    TextureAsset,
    VideoWindow,
)

__all__ = [
    "BINARY_MAGIC",
    "CLOSE_PROTOCOL_ERROR",
    "CLOSE_REPLACED",
    "CLOSE_VERSION_MISMATCH",
    "ERROR_CODES",
    "KIND_MESH",
    "KIND_STATE",
    "KIND_TEXTURE",
    "MAX_BINARY_FRAME_BYTES",
    "MAX_TEXT_FRAME_BYTES",
    "MAX_TO_SERVER_FRAME_BYTES",
    "MESSAGE_TYPES",
    "PROTOCOL_VERSION",
    "Alignment",
    "Asset",
    "Direction",
    "ErrorCode",
    "Haptic",
    "Hello",
    "Input",
    "Message",
    "Ping",
    "Pong",
    "ProtocolError",
    "ProtocolVersionError",
    "RtcAnswer",
    "RtcCandidate",
    "RtcOffer",
    "SceneBegin",
    "SceneClear",
    "SceneEnd",
    "Session",
    "State",
    "Status",
    "VideoWindows",
    "Welcome",
    "decode",
    "encode",
    "version_mismatch_reason",
]

#: Version of the wire protocol. Client and server must use the same version.
PROTOCOL_VERSION = 1

#: First two bytes of every binary frame ("RX").
BINARY_MAGIC = b"RX"
KIND_STATE = 1
KIND_MESH = 2
KIND_TEXTURE = 3
TEXTURE_FORMATS = {1: "jpeg", 2: "png"}

#: Little-endian binary headers, see the protocol README for the byte offsets.
STATE_HEADER = struct.Struct("<2sBBIIId")  # 24 bytes
MESH_HEADER = struct.Struct("<2sBB32sIII")  # 48 bytes
TEXTURE_HEADER = struct.Struct("<2sBB32sIIB3sI")  # 52 bytes
MESH_FLAG_NORMALS = 1
MESH_FLAG_UVS = 2

#: Largest frame a browser may send (all its messages are small JSON); the server sets this as max_size.
MAX_TO_SERVER_FRAME_BYTES = 64 * 1024
#: Largest JSON text frame the server sends (UTF-8 bytes); a scene manifest is the largest.
MAX_TEXT_FRAME_BYTES = 16 * 1024 * 1024
#: Largest binary frame (one mesh or texture asset).
MAX_BINARY_FRAME_BYTES = 256 * 1024 * 1024

#: WebSocket close codes used by the server (4000-4999 are reserved for applications).
CLOSE_PROTOCOL_ERROR = 4000
CLOSE_VERSION_MISMATCH = 4001
CLOSE_REPLACED = 4002

Direction = Literal["to_server", "to_browser", "both"]
SessionEvent = Literal[
    "xr_entered",
    "xr_exited",
    "visible",
    "hidden",
    "menu_opened",
    "menu_closed",
    "tracking_reset",
    "reset_acknowledged",
]
ResetAnswer = Literal["realign", "frame_ok"]


class ProtocolVersionError(ProtocolError):
    """A ``hello``, ``welcome`` or binary frame carries a protocol version other than :data:`PROTOCOL_VERSION`."""

    def __init__(self, remote_version: int, message: str) -> None:
        super().__init__("version_mismatch", message)
        self.remote_version = remote_version


def version_mismatch_reason(server_version: int, client_version: int) -> str:
    """Close reason the server sends with :data:`CLOSE_VERSION_MISMATCH`."""
    return f"protocol version mismatch: server {server_version}, client {client_version}"


class Message:
    """Base class of all protocol messages."""

    __slots__ = ()
    TYPE: ClassVar[str]
    DIRECTION: ClassVar[Direction]
    BINARY: ClassVar[bool] = False

    def __post_init__(self) -> None:
        validate_fields(self, self.TYPE)


# ---------------------------------------------------------------------------------------------------------------
# messages, in the order of the protocol table
# ---------------------------------------------------------------------------------------------------------------


@register
@dataclass(frozen=True, slots=True)
class Hello(Message):
    """First message of the browser after the socket opens."""

    TYPE: ClassVar[str] = "hello"
    DIRECTION: ClassVar[Direction] = "to_server"

    protocol_version: int = field(
        metadata=wire(doc="protocol version of the browser; must equal PROTOCOL_VERSION", min=0, max=UINT32_MAX)
    )
    device_name: str = field(metadata=wire(doc='the page\'s device name, "RCSNode" by default', min_len=1, max_len=64))
    role: Role = field(metadata=wire(doc="requested role"))
    xr_available: bool = field(metadata=wire(doc="whether navigator.xr supports immersive-ar"))
    cached_assets: tuple[str, ...] = field(
        metadata=wire(
            doc="asset ids the browser holds from earlier connections; the server does not send them again",
            max_items=512,
            pattern=ASSET_ID_PATTERN,
            min_len=64,
            max_len=64,
        )
    )


@register
@dataclass(frozen=True, slots=True)
class Welcome(Message):
    """The server's answer to ``hello``."""

    TYPE: ClassVar[str] = "welcome"
    DIRECTION: ClassVar[Direction] = "to_browser"

    protocol_version: int = field(metadata=wire(doc="protocol version of the server", min=0, max=UINT32_MAX))
    role: Role = field(metadata=wire(doc="granted role"))
    mode: Mode = field(metadata=wire(doc="simulation (a MuJoCo scene follows) or hardware (passthrough only)"))
    client_id: int = field(metadata=wire(doc="server-assigned id of this connection, for logs", min=0, max=UINT32_MAX))
    server_version: str = field(metadata=wire(doc="rcs_webxr package version", max_len=64))
    settings: ServerSettings = field(metadata=wire(doc="the server's settings"))


@register
@dataclass(frozen=True, slots=True)
class Input(Message):
    """Controller and head state of one XR frame, in the aligned robot frame (RCS axes)."""

    TYPE: ClassVar[str] = "input"
    DIRECTION: ClassVar[Direction] = "to_server"

    left: HandState = field(metadata=wire(doc="left controller, in the aligned robot frame"))
    right: HandState = field(metadata=wire(doc="right controller, in the aligned robot frame"))
    buttons: Buttons = field(metadata=wire(doc="face buttons: A, B on the right controller, X, Y on the left"))
    head: PoseData = field(metadata=wire(doc="head (viewer) pose in the aligned robot frame"))
    timestamp: float = field(metadata=wire(doc="headset clock, s"))
    seq: int = field(metadata=wire(doc="increments by one per input message of a connection, starting at 0", min=0))

    def to_controller_data(self) -> ControllerData:
        return ControllerData(
            left=self.left,
            right=self.right,
            buttons=self.buttons,
            head=self.head,
            timestamp=self.timestamp,
            seq=self.seq,
        )

    @classmethod
    def from_controller_data(cls, data: ControllerData) -> "Input":
        return cls(
            left=data.left,
            right=data.right,
            buttons=data.buttons,
            head=data.head,
            timestamp=data.timestamp,
            seq=data.seq,
        )


@register
@dataclass(frozen=True, slots=True)
class Session(Message):
    """A change of the XR session, the menu or tracking in the browser."""

    TYPE: ClassVar[str] = "session"
    DIRECTION: ClassVar[Direction] = "to_server"

    event: SessionEvent = field(metadata=wire(doc="what happened"))
    reset_answer: ResetAnswer | None = field(metadata=wire(doc='set if and only if event is "reset_acknowledged"'))
    timestamp: float = field(metadata=wire(doc="headset clock, s"))

    def __post_init__(self) -> None:
        validate_fields(self, self.TYPE)
        if (self.event == "reset_acknowledged") != (self.reset_answer is not None):
            msg = f"session.reset_answer must be set if and only if event is 'reset_acknowledged' ({self.event!r})"
            raise ProtocolError(code="invalid_value", message=msg)


@register
@dataclass(frozen=True, slots=True)
class Alignment(Message):
    """The aligned robot frame changed."""

    TYPE: ClassVar[str] = "alignment"
    DIRECTION: ClassVar[Direction] = "to_server"

    alignment: AlignmentInfo = field(metadata=wire(doc="the new robot frame and how it was set"))


@register
@dataclass(frozen=True, slots=True)
class SceneBegin(Message):
    """Starts a scene: the manifest; the assets the browser lacks follow, then ``scene_end``."""

    TYPE: ClassVar[str] = "scene_begin"
    DIRECTION: ClassVar[Direction] = "to_browser"

    manifest: SceneManifest = field(metadata=wire(doc="the scene"))


@register
@dataclass(frozen=True, slots=True)
class Asset(Message):
    """One mesh or texture (binary frame)."""

    TYPE: ClassVar[str] = "asset"
    DIRECTION: ClassVar[Direction] = "to_browser"
    BINARY: ClassVar[bool] = True

    asset: MeshAsset | TextureAsset = field(metadata=wire(doc="a MeshAsset or a TextureAsset"))


@register
@dataclass(frozen=True, slots=True)
class SceneEnd(Message):
    """All assets of the scene are sent; the browser shows the scene."""

    TYPE: ClassVar[str] = "scene_end"
    DIRECTION: ClassVar[Direction] = "to_browser"

    scene_id: int = field(
        metadata=wire(doc="SceneManifest.scene_id of the scene whose assets are complete", min=0, max=UINT32_MAX)
    )


@register
@dataclass(frozen=True, slots=True)
class State(Message):
    """Body poses of the current scene (binary frame, droppable)."""

    TYPE: ClassVar[str] = "state"
    DIRECTION: ClassVar[Direction] = "to_browser"
    BINARY: ClassVar[bool] = True

    frame: StateFrame = field(metadata=wire(doc="the body poses"))


@register
@dataclass(frozen=True, slots=True)
class SceneClear(Message):
    """Removes the scene."""

    TYPE: ClassVar[str] = "scene_clear"
    DIRECTION: ClassVar[Direction] = "to_browser"

    scene_id: int = field(metadata=wire(doc="SceneManifest.scene_id of the scene to remove", min=0, max=UINT32_MAX))


@register
@dataclass(frozen=True, slots=True)
class VideoWindows(Message):
    """The complete list of camera windows; replaces any earlier list."""

    TYPE: ClassVar[str] = "video_windows"
    DIRECTION: ClassVar[Direction] = "to_browser"

    windows: tuple[VideoWindow, ...] = field(
        metadata=wire(doc="all camera windows; an empty list removes all windows", max_items=64)
    )

    def __post_init__(self) -> None:
        validate_fields(self, self.TYPE)
        names = [w.name for w in self.windows]
        tracks = [w.track_id for w in self.windows if w.track_id is not None]
        if len(set(names)) != len(names):
            msg = "video_windows.windows: window names must be unique"
            raise ProtocolError(code="invalid_value", message=msg)
        if len(set(tracks)) != len(tracks):
            msg = "video_windows.windows: track ids must be unique"
            raise ProtocolError(code="invalid_value", message=msg)


@register
@dataclass(frozen=True, slots=True)
class RtcOffer(Message):
    """WebRTC session description of type "offer"."""

    TYPE: ClassVar[str] = "rtc_offer"
    DIRECTION: ClassVar[Direction] = "both"

    sdp: str = field(metadata=wire(doc="SDP text (RTCSessionDescription.sdp)", min_len=1, max_len=60_000))


@register
@dataclass(frozen=True, slots=True)
class RtcAnswer(Message):
    """WebRTC session description of type "answer"."""

    TYPE: ClassVar[str] = "rtc_answer"
    DIRECTION: ClassVar[Direction] = "both"

    sdp: str = field(metadata=wire(doc="SDP text (RTCSessionDescription.sdp)", min_len=1, max_len=60_000))


@register
@dataclass(frozen=True, slots=True)
class RtcCandidate(Message):
    """A trickled ICE candidate; an empty ``candidate`` marks the end of candidates."""

    TYPE: ClassVar[str] = "rtc_candidate"
    DIRECTION: ClassVar[Direction] = "both"

    candidate: str = field(metadata=wire(doc="RTCIceCandidate.candidate", max_len=2048))
    sdp_mid: str | None = field(metadata=wire(doc="RTCIceCandidate.sdpMid", max_len=64))
    sdp_mline_index: int | None = field(metadata=wire(doc="RTCIceCandidate.sdpMLineIndex", min=0, max=65535))


@register
@dataclass(frozen=True, slots=True)
class Status(Message):
    """Robot-side status for the status line and the recording indicator."""

    TYPE: ClassVar[str] = "status"
    DIRECTION: ClassVar[Direction] = "to_browser"

    status: StatusInfo = field(metadata=wire(doc="the status"))


@register
@dataclass(frozen=True, slots=True)
class Haptic(Message):
    """Vibrate a controller."""

    TYPE: ClassVar[str] = "haptic"
    DIRECTION: ClassVar[Direction] = "to_browser"

    haptic: HapticCommand = field(metadata=wire(doc="the vibration"))


@register
@dataclass(frozen=True, slots=True)
class Ping(Message):
    """Round-trip probe; the receiver answers with ``pong`` at once."""

    TYPE: ClassVar[str] = "ping"
    DIRECTION: ClassVar[Direction] = "both"

    seq: int = field(metadata=wire(doc="chosen by the sender, echoed in pong", min=0, max=UINT32_MAX))
    time: float = field(metadata=wire(doc="sender's clock when sending, s"))


@register
@dataclass(frozen=True, slots=True)
class Pong(Message):
    """Answer to ``ping``."""

    TYPE: ClassVar[str] = "pong"
    DIRECTION: ClassVar[Direction] = "both"

    seq: int = field(metadata=wire(doc="ping.seq", min=0, max=UINT32_MAX))
    ping_time: float = field(metadata=wire(doc="ping.time, unchanged"))
    time: float = field(metadata=wire(doc="responder's clock when answering, s"))


#: All message classes by type, in the order of the protocol table.
_ALL_MESSAGES: tuple[type[Message], ...] = (
    Hello,
    Welcome,
    Input,
    Session,
    Alignment,
    SceneBegin,
    Asset,
    SceneEnd,
    State,
    SceneClear,
    VideoWindows,
    RtcOffer,
    RtcAnswer,
    RtcCandidate,
    Status,
    Haptic,
    Ping,
    Pong,
)
MESSAGE_TYPES: dict[str, type[Message]] = {cls.TYPE: cls for cls in _ALL_MESSAGES}

_VERSIONED = frozenset({"hello", "welcome"})


# ---------------------------------------------------------------------------------------------------------------
# encoding
# ---------------------------------------------------------------------------------------------------------------


def encode(msg: Message) -> str | bytes:
    """Encodes a message: ``str`` (JSON text frame) or ``bytes`` (binary frame for ``asset`` and ``state``)."""
    if not isinstance(msg, Message) or type(msg) not in MESSAGE_TYPES.values():
        msg_text = f"cannot encode {type(msg).__name__}, expected a protocol message"
        raise TypeError(msg_text)
    if isinstance(msg, State):
        return _encode_state(msg.frame)
    if isinstance(msg, Asset):
        return _encode_asset(msg.asset)
    return dump_json({"type": msg.TYPE, **dataclass_to_json(msg)})


def _encode_state(frame: StateFrame) -> bytes:
    header = STATE_HEADER.pack(
        BINARY_MAGIC, KIND_STATE, PROTOCOL_VERSION, frame.scene_id, frame.seq, len(frame.poses), frame.sim_time
    )
    return header + np.ascontiguousarray(frame.poses, dtype="<f4").tobytes()


def _encode_asset(asset: MeshAsset | TextureAsset) -> bytes:
    kind = KIND_MESH if isinstance(asset, MeshAsset) else KIND_TEXTURE
    return BINARY_MAGIC + bytes([kind, PROTOCOL_VERSION]) + bytes.fromhex(asset.id) + asset.content_bytes()


# ---------------------------------------------------------------------------------------------------------------
# decoding
# ---------------------------------------------------------------------------------------------------------------

_load_json = json_loader()


def decode(data: str | bytes | bytearray | memoryview, *, direction: Direction | None = None) -> Message:
    """Decodes a WebSocket frame payload into a message.

    ``str`` is a text frame (JSON), bytes-like is a binary frame. With ``direction="to_server"`` (on the
    server) or ``"to_browser"`` (in a client) only messages that may travel in that direction are accepted.
    Raises :class:`ProtocolError`.
    """
    if isinstance(data, str):
        msg = _decode_text(data, direction)
    elif isinstance(data, bytes | bytearray | memoryview):
        msg = _decode_binary(memoryview(data).cast("B"), direction)
    else:
        text = f"frame payload must be str or bytes, got {type(data).__name__}"
        raise ProtocolError(code="malformed", message=text)
    return msg


def _check_direction(cls: type[Message], direction: Direction | None) -> None:
    if direction is None or cls.DIRECTION in ("both", direction):
        return
    msg = f"{cls.TYPE} messages travel {cls.DIRECTION.replace('_', ' ')}, not {direction.replace('_', ' ')}"
    raise ProtocolError(code="wrong_direction", message=msg)


def _decode_text(text: str, direction: Direction | None) -> Message:
    limit = MAX_TO_SERVER_FRAME_BYTES if direction == "to_server" else MAX_TEXT_FRAME_BYTES
    if len(text) > limit or (4 * len(text) > limit and len(text.encode("utf-8", "surrogatepass")) > limit):
        msg = f"text frame is larger than {limit} bytes"
        raise ProtocolError(code="too_large", message=msg)
    try:
        obj = _load_json(text)
    except ProtocolError:
        raise
    except ValueError as e:
        msg = f"invalid JSON: {e}"
        raise ProtocolError(code="malformed", message=msg) from None
    if not isinstance(obj, dict):
        msg = "a text frame must be a JSON object"
        raise ProtocolError(code="malformed", message=msg)
    if "type" not in obj:
        msg = "message: missing field 'type'"
        raise ProtocolError(code="missing_field", message=msg)
    msg_type = obj["type"]
    if not isinstance(msg_type, str):
        msg = f"message.type: expected string, got {type(msg_type).__name__}"
        raise ProtocolError(code="wrong_type", message=msg)
    cls = MESSAGE_TYPES.get(msg_type)
    if cls is None:
        msg = f"unknown message type {msg_type!r}"
        raise ProtocolError(code="unknown_type", message=msg)
    if cls.BINARY:
        msg = f"{msg_type} messages are binary frames, not JSON"
        raise ProtocolError(code="malformed", message=msg)
    _check_direction(cls, direction)
    if msg_type in _VERSIONED:
        _check_version(msg_type, obj.get("protocol_version"))
    return from_json(cls, obj, msg_type, skip=frozenset({"type"}))


def _check_version(msg_type: str, version: Any) -> None:
    # checked before the other fields so that a client of another version gets a version error, not a
    # complaint about fields that its version has and this one has not
    if isinstance(version, bool) or not isinstance(version, int | float):
        return
    if math.isfinite(version) and float(version).is_integer() and version != PROTOCOL_VERSION:
        msg = f"{msg_type}.protocol_version is {int(version)}, this side speaks version {PROTOCOL_VERSION}"
        raise ProtocolVersionError(remote_version=int(version), message=msg)


def _bad(message: str) -> ProtocolError:
    return ProtocolError(code="bad_binary", message=message)


def _decode_binary(buf: memoryview, direction: Direction | None) -> Message:
    size = len(buf)
    if size > MAX_BINARY_FRAME_BYTES:
        msg = f"binary frame is larger than {MAX_BINARY_FRAME_BYTES} bytes"
        raise ProtocolError(code="too_large", message=msg)
    if size < 4:
        msg = f"binary frame is truncated: {size} bytes, the common header has 4"
        raise _bad(msg)
    if bytes(buf[:2]) != BINARY_MAGIC:
        msg = f"binary frame does not start with {BINARY_MAGIC!r}"
        raise _bad(msg)
    kind, version = buf[2], buf[3]
    if version != PROTOCOL_VERSION:
        msg = f"binary frame has protocol version {version}, this side speaks version {PROTOCOL_VERSION}"
        raise ProtocolVersionError(remote_version=version, message=msg)
    if kind == KIND_STATE:
        _check_direction(State, direction)
        return _decode_state(buf)
    if kind in (KIND_MESH, KIND_TEXTURE):
        _check_direction(Asset, direction)
        return _decode_mesh(buf) if kind == KIND_MESH else _decode_texture(buf)
    msg = f"unknown binary frame kind {kind}"
    raise _bad(msg)


def _require_size(name: str, buf: memoryview, header: int, expected: int | None = None) -> None:
    if len(buf) < header:
        msg = f"{name} frame is truncated: {len(buf)} bytes, the header has {header}"
        raise _bad(msg)
    if expected is not None and len(buf) != expected:
        word = "truncated" if len(buf) < expected else "too long"
        msg = f"{name} frame is {word}: {len(buf)} bytes, the header announces {expected}"
        raise _bad(msg)


def _wrap(fn: Any, path: str) -> Any:
    try:
        return fn()
    except ProtocolError as e:
        raise ProtocolError(e.code, f"{path}: {e.detail}") from None


def _decode_state(buf: memoryview) -> State:
    _require_size("state", buf, STATE_HEADER.size)
    _, _, _, scene_id, seq, count, sim_time = STATE_HEADER.unpack_from(buf)
    _require_size("state", buf, STATE_HEADER.size, STATE_HEADER.size + 28 * count)
    poses = np.frombuffer(buf, dtype="<f4", count=7 * count, offset=STATE_HEADER.size).reshape(count, 7)
    if poses.dtype != np.float32:  # pragma: no cover - only on big-endian machines
        poses = poses.astype(np.float32)
    frame = _wrap(lambda: StateFrame(scene_id=scene_id, seq=seq, sim_time=sim_time, poses=poses), "state")
    return State(frame=frame)


def _check_id(path: str, digest: bytes, asset: MeshAsset | TextureAsset) -> None:
    if digest.hex() != asset.id:
        msg = f"{path}: asset id {digest.hex()} does not match the content (sha256 {asset.id})"
        raise ProtocolError(code="invalid_value", message=msg)


def _decode_mesh(buf: memoryview) -> Asset:
    _require_size("mesh asset", buf, MESH_HEADER.size)
    _, _, _, digest, n_vert, n_face, flags = MESH_HEADER.unpack_from(buf)
    if flags & ~(MESH_FLAG_NORMALS | MESH_FLAG_UVS):
        msg = f"mesh asset has unknown flags {flags:#x}"
        raise _bad(msg)
    has_normals = bool(flags & MESH_FLAG_NORMALS)
    has_uvs = bool(flags & MESH_FLAG_UVS)
    expected = MESH_HEADER.size + 12 * n_vert + 12 * n_face + (12 * n_vert if has_normals else 0)
    expected += 8 * n_vert if has_uvs else 0
    _require_size("mesh asset", buf, MESH_HEADER.size, expected)
    offset = MESH_HEADER.size

    def take(dtype: str, rows: int, cols: int) -> np.ndarray:
        nonlocal offset
        arr = np.frombuffer(buf, dtype=dtype, count=rows * cols, offset=offset).reshape(rows, cols)
        offset += 4 * rows * cols
        return arr

    vertices = take("<f4", n_vert, 3)
    faces = take("<u4", n_face, 3)
    normals = take("<f4", n_vert, 3) if has_normals else None
    uvs = take("<f4", n_vert, 2) if has_uvs else None
    asset = _wrap(lambda: MeshAsset(vertices=vertices, faces=faces, normals=normals, uvs=uvs), "asset")
    _check_id("asset", digest, asset)
    return Asset(asset=asset)


def _decode_texture(buf: memoryview) -> Asset:
    _require_size("texture asset", buf, TEXTURE_HEADER.size)
    _, _, _, digest, width, height, fmt, reserved, length = TEXTURE_HEADER.unpack_from(buf)
    if fmt not in TEXTURE_FORMATS:
        msg = f"texture asset has unknown format {fmt}"
        raise _bad(msg)
    if reserved != b"\0\0\0":
        msg = "texture asset reserved bytes must be zero"
        raise _bad(msg)
    _require_size("texture asset", buf, TEXTURE_HEADER.size, TEXTURE_HEADER.size + length)
    data = bytes(buf[TEXTURE_HEADER.size :])
    asset = _wrap(
        lambda: TextureAsset(format=TEXTURE_FORMATS[fmt], width=width, height=height, data=data),  # type: ignore[arg-type]
        "asset",
    )
    _check_id("asset", digest, asset)
    return Asset(asset=asset)
