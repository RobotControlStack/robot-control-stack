"""Typed data of the rcs_webxr extension: scene, state, video, alignment, feedback and server settings.

All classes are frozen dataclasses with slots. Every field is validated in ``__post_init__`` against the
same type specs that the protocol decoder and the TypeScript codec use (see :mod:`rcs_webxr._schema`);
invalid values raise :class:`rcs_webxr.protocol.ProtocolError` (a ``ValueError``) with the code
``wrong_type`` or ``invalid_value``. Lists are accepted for tuple fields and stored as tuples.

Frames and units: everything is in the RCS/MuJoCo frame (metres, right-handed, x forward, y left, z up,
quaternions xyzw) unless a field says otherwise. Scene data is in MuJoCo's world frame and the browser
places the whole scene in the aligned robot frame. Times are seconds.

Bulk data (state poses, mesh arrays) are numpy arrays whose dtype and shape are checked; they are not
copied, so do not modify an array after handing it to one of these classes.

The controller input types (``ControllerData``, ``HandState``, ``Buttons``, ``PoseData``) live in rcs-core,
``rcs.operator.controller_data``, and are re-exported here for convenience.
"""

import hashlib
import struct
from dataclasses import dataclass, field
from typing import ClassVar, Literal

import numpy as np
from rcs.operator.controller_data import (
    Buttons,
    ControllerData,
    HandState,
    PoseData,
    Quat,
    Vec2,
    Vec3,
)
from rcs_webxr._schema import UINT32_MAX, ProtocolError, register, validate_fields, wire

__all__ = [
    "AlignmentInfo",
    "AlignmentMethod",
    "BodySpec",
    "Buttons",
    "ControllerData",
    "GeomSpec",
    "GeomType",
    "HandState",
    "HapticCommand",
    "LightSpec",
    "LightType",
    "MaterialSpec",
    "MeshAsset",
    "Mode",
    "PoseData",
    "Role",
    "SceneManifest",
    "ServerSettings",
    "StateFrame",
    "StatusInfo",
    "StreamConfig",
    "TextureAsset",
    "VideoWindow",
    "WindowPlacement",
]

Vec4 = tuple[float, float, float, float]
Role = Literal["operator", "viewer"]
Mode = Literal["simulation", "hardware"]
GeomType = Literal["plane", "box", "sphere", "capsule", "ellipsoid", "cylinder", "mesh"]
LightType = Literal["directional", "spot", "point"]
AlignmentMethod = Literal["manual", "offset", "restored"]
Command = Literal["start", "success", "failure"]
Hand = Literal["left", "right", "both"]
TextureFormat = Literal["jpeg", "png"]

#: Lowercase hex SHA-256, the form of every asset id.
ASSET_ID_PATTERN = "[0-9a-f]{64}"

PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
JPEG_SIGNATURE = b"\xff\xd8\xff"


def _fail(message: str) -> ProtocolError:
    return ProtocolError(code="invalid_value", message=message)


# ---------------------------------------------------------------------------------------------------------------
# server settings, alignment and feedback
# ---------------------------------------------------------------------------------------------------------------


@register
@dataclass(frozen=True, slots=True)
class ServerSettings:
    """Settings of the WebXR server; sent to the browser in ``welcome``."""

    host: str = field(default="0.0.0.0", metadata=wire(doc="interface to bind", min_len=1, max_len=255))
    port: int = field(default=8443, metadata=wire(doc="one port for the page and the WebSocket", min=1, max=65535))
    tls: bool = field(
        default=True, metadata=wire(doc="HTTPS with a self-signed certificate; off for adb reverse over USB")
    )
    stale_input_timeout: float = field(
        default=0.2, metadata=wire(doc='s without input until "no data"', gt=0.0, max=60.0)
    )
    state_rate: float = field(default=60.0, metadata=wire(doc="Hz of state frames", gt=0.0, max=1000.0))
    ping_interval: float = field(default=1.0, metadata=wire(doc="s between pings of either side", gt=0.0, max=3600.0))

    def __post_init__(self) -> None:
        validate_fields(self)


@register
@dataclass(frozen=True, slots=True)
class AlignmentInfo:
    """The aligned robot frame as the headset holds it.

    ``robot_pose`` is the pose of the robot frame relative to the browser's XR reference space
    (``local-floor``), expressed in RCS axes (see :mod:`rcs_webxr.conventions`). The reference space moves
    between sessions and on tracking resets, so Python uses this only for logging; controller poses arrive
    already expressed in the robot frame.
    """

    robot_pose: PoseData = field(
        metadata=wire(doc="pose of the robot frame in the XR reference space, RCS axes, m and xyzw")
    )
    method: AlignmentMethod = field(
        metadata=wire(doc="manual: grab and place; offset: slider; restored: from a persistent anchor")
    )
    persistent: bool = field(
        metadata=wire(doc="whether the frame is stored in a persistent anchor and survives the session")
    )
    timestamp: float = field(metadata=wire(doc="headset clock, s"))

    def __post_init__(self) -> None:
        validate_fields(self)


@register
@dataclass(frozen=True, slots=True)
class StatusInfo:
    """What the status line in the headset shows about the robot side."""

    recording: bool = field(metadata=wire(doc="whether an episode is being recorded; drives the red recording dot"))
    last_command: Command | None = field(metadata=wire(doc="the last recording command, None before the first"))
    text: str = field(metadata=wire(doc="short free text for the status line, may be empty", max_len=200))

    def __post_init__(self) -> None:
        validate_fields(self)


@register
@dataclass(frozen=True, slots=True)
class HapticCommand:
    """A controller vibration: ``pulses`` pulses of ``duration`` seconds, ``gap`` seconds apart."""

    hand: Hand = field(metadata=wire(doc="controller to vibrate"))
    strength: float = field(metadata=wire(doc="intensity 0..1", min=0.0, max=1.0))
    duration: float = field(metadata=wire(doc="s per pulse", gt=0.0, max=5.0))
    pulses: int = field(
        metadata=wire(doc="number of pulses (1 for start, e.g. 2 for success, 3 for failure)", min=1, max=10)
    )
    gap: float = field(metadata=wire(doc="s between pulses", min=0.0, max=2.0))

    def __post_init__(self) -> None:
        validate_fields(self)


# ---------------------------------------------------------------------------------------------------------------
# scene
# ---------------------------------------------------------------------------------------------------------------


@register
@dataclass(frozen=True, slots=True)
class BodySpec:
    """One body of the scene. Its index in ``SceneManifest.bodies`` is its row in every ``state`` frame."""

    name: str = field(metadata=wire(doc="MuJoCo body name, may be empty"))
    parent: int = field(
        metadata=wire(doc="index of the parent body, -1 only for the root (index 0)", min=-1, max=UINT32_MAX)
    )
    pos: Vec3 = field(metadata=wire(doc="initial world position, m"))
    rot: Quat = field(metadata=wire(doc="initial world orientation, xyzw", unit=True))

    def __post_init__(self) -> None:
        validate_fields(self)


@register
@dataclass(frozen=True, slots=True)
class GeomSpec:
    """One visual geom, attached to a body.

    ``size`` follows MuJoCo's ``geom_size`` (metres): plane (half x, half y, grid spacing; 0 means infinite),
    box (half x, half y, half z), sphere (radius, 0, 0), capsule and cylinder (radius, half length along z,
    0), ellipsoid (radius x, radius y, radius z), mesh (unused, 0, 0, 0; the vertices carry the size).
    """

    name: str = field(metadata=wire(doc="MuJoCo geom name, may be empty"))
    body: int = field(metadata=wire(doc="index into SceneManifest.bodies", min=0, max=UINT32_MAX))
    type: GeomType = field(metadata=wire(doc="MuJoCo geom type"))
    size: Vec3 = field(metadata=wire(doc="MuJoCo geom_size, m; meaning per type in the class description", min=0.0))
    pos: Vec3 = field(metadata=wire(doc="position in the body frame, m"))
    rot: Quat = field(metadata=wire(doc="orientation in the body frame, xyzw", unit=True))
    rgba: Vec4 = field(metadata=wire(doc="geom colour, used when material is None", min=0.0, max=1.0))
    material: int | None = field(metadata=wire(doc="index into SceneManifest.materials", min=0, max=UINT32_MAX))
    mesh: str | None = field(
        metadata=wire(doc="asset id, iff type is mesh", pattern=ASSET_ID_PATTERN, min_len=64, max_len=64)
    )
    group: int = field(metadata=wire(doc="MuJoCo geom group", min=0, max=31))

    def __post_init__(self) -> None:
        validate_fields(self)
        if (self.type == "mesh") != (self.mesh is not None):
            msg = f"GeomSpec.mesh must be set if and only if type is 'mesh' (type {self.type!r})"
            raise _fail(msg)


@register
@dataclass(frozen=True, slots=True)
class MaterialSpec:
    """A MuJoCo material (``mat_*`` arrays)."""

    name: str = field(metadata=wire(doc="MuJoCo material name, may be empty"))
    rgba: Vec4 = field(metadata=wire(doc="colour, mat_rgba", min=0.0, max=1.0))
    specular: float = field(metadata=wire(doc="mat_specular", min=0.0, max=1.0))
    shininess: float = field(metadata=wire(doc="mat_shininess", min=0.0, max=1.0))
    reflectance: float = field(metadata=wire(doc="mat_reflectance", min=0.0, max=1.0))
    emission: float = field(metadata=wire(doc="mat_emission", min=0.0))
    texture: str | None = field(metadata=wire(doc="texture asset id", pattern=ASSET_ID_PATTERN, min_len=64, max_len=64))
    texrepeat: Vec2 = field(metadata=wire(doc="texture repetitions, as mat_texrepeat"))
    texuniform: bool = field(metadata=wire(doc="repeat per metre instead of per object, as mat_texuniform"))

    def __post_init__(self) -> None:
        validate_fields(self)


@register
@dataclass(frozen=True, slots=True)
class LightSpec:
    """A MuJoCo light. ``pos`` and ``dir`` are relative to the body the light is attached to."""

    name: str = field(metadata=wire(doc="MuJoCo light name, may be empty"))
    body: int = field(metadata=wire(doc="index into SceneManifest.bodies", min=0, max=UINT32_MAX))
    type: LightType = field(metadata=wire(doc="light type; MuJoCo's image lights are not exported"))
    pos: Vec3 = field(metadata=wire(doc="m, in the body frame"))
    dir: Vec3 = field(metadata=wire(doc="direction in the body frame (spot and directional lights)"))
    diffuse: Vec3 = field(metadata=wire(doc="rgb", min=0.0))
    ambient: Vec3 = field(metadata=wire(doc="rgb", min=0.0))
    specular: Vec3 = field(metadata=wire(doc="rgb", min=0.0))
    attenuation: Vec3 = field(metadata=wire(doc="constant, linear, quadratic", min=0.0))
    cutoff: float = field(metadata=wire(doc="spot cutoff angle, degrees", min=0.0, max=180.0))
    exponent: float = field(metadata=wire(doc="spot exponent", min=0.0))
    castshadow: bool = field(metadata=wire(doc="whether the light casts shadows"))
    active: bool = field(metadata=wire(doc="whether the light is on"))

    def __post_init__(self) -> None:
        validate_fields(self)


@register
@dataclass(frozen=True, slots=True)
class SceneManifest:
    """Everything the browser needs to build the scene except the binary assets.

    Index rules (checked): ``bodies[0]`` is the root (MuJoCo's world body) with ``parent == -1``; every other
    body has ``0 <= parent < its own index``. Geom and light ``body`` indices, geom ``material`` indices and
    all asset ids referenced by geoms and materials point into this manifest; ``assets`` lists every asset
    id the scene needs exactly once.
    """

    scene_id: int = field(metadata=wire(doc="chosen by the server, new for every scene_begin", min=0, max=UINT32_MAX))
    name: str = field(metadata=wire(doc="model name"))
    center: Vec3 = field(
        metadata=wire(doc="centre of the model (mjModel.stat.center), m; for the desktop viewer's camera")
    )
    extent: float = field(metadata=wire(doc="size of the model (mjModel.stat.extent), m", gt=0.0))
    bodies: tuple[BodySpec, ...] = field(
        metadata=wire(
            doc="all bodies, index 0 is the root; row i of every state frame belongs to bodies[i]", max_items=10_000
        )
    )
    geoms: tuple[GeomSpec, ...] = field(metadata=wire(doc="visual geoms that pass the group filter", max_items=100_000))
    materials: tuple[MaterialSpec, ...] = field(
        metadata=wire(doc="materials referenced by index from geoms", max_items=10_000)
    )
    lights: tuple[LightSpec, ...] = field(metadata=wire(doc="lights", max_items=100))
    assets: tuple[str, ...] = field(
        metadata=wire(
            doc="ids of all mesh and texture assets the scene uses, each once",
            max_items=100_000,
            pattern=ASSET_ID_PATTERN,
            min_len=64,
            max_len=64,
        )
    )

    def __post_init__(self) -> None:
        validate_fields(self)
        n = len(self.bodies)
        if n == 0:
            msg = "SceneManifest.bodies must contain at least the root body"
            raise _fail(msg)
        for i, body in enumerate(self.bodies):
            if (i == 0 and body.parent != -1) or (i > 0 and not 0 <= body.parent < i):
                msg = f"SceneManifest.bodies[{i}].parent must be {'-1' if i == 0 else f'in [0, {i})'}"
                raise _fail(msg + f", got {body.parent}")
        assets = set(self.assets)
        if len(assets) != len(self.assets):
            msg = "SceneManifest.assets must not contain duplicates"
            raise _fail(msg)
        for i, geom in enumerate(self.geoms):
            if geom.body >= n:
                msg = f"SceneManifest.geoms[{i}].body {geom.body} is not a body index (< {n})"
                raise _fail(msg)
            if geom.material is not None and geom.material >= len(self.materials):
                msg = f"SceneManifest.geoms[{i}].material {geom.material} is not a material index"
                raise _fail(msg)
            if geom.mesh is not None and geom.mesh not in assets:
                msg = f"SceneManifest.geoms[{i}].mesh is not listed in assets"
                raise _fail(msg)
        for i, material in enumerate(self.materials):
            if material.texture is not None and material.texture not in assets:
                msg = f"SceneManifest.materials[{i}].texture is not listed in assets"
                raise _fail(msg)
        for i, light in enumerate(self.lights):
            if light.body >= n:
                msg = f"SceneManifest.lights[{i}].body {light.body} is not a body index (< {n})"
                raise _fail(msg)


@register
@dataclass(frozen=True, slots=True, eq=False)
class MeshAsset:
    """A triangle mesh in its mesh frame (as ``mjModel.mesh_vert``); the geom pose places that frame.

    All per-vertex arrays share the vertex index (as three.js non-indexed attributes): an exporter that has
    separate normal or UV indices duplicates vertices. Faces are counter-clockwise seen from outside.
    ``id`` is the asset id: lowercase hex SHA-256 of the frame bytes after the id (see protocol README).
    """

    KIND: ClassVar[str] = "mesh"

    vertices: np.ndarray = field(metadata=wire(doc="(V, 3), m", dtype="float32", shape=(None, 3)))
    faces: np.ndarray = field(metadata=wire(doc="(F, 3) vertex indices", dtype="uint32", shape=(None, 3)))
    normals: np.ndarray | None = field(metadata=wire(doc="(V, 3) unit normals", dtype="float32", shape=(None, 3)))
    uvs: np.ndarray | None = field(metadata=wire(doc="(V, 2) texture coordinates", dtype="float32", shape=(None, 2)))
    id: str = field(
        init=False, metadata=wire(doc="asset id: lowercase hex SHA-256 of the frame bytes after the id (computed)")
    )

    def __post_init__(self) -> None:
        validate_fields(self)
        v = len(self.vertices)
        if v == 0 or len(self.faces) == 0:
            msg = "MeshAsset must have at least one vertex and one face"
            raise _fail(msg)
        if v > UINT32_MAX or len(self.faces) > UINT32_MAX:  # pragma: no cover - needs > 4e9 elements
            msg = "MeshAsset is too large"
            raise _fail(msg)
        for name in ("normals", "uvs"):
            arr = getattr(self, name)
            if arr is not None and len(arr) != v:
                msg = f"MeshAsset.{name} must have one row per vertex ({v}), got {len(arr)}"
                raise _fail(msg)
        if int(self.faces.max()) >= v:
            msg = f"MeshAsset.faces index {int(self.faces.max())} is out of range for {v} vertices"
            raise _fail(msg)
        object.__setattr__(self, "id", hashlib.sha256(self.content_bytes()).hexdigest())

    @property
    def flags(self) -> int:
        """Bit 0: has normals, bit 1: has UVs."""
        return (1 if self.normals is not None else 0) | (2 if self.uvs is not None else 0)

    def content_bytes(self) -> bytes:
        """The frame bytes after the id: counts, flags and the arrays, little-endian."""
        parts = [
            struct.pack("<III", len(self.vertices), len(self.faces), self.flags),
            np.ascontiguousarray(self.vertices, dtype="<f4").tobytes(),
            np.ascontiguousarray(self.faces, dtype="<u4").tobytes(),
        ]
        if self.normals is not None:
            parts.append(np.ascontiguousarray(self.normals, dtype="<f4").tobytes())
        if self.uvs is not None:
            parts.append(np.ascontiguousarray(self.uvs, dtype="<f4").tobytes())
        return b"".join(parts)

    def __eq__(self, other: object) -> bool:
        return isinstance(other, MeshAsset) and other.id == self.id

    def __hash__(self) -> int:
        return hash(self.id)


@register
@dataclass(frozen=True, slots=True)
class TextureAsset:
    """An encoded 2D texture image (JPEG, or PNG when it has an alpha channel), first row at the top."""

    KIND: ClassVar[str] = "texture"

    format: TextureFormat = field(metadata=wire(doc="image encoding"))
    width: int = field(metadata=wire(doc="pixels", min=1, max=16384))
    height: int = field(metadata=wire(doc="pixels", min=1, max=16384))
    data: bytes = field(metadata=wire(doc="the encoded image file"))
    id: str = field(
        init=False, metadata=wire(doc="asset id: lowercase hex SHA-256 of the frame bytes after the id (computed)")
    )

    def __post_init__(self) -> None:
        validate_fields(self)
        signature = PNG_SIGNATURE if self.format == "png" else JPEG_SIGNATURE
        if not self.data.startswith(signature):
            msg = f"TextureAsset.data does not start with the {self.format} signature"
            raise _fail(msg)
        object.__setattr__(self, "id", hashlib.sha256(self.content_bytes()).hexdigest())

    def content_bytes(self) -> bytes:
        """The frame bytes after the id: width, height, format, reserved bytes, length and the image."""
        fmt = 1 if self.format == "jpeg" else 2
        return struct.pack("<IIB3xI", self.width, self.height, fmt, len(self.data)) + self.data


@register
@dataclass(frozen=True, slots=True, eq=False)
class StateFrame:
    """World poses of all bodies of one scene at one instant.

    Row ``i`` of ``poses`` is ``[x, y, z, qx, qy, qz, qw]`` of ``SceneManifest.bodies[i]`` in MuJoCo's world
    frame (``mjData.xpos``, ``mjData.xquat`` reordered to xyzw). A frame whose ``scene_id`` is not the
    current scene or whose row count differs from the manifest's body count is ignored by the browser.
    """

    scene_id: int = field(
        metadata=wire(doc="SceneManifest.scene_id of the scene the poses belong to", min=0, max=UINT32_MAX)
    )
    seq: int = field(metadata=wire(doc="increments per frame, wraps to 0 after 2**32 - 1", min=0, max=UINT32_MAX))
    sim_time: float = field(metadata=wire(doc="mjData.time, s"))
    poses: np.ndarray = field(
        metadata=wire(
            doc="(n, 7) float32 rows [x, y, z, qx, qy, qz, qw], world frame, m", dtype="float32", shape=(None, 7)
        )
    )

    def __post_init__(self) -> None:
        validate_fields(self)

    def __eq__(self, other: object) -> bool:
        return (
            isinstance(other, StateFrame)
            and (self.scene_id, self.seq, self.sim_time) == (other.scene_id, other.seq, other.sim_time)
            and np.array_equal(self.poses, other.poses)
        )

    def __hash__(self) -> int:
        return hash((self.scene_id, self.seq, self.sim_time, self.poses.tobytes()))


# ---------------------------------------------------------------------------------------------------------------
# video
# ---------------------------------------------------------------------------------------------------------------


@register
@dataclass(frozen=True, slots=True)
class WindowPlacement:
    """Placement of a camera window, relative to the aligned robot frame (RCS axes).

    The window's centre is at ``pos``. With identity ``rot`` the picture lies in the frame's y-z plane and
    its front faces -x, so an operator at -x looking along +x sees it upright: image right is -y and image
    up is +z. ``width`` is the width of the picture in metres (for stereo windows of one eye's picture); the
    height follows from the aspect ratio.
    """

    pos: Vec3 = field(metadata=wire(doc="m"))
    rot: Quat = field(metadata=wire(doc="orientation in the robot frame, xyzw", unit=True))
    width: float = field(metadata=wire(doc="m", gt=0.0, max=100.0))

    def __post_init__(self) -> None:
        validate_fields(self)


@register
@dataclass(frozen=True, slots=True)
class VideoWindow:
    """One camera window in the headset."""

    name: str = field(
        metadata=wire(doc="unique; for a stereo pair the camera name without _left/_right", min_len=1, max_len=128)
    )
    width: int = field(metadata=wire(doc="pixels of one eye's image as sent", min=1, max=16384))
    height: int = field(metadata=wire(doc="pixels", min=1, max=16384))
    stereo: bool = field(metadata=wire(doc="the video track carries left|right side by side, 2 * width pixels wide"))
    track_id: str | None = field(
        metadata=wire(doc="SDP mid of the transceiver; None: not streaming yet", min_len=1, max_len=64)
    )
    placement: WindowPlacement = field(metadata=wire(doc="default placement; the user's own layout takes precedence"))

    def __post_init__(self) -> None:
        validate_fields(self)


@dataclass(frozen=True, slots=True)
class StreamConfig:
    """Python-side settings of one camera stream (not sent on the wire as such).

    ``max_width`` scales images down before encoding (per eye), ``max_rate`` limits frames per second and
    ``bitrate`` is the encoder's target in bits per second. These replace SimPublisher's JPEG quality.
    """

    name: str = field(metadata=wire(doc="stream name; a stereo pair is named after the camera", min_len=1, max_len=128))
    width: int = field(metadata=wire(doc="pixels of one eye's image as captured", min=1, max=16384))
    height: int = field(metadata=wire(doc="pixels", min=1, max=16384))
    stereo: bool = field(default=False, metadata=wire(doc="whether this is a two-eyed stream"))
    max_width: int = field(
        default=1280,
        metadata=wire(doc="images wider than this are scaled down before encoding, pixels per eye", min=16, max=16384),
    )
    max_rate: float = field(default=30.0, metadata=wire(doc="frames per second at most", gt=0.0, max=240.0))
    bitrate: int = field(
        default=2_000_000, metadata=wire(doc="encoder target, bits per second", min=10_000, max=100_000_000)
    )

    def __post_init__(self) -> None:
        validate_fields(self)
