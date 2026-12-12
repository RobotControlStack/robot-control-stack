"""Export of a MuJoCo model into a :class:`~rcs_webxr.types.SceneManifest` plus binary assets, and packing of
body poses from ``mjData`` into :class:`~rcs_webxr.types.StateFrame` objects.

Everything stays in MuJoCo's world frame (metres, x forward, y left, z up). Quaternions are converted from
MuJoCo's ``[w, x, y, z]`` to the contract's ``[x, y, z, w]``; nothing else is converted.

**Bodies.** ``manifest.bodies[i]`` is MuJoCo body ``i`` for every body of the model (``bodies[0]`` is the world
body), so row ``i`` of a state frame is ``mjData.xpos[i]``/``mjData.xquat[i]`` and packing is a plain array
copy. Unnamed bodies get a generated name (``body<id>``, made unique). ``no_rendered_objects`` removes the
geoms of the named bodies, the bodies themselves stay (as in SimPublisher) so that state frames keep the
model's layout. ``BodySpec.pos``/``rot`` is the world pose at export time: from the ``data`` passed to
:func:`export_scene`, else from ``qpos0`` (``mj_kinematics`` on a fresh ``mjData``).

**Geoms.** Exported when their group is in ``visible_geom_groups``, their body is not in
``no_rendered_objects``, their effective alpha is not 0 and their type is supported. ``GeomSpec.pos``/``rot``
is ``geom_pos``/``geom_quat`` (pose in the body frame). Sizes follow ``geom_size`` with unused entries set to
0. What the browser builds (three.js), in the geom frame:

* ``plane``: ``PlaneGeometry(2 * sx, 2 * sy)`` in the xy plane, front face +z. ``sx`` or ``sy`` equal to 0
  means infinite in MuJoCo; draw a large finite plane (the convention of the protocol README). ``size[2]`` is
  MuJoCo's grid spacing for rendering and may be ignored.
* ``box``: ``BoxGeometry(2 * sx, 2 * sy, 2 * sz)``.
* ``sphere``: ``SphereGeometry(r)``.
* ``capsule``: ``CapsuleGeometry(r, 2 * h)`` (``h`` is the half length of the cylindrical part), whose axis is
  three.js' y; rotate it by +90 degrees about x so that the axis is the geom's z.
* ``cylinder``: ``CylinderGeometry(r, r, 2 * h)``, rotated by +90 degrees about x like the capsule.
* ``ellipsoid``: a unit ``SphereGeometry(1)`` scaled by ``(rx, ry, rz)``.
* ``mesh``: the :class:`~rcs_webxr.types.MeshAsset` ``geom.mesh``, vertices in the geom frame (MuJoCo bakes
  the mesh scale and the mesh's own offset into ``mesh_vert`` and ``geom_pos``/``geom_quat``).

Height fields, SDF geoms and any other type are skipped with a warning and counted in the report.

**Colour and materials.** MuJoCo uses the material's rgba unless the geom's rgba differs from the default
``(0.5, 0.5, 0.5, 1)``, in which case the geom rgba wins and the material's other properties (texture,
specular, ...) still apply. The exporter reproduces this within the contract: ``GeomSpec.rgba`` is always the
effective colour, and when a geom's own rgba overrides its material, the geom references a copy of the
material whose ``rgba`` is the geom's. ``MaterialSpec`` entries are therefore per (material, override) pair,
in order of first use, and only materials used by exported geoms are listed. A geom whose effective alpha is
0 is invisible in MuJoCo and is not exported.

**Meshes.** Built from ``mesh_vert``/``mesh_face``. MuJoCo stores normals and texture coordinates with their
own per-face indices (``mesh_facenormal``, ``mesh_facetexcoord``); the exporter takes position, normal and UV
per face corner and welds identical corners again, so every output vertex has one normal and one UV. Faces
keep MuJoCo's order and winding (counter-clockwise seen from outside). Normals reproduce MuJoCo's renderer: the
model's vertex normal is used unless it deviates from the face normal by more than ``acos(0.8)`` (about 37
degrees), in which case the face normal is used (flat shading at sharp edges). UVs: MuJoCo puts the first
texture row at ``v = 0``; the exporter writes ``v' = 1 - v`` so that ``(0, 0)`` is the bottom-left corner of the
image (OpenGL convention, three.js' default ``texture.flipY = true`` for an image whose first row is the top).
Identical meshes become one asset (content hash); geoms reference it by id.

**Textures.** The material's base-colour texture (``mat_texid`` role RGB, else RGBA) when it is a 2D texture;
cube and skybox textures are not exported (counted in the report). Encoded as PNG when there is an alpha
channel with any value below 255, else JPEG; images larger than ``max_texture_size`` are downsampled. MuJoCo
modulates the texture by the material rgba, as three.js does with ``map`` and ``color``. On primitives the
browser has to generate texture coordinates itself (``texrepeat``/``texuniform`` as MuJoCo).

**Lights.** Spot, directional and point lights with ``light_pos``/``light_dir`` in their body's frame. Image
lights are skipped. Lights in a tracking mode (``light_mode`` other than fixed) are exported as if fixed to
their body (warning).

**State.** :class:`StatePacker` (or :func:`pack_state`) copies ``xpos``/``xquat`` into the float32 ``(nbody,
7)`` array of a state frame, with the bodies in ``no_tracked_objects`` held at their initial pose.
"""

from __future__ import annotations

import io
import logging
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from typing import Literal

import mujoco
import numpy as np
from PIL import Image
from rcs_webxr.types import (
    BodySpec,
    GeomSpec,
    GeomType,
    LightSpec,
    LightType,
    MaterialSpec,
    MeshAsset,
    SceneManifest,
    StateFrame,
    TextureAsset,
)

__all__ = [
    "DEFAULT_MAX_TEXTURE_BYTES",
    "DEFAULT_MAX_TEXTURE_SIZE",
    "DEFAULT_MAX_TRIANGLES",
    "DEFAULT_VISIBLE_GEOM_GROUPS",
    "AssetReport",
    "ExportReport",
    "SceneExport",
    "StatePacker",
    "body_names",
    "export_scene",
    "pack_state",
]

logger = logging.getLogger(__name__)

#: Geom groups exported by default (SimPublisher's default).
DEFAULT_VISIBLE_GEOM_GROUPS: tuple[int, ...] = (0, 1, 2, 3, 4)
#: Textures whose width or height exceeds this are downsampled (pixels).
DEFAULT_MAX_TEXTURE_SIZE = 2048
#: Triangle budget of a scene; a warning is logged above it.
DEFAULT_MAX_TRIANGLES = 500_000
#: Budget for encoded texture bytes of a scene; a warning is logged above it.
DEFAULT_MAX_TEXTURE_BYTES = 16 * 1024 * 1024
#: JPEG quality of exported textures.
JPEG_QUALITY = 90

#: MuJoCo's default geom rgba; a geom with this rgba and a material shows the material's colour.
_DEFAULT_GEOM_RGBA = np.array([0.5, 0.5, 0.5, 1.0], dtype=np.float32)
#: MuJoCo's renderer uses the face normal where the vertex normal's cosine to it is below this.
_NORMAL_COS_THRESHOLD = 0.8

_GEOM_TYPES: dict[int, GeomType] = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
    int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
    int(mujoco.mjtGeom.mjGEOM_ELLIPSOID): "ellipsoid",
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
    int(mujoco.mjtGeom.mjGEOM_BOX): "box",
    int(mujoco.mjtGeom.mjGEOM_MESH): "mesh",
}
#: Number of meaningful ``geom_size`` entries per exported type; the rest is set to 0.
_SIZE_ENTRIES: dict[GeomType, int] = {
    "plane": 3,
    "box": 3,
    "sphere": 1,
    "capsule": 2,
    "cylinder": 2,
    "ellipsoid": 3,
    "mesh": 0,
}
_LIGHT_TYPES: dict[int, LightType] = {
    int(mujoco.mjtLightType.mjLIGHT_SPOT): "spot",
    int(mujoco.mjtLightType.mjLIGHT_DIRECTIONAL): "directional",
    int(mujoco.mjtLightType.mjLIGHT_POINT): "point",
}
_TEXTURE_ROLES = (int(mujoco.mjtTextureRole.mjTEXROLE_RGB), int(mujoco.mjtTextureRole.mjTEXROLE_RGBA))


# ---------------------------------------------------------------------------------------------------------------
# report
# ---------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class AssetReport:
    """Size of one exported asset. ``bytes`` is the payload of its binary frame (everything after the id)."""

    id: str
    kind: Literal["mesh", "texture"]
    name: str  # MuJoCo name of the (first) mesh or texture the asset was made from
    vertices: int  # 0 for textures
    triangles: int  # 0 for textures
    bytes: int


@dataclass(frozen=True, slots=True)
class ExportReport:
    """What :func:`export_scene` exported and skipped, and how large the result is."""

    bodies: int
    geoms: int
    materials: int
    lights: int
    assets: tuple[AssetReport, ...]
    #: number of geoms, textures or lights not exported, by reason (e.g. ``"group"``, ``"type hfield"``)
    skipped: dict[str, int]
    warnings: tuple[str, ...]
    max_triangles: int | None
    max_texture_bytes: int | None

    @property
    def triangles(self) -> int:
        return sum(a.triangles for a in self.assets)

    @property
    def vertices(self) -> int:
        return sum(a.vertices for a in self.assets)

    @property
    def mesh_bytes(self) -> int:
        return sum(a.bytes for a in self.assets if a.kind == "mesh")

    @property
    def texture_bytes(self) -> int:
        return sum(a.bytes for a in self.assets if a.kind == "texture")

    @property
    def over_budget(self) -> bool:
        return (self.max_triangles is not None and self.triangles > self.max_triangles) or (
            self.max_texture_bytes is not None and self.texture_bytes > self.max_texture_bytes
        )

    def summary(self) -> str:
        """A multi-line, human-readable summary with one line per asset."""
        lines = [
            f"{self.bodies} bodies, {self.geoms} geoms, {self.materials} materials, {self.lights} lights, "
            f"{sum(a.kind == 'mesh' for a in self.assets)} meshes, {sum(a.kind == 'texture' for a in self.assets)}"
            f" textures",
            f"total: {self.triangles} triangles, {self.vertices} vertices, {self.mesh_bytes} mesh bytes, "
            f"{self.texture_bytes} texture bytes",
        ]
        if self.skipped:
            lines.append("skipped: " + ", ".join(f"{k}: {v}" for k, v in sorted(self.skipped.items())))
        lines.extend(
            f"  {a.kind} {a.id[:12]} {a.name!r}: {a.triangles} triangles, {a.vertices} vertices, {a.bytes} bytes"
            for a in self.assets
        )
        lines.extend(f"warning: {w}" for w in self.warnings)
        return "\n".join(lines)


@dataclass(frozen=True, slots=True)
class SceneExport:
    """Result of :func:`export_scene`: the manifest, its assets in ``manifest.assets`` order, and the report."""

    manifest: SceneManifest
    assets: tuple[MeshAsset | TextureAsset, ...]
    report: ExportReport


# ---------------------------------------------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------------------------------------------


def _xyzw(q_wxyz: np.ndarray) -> tuple[float, float, float, float]:
    q = np.asarray(q_wxyz, dtype=np.float64)
    q = q / np.linalg.norm(q)
    return (float(q[1]), float(q[2]), float(q[3]), float(q[0]))


def _vec3(v: np.ndarray) -> tuple[float, float, float]:
    return (float(v[0]), float(v[1]), float(v[2]))


def _vec4(v: np.ndarray) -> tuple[float, float, float, float]:
    return (float(v[0]), float(v[1]), float(v[2]), float(v[3]))


def _name(model: mujoco.MjModel, obj: mujoco.mjtObj, i: int) -> str:
    return mujoco.mj_id2name(model, obj, i) or ""


def _model_name(model: mujoco.MjModel) -> str:
    names = bytes(model.names)
    return names[: names.find(b"\0")].decode() if b"\0" in names else names.decode()


def _unique_names(raw: Sequence[str], fallback: Sequence[str]) -> tuple[str, ...]:
    """``raw[i]`` if set, else ``fallback[i]``; generated names get a numeric suffix if already taken."""
    taken = {n for n in raw if n}
    out = []
    for given, alt in zip(raw, fallback, strict=True):
        name, k = given, 1
        if not name:
            name = alt
            while name in taken:
                name, k = f"{alt}_{k}", k + 1
            taken.add(name)
        out.append(name)
    return tuple(out)


def _initial_poses(model: mujoco.MjModel, data: mujoco.MjData | None) -> tuple[np.ndarray, np.ndarray]:
    if data is None:
        data = mujoco.MjData(model)
        mujoco.mj_kinematics(model, data)
    return np.array(data.xpos, dtype=np.float64), np.array(data.xquat, dtype=np.float64)


def _unknown_names(kind: str, names: Iterable[str], known: set[str], warnings: list[str]) -> set[str]:
    wanted = set(names)
    for name in sorted(wanted - known):
        _warn(warnings, f"{kind}: no body named {name!r}")
    return wanted


def _warn(warnings: list[str], message: str) -> None:
    logger.warning(message)
    warnings.append(message)


def _count(skipped: dict[str, int], reason: str) -> None:
    skipped[reason] = skipped.get(reason, 0) + 1


# ---------------------------------------------------------------------------------------------------------------
# meshes and textures
# ---------------------------------------------------------------------------------------------------------------


def _mesh_asset(model: mujoco.MjModel, mesh_id: int) -> MeshAsset:
    """Converts MuJoCo mesh ``mesh_id`` into a :class:`MeshAsset` (see the module docstring)."""
    vadr, vnum = int(model.mesh_vertadr[mesh_id]), int(model.mesh_vertnum[mesh_id])
    fadr, fnum = int(model.mesh_faceadr[mesh_id]), int(model.mesh_facenum[mesh_id])
    verts = np.asarray(model.mesh_vert[vadr : vadr + vnum], dtype=np.float64)
    faces = np.asarray(model.mesh_face[fadr : fadr + fnum], dtype=np.int64)
    corners = faces.reshape(-1)  # position index per face corner, (3F,)
    pos = verts[faces]  # (F, 3, 3)

    face_normal = np.cross(pos[:, 1] - pos[:, 0], pos[:, 2] - pos[:, 0])
    length = np.linalg.norm(face_normal, axis=1, keepdims=True)
    degenerate = length[:, 0] <= 1e-12
    face_normal = np.divide(face_normal, length, out=np.zeros_like(face_normal), where=~degenerate[:, None])

    nadr, nnum = int(model.mesh_normaladr[mesh_id]), int(model.mesh_normalnum[mesh_id])
    if nnum > 0:
        idx = np.asarray(model.mesh_facenormal[fadr : fadr + fnum], dtype=np.int64)
        normals = np.asarray(model.mesh_normal[nadr : nadr + nnum], dtype=np.float64)[idx]  # (F, 3, 3)
        nlen = np.linalg.norm(normals, axis=2, keepdims=True)
        normals = np.divide(normals, nlen, out=np.zeros_like(normals), where=nlen > 1e-12)
        cos = np.einsum("fkc,fc->fk", normals, face_normal)
        flat = (cos < _NORMAL_COS_THRESHOLD) & ~degenerate[:, None]
        normals = np.where(flat[:, :, None], face_normal[:, None, :], normals)
    else:  # pragma: no cover - the MuJoCo compiler always computes normals
        normals = np.repeat(face_normal[:, None, :], 3, axis=1)
    # corners without any usable normal (degenerate face and zero model normal): any unit vector
    zero = np.linalg.norm(normals, axis=2) < 0.5
    normals[zero] = (0.0, 0.0, 1.0)
    normals32 = normals.reshape(-1, 3).astype(np.float32) + np.float32(0.0)  # + 0 turns -0.0 into 0.0

    key_parts = [corners.astype("<u4").view(np.uint8).reshape(-1, 4), normals32.view(np.uint8).reshape(-1, 12)]
    uvs32 = None
    tadr = int(model.mesh_texcoordadr[mesh_id])
    if tadr >= 0:
        tnum = int(model.mesh_texcoordnum[mesh_id])
        tidx = np.asarray(model.mesh_facetexcoord[fadr : fadr + fnum], dtype=np.int64).reshape(-1)
        uv = np.asarray(model.mesh_texcoord[tadr : tadr + tnum], dtype=np.float64)[tidx]
        uv[:, 1] = 1.0 - uv[:, 1]
        uvs32 = uv.astype(np.float32) + np.float32(0.0)
        key_parts.append(uvs32.view(np.uint8).reshape(-1, 8))

    # weld identical corners; vertices in order of first use
    keys = np.ascontiguousarray(np.concatenate(key_parts, axis=1))
    keys_void = keys.view(np.dtype((np.void, keys.shape[1]))).reshape(-1)
    _, first, inverse = np.unique(keys_void, return_index=True, return_inverse=True)
    order = np.argsort(first, kind="stable")
    rank = np.empty_like(order)
    rank[order] = np.arange(len(order))
    sources = first[order]  # corner index of each output vertex
    return MeshAsset(
        vertices=np.ascontiguousarray(verts[corners[sources]], dtype=np.float32),
        faces=np.ascontiguousarray(rank[inverse.reshape(-1)].reshape(-1, 3), dtype=np.uint32),
        normals=np.ascontiguousarray(normals32[sources]),
        uvs=None if uvs32 is None else np.ascontiguousarray(uvs32[sources]),
    )


def _texture_asset(model: mujoco.MjModel, tex_id: int, max_size: int) -> TextureAsset:
    """Encodes the 2D texture ``tex_id`` (first row at the top) as JPEG, or PNG when it has alpha."""
    w, h, c = int(model.tex_width[tex_id]), int(model.tex_height[tex_id]), int(model.tex_nchannel[tex_id])
    adr = int(model.tex_adr[tex_id])
    pixels = np.asarray(model.tex_data[adr : adr + w * h * c], dtype=np.uint8).reshape(h, w, c)
    has_alpha = c in (2, 4) and bool((pixels[..., -1] < 255).any())
    if c in (2, 4) and not has_alpha:
        pixels = pixels[..., :-1]
    mode = {1: "L", 2: "LA", 3: "RGB", 4: "RGBA"}[pixels.shape[2]]
    image = Image.fromarray(pixels[..., 0] if mode == "L" else pixels, mode=mode)
    if max(w, h) > max_size:
        scale = max_size / max(w, h)
        image = image.resize((max(1, round(w * scale)), max(1, round(h * scale))), Image.Resampling.LANCZOS)
    buf = io.BytesIO()
    if has_alpha:
        image.save(buf, format="PNG", optimize=False)
    else:
        image.save(buf, format="JPEG", quality=JPEG_QUALITY)
    return TextureAsset(
        format="png" if has_alpha else "jpeg", width=image.width, height=image.height, data=buf.getvalue()
    )


def _base_color_texture(model: mujoco.MjModel, mat_id: int) -> int:
    texids = np.atleast_1d(model.mat_texid[mat_id])
    for role in _TEXTURE_ROLES:
        if role < len(texids) and texids[role] >= 0:
            return int(texids[role])
    return -1


# ---------------------------------------------------------------------------------------------------------------
# export
# ---------------------------------------------------------------------------------------------------------------


@dataclass
class _Exporter:
    model: mujoco.MjModel
    max_texture_size: int
    warnings: list[str] = field(default_factory=list)
    skipped: dict[str, int] = field(default_factory=dict)
    assets: dict[str, MeshAsset | TextureAsset] = field(default_factory=dict)
    asset_reports: dict[str, AssetReport] = field(default_factory=dict)
    mesh_ids: dict[int, str] = field(default_factory=dict)
    texture_ids: dict[int, str | None] = field(default_factory=dict)
    materials: list[MaterialSpec] = field(default_factory=list)
    material_index: dict[tuple[int, tuple[float, ...] | None], int] = field(default_factory=dict)

    def _add_asset(self, asset: MeshAsset | TextureAsset, name: str) -> str:
        if asset.id not in self.assets:
            self.assets[asset.id] = asset
            if isinstance(asset, MeshAsset):
                report = AssetReport(
                    asset.id, "mesh", name, len(asset.vertices), len(asset.faces), len(asset.content_bytes())
                )
            else:
                report = AssetReport(asset.id, "texture", name, 0, 0, len(asset.content_bytes()))
            self.asset_reports[asset.id] = report
        return asset.id

    def mesh(self, mesh_id: int) -> str:
        if mesh_id not in self.mesh_ids:
            name = _name(self.model, mujoco.mjtObj.mjOBJ_MESH, mesh_id) or f"mesh{mesh_id}"
            self.mesh_ids[mesh_id] = self._add_asset(_mesh_asset(self.model, mesh_id), name)
        return self.mesh_ids[mesh_id]

    def texture(self, tex_id: int) -> str | None:
        if tex_id not in self.texture_ids:
            name = _name(self.model, mujoco.mjtObj.mjOBJ_TEXTURE, tex_id) or f"texture{tex_id}"
            tex_type = int(self.model.tex_type[tex_id])
            if tex_type != int(mujoco.mjtTexture.mjTEXTURE_2D):
                kind = mujoco.mjtTexture(tex_type).name.removeprefix("mjTEXTURE_").lower()
                _warn(self.warnings, f"texture {name!r}: {kind} textures are not exported")
                _count(self.skipped, f"texture {kind}")
                self.texture_ids[tex_id] = None
            else:
                asset = _texture_asset(self.model, tex_id, self.max_texture_size)
                self.texture_ids[tex_id] = self._add_asset(asset, name)
        return self.texture_ids[tex_id]

    def material(self, mat_id: int, rgba_override: np.ndarray | None) -> int:
        key = (mat_id, None if rgba_override is None else tuple(float(x) for x in rgba_override))
        if key not in self.material_index:
            m = self.model
            tex_id = _base_color_texture(m, mat_id)
            self.material_index[key] = len(self.materials)
            self.materials.append(
                MaterialSpec(
                    name=_name(m, mujoco.mjtObj.mjOBJ_MATERIAL, mat_id),
                    rgba=_vec4(m.mat_rgba[mat_id] if rgba_override is None else rgba_override),
                    specular=float(m.mat_specular[mat_id]),
                    shininess=float(m.mat_shininess[mat_id]),
                    reflectance=float(m.mat_reflectance[mat_id]),
                    emission=float(m.mat_emission[mat_id]),
                    texture=None if tex_id < 0 else self.texture(tex_id),
                    texrepeat=(float(m.mat_texrepeat[mat_id][0]), float(m.mat_texrepeat[mat_id][1])),
                    texuniform=bool(m.mat_texuniform[mat_id]),
                )
            )
        return self.material_index[key]

    def geoms(self, groups: frozenset[int], hidden_bodies: set[str], body_names: tuple[str, ...]) -> list[GeomSpec]:
        m = self.model
        out = []
        geom_names = _unique_names(
            [_name(m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in range(m.ngeom)],
            [f"{body_names[int(m.geom_bodyid[g])]}_geom{g}" for g in range(m.ngeom)],
        )
        for g in range(m.ngeom):
            body = int(m.geom_bodyid[g])
            group = int(m.geom_group[g])
            if group not in groups:
                _count(self.skipped, "group")
                continue
            if body_names[body] in hidden_bodies:
                _count(self.skipped, "no_rendered_objects")
                continue
            raw_type = int(m.geom_type[g])
            gtype = _GEOM_TYPES.get(raw_type)
            if gtype is None:
                kind = mujoco.mjtGeom(raw_type).name.removeprefix("mjGEOM_").lower()
                _warn(self.warnings, f"geom {geom_names[g]!r}: type {kind} is not supported, skipped")
                _count(self.skipped, f"type {kind}")
                continue
            mat_id = int(m.geom_matid[g])
            geom_rgba = np.asarray(m.geom_rgba[g], dtype=np.float32)
            override = mat_id < 0 or not np.array_equal(geom_rgba, _DEFAULT_GEOM_RGBA)
            rgba = geom_rgba if override else np.asarray(m.mat_rgba[mat_id], dtype=np.float32)
            if rgba[3] <= 0.0:
                _count(self.skipped, "invisible")
                continue
            material = None if mat_id < 0 else self.material(mat_id, geom_rgba if override else None)
            size = np.zeros(3)
            n = _SIZE_ENTRIES[gtype]
            size[:n] = m.geom_size[g][:n]
            out.append(
                GeomSpec(
                    name=geom_names[g],
                    body=body,
                    type=gtype,
                    size=_vec3(size),
                    pos=_vec3(m.geom_pos[g]),
                    rot=_xyzw(m.geom_quat[g]),
                    rgba=_vec4(rgba),
                    material=material,
                    mesh=self.mesh(int(m.geom_dataid[g])) if gtype == "mesh" else None,
                    group=group,
                )
            )
        return out

    def lights(self) -> list[LightSpec]:
        m = self.model
        out = []
        for i in range(m.nlight):
            name = _name(m, mujoco.mjtObj.mjOBJ_LIGHT, i)
            label = name or f"light{i}"
            ltype = _LIGHT_TYPES.get(int(m.light_type[i]))
            if ltype is None:
                kind = mujoco.mjtLightType(int(m.light_type[i])).name.removeprefix("mjLIGHT_").lower()
                _warn(self.warnings, f"light {label!r}: type {kind} is not supported, skipped")
                _count(self.skipped, f"light {kind}")
                continue
            if int(m.light_mode[i]) != int(mujoco.mjtCamLight.mjCAMLIGHT_FIXED):
                mode = mujoco.mjtCamLight(int(m.light_mode[i])).name.removeprefix("mjCAMLIGHT_").lower()
                _warn(self.warnings, f"light {label!r}: mode {mode} is exported as fixed to its body")
            out.append(
                LightSpec(
                    name=name,
                    body=int(m.light_bodyid[i]),
                    type=ltype,
                    pos=_vec3(m.light_pos[i]),
                    dir=_vec3(m.light_dir[i]),
                    diffuse=_vec3(m.light_diffuse[i]),
                    ambient=_vec3(m.light_ambient[i]),
                    specular=_vec3(m.light_specular[i]),
                    attenuation=_vec3(m.light_attenuation[i]),
                    cutoff=float(m.light_cutoff[i]),
                    exponent=float(m.light_exponent[i]),
                    castshadow=bool(m.light_castshadow[i]),
                    active=bool(m.light_active[i]),
                )
            )
        return out


def body_names(model: mujoco.MjModel) -> tuple[str, ...]:
    """The body names the exporter uses: MuJoCo's, or ``body<id>`` (made unique) for unnamed bodies."""
    return _unique_names(
        [_name(model, mujoco.mjtObj.mjOBJ_BODY, b) for b in range(model.nbody)],
        [f"body{b}" for b in range(model.nbody)],
    )


def export_scene(
    model: mujoco.MjModel,
    data: mujoco.MjData | None = None,
    *,
    visible_geom_groups: Iterable[int] = DEFAULT_VISIBLE_GEOM_GROUPS,
    no_rendered_objects: Iterable[str] | None = None,
    scene_id: int = 0,
    max_texture_size: int = DEFAULT_MAX_TEXTURE_SIZE,
    max_triangles: int | None = DEFAULT_MAX_TRIANGLES,
    max_texture_bytes: int | None = DEFAULT_MAX_TEXTURE_BYTES,
) -> SceneExport:
    """Exports ``model`` as a scene manifest plus assets (see the module docstring for the conventions).

    Args:
        model: the MuJoCo model.
        data: if given, the initial body poses (``BodySpec.pos``/``rot``) are taken from its ``xpos``/``xquat``
            (call ``mj_forward`` or ``mj_kinematics`` first); otherwise they are computed at ``qpos0``.
        visible_geom_groups: geom groups to export.
        no_rendered_objects: names of bodies whose geoms are not exported (the bodies stay in the manifest).
        scene_id: ``SceneManifest.scene_id``.
        max_texture_size: textures larger than this in width or height are downsampled (pixels).
        max_triangles: triangle budget; a warning is logged when the scene's meshes exceed it (None: no check).
        max_texture_bytes: budget for encoded texture bytes; a warning is logged above it (None: no check).

    Returns:
        The manifest, the assets in ``manifest.assets`` order and an :class:`ExportReport`.
    """
    if max_texture_size < 1:
        msg = f"max_texture_size must be at least 1, got {max_texture_size}"
        raise ValueError(msg)
    exporter = _Exporter(model, max_texture_size)
    names = body_names(model)
    hidden = _unknown_names("no_rendered_objects", no_rendered_objects or (), set(names), exporter.warnings)
    xpos, xquat = _initial_poses(model, data)
    bodies = tuple(
        BodySpec(
            name=names[b],
            parent=-1 if b == 0 else int(model.body_parentid[b]),
            pos=_vec3(xpos[b]),
            rot=_xyzw(xquat[b]),
        )
        for b in range(model.nbody)
    )
    geoms = exporter.geoms(frozenset(int(g) for g in visible_geom_groups), hidden, names)
    lights = exporter.lights()
    manifest = SceneManifest(
        scene_id=scene_id,
        name=_model_name(model),
        center=_vec3(model.stat.center),
        extent=max(float(model.stat.extent), 1e-6),
        bodies=bodies,
        geoms=tuple(geoms),
        materials=tuple(exporter.materials),
        lights=tuple(lights),
        assets=tuple(exporter.assets),
    )
    asset_reports = tuple(exporter.asset_reports.values())
    triangles = sum(a.triangles for a in asset_reports)
    texture_bytes = sum(a.bytes for a in asset_reports if a.kind == "texture")
    if max_triangles is not None and triangles > max_triangles:
        _warn(exporter.warnings, f"scene has {triangles} triangles, more than the budget of {max_triangles}")
    if max_texture_bytes is not None and texture_bytes > max_texture_bytes:
        _warn(
            exporter.warnings, f"scene has {texture_bytes} texture bytes, more than the budget of {max_texture_bytes}"
        )
    report = ExportReport(
        bodies=len(bodies),
        geoms=len(geoms),
        materials=len(exporter.materials),
        lights=len(lights),
        assets=asset_reports,
        skipped=dict(exporter.skipped),
        warnings=tuple(exporter.warnings),
        max_triangles=max_triangles,
        max_texture_bytes=max_texture_bytes,
    )
    return SceneExport(manifest=manifest, assets=tuple(exporter.assets.values()), report=report)


# ---------------------------------------------------------------------------------------------------------------
# state
# ---------------------------------------------------------------------------------------------------------------


class StatePacker:
    """Packs ``mjData`` body poses into :class:`StateFrame` objects for one exported scene.

    Construct once per scene, then call :meth:`pack` per frame; it does a few vectorised array copies and no
    per-body Python work. Bodies named in ``no_tracked_objects`` keep their initial pose: ``BodySpec.pos``/``rot``
    when built from a manifest, the pose at ``qpos0`` when built from a model.
    """

    __slots__ = ("nbody", "scene_id", "_frozen_index", "_frozen_rows")

    def __init__(
        self,
        source: SceneManifest | mujoco.MjModel,
        *,
        no_tracked_objects: Iterable[str] | None = None,
        scene_id: int | None = None,
    ) -> None:
        warnings: list[str] = []
        if isinstance(source, SceneManifest):
            names = tuple(b.name for b in source.bodies)
            initial = np.array([b.pos + b.rot for b in source.bodies], dtype=np.float32)
            self.scene_id = source.scene_id if scene_id is None else scene_id
        else:
            if scene_id is None:
                msg = "scene_id is required when packing from a model"
                raise ValueError(msg)
            names = body_names(source)
            xpos, xquat = _initial_poses(source, None)
            initial = np.concatenate([xpos, xquat[:, 1:], xquat[:, :1]], axis=1).astype(np.float32)
            self.scene_id = scene_id
        frozen = _unknown_names("no_tracked_objects", no_tracked_objects or (), set(names), warnings)
        self.nbody = len(names)
        self._frozen_index = np.array([i for i, n in enumerate(names) if n in frozen], dtype=np.intp)
        self._frozen_rows = initial[self._frozen_index]

    def pack(self, data: mujoco.MjData, *, seq: int) -> StateFrame:
        """The current body poses of ``data`` as a state frame with sequence number ``seq``."""
        xpos, xquat = data.xpos, data.xquat
        if xpos.shape[0] != self.nbody:
            msg = f"mjData has {xpos.shape[0]} bodies, the scene has {self.nbody}"
            raise ValueError(msg)
        poses = np.empty((self.nbody, 7), dtype=np.float32)
        poses[:, :3] = xpos
        poses[:, 3:6] = xquat[:, 1:]
        poses[:, 6] = xquat[:, 0]
        if len(self._frozen_index):
            poses[self._frozen_index] = self._frozen_rows
        return StateFrame(scene_id=self.scene_id, seq=seq, sim_time=float(data.time), poses=poses)


def pack_state(
    source: SceneManifest | mujoco.MjModel,
    data: mujoco.MjData,
    *,
    seq: int,
    scene_id: int | None = None,
    no_tracked_objects: Iterable[str] | None = None,
) -> StateFrame:
    """One-shot form of :class:`StatePacker` (``scene_id`` defaults to the manifest's).

    For a stream of frames, build a :class:`StatePacker` once instead.
    """
    return StatePacker(source, no_tracked_objects=no_tracked_objects, scene_id=scene_id).pack(data, seq=seq)
