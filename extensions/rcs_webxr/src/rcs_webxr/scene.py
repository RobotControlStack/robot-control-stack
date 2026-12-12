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

Meshes, height fields, SDF geoms and any other type are skipped with a warning and counted in the report.

**Colour and materials.** MuJoCo uses the material's rgba unless the geom's rgba differs from the default
``(0.5, 0.5, 0.5, 1)``, in which case the geom rgba wins and the material's other properties (specular,
...) still apply. The exporter reproduces this within the contract: ``GeomSpec.rgba`` is always the
effective colour, and when a geom's own rgba overrides its material, the geom references a copy of the
material whose ``rgba`` is the geom's. ``MaterialSpec`` entries are therefore per (material, override) pair,
in order of first use, and only materials used by exported geoms are listed. A geom whose effective alpha is
0 is invisible in MuJoCo and is not exported.

**State.** :class:`StatePacker` (or :func:`pack_state`) copies ``xpos``/``xquat`` into the float32 ``(nbody,
7)`` array of a state frame, with the bodies in ``no_tracked_objects`` held at their initial pose.
"""

from __future__ import annotations

import logging
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field

import mujoco
import numpy as np
from rcs_webxr.types import (
    BodySpec,
    GeomSpec,
    GeomType,
    MaterialSpec,
    MeshAsset,
    SceneManifest,
    StateFrame,
    TextureAsset,
)

__all__ = [
    "DEFAULT_VISIBLE_GEOM_GROUPS",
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
#: MuJoCo's default geom rgba; a geom with this rgba and a material shows the material's colour.
_DEFAULT_GEOM_RGBA = np.array([0.5, 0.5, 0.5, 1.0], dtype=np.float32)
_GEOM_TYPES: dict[int, GeomType] = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
    int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
    int(mujoco.mjtGeom.mjGEOM_ELLIPSOID): "ellipsoid",
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
    int(mujoco.mjtGeom.mjGEOM_BOX): "box",
}
#: Number of meaningful ``geom_size`` entries per exported type; the rest is set to 0.
_SIZE_ENTRIES: dict[GeomType, int] = {
    "plane": 3,
    "box": 3,
    "sphere": 1,
    "capsule": 2,
    "cylinder": 2,
    "ellipsoid": 3,
}


# ---------------------------------------------------------------------------------------------------------------
# report
# ---------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class ExportReport:
    """What :func:`export_scene` exported and skipped."""

    bodies: int
    geoms: int
    materials: int
    lights: int
    #: number of geoms, textures or lights not exported, by reason (e.g. ``"group"``, ``"type hfield"``)
    skipped: dict[str, int]
    warnings: tuple[str, ...]

    def summary(self) -> str:
        """A multi-line, human-readable summary."""
        lines = [f"{self.bodies} bodies, {self.geoms} geoms, {self.materials} materials, {self.lights} lights"]
        if self.skipped:
            lines.append("skipped: " + ", ".join(f"{k}: {v}" for k, v in sorted(self.skipped.items())))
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
# export
# ---------------------------------------------------------------------------------------------------------------


@dataclass
class _Exporter:
    model: mujoco.MjModel
    warnings: list[str] = field(default_factory=list)
    skipped: dict[str, int] = field(default_factory=dict)
    materials: list[MaterialSpec] = field(default_factory=list)
    material_index: dict[tuple[int, tuple[float, ...] | None], int] = field(default_factory=dict)

    def material(self, mat_id: int, rgba_override: np.ndarray | None) -> int:
        key = (mat_id, None if rgba_override is None else tuple(float(x) for x in rgba_override))
        if key not in self.material_index:
            m = self.model
            self.material_index[key] = len(self.materials)
            self.materials.append(
                MaterialSpec(
                    name=_name(m, mujoco.mjtObj.mjOBJ_MATERIAL, mat_id),
                    rgba=_vec4(m.mat_rgba[mat_id] if rgba_override is None else rgba_override),
                    specular=float(m.mat_specular[mat_id]),
                    shininess=float(m.mat_shininess[mat_id]),
                    reflectance=float(m.mat_reflectance[mat_id]),
                    emission=float(m.mat_emission[mat_id]),
                    texture=None,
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
                    mesh=None,
                    group=group,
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
) -> SceneExport:
    """Exports ``model`` as a scene manifest plus assets (see the module docstring for the conventions).

    Args:
        model: the MuJoCo model.
        data: if given, the initial body poses (``BodySpec.pos``/``rot``) are taken from its ``xpos``/``xquat``
            (call ``mj_forward`` or ``mj_kinematics`` first); otherwise they are computed at ``qpos0``.
        visible_geom_groups: geom groups to export.
        no_rendered_objects: names of bodies whose geoms are not exported (the bodies stay in the manifest).
        scene_id: ``SceneManifest.scene_id``.

    Returns:
        The manifest, its assets (none yet) and an :class:`ExportReport`.
    """
    exporter = _Exporter(model)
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
    manifest = SceneManifest(
        scene_id=scene_id,
        name=_model_name(model),
        center=_vec3(model.stat.center),
        extent=max(float(model.stat.extent), 1e-6),
        bodies=bodies,
        geoms=tuple(geoms),
        materials=tuple(exporter.materials),
        lights=(),
        assets=(),
    )
    report = ExportReport(
        bodies=len(bodies),
        geoms=len(geoms),
        materials=len(exporter.materials),
        lights=0,
        skipped=dict(exporter.skipped),
        warnings=tuple(exporter.warnings),
    )
    return SceneExport(manifest=manifest, assets=(), report=report)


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
