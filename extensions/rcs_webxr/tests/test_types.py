import dataclasses
from typing import Any

import numpy as np
import pytest
from rcs.operator.controller_data import PoseData
from rcs_webxr import _examples
from rcs_webxr._schema import field_specs, type_spec
from rcs_webxr.protocol import ProtocolError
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
    StreamConfig,
    TextureAsset,
    VideoWindow,
    WindowPlacement,
)

ALL_TYPES = [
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
    StreamConfig,
    TextureAsset,
    VideoWindow,
    WindowPlacement,
]


@pytest.mark.parametrize("cls", ALL_TYPES)
def test_frozen_slots_dataclass(cls: type):
    assert dataclasses.is_dataclass(cls)
    assert cls.__dataclass_params__.frozen  # type: ignore[attr-defined]
    assert hasattr(cls, "__slots__")
    assert field_specs(cls)


def test_server_settings_defaults():
    s = ServerSettings()
    assert (s.host, s.port, s.tls, s.stale_input_timeout, s.state_rate) == ("0.0.0.0", 8443, True, 0.2, 60.0)
    assert ServerSettings(port=9000, tls=False).port == 9000
    with pytest.raises(ProtocolError, match="invalid_value"):
        ServerSettings(port=0)
    with pytest.raises(ProtocolError, match="invalid_value"):
        ServerSettings(stale_input_timeout=0)
    with pytest.raises(ProtocolError, match="wrong_type"):
        ServerSettings(tls=1)  # type: ignore[arg-type]


def test_lists_become_tuples_and_ints_become_floats():
    body = BodySpec(name="b", parent=-1, pos=[0, 1, 2], rot=np.array([0, 0, 0, 1.0]))  # type: ignore[arg-type]
    assert body.pos == (0.0, 1.0, 2.0)
    assert all(isinstance(x, float) for x in body.pos)
    assert isinstance(body.rot, tuple)
    settings = ServerSettings(state_rate=np.int64(30))  # type: ignore[arg-type]
    assert settings.state_rate == 30.0
    assert isinstance(settings.state_rate, float)


def test_quaternions_must_be_unit():
    with pytest.raises(ProtocolError, match="unit quaternion"):
        BodySpec(name="b", parent=-1, pos=(0, 0, 0), rot=(0, 0, 0, 0.5))
    BodySpec(name="b", parent=-1, pos=(0, 0, 0), rot=(0, 0, 0, 1.0005))


def test_non_finite_numbers_are_rejected():
    with pytest.raises(ProtocolError, match="finite"):
        BodySpec(name="b", parent=-1, pos=(0, float("nan"), 0), rot=(0, 0, 0, 1))
    with pytest.raises(ProtocolError, match="finite"):
        ServerSettings(state_rate=float("inf"))


def test_geom_mesh_rule():
    kwargs: dict[str, Any] = {"name": "g", "body": 0, "size": (0, 0, 0), "pos": (0, 0, 0), "rot": (0, 0, 0, 1)}
    kwargs |= {"rgba": (1, 1, 1, 1), "material": None, "group": 0}
    GeomSpec(type="box", mesh=None, **kwargs)
    GeomSpec(type="mesh", mesh="0" * 64, **kwargs)
    with pytest.raises(ProtocolError, match="mesh"):
        GeomSpec(type="mesh", mesh=None, **kwargs)
    with pytest.raises(ProtocolError, match="mesh"):
        GeomSpec(type="box", mesh="0" * 64, **kwargs)
    with pytest.raises(ProtocolError, match="must match"):
        GeomSpec(type="mesh", mesh="g" * 64, **kwargs)
    with pytest.raises(ProtocolError, match="must be one of"):
        GeomSpec(type="hfield", mesh=None, **kwargs)  # type: ignore[arg-type]


def test_manifest_cross_checks():
    manifest = _examples.manifest()
    assert manifest.bodies[0].parent == -1
    assert {g.type for g in manifest.geoms} == {"plane", "box", "sphere", "capsule", "ellipsoid", "cylinder", "mesh"}
    with pytest.raises(ProtocolError, match="root"):
        dataclasses.replace(manifest, bodies=())
    with pytest.raises(ProtocolError, match="parent"):
        dataclasses.replace(manifest, bodies=(dataclasses.replace(manifest.bodies[0], parent=0),))
    with pytest.raises(ProtocolError, match="duplicates"):
        dataclasses.replace(manifest, assets=(manifest.assets[0], manifest.assets[0]))
    with pytest.raises(ProtocolError, match="not a body index"):
        dataclasses.replace(manifest, bodies=manifest.bodies[:1])
    with pytest.raises(ProtocolError, match="not a material index"):
        dataclasses.replace(manifest, materials=())
    with pytest.raises(ProtocolError, match="mesh is not listed"):
        dataclasses.replace(manifest, assets=(manifest.assets[1],))
    with pytest.raises(ProtocolError, match="texture is not listed"):
        dataclasses.replace(manifest, assets=(manifest.assets[0],))
    with pytest.raises(ProtocolError, match="lights"):
        dataclasses.replace(manifest, geoms=(), lights=manifest.lights, bodies=manifest.bodies[:2])
    with pytest.raises(ProtocolError, match="wrong_type"):
        dataclasses.replace(manifest, bodies=({"name": "x"},))  # type: ignore[arg-type]


def test_mesh_asset_validation():
    mesh = _examples.mesh_tetrahedron()
    assert len(mesh.id) == 64
    assert mesh.flags == 3
    assert _examples.mesh_tetrahedron(with_normals=False).flags == 2
    assert mesh == _examples.mesh_tetrahedron()
    assert hash(mesh) == hash(_examples.mesh_tetrahedron())
    assert mesh != _examples.mesh_tetrahedron(with_uvs=False)
    assert mesh != "mesh"
    v = mesh.vertices
    f = mesh.faces
    with pytest.raises(ProtocolError, match="float32"):
        MeshAsset(vertices=v.astype(np.float64), faces=f, normals=None, uvs=None)
    with pytest.raises(ProtocolError, match="uint32"):
        MeshAsset(vertices=v, faces=f.astype(np.int64), normals=None, uvs=None)
    with pytest.raises(ProtocolError, match="shape"):
        MeshAsset(vertices=v[:, :2].copy(), faces=f, normals=None, uvs=None)
    with pytest.raises(ProtocolError, match="one row per vertex"):
        MeshAsset(vertices=v, faces=f, normals=v[:2].copy(), uvs=None)
    with pytest.raises(ProtocolError, match="out of range"):
        MeshAsset(vertices=v[:3].copy(), faces=f, normals=None, uvs=None)
    with pytest.raises(ProtocolError, match="at least one"):
        MeshAsset(vertices=v, faces=f[:0], normals=None, uvs=None)
    with pytest.raises(ProtocolError, match="numpy array"):
        MeshAsset(vertices=v.tolist(), faces=f, normals=None, uvs=None)  # type: ignore[arg-type]
    bad = v.copy()
    bad[0, 0] = np.inf
    with pytest.raises(ProtocolError, match="finite"):
        MeshAsset(vertices=bad, faces=f, normals=None, uvs=None)


def test_mesh_id_is_independent_of_memory_layout():
    mesh = _examples.mesh_tetrahedron()
    fortran = MeshAsset(
        vertices=np.asfortranarray(mesh.vertices),
        faces=np.asfortranarray(mesh.faces),
        normals=mesh.normals,
        uvs=mesh.uvs,
    )
    assert fortran.id == mesh.id


def test_texture_asset_validation():
    png = _examples.texture_png()
    jpeg = _examples.texture_jpeg()
    assert png.data.startswith(b"\x89PNG")
    assert jpeg.id != png.id
    assert TextureAsset(format="png", width=2, height=2, data=bytearray(png.data)).data == png.data  # type: ignore[arg-type]
    with pytest.raises(ProtocolError, match="signature"):
        TextureAsset(format="jpeg", width=2, height=2, data=png.data)
    with pytest.raises(ProtocolError, match="invalid_value"):
        TextureAsset(format="png", width=0, height=2, data=png.data)
    with pytest.raises(ProtocolError, match="bytes"):
        TextureAsset(format="png", width=2, height=2, data="abc")  # type: ignore[arg-type]


def test_state_frame():
    frame = _examples.state_frame()
    assert frame == _examples.state_frame()
    assert hash(frame) == hash(_examples.state_frame())
    assert frame != dataclasses.replace(frame, seq=1)
    assert frame != "frame"
    with pytest.raises(ProtocolError, match="shape"):
        StateFrame(scene_id=0, seq=0, sim_time=0, poses=np.zeros((2, 6), np.float32))
    with pytest.raises(ProtocolError, match="float32"):
        StateFrame(scene_id=0, seq=0, sim_time=0, poses=np.zeros((2, 7)))
    with pytest.raises(ProtocolError, match="invalid_value"):
        StateFrame(scene_id=-1, seq=0, sim_time=0, poses=np.zeros((2, 7), np.float32))
    with pytest.raises(ProtocolError, match="invalid_value"):
        StateFrame(scene_id=0, seq=2**32, sim_time=0, poses=np.zeros((2, 7), np.float32))


def test_feedback_types():
    assert StatusInfo(recording=True, last_command="success", text="ok").last_command == "success"
    with pytest.raises(ProtocolError, match="must be one of"):
        StatusInfo(recording=True, last_command="stop", text="")  # type: ignore[arg-type]
    with pytest.raises(ProtocolError, match="length"):
        StatusInfo(recording=True, last_command=None, text="x" * 201)
    HapticCommand(hand="both", strength=1, duration=5, pulses=10, gap=2)
    with pytest.raises(ProtocolError, match="invalid_value"):
        HapticCommand(hand="both", strength=1.1, duration=0.1, pulses=1, gap=0)
    with pytest.raises(ProtocolError, match="invalid_value"):
        HapticCommand(hand="left", strength=1, duration=0.1, pulses=0, gap=0)


def test_alignment_info():
    info = AlignmentInfo(robot_pose=PoseData.identity(), method="offset", persistent=False, timestamp=1.0)
    assert info.method == "offset"
    with pytest.raises(ProtocolError, match="must be one of"):
        AlignmentInfo(robot_pose=PoseData.identity(), method="qr", persistent=False, timestamp=1.0)  # type: ignore[arg-type]
    with pytest.raises(ProtocolError, match="unit quaternion"):
        AlignmentInfo(
            robot_pose=PoseData(pos=(0, 0, 0), rot=(0, 0, 0, 3)), method="manual", persistent=False, timestamp=1.0
        )


def test_video_types():
    placement = WindowPlacement(pos=(1, 0, 1), rot=(0, 0, 0, 1), width=0.5)
    window = VideoWindow(name="head", width=1280, height=720, stereo=True, track_id=None, placement=placement)
    assert window.placement.width == 0.5
    with pytest.raises(ProtocolError, match="invalid_value"):
        VideoWindow(name="", width=1, height=1, stereo=False, track_id="0", placement=placement)
    with pytest.raises(ProtocolError, match="invalid_value"):
        WindowPlacement(pos=(0, 0, 0), rot=(0, 0, 0, 1), width=0)
    config = StreamConfig(name="wrist", width=640, height=480)
    assert (config.stereo, config.max_width, config.max_rate, config.bitrate) == (False, 1280, 30.0, 2_000_000)
    with pytest.raises(ProtocolError, match="invalid_value"):
        StreamConfig(name="wrist", width=640, height=480, max_rate=0)


def test_light_spec():
    light = _examples.manifest().lights[0]
    assert light.type == "directional"
    with pytest.raises(ProtocolError, match="invalid_value"):
        dataclasses.replace(light, cutoff=181)
    with pytest.raises(ProtocolError, match="invalid_value"):
        dataclasses.replace(light, diffuse=(-1, 0, 0))
    assert isinstance(_examples.manifest().materials[0], MaterialSpec)
    assert isinstance(light, LightSpec)
    assert isinstance(_examples.manifest(), SceneManifest)


def test_type_spec_rejects_unsupported_types():
    with pytest.raises(TypeError, match="unsupported"):
        type_spec(dict)
    assert type_spec(int | None) == {"kind": "optional", "inner": type_spec(int)}
