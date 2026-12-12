import io
import logging
from pathlib import Path

import mujoco
import numpy as np
import pytest
from PIL import Image
from rcs_webxr import protocol
from rcs_webxr.scene import export_scene, pack_state
from rcs_webxr.types import MeshAsset, TextureAsset
from scene_reconstruction import (
    check_scene_geometry,
    geom_ids_by_name,
    geom_world_pose,
    mesh_world_corners,
)
from test_scene import moved_data

CUBE_VERTS = "-1 -1 -1 1 -1 -1 -1 1 -1 1 1 -1 -1 -1 1 1 -1 1 -1 1 1 1 1 1"
TET_VERTS = "0 0 0 0.1 0 0 0 0.1 0 0 0 0.1"


def sphere_mesh(n_lat: int = 12, n_lon: int = 24, radius: float = 0.1) -> tuple[np.ndarray, np.ndarray]:
    """A UV sphere: vertices (with poles) and outward counter-clockwise faces."""
    verts = [(0.0, 0.0, radius)]
    for i in range(1, n_lat):
        theta = np.pi * i / n_lat
        for j in range(n_lon):
            phi = 2 * np.pi * j / n_lon
            verts.append(
                (radius * np.sin(theta) * np.cos(phi), radius * np.sin(theta) * np.sin(phi), radius * np.cos(theta))
            )
    verts.append((0.0, 0.0, -radius))
    faces = []
    ring = lambda i, j: 1 + (i - 1) * n_lon + (j % n_lon)  # noqa: E731
    for j in range(n_lon):
        faces.append((0, ring(1, j), ring(1, j + 1)))
        faces.append((len(verts) - 1, ring(n_lat - 1, j + 1), ring(n_lat - 1, j)))
    for i in range(1, n_lat - 1):
        for j in range(n_lon):
            a, b, c, d = ring(i, j), ring(i, j + 1), ring(i + 1, j), ring(i + 1, j + 1)
            faces += [(a, c, d), (a, d, b)]
    return np.array(verts), np.array(faces)


def fmt(a) -> str:
    return " ".join(f"{x:.9g}" for x in np.asarray(a).ravel())


# A textured cube as an OBJ file: 8 positions, 4 texture coordinates and 6 normals, with separate indices per
# corner, so MuJoCo stores separate normal and texcoord indices and the exporter has to unweld.
CUBE_OBJ = """\
v -0.1 -0.05 -0.02
v 0.1 -0.05 -0.02
v 0.1 0.05 -0.02
v -0.1 0.05 -0.02
v -0.1 -0.05 0.02
v 0.1 -0.05 0.02
v 0.1 0.05 0.02
v -0.1 0.05 0.02
vt 0 0
vt 1 0
vt 1 1
vt 0 1
vn 0 0 -1
vn 0 0 1
vn 0 -1 0
vn 1 0 0
vn 0 1 0
vn -1 0 0
f 1/1/1 4/4/1 3/3/1
f 1/1/1 3/3/1 2/2/1
f 5/1/2 6/2/2 7/3/2
f 5/1/2 7/3/2 8/4/2
f 1/1/3 2/2/3 6/3/3
f 1/1/3 6/3/3 5/4/3
f 2/1/4 3/2/4 7/3/4
f 2/1/4 7/3/4 6/4/4
f 3/1/5 4/2/5 8/3/5
f 3/1/5 8/3/5 7/4/5
f 4/1/6 1/2/6 5/3/6
f 4/1/6 5/3/6 8/4/6
"""


def parse_obj(text: str):
    v, vt, vn, corners = [], [], [], []
    for line in text.splitlines():
        kind, *rest = line.split()
        if kind == "v":
            v.append([float(x) for x in rest])
        elif kind == "vt":
            vt.append([float(x) for x in rest])
        elif kind == "vn":
            vn.append([float(x) for x in rest])
        else:
            corners.append([[int(i) - 1 for i in c.split("/")] for c in rest])
    idx = np.array(corners)  # (F, 3, 3): position, uv, normal index
    return np.array(v)[idx[..., 0]], np.array(vt)[idx[..., 1]], np.array(vn)[idx[..., 2]]


def write_assets(tmp_path: Path) -> None:
    (tmp_path / "cube.obj").write_text(CUBE_OBJ)
    rgb = np.zeros((32, 64, 3), dtype=np.uint8)
    rgb[:16] = (255, 0, 0)  # top half red
    rgb[16:] = (0, 0, 255)  # bottom half blue
    Image.fromarray(rgb).save(tmp_path / "rgb.png")
    rgba = np.zeros((8, 8, 4), dtype=np.uint8)
    rgba[..., 1] = 200
    rgba[..., 3] = np.linspace(0, 255, 8, dtype=np.uint8)[None, :]
    Image.fromarray(rgba).save(tmp_path / "alpha.png")
    opaque = np.full((8, 4, 4), 255, dtype=np.uint8)
    opaque[..., 0] = 10
    Image.fromarray(opaque).save(tmp_path / "opaque.png")


def mesh_xml(tmp_path: Path) -> str:
    sv, sf = sphere_mesh()
    return f"""
<mujoco model="meshes">
  <compiler meshdir="{tmp_path}" texturedir="{tmp_path}"/>
  <asset>
    <mesh name="tet" vertex="{TET_VERTS}"/>
    <mesh name="tet_copy" vertex="{TET_VERTS}"/>
    <mesh name="tet_scaled" vertex="{TET_VERTS}" scale="2 1 0.5"/>
    <mesh name="cube" vertex="{CUBE_VERTS}" scale="0.05 0.05 0.05"/>
    <mesh name="sphere" vertex="{fmt(sv)}" normal="{fmt(sv / np.linalg.norm(sv, axis=1, keepdims=True))}"
          face="{fmt(sf)}"/>
    <mesh name="textured" file="cube.obj"/>
    <texture name="rgb" type="2d" file="rgb.png"/>
    <texture name="alpha" type="2d" file="alpha.png" nchannel="4"/>
    <texture name="opaque" type="2d" file="opaque.png" nchannel="4"/>
    <texture name="checker" type="2d" builtin="checker" width="64" height="64" rgb1="1 1 1" rgb2="0 0 0"/>
    <texture name="cubemap" type="cube" builtin="flat" width="8" height="8" rgb1="1 1 0"/>
    <texture name="sky" type="skybox" builtin="gradient" width="8" height="8" rgb1="0 0 1" rgb2="1 1 1"/>
    <material name="photo" texture="rgb" specular="0.1"/>
    <material name="glass" texture="alpha"/>
    <material name="solid" texture="opaque"/>
    <material name="grid" texture="checker" texrepeat="4 2" texuniform="true" rgba="0.8 0.8 0.8 1"/>
    <material name="cubemat" texture="cubemap"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 0.1" material="grid"/>
    <body name="a" pos="0.2 0.1 0.3" euler="20 -30 40">
      <joint type="hinge" axis="1 0 0"/>
      <geom name="tet" type="mesh" mesh="tet" pos="0.01 0.02 0.03" euler="10 20 30"/>
      <geom name="tet_copy" type="mesh" mesh="tet_copy"/>
      <geom name="tet_again" type="mesh" mesh="tet" euler="0 90 0"/>
      <geom name="tet_scaled" type="mesh" mesh="tet_scaled"/>
      <body name="b" pos="0.1 0 0" euler="0 0 60">
        <joint type="ball"/>
        <geom name="cube" type="mesh" mesh="cube" material="cubemat"/>
        <geom name="sphere" type="mesh" mesh="sphere" pos="0 0.3 0" material="glass"/>
        <geom name="textured" type="mesh" mesh="textured" pos="0.1 0.2 -0.1" euler="30 40 50" material="photo"/>
        <geom name="opaque" type="box" size="0.1 0.1 0.1" material="solid"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""


@pytest.fixture()
def model(tmp_path: Path) -> mujoco.MjModel:
    write_assets(tmp_path)
    return mujoco.MjModel.from_xml_string(mesh_xml(tmp_path))


def by_id(export) -> dict:
    return {a.id: a for a in export.assets}


def geom(export, name: str):
    return next(g for g in export.manifest.geoms if g.name == name)


def decode_image(asset: TextureAsset) -> np.ndarray:
    return np.asarray(Image.open(io.BytesIO(asset.data)))


def face_normals(asset: MeshAsset) -> np.ndarray:
    p = asset.vertices.astype(np.float64)[asset.faces.astype(np.int64)]
    n = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    return n / np.linalg.norm(n, axis=1, keepdims=True)


def check_mesh_sanity(asset: MeshAsset, *, convex: bool) -> None:
    assert asset.vertices.dtype == np.float32 and asset.faces.dtype == np.uint32
    assert int(asset.faces.max()) < len(asset.vertices)
    assert np.isfinite(asset.vertices).all()
    assert asset.normals is not None
    np.testing.assert_allclose(np.linalg.norm(asset.normals, axis=1), 1.0, atol=1e-5)
    fn = face_normals(asset)
    corner_normals = asset.normals[asset.faces.astype(np.int64)]  # (F, 3, 3)
    # winding agrees with the normals: counter-clockwise seen from where the normals point
    assert (np.einsum("fkc,fc->fk", corner_normals, fn) > 0.5).all()
    if convex:  # normals and winding point outward
        centre = asset.vertices.mean(axis=0)
        corners = asset.vertices[asset.faces.astype(np.int64)]
        assert (np.einsum("fkc,fkc->fk", corner_normals, corners - centre) > 0).all()
        assert (np.einsum("fc,fc->f", fn, corners.mean(axis=1) - centre) > 0).all()


def test_mesh_geometry_matches_mujoco_in_moved_configuration(model):
    data = moved_data(model)
    export = export_scene(model)
    frame = pack_state(export.manifest, data, seq=1)
    assert check_scene_geometry(model, data, export.manifest, frame, by_id(export)) == 9


def test_mesh_without_normals_or_uvs(model):
    export = export_scene(model)
    tet = by_id(export)[geom(export, "tet").mesh]
    assert tet.uvs is None and tet.flags == 1
    assert len(tet.faces) == 4
    check_mesh_sanity(tet, convex=True)
    # MuJoCo's computed vertex normals are too far from the face normals here: flat shading, 3 vertices a face
    assert len(tet.vertices) == 12
    np.testing.assert_allclose(tet.normals[tet.faces.astype(np.int64)][:, 0], face_normals(tet), atol=1e-6)


def test_cube_mesh_gets_flat_normals(model):
    export = export_scene(model)
    cube = by_id(export)[geom(export, "cube").mesh]
    check_mesh_sanity(cube, convex=True)
    assert len(cube.faces) == 12 and len(cube.vertices) == 24  # 6 sides x 4 corners
    assert {tuple(np.round(n).astype(int)) for n in cube.normals} == {
        (1, 0, 0),
        (-1, 0, 0),
        (0, 1, 0),
        (0, -1, 0),
        (0, 0, 1),
        (0, 0, -1),
    }


def test_smooth_mesh_keeps_model_normals(model):
    export = export_scene(model)
    sphere = by_id(export)[geom(export, "sphere").mesh]
    check_mesh_sanity(sphere, convex=True)
    m_id = int(model.geom_dataid[geom_ids_by_name(model)["sphere"]])
    assert len(sphere.vertices) == model.mesh_vertnum[m_id]  # welded back: one vertex per model vertex
    # normals are the model's (radial) normals, carried by the vertices
    radial = sphere.vertices / np.linalg.norm(sphere.vertices, axis=1, keepdims=True)
    centre_offset = sphere.vertices.mean(axis=0)
    assert np.linalg.norm(centre_offset) < 0.02
    na, nn = model.mesh_normaladr[m_id], model.mesh_normalnum[m_id]
    fa, fn = model.mesh_faceadr[m_id], model.mesh_facenum[m_id]
    expected = model.mesh_normal[na : na + nn][model.mesh_facenormal[fa : fa + fn]]
    np.testing.assert_allclose(sphere.normals[sphere.faces.astype(np.int64)], expected, atol=1e-6)
    assert (np.einsum("vc,vc->v", sphere.normals, radial) > 0.95).all()


def test_textured_obj_mesh_unwelds_normals_and_uvs(model):
    data = moved_data(model)
    export = export_scene(model)
    spec = geom(export, "textured")
    asset = by_id(export)[spec.mesh]
    assert asset.flags == 3 and asset.uvs is not None
    check_mesh_sanity(asset, convex=True)
    assert len(asset.faces) == 12 and len(asset.vertices) == 24
    # ground truth from the OBJ file: corner positions in the body frame, uvs and normals per corner
    pos, uv, nrm = parse_obj(CUBE_OBJ)
    frame = pack_state(export.manifest, data, seq=0)
    gpos, grot = geom_world_pose(export.manifest, frame, spec)
    body = model.geom_bodyid[geom_ids_by_name(model)["textured"]]
    brot = data.xmat[body].reshape(3, 3)
    g_local_pos = np.array([0.1, 0.2, -0.1])
    g_local_rot = np.empty(9)
    mujoco.mju_euler2Quat(quat := np.empty(4), np.radians([30, 40, 50]), "xyz")
    mujoco.mju_quat2Mat(g_local_rot, quat)
    obj_world = (pos @ g_local_rot.reshape(3, 3).T + g_local_pos) @ brot.T + data.xpos[body]
    np.testing.assert_allclose(mesh_world_corners(asset, gpos, grot), obj_world, atol=1e-6)
    faces = asset.faces.astype(np.int64)
    # the exporter's v' = 1 - v undoes MuJoCo's OBJ flip: the OBJ file's (OpenGL) coordinates come out
    np.testing.assert_allclose(asset.uvs[faces], uv, atol=1e-6)
    np.testing.assert_allclose(asset.normals[faces] @ grot.T, nrm @ g_local_rot.reshape(3, 3).T @ brot.T, atol=1e-5)


def test_meshes_are_deduplicated_by_content(model):
    export = export_scene(model)
    tet, copy, again, scaled = (geom(export, n).mesh for n in ("tet", "tet_copy", "tet_again", "tet_scaled"))
    assert tet == copy == again  # same mesh twice, and an identical second mesh: one asset
    assert scaled != tet  # the scale is baked into the vertices
    ids = list(export.manifest.assets)
    assert len(ids) == len(set(ids)) == len(export.assets)
    assert [a.id for a in export.assets] == ids
    meshes = [a for a in export.report.assets if a.kind == "mesh"]
    assert len(meshes) == 5 and meshes[0].name == "tet"


def test_asset_ids_are_the_contract_hash(model):
    export = export_scene(model)
    for asset in export.assets:
        again: MeshAsset | TextureAsset
        if isinstance(asset, MeshAsset):
            again = MeshAsset(vertices=asset.vertices, faces=asset.faces, normals=asset.normals, uvs=asset.uvs)
        else:
            again = TextureAsset(format=asset.format, width=asset.width, height=asset.height, data=asset.data)
        assert again.id == asset.id
        frame = protocol.encode(protocol.Asset(asset=asset))
        assert isinstance(frame, bytes) and frame[4:36].hex() == asset.id
        decoded = protocol.decode(frame, direction="to_browser")
        assert isinstance(decoded, protocol.Asset) and decoded.asset == asset
        if isinstance(asset, MeshAsset):
            assert isinstance(decoded.asset, MeshAsset)
            np.testing.assert_array_equal(decoded.asset.vertices, asset.vertices)
            np.testing.assert_array_equal(decoded.asset.faces, asset.faces)
        else:
            assert isinstance(decoded.asset, TextureAsset) and decoded.asset.data == asset.data


def test_textures_formats_and_orientation(model):
    export = export_scene(model)
    assets = by_id(export)
    mats = {m.name: m for m in export.manifest.materials}
    photo = assets[mats["photo"].texture]
    assert isinstance(photo, TextureAsset) and photo.format == "jpeg" and (photo.width, photo.height) == (64, 32)
    pixels = decode_image(photo).astype(int)
    assert pixels.shape == (32, 64, 3)
    assert np.abs(pixels[2, 10] - (255, 0, 0)).max() < 20  # first row at the top: red
    assert np.abs(pixels[-3, 10] - (0, 0, 255)).max() < 20
    glass = assets[mats["glass"].texture]
    assert glass.format == "png" and (glass.width, glass.height) == (8, 8)
    rgba = decode_image(glass)
    assert rgba.shape == (8, 8, 4)
    np.testing.assert_array_equal(rgba[..., 3], np.broadcast_to(np.linspace(0, 255, 8, dtype=np.uint8), (8, 8)))
    solid = assets[mats["solid"].texture]
    assert solid.format == "jpeg" and (solid.width, solid.height) == (4, 8)  # opaque alpha is dropped
    assert decode_image(solid).shape == (8, 4, 3)


def test_material_fields_and_texrepeat(model):
    export = export_scene(model)
    mats = {m.name: m for m in export.manifest.materials}
    grid = mats["grid"]
    assert grid.texrepeat == (4.0, 2.0) and grid.texuniform is True
    assert grid.rgba == pytest.approx((0.8, 0.8, 0.8, 1.0))
    assert geom(export, "floor").rgba == pytest.approx((0.8, 0.8, 0.8, 1.0))
    assert mats["photo"].specular == pytest.approx(0.1)
    checker = by_id(export)[grid.texture]
    assert isinstance(checker, TextureAsset) and (checker.width, checker.height) == (64, 64)


def test_cube_textures_are_skipped(model, caplog):
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.scene"):
        export = export_scene(model)
    cubemat = next(m for m in export.manifest.materials if m.name == "cubemat")
    assert cubemat.texture is None
    assert export.report.skipped["texture cube"] == 1
    assert "cube textures are not exported" in caplog.text
    assert len([a for a in export.assets if isinstance(a, TextureAsset)]) == 4  # skybox is never referenced


def test_max_texture_size_downsamples(model):
    export = export_scene(model, max_texture_size=16)
    mats = {m.name: m for m in export.manifest.materials}
    photo = by_id(export)[mats["photo"].texture]
    assert (photo.width, photo.height) == (16, 8)
    assert decode_image(photo).shape == (8, 16, 3)
    glass = by_id(export)[mats["glass"].texture]
    assert (glass.width, glass.height) == (8, 8)


def test_report_totals_and_budgets(model, caplog):
    export = export_scene(model)
    report = export.report
    meshes = [a for a in export.assets if isinstance(a, MeshAsset)]
    assert report.triangles == sum(len(a.faces) for a in meshes)
    assert report.vertices == sum(len(a.vertices) for a in meshes)
    assert report.mesh_bytes == sum(len(a.content_bytes()) for a in meshes)
    assert report.texture_bytes == sum(len(a.content_bytes()) for a in export.assets if isinstance(a, TextureAsset))
    assert not report.over_budget and report.warnings == ("texture 'cubemap': cube textures are not exported",)
    assert "triangles" in report.summary()
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.scene"):
        tight = export_scene(model, max_triangles=10, max_texture_bytes=100).report
    assert tight.over_budget
    assert f"{report.triangles} triangles, more than the budget of 10" in caplog.text
    assert "texture bytes, more than the budget of 100" in caplog.text
    unchecked = export_scene(model, max_triangles=None, max_texture_bytes=None).report
    assert not unchecked.over_budget


def test_single_channel_texture(tmp_path):
    grey = np.tile(np.linspace(0, 255, 8, dtype=np.uint8), (4, 1))
    Image.fromarray(grey).save(tmp_path / "grey.png")
    xml = f"""
    <mujoco><compiler texturedir="{tmp_path}"/><asset>
      <texture name="grey" type="2d" file="grey.png" nchannel="1"/>
      <material name="m" texture="grey"/>
    </asset><worldbody><geom size="0.1" material="m"/></worldbody></mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    assert model.tex_nchannel[0] == 1
    export = export_scene(model)
    (texture,) = export.assets
    assert isinstance(texture, TextureAsset) and texture.format == "jpeg"
    pixels = decode_image(texture)
    assert pixels.shape == (4, 8)
    assert np.abs(pixels.astype(int) - grey).max() < 10


def test_mesh_export_is_deterministic(model, tmp_path):
    first = export_scene(model)
    second = export_scene(mujoco.MjModel.from_xml_string(mesh_xml(tmp_path)))
    assert first.manifest == second.manifest
    assert [a.id for a in first.assets] == [a.id for a in second.assets]
