"""Export of the FR3 duo scene of the teleop example (groups 1 and 2, as MujocoPublisher is called there)."""

import mujoco
import numpy as np
import pytest
from rcs_webxr import protocol
from rcs_webxr.scene import export_scene, pack_state
from rcs_webxr.types import MeshAsset, TextureAsset
from scene_reconstruction import check_scene_geometry
from test_scene import moved_data


@pytest.fixture(scope="module")
def fr3_model() -> mujoco.MjModel:
    from rcs.envs.configs import EmptyWorldFR3Duo
    from rcs.sim.composer import ModelComposer

    scene = EmptyWorldFR3Duo()
    cfg = scene.config()
    cfg.headless = True
    cfg.camera_cfgs = {}
    composer = scene.create_model(cfg)
    assert isinstance(composer, ModelComposer)
    return composer.spec.compile()


@pytest.fixture(scope="module")
def fr3_export(fr3_model):
    return export_scene(fr3_model, visible_geom_groups=[1, 2], max_triangles=None)


def test_fr3_duo_export_counts(fr3_model, fr3_export):
    manifest, report = fr3_export.manifest, fr3_export.report
    print("\n" + report.summary())
    selected = np.isin(fr3_model.geom_group, [1, 2])
    assert len(manifest.bodies) == fr3_model.nbody
    assert len(manifest.geoms) == int(selected.sum()) == report.geoms
    mesh_geoms = [g for g in manifest.geoms if g.type == "mesh"]
    distinct_model_meshes = len({int(fr3_model.geom_dataid[g]) for g in np.flatnonzero(selected)})
    meshes = [a for a in fr3_export.assets if isinstance(a, MeshAsset)]
    assert len(meshes) <= distinct_model_meshes
    assert len(meshes) < len(mesh_geoms)  # both arms share their meshes
    assert {g.mesh for g in mesh_geoms} == {a.id for a in meshes}
    ids = [a.id for a in fr3_export.assets]
    assert ids == list(manifest.assets) and len(set(ids)) == len(ids)
    for asset in fr3_export.assets:
        again: MeshAsset | TextureAsset
        if isinstance(asset, MeshAsset):
            assert np.isfinite(asset.vertices).all()
            assert asset.normals is not None and np.isfinite(asset.normals).all()
            np.testing.assert_allclose(np.linalg.norm(asset.normals, axis=1), 1.0, atol=1e-5)
            again = MeshAsset(vertices=asset.vertices, faces=asset.faces, normals=asset.normals, uvs=asset.uvs)
        else:
            again = TextureAsset(format=asset.format, width=asset.width, height=asset.height, data=asset.data)
        assert again.id == asset.id
    assert report.triangles > 100_000
    for body in manifest.bodies:
        assert np.isfinite(body.pos).all() and np.isfinite(body.rot).all()


def test_fr3_duo_geometry_matches_mujoco(fr3_model, fr3_export):
    data = moved_data(fr3_model, seed=3)
    frame = pack_state(fr3_export.manifest, data, seq=0)
    assets = {a.id: a for a in fr3_export.assets}
    checked = check_scene_geometry(fr3_model, data, fr3_export.manifest, frame, assets, atol=2e-5)
    assert checked == len(fr3_export.manifest.geoms)


def test_fr3_duo_round_trip_and_determinism(fr3_model, fr3_export):
    begin = protocol.encode(protocol.SceneBegin(manifest=fr3_export.manifest))
    decoded = protocol.decode(begin, direction="to_browser")
    assert isinstance(decoded, protocol.SceneBegin) and decoded.manifest == fr3_export.manifest
    for asset in fr3_export.assets:
        back = protocol.decode(protocol.encode(protocol.Asset(asset=asset)), direction="to_browser")
        assert isinstance(back, protocol.Asset) and back.asset == asset
    again = export_scene(fr3_model, visible_geom_groups=[1, 2], max_triangles=None)
    assert again.manifest == fr3_export.manifest
    assert [a.id for a in again.assets] == [a.id for a in fr3_export.assets]
