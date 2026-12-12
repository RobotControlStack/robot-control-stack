import logging
import time

import mujoco
import numpy as np
import pytest
from rcs_webxr import protocol
from rcs_webxr.scene import (
    DEFAULT_VISIBLE_GEOM_GROUPS,
    StatePacker,
    body_names,
    export_scene,
    pack_state,
)
from scene_reconstruction import check_scene_geometry, quat_xyzw_to_mat

PRIMITIVES_XML = """
<mujoco model="primitives">
  <asset>
    <material name="red" rgba="1 0 0 1" specular="0.3" shininess="0.7" reflectance="0.2" emission="0.5"/>
    <material name="ghost" rgba="0 1 0 0"/>
    <hfield name="terrain" nrow="3" ncol="3" size="1 1 0.1 0.1"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.5" group="0"/>
    <geom name="tile" type="plane" size="0.4 0.3 0.1" pos="0 0 0.01" euler="0 0 30" group="1"/>
    <geom name="ground" type="hfield" hfield="terrain" pos="3 3 0"/>
    <body name="base" pos="0.1 -0.2 0.3" euler="10 20 30">
      <joint name="j0" type="hinge" axis="0 0 1"/>
      <geom name="box" type="box" size="0.1 0.2 0.3" pos="0.05 0.1 -0.02" euler="15 -40 70" material="red"/>
      <geom type="sphere" size="0.07" pos="0 0 0.4"/>
      <body pos="0.3 0 0" axisangle="1 1 0 50">
        <joint name="j1" type="hinge" axis="0 1 0"/>
        <geom name="capsule" type="capsule" size="0.04 0.12" euler="30 60 -20" rgba="0 0 1 1" material="red"/>
        <geom name="capsule_fromto" type="capsule" fromto="0 0 0 0.1 0.2 0.3" size="0.02" group="2"/>
        <body name="tip" pos="0 0.2 0.1" quat="0.8 0.2 -0.4 0.4">
          <joint name="j2" type="ball"/>
          <geom name="ellipsoid" type="ellipsoid" size="0.05 0.1 0.2" euler="-20 10 80" material="red" rgba="0.5 0.5 0.5 1"/>
          <geom name="cylinder" type="cylinder" size="0.03 0.15" pos="0.1 0 0" euler="90 0 45"/>
          <geom name="cylinder_fromto" type="cylinder" fromto="0 0 0 -0.2 0.1 0.05" size="0.025" group="3"/>
          <geom name="hidden" type="sphere" size="0.05" rgba="1 1 1 0"/>
          <geom name="ghost" type="sphere" size="0.05" material="ghost"/>
          <geom name="unghost" type="sphere" size="0.05" material="ghost" rgba="0 1 0 1"/>
          <geom name="group5" type="sphere" size="0.05" group="5"/>
        </body>
      </body>
    </body>
    <body name="free" pos="-0.5 0.5 1">
      <freejoint/>
      <geom name="free_box" type="box" size="0.05 0.05 0.05" material="red"/>
    </body>
  </worldbody>
</mujoco>
"""


@pytest.fixture()
def model() -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(PRIMITIVES_XML)


def moved_data(model: mujoco.MjModel, seed: int = 1) -> mujoco.MjData:
    """Data in a non-trivial configuration: random joint values and a random free-body pose."""
    data = mujoco.MjData(model)
    rng = np.random.default_rng(seed)
    for j in range(model.njnt):
        adr = model.jnt_qposadr[j]
        jtype = model.jnt_type[j]
        if jtype == mujoco.mjtJoint.mjJNT_HINGE:
            data.qpos[adr] = rng.uniform(-2, 2)
        elif jtype in (mujoco.mjtJoint.mjJNT_BALL, mujoco.mjtJoint.mjJNT_FREE):
            q = rng.normal(size=4)
            off = 3 if jtype == mujoco.mjtJoint.mjJNT_FREE else 0
            if off:
                data.qpos[adr : adr + 3] = rng.uniform(-1, 1, size=3)
            data.qpos[adr + off : adr + off + 4] = q / np.linalg.norm(q)
    mujoco.mj_forward(model, data)
    return data


def names(seq) -> list[str]:
    return [x.name for x in seq]


def test_bodies_in_model_order_with_parents(model):
    export = export_scene(model)
    bodies = export.manifest.bodies
    assert len(bodies) == model.nbody
    assert names(bodies) == ["world", "base", "body2", "tip", "free"]
    assert [b.parent for b in bodies] == [-1, 0, 1, 2, 0]
    assert export.report.bodies == model.nbody


def test_initial_body_poses_from_qpos0_or_given_data(model):
    reference = mujoco.MjData(model)
    mujoco.mj_forward(model, reference)
    bodies = export_scene(model).manifest.bodies
    for i, body in enumerate(bodies):
        np.testing.assert_allclose(body.pos, reference.xpos[i], atol=1e-12)
        np.testing.assert_allclose(quat_xyzw_to_mat(body.rot), reference.xmat[i].reshape(3, 3), atol=1e-12)
    data = moved_data(model)
    bodies = export_scene(model, data).manifest.bodies
    for i, body in enumerate(bodies):
        np.testing.assert_allclose(body.pos, data.xpos[i], atol=1e-12)
        assert body.rot == pytest.approx(tuple(data.xquat[i][[1, 2, 3, 0]]), abs=1e-12)


def test_generated_names_are_unique_and_stable():
    xml = """
    <mujoco><worldbody>
      <body><geom size="0.1"/><geom name="body1_geom1" size="0.1"/></body>
      <body name="body1"><geom size="0.1"/></body>
      <body><geom size="0.1"/></body>
    </worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    assert body_names(m) == ("world", "body1_1", "body1", "body3")
    export = export_scene(m)
    assert names(export.manifest.bodies) == ["world", "body1_1", "body1", "body3"]
    geom_names = names(export.manifest.geoms)
    assert geom_names == ["body1_1_geom0", "body1_geom1", "body1_geom2", "body3_geom3"]
    assert len(set(geom_names)) == len(geom_names)
    assert names(export_scene(m).manifest.geoms) == geom_names


def test_geom_types_sizes_and_local_poses(model):
    export = export_scene(model, visible_geom_groups=range(6))
    geoms = {g.name: g for g in export.manifest.geoms}
    expected_types = {
        "floor": "plane",
        "tile": "plane",
        "box": "box",
        "base_geom4": "sphere",
        "capsule": "capsule",
        "capsule_fromto": "capsule",
        "ellipsoid": "ellipsoid",
        "cylinder": "cylinder",
        "cylinder_fromto": "cylinder",
    }
    for name, gtype in expected_types.items():
        assert geoms[name].type == gtype
    assert geoms["floor"].size == (0.0, 0.0, 0.5)  # infinite plane: 0 stays 0
    assert geoms["tile"].size == pytest.approx((0.4, 0.3, 0.1))
    assert geoms["box"].size == pytest.approx((0.1, 0.2, 0.3))
    assert geoms["base_geom4"].size == pytest.approx((0.07, 0.0, 0.0))
    assert geoms["capsule"].size == pytest.approx((0.04, 0.12, 0.0))
    assert geoms["capsule_fromto"].size == pytest.approx((0.02, np.linalg.norm([0.1, 0.2, 0.3]) / 2, 0.0))
    assert geoms["ellipsoid"].size == pytest.approx((0.05, 0.1, 0.2))
    assert geoms["cylinder"].size == pytest.approx((0.03, 0.15, 0.0))
    ids = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "base_geom4": g for g in range(model.ngeom)}
    for geom in export.manifest.geoms:
        g = ids[geom.name]
        assert geom.body == model.geom_bodyid[g]
        assert geom.group == model.geom_group[g]
        np.testing.assert_allclose(geom.pos, model.geom_pos[g])
        assert geom.rot == pytest.approx(tuple(model.geom_quat[g][[1, 2, 3, 0]]))  # wxyz -> xyzw
        assert geom.mesh is None
    assert export.manifest.name == "primitives"
    assert export.manifest.center == pytest.approx(tuple(model.stat.center))
    assert export.manifest.extent == pytest.approx(model.stat.extent)


def test_geom_group_filter(model):
    default = export_scene(model)
    assert DEFAULT_VISIBLE_GEOM_GROUPS == (0, 1, 2, 3, 4)
    assert "group5" not in names(default.manifest.geoms)
    assert "cylinder_fromto" in names(default.manifest.geoms)
    teleop = export_scene(model, visible_geom_groups=[1, 2])
    assert names(teleop.manifest.geoms) == ["tile", "capsule_fromto"]
    assert {g.group for g in teleop.manifest.geoms} == {1, 2}
    assert teleop.report.skipped["group"] == model.ngeom - 2
    assert export_scene(model, visible_geom_groups=[]).manifest.geoms == ()


def test_no_rendered_objects_skips_geoms_but_keeps_bodies(model, caplog):
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.scene"):
        export = export_scene(model, no_rendered_objects=["tip", "free", "nonexistent"])
    assert len(export.manifest.bodies) == model.nbody
    bodies = {g.body for g in export.manifest.geoms}
    assert 3 not in bodies and 4 not in bodies and 1 in bodies and 2 in bodies
    tip_and_free = sum(model.geom_bodyid[g] in (3, 4) and model.geom_group[g] <= 4 for g in range(model.ngeom))
    assert export.report.skipped["no_rendered_objects"] == tip_and_free
    assert "nonexistent" in caplog.text
    assert any("nonexistent" in w for w in export.report.warnings)


def test_unsupported_geom_types_are_skipped_with_warning(model, caplog):
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.scene"):
        export = export_scene(model)
    assert "ground" not in names(export.manifest.geoms)
    assert export.report.skipped["type hfield"] == 1
    assert "type hfield is not supported" in caplog.text


def test_colour_and_material_precedence(model):
    export = export_scene(model)
    manifest = export.manifest
    geoms = {g.name: g for g in manifest.geoms}
    mats = manifest.materials
    # material with the default geom rgba: the material's colour
    box = geoms["box"]
    assert box.material is not None and mats[box.material].name == "red"
    assert mats[box.material].rgba == (1.0, 0.0, 0.0, 1.0)
    assert box.rgba == (1.0, 0.0, 0.0, 1.0)
    # explicit default rgba is indistinguishable from none in mjModel: the material wins, as in MuJoCo
    assert geoms["ellipsoid"].material == box.material
    assert geoms["free_box"].material == box.material
    # geom rgba overrides the material's colour, keeping the other material properties
    capsule = geoms["capsule"]
    assert capsule.material is not None
    override = mats[capsule.material]
    assert capsule.material != box.material
    assert override.name == "red" and override.rgba == (0.0, 0.0, 1.0, 1.0) and capsule.rgba == override.rgba
    assert (override.specular, override.shininess, override.reflectance, override.emission) == pytest.approx(
        (0.3, 0.7, 0.2, 0.5)
    )
    assert override.texture is None and override.texrepeat == (1.0, 1.0) and override.texuniform is False
    # no material: the geom's rgba
    assert geoms["cylinder"].material is None and geoms["cylinder"].rgba == (0.5, 0.5, 0.5, 1.0)
    # only used materials, each (material, override) once
    assert len(mats) == export.report.materials == 3
    assert {m.name for m in mats} == {"red", "ghost"}


def test_invisible_geoms_are_skipped(model):
    export = export_scene(model)
    geom_names = names(export.manifest.geoms)
    assert "hidden" not in geom_names  # rgba alpha 0
    assert "ghost" not in geom_names  # material alpha 0 and default geom rgba
    assert "unghost" in geom_names  # geom rgba overrides the transparent material
    assert export.report.skipped["invisible"] == 2


def test_report_summary(model):
    report = export_scene(model).report
    text = report.summary()
    assert f"{model.nbody} bodies" in text and "0 meshes" in text and "skipped: group: 1" in text
    assert report.triangles == report.vertices == report.mesh_bytes == report.texture_bytes == 0
    assert not report.over_budget
    with pytest.raises(ValueError, match="max_texture_size"):
        export_scene(model, max_texture_size=0)


def test_geometry_matches_mujoco_in_moved_configuration(model):
    data = moved_data(model)
    export = export_scene(model, visible_geom_groups=range(6))
    frame = pack_state(export.manifest, data, seq=7)
    assert check_scene_geometry(model, data, export.manifest, frame, {}) == len(export.manifest.geoms) == 12


def test_geometry_check_detects_a_wrong_size(model):
    data = moved_data(model)
    export = export_scene(model)
    frame = pack_state(export.manifest, data, seq=0)
    import dataclasses

    geoms = list(export.manifest.geoms)
    i = next(i for i, g in enumerate(geoms) if g.type == "capsule")
    geoms[i] = dataclasses.replace(geoms[i], size=(geoms[i].size[0], 2 * geoms[i].size[1], 0.0))
    broken = dataclasses.replace(export.manifest, geoms=tuple(geoms))
    with pytest.raises(AssertionError):
        check_scene_geometry(model, data, broken, frame, {})


def test_state_frame_layout(model):
    data = moved_data(model)
    export = export_scene(model)
    data.time = 1.25
    frame = pack_state(export.manifest, data, seq=3)
    assert frame.scene_id == export.manifest.scene_id == 0
    assert frame.seq == 3 and frame.sim_time == 1.25
    assert frame.poses.dtype == np.float32 and frame.poses.shape == (model.nbody, 7)
    np.testing.assert_allclose(frame.poses[:, :3], data.xpos, atol=1e-6)
    np.testing.assert_allclose(frame.poses[:, 3:6], data.xquat[:, 1:], atol=1e-6)
    np.testing.assert_allclose(frame.poses[:, 6], data.xquat[:, 0], atol=1e-6)
    from_model = pack_state(model, data, seq=3, scene_id=0)
    assert from_model == frame
    assert pack_state(export.manifest, data, seq=3, scene_id=9).scene_id == 9


def test_state_frames_do_not_share_memory(model):
    data = moved_data(model)
    packer = StatePacker(export_scene(model).manifest)
    first = packer.pack(data, seq=0)
    copy = first.poses.copy()
    data.qpos[:] = 0
    mujoco.mj_forward(model, data)
    second = packer.pack(data, seq=1)
    np.testing.assert_array_equal(first.poses, copy)
    assert not np.array_equal(first.poses, second.poses)


def test_no_tracked_objects_keep_initial_pose(model, caplog):
    export = export_scene(model)
    data = moved_data(model)
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.scene"):
        frame = pack_state(export.manifest, data, seq=0, no_tracked_objects=["tip", "missing"])
    assert "missing" in caplog.text
    tip = export.manifest.bodies[3]
    np.testing.assert_allclose(frame.poses[3], tip.pos + tip.rot, atol=1e-6)
    np.testing.assert_allclose(frame.poses[2, :3], data.xpos[2], atol=1e-6)
    from_model = pack_state(model, data, seq=0, scene_id=0, no_tracked_objects=["tip"])
    np.testing.assert_allclose(from_model.poses, frame.poses, atol=1e-6)


def test_state_packing_errors(model):
    export = export_scene(model)
    other = mujoco.MjModel.from_xml_string("<mujoco><worldbody/></mujoco>")
    with pytest.raises(ValueError, match="bodies"):
        pack_state(export.manifest, mujoco.MjData(other), seq=0)
    with pytest.raises(ValueError, match="scene_id"):
        StatePacker(model)


def chain_xml(n: int) -> str:
    body = "".join('<body pos="0.1 0 0"><joint type="hinge" axis="0 0 1"/><geom size="0.01"/>' for _ in range(n))
    return f"<mujoco><worldbody>{body}{'</body>' * n}</worldbody></mujoco>"


def test_state_packing_is_fast():
    model = mujoco.MjModel.from_xml_string(chain_xml(99))
    assert model.nbody == 100
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    manifest = export_scene(model).manifest
    packer = StatePacker(manifest, no_tracked_objects=["body5", "body50"])
    n = 2000
    start = time.perf_counter()
    for seq in range(n):
        packer.pack(data, seq=seq)
    per_frame = (time.perf_counter() - start) / n
    start = time.perf_counter()
    for seq in range(200):
        pack_state(manifest, data, seq=seq, no_tracked_objects=["body5"])
    one_shot = (time.perf_counter() - start) / 200
    print(f"StatePacker.pack: {per_frame * 1e6:.1f} us, pack_state: {one_shot * 1e6:.1f} us per 100-body frame")
    assert per_frame < 2.5e-4
    assert one_shot < 1e-3


def test_manifest_and_state_round_trip_through_protocol(model):
    export = export_scene(model, scene_id=42)
    encoded = protocol.encode(protocol.SceneBegin(manifest=export.manifest))
    decoded = protocol.decode(encoded, direction="to_browser")
    assert isinstance(decoded, protocol.SceneBegin) and decoded.manifest == export.manifest
    frame = pack_state(export.manifest, moved_data(model), seq=5)
    state = protocol.decode(protocol.encode(protocol.State(frame=frame)), direction="to_browser")
    assert isinstance(state, protocol.State) and state.frame == frame


def test_export_is_deterministic(model):
    first, second = export_scene(model), export_scene(mujoco.MjModel.from_xml_string(PRIMITIVES_XML))
    assert first.manifest == second.manifest
    assert protocol.encode(protocol.SceneBegin(manifest=first.manifest)) == protocol.encode(
        protocol.SceneBegin(manifest=second.manifest)
    )
