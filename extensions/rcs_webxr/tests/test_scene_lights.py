import logging

import mujoco
import numpy as np
import pytest
from rcs_webxr import protocol
from rcs_webxr.scene import export_scene, pack_state
from scene_reconstruction import body_world_pose
from test_scene import moved_data

LIGHTS_XML = """
<mujoco model="lights">
  <asset>
    <texture name="env" type="2d" builtin="flat" width="4" height="4" rgb1="1 1 1"/>
  </asset>
  <worldbody>
    <light name="sun" type="directional" dir="0 -0.6 -0.8" diffuse="0.9 0.8 0.7" ambient="0.1 0.2 0.3"
           specular="0.4 0.4 0.4" castshadow="false"/>
    <light name="bulb" type="point" pos="1 2 3" diffuse="1 0 0" attenuation="1 0.1 0.01" active="false"/>
    <body name="arm" pos="0.5 0 1" euler="0 30 0">
      <joint type="hinge" axis="0 0 1"/>
      <geom size="0.05"/>
      <light name="torch" type="spot" pos="0.1 0 0" dir="1 0 0" cutoff="25" exponent="5" castshadow="true"/>
      <light type="spot" mode="trackcom" pos="0 0 1" dir="0 0 -1"/>
    </body>
  </worldbody>
</mujoco>
"""


@pytest.fixture()
def model() -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(LIGHTS_XML)


def test_light_types_and_properties(model):
    export = export_scene(model)
    lights = {light.name: light for light in export.manifest.lights}
    assert export.report.lights == len(export.manifest.lights) == 4
    sun, bulb, torch = lights["sun"], lights["bulb"], lights["torch"]
    assert (sun.type, bulb.type, torch.type) == ("directional", "point", "spot")
    assert sun.body == bulb.body == 0 and torch.body == 1
    assert sun.dir == pytest.approx((0.0, -0.6, -0.8))
    assert sun.diffuse == pytest.approx((0.9, 0.8, 0.7)) and sun.ambient == pytest.approx((0.1, 0.2, 0.3))
    assert sun.specular == pytest.approx((0.4, 0.4, 0.4))
    assert sun.castshadow is False and sun.active is True
    assert bulb.pos == (1.0, 2.0, 3.0) and bulb.active is False
    assert bulb.attenuation == pytest.approx((1.0, 0.1, 0.01))
    assert torch.cutoff == 25.0 and torch.exponent == 5.0 and torch.castshadow is True
    assert torch.pos == pytest.approx((0.1, 0.0, 0.0)) and torch.dir == pytest.approx((1.0, 0.0, 0.0))
    assert lights[""].type == "spot"


def test_tracking_light_mode_is_exported_as_fixed_with_warning(model, caplog):
    with caplog.at_level(logging.WARNING, logger="rcs_webxr.scene"):
        export = export_scene(model)
    assert "light 'light3': mode trackcom is exported as fixed to its body" in caplog.text
    assert any("trackcom" in w for w in export.report.warnings)


def test_light_world_pose_matches_mujoco(model):
    """A fixed light placed by the browser (body pose from the state frame, then pos/dir) is where MuJoCo has it."""
    data = moved_data(model)
    export = export_scene(model)
    frame = pack_state(export.manifest, data, seq=0)
    for i, light in enumerate(export.manifest.lights):
        if model.light_mode[i] != mujoco.mjtCamLight.mjCAMLIGHT_FIXED:
            continue
        pos, rot = body_world_pose(frame, light.body)
        np.testing.assert_allclose(pos + rot @ np.asarray(light.pos), data.light_xpos[i], atol=1e-6)
        np.testing.assert_allclose(rot @ np.asarray(light.dir), data.light_xdir[i], atol=1e-6)


def test_image_lights_are_skipped():
    xml = """
    <mujoco><asset><texture name="env" type="2d" builtin="flat" width="4" height="4" rgb1="1 1 1"/></asset>
    <worldbody><light type="image" texture="env"/><light type="point"/></worldbody></mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    export = export_scene(model)
    assert [light.type for light in export.manifest.lights] == ["point"]
    assert export.report.skipped["light image"] == 1


def test_lights_round_trip(model):
    manifest = export_scene(model).manifest
    decoded = protocol.decode(protocol.encode(protocol.SceneBegin(manifest=manifest)), direction="to_browser")
    assert isinstance(decoded, protocol.SceneBegin) and decoded.manifest.lights == manifest.lights
