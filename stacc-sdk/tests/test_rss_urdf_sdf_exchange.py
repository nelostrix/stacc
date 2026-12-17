"""Independent XML fixtures for strict portable RSS exchange."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import pytest

from stacc.converters.rss_compat import (
    ConversionError, assess_exchange, exchange_field_capabilities, export_exchange, import_exchange,
)
from stacc.rss import build_model, parse
from stacc.rss.units import LENGTH, MASS


FIX = Path(__file__).parent / "fixtures/rss_strict_exchange"


def text(model, kind, name, key):
    element = next(e for e in model.elements if e.kind == kind and e.name == name)
    return element.properties[key]


def magnitude(values):
    return tuple(v.magnitude for v in values)


def test_independent_urdf_mobile_mechanics_mesh_and_actuation():
    model = import_exchange((FIX / "mobile.urdf").read_text(), "urdf", source_name="mobile.urdf")
    assert model.properties["base"] == "free" or model.properties["base"].value == "free"
    assert len(model.links) == 2 and model.joints[0].joint_type == "continuous"
    assert model.actuators[0].name == "wheel_motor"
    xml, report = export_exchange(model, "urdf")
    assert report.allowed() and not report.diagnostics
    root = ET.fromstring(xml)
    assert root.find("./link[@name='chassis']/visual/geometry/mesh").get("scale") == "1.0 2.0 1.0"
    assert root.find("./link[@name='chassis']/visual").get("name") == "shell"
    assert root.find("./joint[@name='__rss_root']") is None
    assert root.find("./transmission/joint").get("name") == "axle"
    restored = import_exchange(xml, "urdf")
    assert restored.joints[0].properties["max_velocity"].magnitude == pytest.approx(12)
    visual = next(e for e in restored.links if e.name == "chassis").children[1]
    assert visual.name == "shell"
    assert visual.properties["mesh_scale"][1].magnitude == 2


def test_independent_sdf_frames_sensors_and_transforms():
    model = import_exchange((FIX / "sensor_rig.sdf").read_text(), "sdf")
    assert len(model.frames) == 1 and len(model.sensors) == 2
    hinge = model.joints[0]
    assert magnitude(hinge.properties["origin"]) == pytest.approx((0, 0, .4, 0, .2, 0))
    xml, report = export_exchange(model, "sdf")
    assert report.allowed()
    root = ET.fromstring(xml)
    assert root.find(".//frame").get("attached_to") == "base"
    assert root.find(".//sensor[@name='front_camera']/pose").get("relative_to") == "optical_mount"
    restored = import_exchange(xml, "sdf")
    assert restored.frames[0].name == "optical_mount"
    assert {s.kind for s in restored.sensors} == {"camera", "imu"}
    camera = next(s for s in restored.sensors if s.kind == "camera")
    assert camera.properties["fov_h"].magnitude == pytest.approx(1.2)
    assert magnitude(camera.properties["resolution"]) == (640, 480)
    assert magnitude(restored.joints[0].properties["origin"]) == pytest.approx(magnitude(hinge.properties["origin"]))
    assert not assess_exchange(model, "urdf").allowed()
    with pytest.raises(ConversionError) as err:
        export_exchange(model, "urdf")
    assert any(d.code == "RSS-ADAPTER-SENSOR" for d in err.value.report.diagnostics)


@pytest.mark.parametrize("fmt", ["urdf", "sdf"])
def test_fixed_frame_chain_and_inertia_round_trip(fmt):
    source = '''rss_version: "2.0";
    robot rig {
      base: fixed;
      link base_link {
        mass: 2kg; origin: [1cm, 0m, 0m, 10deg, 20deg, 30deg];
        inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; ixy: 0.1kgm2; }
      }
      frame mount { parent: base_link; origin: [1cm, 0m, 0m, 0deg, 0deg, 90deg]; }
      frame tip { parent: mount; origin: [0m, 2cm, 0m, 0deg, 0deg, 0deg]; }
    }'''
    model = build_model(parse(source))
    xml, _ = export_exchange(model, fmt)
    restored = import_exchange(xml, fmt)
    assert {f.name for f in restored.frames} == {"mount", "tip"}
    tip = next(f for f in restored.frames if f.name == "tip")
    assert tip.properties["parent"].value == "mount"
    inertia = next(c for c in restored.links[0].children if c.kind == "inertia")
    assert inertia.properties["ixy"].magnitude == pytest.approx(.1)
    assert magnitude(restored.links[0].properties["origin"]) == pytest.approx(magnitude(model.links[0].properties["origin"]))


@pytest.mark.parametrize("fmt,fixture,old,new", [
    ("urdf", "mobile.urdf", '<axis xyz="0 0 1"/>', '<axis xyz="0 0 1" extra="x"/>'),
    ("urdf", "mobile.urdf", '<dynamics damping="0.1" friction="0.02"/>', '<mimic joint="other"/>'),
    ("urdf", "mobile.urdf", 'type="continuous"', 'type="floating"'),
    ("sdf", "sensor_rig.sdf", '<pose relative_to="tip">', '<pose relative_to="base">'),
    ("sdf", "sensor_rig.sdf", '<imu/>', '<imu><noise>1</noise></imu>'),
    ("sdf", "sensor_rig.sdf", '<pose relative_to="optical_mount">', '<pose relative_to="tip">'),
    ("sdf", "sensor_rig.sdf", '<format>R8G8B8</format>', '<format>L8</format>'),
])
def test_external_unmapped_fields_fail_closed(fmt, fixture, old, new):
    xml = (FIX / fixture).read_text()
    assert old in xml
    with pytest.raises(ConversionError) as error:
        import_exchange(xml.replace(old, new), fmt)
    assert error.value.report.diagnostics[0].severity == "error"


@pytest.mark.parametrize("fmt", ["urdf", "sdf"])
def test_valid_rss_drive_contract_is_rejected_without_silent_loss(fmt):
    source = '''rss_version: "2.0"; robot mobile {
      base: free;
      link chassis { mass: 2kg; inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } }
      link wheel { mass: 1kg; inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } }
      joint axle { parent: chassis; child: wheel; type: continuous; axis: [0, 0, 1];
                   max_velocity: 2rad/s; max_effort: 3Nm; }
      differential_drive drive { wheel_joints: [axle, axle]; wheel_radius: 0.1m; track_width: 0.4m; }
    }'''
    # A valid differential drive requires two distinct wheels.
    source = source.replace("joint axle", "link wheel2 { mass: 1kg; inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } } joint axle2 { parent: chassis; child: wheel2; type: continuous; axis: [0, 0, 1]; max_velocity: 2rad/s; max_effort: 3Nm; } joint axle").replace("[axle, axle]", "[axle, axle2]")
    model = build_model(parse(source))
    assert not assess_exchange(model, fmt).allowed()
    with pytest.raises(ConversionError):
        export_exchange(model, fmt)


def test_capabilities_and_xml_security():
    assert exchange_field_capabilities("sdf")["sensor"]["export"] != "unsupported"
    assert exchange_field_capabilities("urdf")["sensor"]["status"] == "unsupported"
    with pytest.raises(ConversionError):
        import_exchange('<!DOCTYPE robot [<!ENTITY x "bad">]><robot name="x"/>', "urdf")


def test_bounded_joint_cross_format_round_trip():
    xml = (FIX / "mobile.urdf").read_text().replace('type="continuous"', 'type="revolute"').replace(
        '<limit effort="8" velocity="12"/>', '<limit lower="-1" upper="2" effort="8" velocity="12"/>')
    original = import_exchange(xml, "urdf")
    # SDF has no portable effort transmission contract.
    assert not assess_exchange(original, "sdf").allowed()
    root = ET.fromstring(xml)
    root.remove(root.find("transmission"))
    bounded = import_exchange(ET.tostring(root, encoding="unicode"), "urdf")
    sdf, _ = export_exchange(bounded, "sdf")
    restored = import_exchange(sdf, "sdf")
    urdf, _ = export_exchange(restored, "urdf")
    joint = ET.fromstring(urdf).find("./joint[@name='axle']")
    assert joint.find("limit").get("lower") == "-1.0"
    assert joint.find("limit").get("upper") == "2.0"
    assert joint.find("limit").get("velocity") == "12.0"
    assert ET.fromstring(urdf).find("./link[@name='chassis']/visual/geometry/mesh").get("filename").startswith("package://")


def test_unknown_nested_content_and_nonunit_axis_are_rejected():
    xml = (FIX / "mobile.urdf").read_text()
    for bad in (
        xml.replace('<axis xyz="0 0 1"/>', '<axis xyz="0 0 2"/>'),
        xml.replace('<mass value="12"/>', '<mass value="12"/><custom>42</custom>'),
        xml.replace('filename="package://mobile_description/meshes/shell.stl"', 'filename=""'),
    ):
        with pytest.raises(ConversionError):
            import_exchange(bad, "urdf")


def test_invalid_camera_and_cross_link_mount_are_rejected():
    xml = (FIX / "sensor_rig.sdf").read_text()
    for bad in (
        xml.replace('<near>0.1</near><far>20</far>', '<near>30</near><far>20</far>'),
        xml.replace('relative_to="optical_mount"', 'relative_to="tip"'),
        xml.replace('<update_rate>30</update_rate>', '<update_rate>0</update_rate>'),
    ):
        with pytest.raises(ConversionError):
            import_exchange(bad, "sdf")
