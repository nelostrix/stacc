"""Strict format exchange tests. No physical hardware is exercised."""
from dataclasses import asdict
import ast
import importlib.util
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from stacc.rss import build_model, parse
from stacc.converters.rss_compat import (
    ConversionError, assess_model, capability_map, export_model, project_model,
    read_exported, ros2_description,
)

FIXTURE = Path(__file__).parent / "fixtures/rss_compat/fixed_arm.rss"
FAMILIES = Path(__file__).parent / "fixtures/rss_family_acceptance"


def model(source=None):
    return build_model(parse(source or FIXTURE.read_text(), source_name=str(FIXTURE)))


def assert_close(a, b):
    if isinstance(a, dict):
        assert a.keys() == b.keys()
        for k in a: assert_close(a[k], b[k])
    elif isinstance(a, (tuple, list)):
        assert len(a) == len(b)
        for x, y in zip(a, b): assert_close(x, y)
    elif isinstance(a, (float, int)):
        assert math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-13), (a, b)
    else:
        assert a == b


@pytest.mark.parametrize("fmt", ["urdf", "sdf", "mjcf", "ros2"])
def test_fixed_arm_round_trip(fmt):
    source = model()
    projected, report = project_model(source, fmt, allow_lossy=True)
    xml, _ = export_model(source, fmt, allow_lossy=True)
    assert_close(asdict(projected), asdict(read_exported(xml, fmt)))
    assert len(projected.links) == 4 and len(projected.joints) == 3
    assert projected.links[-1].name == "upper_arm"
    assert projected.links[-1].inertia[3] == 0.001
    if fmt == "mjcf":
        assert {d.code for d in report.diagnostics} == {"RSS-ADAPTER-VELOCITY"}
        with pytest.raises(ConversionError): export_model(source, fmt)
    else:
        assert not report.diagnostics


@pytest.mark.parametrize("fmt", ["urdf", "sdf", "mjcf", "ros2"])
def test_import_rejects_unrecognized_content(fmt):
    xml, _ = export_model(model(), fmt, allow_lossy=True)
    root = ET.fromstring(xml)
    ET.SubElement(root, "unexpected", {"important": "true"})
    with pytest.raises(ValueError, match="unsupported or noncanonical"):
        read_exported(ET.tostring(root, encoding="unicode"), fmt)


def test_unsupported_valid_models_are_diagnosed_without_changing_validity():
    source = FIXTURE.read_text().replace("base: fixed;", "base: free;").replace(
        "    joint flange_mount", "    frame tcp { parent: flange; }\n    joint flange_mount")
    valid = model(source)
    for fmt in ("urdf", "sdf", "mjcf", "ros2"):
        report = assess_model(valid, fmt)
        assert "RSS-ADAPTER-BASE" in {d.code for d in report.diagnostics}
        if fmt != "mjcf":
            assert "RSS-ADAPTER-FEATURE" in {d.code for d in report.diagnostics}
        with pytest.raises(ConversionError): export_model(valid, fmt, allow_lossy=True)
    assert valid.rss_version == "2.0"


def test_capability_limits_and_motor_mapping():
    source = FIXTURE.read_text().replace("\n}", "\n    actuator drive { joint: shoulder; type: motor; interface: effort; gear_ratio: 1; }\n}")
    valid = model(source)
    for fmt in ("urdf", "mjcf", "ros2"):
        xml, _ = export_model(valid, fmt, allow_lossy=True)
        projected, _ = project_model(valid, fmt, allow_lossy=True)
        assert_close(asdict(projected), asdict(read_exported(xml, fmt)))
        assert read_exported(xml, fmt).motors[0].joint == "shoulder"
    with pytest.raises(ConversionError) as error: export_model(valid, "sdf")
    assert any(d.code == "RSS-ADAPTER-ACTUATOR" for d in error.value.report.diagnostics)
    with pytest.raises(ConversionError) as error: export_model(valid, "ros2")
    assert any(d.code == "RSS-ADAPTER-ROS2-CONTROL" for d in error.value.report.diagnostics)
    with pytest.raises(ConversionError):
        ros2_description(valid, package_name="arm", maintainer="Team", email="team@example.com", license_id="MIT")
    assert capability_map("usd")["fixed_tree"] == "conditional"
    if importlib.util.find_spec("pxr"):
        with pytest.raises(ConversionError): export_model(valid, "usd")
        xml, report = export_model(valid, "usd", allow_lossy=True)
        assert any(d.code == "RSS-ADAPTER-USD-MOTOR" for d in report.diagnostics)
        assert read_exported(xml, "usd").robot.motors[0].joint == "shoulder"


def test_rotated_inertia_and_continuous_joint_are_rejected_only_where_needed():
    rotated = model(FIXTURE.read_text().replace("0mm, 0mm, 120mm, 0deg, 0deg, 0deg",
                                               "0mm, 0mm, 120mm, 10deg, 0deg, 0deg"))
    assert assess_model(rotated, "urdf").allowed()
    assert assess_model(rotated, "sdf").allowed()
    assert assess_model(rotated, "mjcf").allowed(allow_lossy=True)
    xml, _ = export_model(rotated, "mjcf", allow_lossy=True)
    assert read_exported(xml, "mjcf").robot.links
    continuous = FIXTURE.read_text().replace("type: revolute;", "type: continuous;").replace(
        "limits: [-90deg, 90deg]; ", "")
    assert any(d.code == "RSS-ADAPTER-JOINT" for d in assess_model(model(continuous), "sdf").diagnostics)


def test_profile_rejects_legacy_units():
    legacy = model(FIXTURE.read_text().replace('rss_version: "2.0";', 'rss_version: "1.0";'))
    assert any(d.code == "RSS-ADAPTER-VERSION" for d in assess_model(legacy, "urdf").diagnostics)


def test_mjcf_preserves_gimbal_lock_pose_in_scene_record():
    rotated = model(FIXTURE.read_text().replace("0deg, 0deg, 15deg", "10deg, 90deg, 15deg"))
    assert assess_model(rotated, "urdf").allowed()
    xml, _ = export_model(rotated, "mjcf", allow_lossy=True)
    projected, _ = project_model(rotated, "mjcf", allow_lossy=True)
    assert read_exported(xml, "mjcf") == projected


def test_named_geometry_diagnostic_has_source_location():
    named = model(FIXTURE.read_text().replace("visual {", "visual shell {", 1))
    diagnostic = next(d for d in assess_model(named, "urdf").diagnostics if d.code == "RSS-ADAPTER-NAME")
    assert diagnostic.path == "visual.shell"
    assert diagnostic.file == str(FIXTURE) and diagnostic.line and diagnostic.col
    with pytest.raises(ConversionError): export_model(named, "urdf", allow_lossy=True)


def test_industrial_family_explicitly_enriched_for_exchange():
    original = (FAMILIES / "industrial.rss").read_text()
    report = assess_model(model(original), "urdf")
    assert {"RSS-ADAPTER-INERTIA", "RSS-ADAPTER-ACTUATOR", "RSS-ADAPTER-JOINT"} <= {
        d.code for d in report.diagnostics
    }
    # Test-only engineering values are authored here. The adapter never infers
    # inertia, motion limits, or an effort interface from the family fixture.
    enriched = original.replace("mass: 1kg;", "mass: 1kg; inertia { ixx: 0.01kgm2; iyy: 0.01kgm2; izz: 0.01kgm2; }")
    enriched = enriched.replace("limits: [-90deg, 90deg];", "limits: [-90deg, 90deg]; max_velocity: 90deg/s; max_effort: 10Nm;")
    enriched = enriched.replace("type: servo;", "type: motor; interface: effort;")
    valid = model(enriched)
    for fmt in ("urdf", "sdf", "mjcf", "ros2"):
        if fmt == "sdf":
            assert any(d.code == "RSS-ADAPTER-ACTUATOR" for d in assess_model(valid, fmt).diagnostics)
            continue
        expected, _ = project_model(valid, fmt, allow_lossy=True)
        xml, _ = export_model(valid, fmt, allow_lossy=True)
        assert_close(asdict(expected), asdict(read_exported(xml, fmt)))


def test_legacy_urdf_parser_and_loss_warnings():
    from stacc.core.urdf_parser import load_urdf_string
    from stacc.converters.legacy_diagnostics import LegacyConversionWarning
    xml, _ = export_model(model(), "urdf")
    robot = load_urdf_string(xml)
    shoulder = next(j for j in robot.joints if j.name == "shoulder")
    upper = next(l for l in robot.links if l.name == "upper_arm")
    assert shoulder.limits == pytest.approx((-math.pi/2, math.pi/2))
    assert shoulder.max_velocity == pytest.approx(math.radians(120))
    assert upper.mass == pytest.approx(2)
    assert upper.inertia.ixy == pytest.approx(0.001)
    assert upper.collision.radius == pytest.approx(0.028)
    from stacc.converters.urdf_mjcf_usd import ModelTranspiler
    with pytest.warns(LegacyConversionWarning, match="world anchoring"):
        ModelTranspiler.robot_to_urdf(robot)
    with pytest.warns(LegacyConversionWarning, match="preview dictionary"):
        ModelTranspiler.robot_to_usd_spec(robot)
    with pytest.raises(ValueError, match="Unsupported URDF joint"):
        load_urdf_string(xml.replace('type="revolute"', 'type="floating"'))


def test_legacy_sdf_and_ros2_report_unverified_behavior(tmp_path):
    from stacc.core.urdf_parser import _parse_sdf_model, load_urdf_string
    from stacc.converters.legacy_diagnostics import LegacyConversionWarning
    from stacc.rss.ros2_skeleton import write_ros2_package
    sdf = ET.fromstring('<model name="arm"><link name="base"><visual name="v">'
                        '<geometry><box><size>1 2 3</size></box></geometry></visual></link></model>')
    with pytest.warns(LegacyConversionWarning, match="SDF geometry"):
        _parse_sdf_model(sdf)
    ET.SubElement(sdf, "joint", name="screw", type="screw")
    with pytest.warns(LegacyConversionWarning), pytest.raises(ValueError, match="Unsupported SDF joint"):
        _parse_sdf_model(sdf)
    xml, _ = export_model(model(), "urdf")
    robot = load_urdf_string(xml)
    with pytest.warns(LegacyConversionWarning, match="placeholder"):
        package = write_ros2_package(robot, xml, tmp_path)
    assert (package / "config/controllers.yaml").is_file()


def test_ros2_description_has_no_hardware_plugin():
    files, report = ros2_description(model(), package_name="fixed_arm_description",
                                    maintainer="Robot Team", email="robot@example.com", license_id="Apache-2.0")
    assert report.allowed()
    assert ET.fromstring(files["package.xml"]).findtext("name") == "fixed_arm_description"
    assert ET.fromstring(files["urdf/robot.urdf"]).tag == "robot"
    ast.parse(files["launch/display.launch.py"])
    assert "ros2_control" not in files["urdf/robot.urdf"]
    with pytest.raises(ValueError):
        ros2_description(model(), package_name="../bad", maintainer="Team", email="x@y", license_id="MIT")


@pytest.mark.parametrize("family", sorted(p.stem for p in FAMILIES.glob("*.rss")))
def test_agent8_fixtures_fail_closed_when_outside_profile(family):
    valid = model((FAMILIES / (family + ".rss")).read_text())
    for fmt in ("urdf", "sdf", "mjcf", "usd", "ros2"):
        report = assess_model(valid, fmt)
        if not report.allowed(allow_lossy=True):
            assert any(d.severity == "error" for d in report.diagnostics)
            with pytest.raises(ConversionError): export_model(valid, fmt, allow_lossy=True)
        else:
            xml, _ = export_model(valid, fmt, allow_lossy=True)
            read_exported(xml, fmt)


def test_native_mujoco_fixed_arm_kinematics_and_motor():
    mujoco = pytest.importorskip("mujoco")
    import numpy as np

    source = FIXTURE.read_text().replace("\n}", "\n    actuator drive { joint: shoulder; type: motor; interface: effort; }\n}")
    xml, report = export_model(model(source), "mjcf", allow_lossy=True)
    native = mujoco.MjModel.from_xml_string(xml)
    assert native.njnt == 2 and native.nu == 1
    data = mujoco.MjData(native)
    ids = {name: mujoco.mj_name2id(native, mujoco.mjtObj.mjOBJ_JOINT, name)
           for name in ("shoulder", "elbow")}
    data.qpos[native.jnt_qposadr[ids["shoulder"]]] = 0.3
    data.qpos[native.jnt_qposadr[ids["elbow"]]] = 0.02
    mujoco.mj_forward(native, data)
    assert any(d.code == "RSS-ADAPTER-VELOCITY" for d in report.diagnostics)
    upper = mujoco.mj_name2id(native, mujoco.mjtObj.mjOBJ_BODY, "upper_arm")
    assert native.body_mass[upper] == pytest.approx(2)
    assert native.jnt_range[ids["shoulder"]] == pytest.approx([-math.pi/2, math.pi/2])
    assert native.jnt_actfrcrange[ids["shoulder"]] == pytest.approx([-40, 40])
    assert native.body_ipos[upper] == pytest.approx([0, 0, 0.12])
    principal_axes = np.empty(9)
    mujoco.mju_quat2Mat(principal_axes, native.body_iquat[upper])
    principal_axes = principal_axes.reshape(3, 3)
    tensor = principal_axes @ np.diag(native.body_inertia[upper]) @ principal_axes.T
    assert tensor == pytest.approx(np.array([[0.018, 0.001, 0], [0.001, 0.019, 0], [0, 0, 0.008]]), abs=1e-10)
    visual = mujoco.mj_name2id(native, mujoco.mjtObj.mjOBJ_GEOM, "upper_arm__visual")
    collision = mujoco.mj_name2id(native, mujoco.mjtObj.mjOBJ_GEOM, "upper_arm__collision")
    assert native.geom_size[visual, :2] == pytest.approx([0.03, 0.12])
    assert native.geom_size[collision, :2] == pytest.approx([0.028, 0.1175])
    assert native.geom_contype[visual] == 0 and native.geom_contype[collision] != 0
    # Independent FK for the shoulder's 15-degree rest yaw plus joint angle.
    yaw = math.radians(15) + 0.3
    assert data.xmat[upper].reshape(3, 3) == pytest.approx(
        np.array([[math.cos(yaw), -math.sin(yaw), 0],
                  [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]), abs=1e-10)
    assert data.xpos[upper] == pytest.approx([0, 0, 0.04])
