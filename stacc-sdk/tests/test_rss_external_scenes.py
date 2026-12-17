"""Independent native scene fixtures for the strict import profiles."""
import math
from pathlib import Path

import pytest

from stacc.converters.rss_compat import ConversionError, assess_model, import_exchange
from stacc.rss import RobotModel

FIX = Path(__file__).parent / "fixtures/rss_external_scenes"


def vector(values):
    return tuple(v.magnitude for v in values)


def link(model, name):
    return next(e for e in model.links if e.name == name)


def inertia(element):
    return next(c.properties for c in element.children if c.kind == "inertia")


def test_mjcf_import_without_native_runtime():
    model = import_exchange((FIX / "pendulum.xml").read_text(), "mjcf", source_name="pendulum.xml")
    assert {l.name for l in model.links} == {"base", "arm"}
    joint = model.joints[0]
    assert joint.joint_type == "revolute"
    assert vector(joint.properties["axis"]) == pytest.approx((0, 1, 0))
    assert vector(joint.properties["limits"]) == pytest.approx((-math.pi / 2, math.pi / 2))
    assert vector(joint.properties["origin"]) == pytest.approx((0, 0, .3, 0, 0, math.pi / 2))
    assert joint.properties["damping"].magnitude == pytest.approx(.1)
    assert joint.properties["friction"].magnitude == pytest.approx(.02)
    assert model.actuators[0].name == "drive"
    assert "max_velocity" not in joint.properties
    assert RobotModel.from_dict(model.to_dict()).to_dict() == model.to_dict()
    # An imported valid model does not acquire invented adapter limits.
    assert not assess_model(model, "mjcf").allowed(allow_lossy=True)


def test_mjcf_native_fixture_mass_geometry_and_joint():
    mujoco = pytest.importorskip("mujoco")
    source = (FIX / "pendulum.xml").read_text()
    native = mujoco.MjModel.from_xml_string(source)
    model = import_exchange(source, "mjcf")
    arm = link(model, "arm")
    assert arm.properties["mass"].magnitude == pytest.approx(native.body_mass[2])
    assert vector(arm.properties["origin"])[:3] == pytest.approx(native.body_ipos[2])
    assert tuple(inertia(arm)[k].magnitude for k in ("ixx", "iyy", "izz")) == pytest.approx(native.body_inertia[2])
    assert vector(model.joints[0].properties["axis"]) == pytest.approx(native.jnt_axis[0])
    assert vector(model.joints[0].properties["limits"]) == pytest.approx(native.jnt_range[0])
    visual = next(c for c in arm.children if c.kind == "visual")
    assert visual.properties["radius"].magnitude == pytest.approx(native.geom_size[1, 0])
    assert native.nu == 1 and native.actuator_gear[0, 0] == 1


def test_usda_native_fixture_mass_geometry_and_joint():
    usd = pytest.importorskip("pxr.Usd")
    from pxr import Sdf, UsdPhysics
    source = (FIX / "pendulum.usda").read_text()
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(source)
    stage = usd.Stage.Open(layer)
    model = import_exchange(source, "usd", source_name="pendulum.usda")
    arm = link(model, "arm")
    mass = UsdPhysics.MassAPI(stage.GetPrimAtPath("/pendulum/arm"))
    assert arm.properties["mass"].magnitude == pytest.approx(mass.GetMassAttr().Get())
    assert vector(arm.properties["origin"])[:3] == pytest.approx(mass.GetCenterOfMassAttr().Get())
    assert tuple(inertia(arm)[k].magnitude for k in ("ixx", "iyy", "izz")) == pytest.approx(mass.GetDiagonalInertiaAttr().Get())
    joint = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath("/pendulum/hinge"))
    assert vector(model.joints[0].properties["limits"]) == pytest.approx(tuple(
        math.radians(x) for x in (joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get())))
    assert vector(model.joints[0].properties["axis"]) == pytest.approx((0, 1, 0))
    assert {(c.kind, c.name) for c in arm.children if c.kind in {"visual", "collision"}} == {
        ("visual", "ball"), ("collision", "ball")}
    assert RobotModel.from_dict(model.to_dict()).to_dict() == model.to_dict()


@pytest.mark.parametrize("old,new", [
    ('<compiler angle="degree"/>', '<compiler angle="degree"/><default/>'),
    ('axis="0 1 0"', 'axis="0 0 0"'),
    ('<motor name="drive"', '<position name="drive"'),
    ('<geom type="sphere"', '<geom type="mesh"'),
    ('range="-90 90"', 'limited="false" range="-90 90"'),
    ('gear="1"', 'gear="2"'),
    ('joint="hinge"', 'joint="missing"'),
    ('<worldbody>', '<worldbody><include file="other.xml"/>'),
    ('<mujoco', '<!DOCTYPE mujoco [<!ENTITY x "1">]><mujoco'),
    ('model="pendulum"', 'name="pendulum"'),
])
def test_mjcf_unsupported_is_actionable(old, new):
    source = (FIX / "pendulum.xml").read_text()
    assert old in source
    with pytest.raises(ConversionError) as error:
        import_exchange(source.replace(old, new), "mjcf", source_name="pendulum.xml")
    report = error.value.report
    assert report.format == "mjcf"
    assert report.diagnostics[0].severity == "error"
    assert report.diagnostics[0].file == "pendulum.xml"
    assert report.diagnostics[0].path


@pytest.mark.parametrize("old,new", [
    ("metersPerUnit = 1", "metersPerUnit = 0.01"),
    ("physics:localPos1 = (0, 0, 0)", "physics:localPos1 = (0.1, 0, 0)"),
    ("</pendulum/base>", "</missing>"),
    ('uniform token physics:axis = "Y"', 'uniform token physics:axis = "bad"'),
    ('def Sphere "ball"', 'def Capsule "ball"'),
    ('defaultPrim = "pendulum"', 'defaultPrim = "other"'),
    ('PhysicsFixedJoint "__rss_root"', 'PhysicsFixedJoint "anchor"'),
    ('float physics:mass = 1', 'float physics:mass = 0'),
])
def test_usda_unsupported_is_actionable(old, new):
    pytest.importorskip("pxr.Usd")
    source = (FIX / "pendulum.usda").read_text()
    assert old in source
    with pytest.raises(ConversionError) as error:
        import_exchange(source.replace(old, new), "usd", source_name="pendulum.usda")
    report = error.value.report
    assert report.format == "usd"
    assert report.diagnostics[0].severity == "error"
    assert report.diagnostics[0].file == "pendulum.usda"


def test_named_mjcf_geometry_is_preserved():
    source = (FIX / "pendulum.xml").read_text().replace('<geom type="sphere"', '<geom name="ball" type="sphere"')
    model = import_exchange(source, "mjcf")
    assert {(c.kind, c.name) for c in link(model, "arm").children if c.kind in {"visual", "collision"}} == {
        ("visual", "ball"), ("collision", "ball")}


def test_canonical_mjcf_tampering_never_falls_back_to_external_import():
    from stacc.converters.rss_compat import export_model
    source = '''rss_version: "2.0"; robot rig { base: fixed;
      link base_link { mass: 1kg; inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } }
    }'''
    from stacc.rss import build_model, parse
    output, _ = export_model(build_model(parse(source)), "mjcf")
    with pytest.raises(ValueError):
        import_exchange(output.replace("<worldbody>", "<worldbody><unexpected/>"), "mjcf")
