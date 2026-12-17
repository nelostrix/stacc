"""Executable family language gate. No simulator or hardware is required."""

import json
from pathlib import Path
from unittest.mock import patch

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse, validate_source
from stacc.rss.assembly_model import assembly_views
from stacc.rss.coordination_contracts import coordination_views
from stacc.rss.kinematics_model import kinematics_view
from stacc.rss.mobility_model import mobility_views
from stacc.rss.soft_model import soft_body_views
from stacc.rss.tendon_model import tendon_route_views
from stacc.rss.deformable_model import deformable_body_views

FIXTURES = Path(__file__).parent / "fixtures"
FAMILIES = (
    "industrial", "humanoid", "wheeled", "tracked", "legged", "aerial",
    "underwater", "surface_marine", "space", "collaborative", "medical",
    "service", "agricultural", "autonomous_vehicle", "soft", "swarm",
    "modular", "micro_nano", "wearable", "hybrid",
)
COMBINATIONS = ("mobile_soft_tool", "closed_linkage_inspection")
NEGATIVES = {
    "missing_link": "unknown child link",
    "wrong_mass_unit": "incompatible physical units",
    "negative_mass": "cannot be negative",
    "impossible_inertia": "triangle inequalities",
    "invalid_wheel": "positive|negative|greater than zero",
    "invalid_material": "poisson_ratio",
}


def assert_round_trip(path):
    source = path.read_text(encoding="utf-8")
    # A language fixture must never be lowered into the runtime tree.
    with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime projection")), patch(
        "stacc.rss.compiler.compile_robot", side_effect=AssertionError("runtime projection")
    ):
        model = build_model(parse(source, source_name=path.name))
        assert model.rss_version == "2.0"
        assert model == validate_source(source, file=path.name)
        record = json.loads(json.dumps(model.to_dict(), allow_nan=False, sort_keys=True))
        restored = RobotModel.from_dict(record)
        assert restored == model
        assert restored.ontology == model.ontology
        assert restored.structure == model.structure
        assert restored.to_dict() == record
        # Derived typed views must preserve their meaning as well as the tree.
        for view in (kinematics_view, mobility_views, soft_body_views, assembly_views,
                     tendon_route_views, deformable_body_views, coordination_views):
            assert view(restored) == view(model)
        return model


@pytest.mark.parametrize("family", FAMILIES)
def test_family_language_round_trip(family):
    model = assert_round_trip(FIXTURES / "rss_family_acceptance" / f"{family}.rss")
    assert model.links


@pytest.mark.parametrize("combination", COMBINATIONS)
def test_combined_language_round_trip(combination):
    model = assert_round_trip(FIXTURES / "rss_language_gate" / "positive" / f"{combination}.rss")
    if combination == "mobile_soft_tool":
        assert mobility_views(model)[0].wheels
        assert soft_body_views(model)[0].segments
        assert tendon_route_views(model)[0].body == "tip"
    else:
        assert kinematics_view(model).constraints
        assert any(frame.motion_joint == "elbow" for frame in kinematics_view(model).frames)


@pytest.mark.parametrize("name,reason", NEGATIVES.items())
def test_negative_language_fixture(name, reason):
    path = FIXTURES / "rss_language_gate" / "negative" / f"{name}.rss"
    document = parse(path.read_text(encoding="utf-8"), source_name=path.name)
    with pytest.raises(RSSModelError, match=reason) as error:
        build_model(document)
    assert error.value.span is not None
    assert error.value.span.source_name == path.name
    assert error.value.span.start_line > 0


@pytest.mark.parametrize(("family", "field", "count"), [
    ("wheeled", "wheels", 2), ("service", "wheels", 2),
    ("agricultural", "steering", 1), ("autonomous_vehicle", "steering", 1),
    ("tracked", "tracks", 2), ("humanoid", "contacts", 1),
    ("legged", "contacts", 1), ("aerial", "propulsors", 4),
    ("underwater", "propulsors", 2), ("surface_marine", "propulsors", 2),
    ("hybrid", "propulsors", 1),
])
def test_mobility_details_are_typed(family, field, count):
    path = FIXTURES / "rss_family_acceptance" / f"{family}.rss"
    model = validate_source(path.read_text(encoding="utf-8"), file=path.name)
    assert sum(len(getattr(system, field)) for system in mobility_views(model)) == count


def test_segmented_model_valid_without_runtime_projection():
    from stacc.rss import RSSCompileError, compile_document

    path = FIXTURES / "rss_family_acceptance" / "micro_nano.rss"
    source = path.read_text(encoding="utf-8")
    model = assert_round_trip(path)
    assert soft_body_views(model)[0].segments[0].length.magnitude == pytest.approx(20e-6)
    # The current rigid runtime compiler explicitly rejects RSS 2.0.
    with pytest.raises(RSSCompileError, match="unsupported RSS version"):
        compile_document(parse(source))


def test_multi_robot_project_round_trip():
    from stacc.rss.project_assembly import ProjectAssembly, load_project

    workspace = FIXTURES / "rss_language_gate" / "projects"
    with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime projection")):
        project = load_project("two_inspection_nodes.rss", workspace, project_name="inspection_team")
        record = json.loads(json.dumps(project.to_dict(), allow_nan=False, sort_keys=True))
        restored = ProjectAssembly.from_dict(record)
        assert restored.to_dict() == record
        assert [instance.name for instance in restored.instances] == ["node_a", "node_b"]
        assert restored.connections[1].origin[0] == pytest.approx(0.5)
        assert restored.instances[0].model == project.instances[0].model


def test_spatial_soft_tool_without_solver():
    path = FIXTURES / "rss_language_gate" / "positive" / "soft_gripper_volume.rss"
    model = assert_round_trip(path)
    body, = deformable_body_views(model)
    assert body.topology == "tetrahedral"
    assert body.attachments[0].frame == "pad_mount"
    assert body.elements[0].nodes == ("root", "side_x", "side_y", "tip")
    assert tendon_route_views(model)[0].body == "pad"


def test_paired_loops_and_gear_round_trip():
    model = assert_round_trip(FIXTURES / "rss_language_gate" / "positive" / "two_loop_linkage.rss")
    constraints = kinematics_view(model).constraints
    assert [c.kind for c in constraints] == ["loop_constraint", "loop_constraint", "gear_constraint"]
    assert constraints[0].joints == ("input_a", "elbow_a", "output_a", "closure_a")
    assert constraints[1].joints == ("input_b", "elbow_b", "output_b", "closure_b")
    assert constraints[2].ratio.magnitude == -1


def test_power_sensor_and_interface_relationships_round_trip():
    model = assert_round_trip(FIXTURES / "rss_language_gate" / "positive" / "powered_camera_station.rss")
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert restored.power_sources[0].name == "supply"
    assert restored.power_sources[0].properties["voltage"].magnitude == 24
    camera = restored.sensors[0]
    assert camera.properties["power_source"].value == "supply"
    assert camera.properties["frame"].value == "wrist_mount"
    assert camera.properties["sample_rate"].magnitude == 30
    assert camera.properties["latency"].magnitude == pytest.approx(0.015)
    assert restored.actuators[0].properties["transmission"].value == "reducer"
    assert restored.transmissions[0].properties["output"].value == "shoulder"
    assert {interface.name for interface in restored.interfaces} == {"bus", "shoulder_position", "shoulder_feedback"}
    assert {child.kind for child in camera.children} == {"calibration", "noise"}


def test_micro_gripper_scale_and_power_round_trip():
    model = assert_round_trip(FIXTURES / "rss_language_gate" / "positive" / "micro_gripper.rss")
    slide, = kinematics_view(model).joints
    assert slide.limits[1].magnitude == pytest.approx(15e-6)
    assert slide.origin[0].magnitude == pytest.approx(20e-6)
    assert model.links[0].properties["mass"].magnitude == pytest.approx(1e-8, rel=1e-9, abs=1e-18)
    assert model.actuators[0].properties["joint"].value == "slide"
    assert model.sensors[0].properties["sample_rate"].magnitude == 1000
    assert model.power_sources[0].properties["voltage"].magnitude == 60


@pytest.mark.parametrize("family", ["hybrid", "modular"])
def test_family_coordination_values(family):
    model = assert_round_trip(FIXTURES / "rss_family_acceptance" / f"{family}.rss")
    view = coordination_views(model)
    if family == "hybrid":
        assert [(m.name, m.mobility) for m in view.modes] == [
            ("grounded", ("gait",)), ("airborne", ("lift",))]
        assert view.transitions[0].min_dwell.magnitude == pytest.approx(0.5)
    else:
        assert [(i.frame, i.polarity) for i in view.interfaces] == [
            ("base", "female"), ("tool", "male")]
        assert view.connections[0].origin[2].magnitude == pytest.approx(0.08)
