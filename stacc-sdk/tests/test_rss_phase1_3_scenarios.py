"""Independent source, identity, scenario and motor-envelope conformance."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import RobotModel, RSSModelError, parse, validate_source, validation_diagnostic
from stacc.rss.ast_nodes import NumberValue, VarRef
from stacc.rss.motor_curves import motor_curves
from stacc.rss.units import quantity

ROOT = Path(__file__).parent / "fixtures" / "rss_scenarios"
SOURCE = (ROOT / "workcell.rss").read_text()


def test_source_ast_preserves_order_spelling_and_spans():
    doc = parse(SOURCE, source_name="workcell.rss")
    assert doc.source_text == SOURCE
    assert [item.kind for item in doc.items] == ["version", "component", "robot"]
    robot = doc.robots[0]
    assert [i.kind for i in robot.block.items][:3] == ["property"] * 3
    slide = robot.block.child("joint")
    assert slide.uses == ["slide_defaults"]
    assert isinstance(slide.properties["limits"][1], VarRef)
    assert slide.value_spans["limits"].source_name == "workcell.rss"
    assert slide.label_span.start_line > 0
    assert any(t.raw == "100mm" for t in doc.tokens)
    assert isinstance(doc.components["slide_defaults"].block.var_decls["--travel"], NumberValue)
    assert all(t.end_line is not None for t in doc.tokens)


def test_typed_scenario_identity_and_motor_values_round_trip():
    model = validate_source(SOURCE, file="workcell.rss")
    assert model.identity.id == "urn:nelo:inspection-slide"
    assert model.identity.version == "1.2.0"
    assert model.identity.license == "Apache-2.0"
    assert model.identity.targets == ("inspection",)
    assert model.joints[0].properties["limits"][1].magnitude == pytest.approx(0.1)
    (env,), (task,) = model.scenarios
    assert env.frame == "world"
    assert [q.magnitude for q in env.workspace.maximum] == [1, 1, 2]
    assert env.obstacles[0].dimensions[1].magnitude == pytest.approx(0.2)
    assert env.obstacles[1].dimensions[0].magnitude == pytest.approx(0.01)
    assert task.environment == "lab"
    assert task.initial_states[0].position.magnitude == pytest.approx(0.025)
    assert task.goals[0].origin[0].magnitude == pytest.approx(0.08)
    assert task.goals[0].angle_tolerance.magnitude == pytest.approx(math.pi / 180)
    motor = model.actuators[0].children[0]
    curve, = motor_curves(motor)
    assert curve.torque_at(quantity(5, "rad/s")).magnitude == pytest.approx(3.5)
    assert curve.torque_at(quantity(15, "rad/s")).magnitude == pytest.approx(1.5)
    with pytest.raises(ValueError, match="outside"):
        curve.torque_at(quantity(21, "rad/s"))
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert restored.identity == model.identity and restored.scenarios == model.scenarios
    assert motor_curves(restored.actuators[0].children[0]) == (curve,)


@pytest.mark.parametrize("name,message", [
    ("bad_identity", "stable identifier"), ("bad_version", "major.minor.patch"),
    ("bad_license", "SPDX"), ("credential_link", "without credentials"),
    ("bad_workspace", "minimum must be below maximum"), ("unknown_environment", "unknown environment"),
    ("bad_initial", "outside joint limits"), ("bad_goal_unit", "compatible units"),
    ("bad_motor_speed", "max_speed"), ("bad_motor_torque", "torque rating"),
    ("bad_motor_power", "mechanical power"),
])
def test_invalid_scenario_files_have_source_locations(name, message):
    path = ROOT / "negative" / (name + ".rss")
    with pytest.raises(RSSModelError, match=message) as caught:
        validate_source(path.read_text(), file=str(path))
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["file"] == str(path)
    assert diagnostic["line"] > 0 and diagnostic["col"] > 0
    if name in {"bad_workspace", "unknown_environment", "bad_initial"}:
        assert diagnostic["rule"] == "RSS-SCENARIO"
    if name.startswith("bad_motor_"):
        assert diagnostic["rule"] == "RSS-MOTOR-CURVE"


def test_component_constraints_apply_without_workspace_resolver():
    source = SOURCE.replace("use slide_defaults;", 'use "slide_defaults@^1.0.0";')
    assert validate_source(source).joints[0].properties["limits"][1].magnitude == pytest.approx(0.1)
    with pytest.raises(RSSModelError, match="does not satisfy"):
        validate_source(source.replace("^1.0.0", "^2.0.0"))


def test_duplicate_document_identity_and_corrupt_reload():
    source = 'rss_version: "2.0"; robot a { id: "urn:test:a"; link base {} } robot b { id: "urn:test:a"; link base {} }'
    with pytest.raises(RSSModelError, match="duplicate robot id"):
        validate_source(source, robot_name="a")
    record = validate_source(SOURCE).to_dict()
    record["properties"]["version"] = "invalid"
    with pytest.raises(RSSModelError, match="major.minor.patch"):
        RobotModel.from_dict(record)


def test_legacy_identity_metadata_is_not_reinterpreted():
    model = validate_source('rss_version: "1.0"; robot old { version: "draft"; body { shape: box; } }')
    assert model.properties["version"] == "draft"
    assert model.identity.version is None


def test_legacy_component_metadata_is_not_reinterpreted():
    source = 'component legacy { component_version: "draft"; link base {} } robot r { use legacy; }'
    assert validate_source(source).properties["component_version"] == "draft"


def test_interpolated_power_peak_is_checked_between_samples():
    source = SOURCE.replace("rated_torque: 4Nm; peak_torque: 6Nm;", "rated_torque: 10Nm; peak_torque: 10Nm;")
    source = source.replace("power: 100W", "power: 20W")
    source = source.replace("speed: 0rad/s; torque: 4Nm", "speed: 0rad/s; torque: 10Nm")
    source = source.replace("motor_point rated { speed: 10rad/s; torque: 3Nm; }", "")
    source = source.replace("speed: 20rad/s; torque: 0Nm", "speed: 10rad/s; torque: 0Nm")
    # Endpoints have zero power, but the midpoint reaches 25 W.
    with pytest.raises(RSSModelError, match="interpolated motor mechanical power"):
        validate_source(source)


@pytest.mark.parametrize("version", ["1.0.0-01", "1.0.0-a..b", "1.0.0+build..1"])
def test_invalid_semver_components_are_rejected(version):
    with pytest.raises(RSSModelError, match="major.minor.patch"):
        validate_source(SOURCE.replace('"1.2.0"', f'"{version}"'))


def test_qualified_components_resolve_in_their_declaring_scope(tmp_path):
    from stacc.rss.workspace import load_workspace_model
    library = tmp_path / "parts.rss"
    library.write_text('''rss_version: "2.0";
        component vendor::base { component_version: "1.0.0"; link base { mass: 2kg; } }
        component vendor::stage { component_version: "1.1.0"; use vendor::base; }
    ''')
    source = tmp_path / "robot.rss"
    source.write_text('''rss_version: "2.0";
        component vendor::base { link wrong { mass: 9kg; } }
        robot r { use "parts.rss:vendor::stage@^1.0.0"; }
    ''')
    ordinary = validate_source(source.read_text(), file=str(source))
    locked = load_workspace_model(source, tmp_path).model
    assert [link.name for link in ordinary.links] == ["base"]
    assert ordinary.links[0].properties["mass"].magnitude == pytest.approx(2)
    assert locked.links[0].properties == ordinary.links[0].properties
    assert {use["component"] for use in locked.dependency_records["uses"]} == {"vendor::base", "vendor::stage"}


@pytest.mark.parametrize("target", ["missing", "missing.rss:part"])
def test_missing_component_diagnostic_points_to_use(tmp_path, target):
    from stacc.rss import check_source
    source = f'rss_version: "2.0";\nrobot r {{\n    use "{target}";\n}}'
    result = check_source(source, file=str(tmp_path / "robot.rss"))
    diagnostic = result["diagnostics"][0]
    assert diagnostic["code"] == "RSS-MODEL"
    assert diagnostic["rule"] == "RSS-IMPORT"
    assert (diagnostic["line"], diagnostic["col"]) == (3, 5)
