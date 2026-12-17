"""Independent defaults, omissions and boundary checks for the RSS 2.0 catalog."""
import json
from pathlib import Path

import pytest

from stacc.rss import (
    ExtensionSchema, RSSModelError, RobotModel, analyze_kinematics, build_model, check_source,
    coordination_views, hybrid_transition_plan, joint_motion, language_catalog, mobility_views,
    parse, power_budget_views, propulsion_wrench, quantity, soft_body_views,
)
from stacc.rss.project_service import check_project_request

ROOT = Path(__file__).parent / "fixtures"
HEADER = 'rss_version: "2.0";\n'


def model(source):
    return build_model(parse(source, "design.rss"))


def test_machine_readable_default_inventory_and_legacy_boundary():
    data = json.loads(json.dumps(language_catalog(), allow_nan=False))
    assert data["schema"] == "rss-language-contract/1"
    assert data["unversioned"] == data["runtime"] == "1.0" and data["model"] == "2.0"
    assert "rotor" in data["legacy"]["limb_shorthand"] and "rotor" not in data["parents"]
    assert data["units"]["mm"]["scale_to_si"] == .001
    assert data["units"]["Nm"]["dimension"] == [2, 1, -2, 0, 0, -1]
    assert data["defaults"] == {
        "joint.mimic_multiplier": 1, "joint.mimic_offset_si": 0, "gear_constraint.offset_si": 0,
        "coupling_constraint.offset_si": 0, "loop_constraint.four_bar.branch": "positive",
        "joint.planar.normal": [0, 0, 1], "soft_segment.material": "inherit_body_material",
        "power_budget.reserve_W": 0, "mode_transition.min_dwell_s": 0,
        "propulsor.max_reverse_thrust_N": 0,
    }


def test_kinematic_defaults_are_only_applied_when_evaluating():
    src = HEADER + """robot unit {
        link root {} link a {} link b {} link c {}
        joint first { parent: root; child: a; type: revolute; }
        joint second { parent: a; child: b; type: revolute; mimic: first; }
        joint plane { parent: b; child: c; type: planar; }
        gear_constraint gears { joints: [first, second]; ratio: 1; }
        coupling_constraint same { joints: [first, second]; coefficients: [1, -1]; }
    }"""
    m = model(src)
    for item in (m, RobotModel.from_dict(m.to_dict())):
        equations = analyze_kinematics(item).equations
        assert [(eq.name, eq.offset) for eq in equations] == [("second", 0), ("gears", 0), ("same", 0)]
        assert [term.coefficient for term in equations[0].terms] == [1, -1]
        a, b, plane = item.kinematics.joints
        assert a.origin is a.axis is a.limits is b.mimic.multiplier is b.mimic.offset is None
        assert not item.links[0].properties and not item.geometries
        with pytest.raises(ValueError, match="axis"):
            joint_motion(a, (quantity(0, "rad"),))
        assert plane.axis is None
        mat = joint_motion(plane, (quantity(2, "m"), quantity(3, "m"), quantity(90, "deg")))
        assert mat[0] == pytest.approx((0, -1, 0, 2))
        assert mat[1] == pytest.approx((1, 0, 0, 3))
    src = (ROOT / "kinematics_semantic/four_bar_numeric.rss").read_text().replace("branch: positive;", "")
    assert analyze_kinematics(model(src)).four_bars[0].branch == "positive"


def test_defaults_for_mobility_transitions_soft_materials_and_budgets():
    family = ROOT / "rss_family_acceptance"
    src = (family / "hybrid.rss").read_text().replace("min_dwell: 500ms;", "")
    view = coordination_views(model(src))
    decision = hybrid_transition_plan(view, "grounded", "lift_requested", quantity(0, "s"))
    assert (decision.status, decision.target) == ("ready", "airborne")
    drive, = mobility_views(model((family / "underwater.rss").read_text()))
    names = ["screw_1", "screw_2"]
    with pytest.raises(ValueError, match="thrust limits"):
        propulsion_wrench(drive, positions={name: (quantity(0, "m"),)*3 for name in names},
                          directions={name: tuple(quantity(x) for x in [1, 0, 0]) for name in names},
                          thrusts={name: quantity(-.01, "N") for name in names},
                          reaction_torques={name: quantity(0, "Nm") for name in names})
    soft, = soft_body_views(model((family / "soft.rss").read_text()))
    assert [s.material.name for s in soft.segments] == ["elastomer", "elastomer"]
    bench = model((ROOT / "rss_roadmap/operations.rss").read_text())
    assert [b.reserve.magnitude for b in power_budget_views(bench)] == [2, 0]
    assert bench.controllers[0].name == "position_loop" and bench.power_cycles[0].name == "drawing"


@pytest.mark.parametrize("field", [
    "friction: -1;", "friction: 1N;", "normal: [0, 0, 0];", "stiffness: -1N/m;",
    "linear_stiffness: 0N/m;", "damping: 1Nm;", "damping: 1Ns/m; linear_damping: 1Ns/m;",
    "ratio: 1;", "gear_ratio: 2;", "temperature: 300K;",
])
def test_specific_constraint_shapes_and_units(field):
    src = HEADER + "robot r { link a {} link b {}\n contact_constraint pad { links: [a, b]; " + field + " } }"
    with pytest.raises(RSSModelError) as error:
        model(src)
    assert error.value.span.start_line == 3


def test_contact_parameters_and_canonical_revalidation():
    src = HEADER + """robot r { link a {} link b {}
        contact_constraint pad { links: [a, b]; normal: [0, 0, 1]; friction: 0.4; stiffness: 20N/m; damping: 1Ns/m; }
    }"""
    contact = model(src)
    assert contact.kinematics.constraints[0].stiffness.magnitude == 20
    record = contact.to_dict()
    record["elements"][-1]["properties"]["friction"]["magnitude"] = -1
    with pytest.raises(RSSModelError, match="friction"):
        RobotModel.from_dict(record)


def test_selectors_and_namespaced_data_are_never_equipment():
    src = HEADER + """robot r {
        link body {}
        sensors { lab::extra custom { note: "opaque"; } }
        style { link { color: blue; } joint { color: black; } }
    }"""
    schemas = [ExtensionSchema("lab.extra", "1", "lab::extra", {}, allow_unknown_fields=True)]
    m = build_model(parse(src), extension_schemas=schemas)
    for item in (m, RobotModel.from_dict(m.to_dict(), extension_schemas=schemas)):
        assert [link.name for link in item.links] == ["body"]
        assert not item.sensors and not item.joints
        assert item.extension_schemas == ("lab.extra@1",)
        assert item.elements[1].children[0].properties["note"] == "opaque"
        assert item.elements[2].children[0].properties["color"].value == "blue"


@pytest.mark.parametrize("text", [
    "link arm { visual { shape: sphere; radius: 1cm; material: 3; } }",
    "link arm { visual { shape: 3; geometry { shape: sphere; radius: 1cm; } } }",
    "drive stage { joints: [p, p]; }", "tags: 2;", "note: [1,2];", "constraint inert {}",
    "link arm { note: 42; }",
])
def test_field_collisions_are_located(text):
    result = check_source(HEADER + "robot r {link b {} link c {} joint p { parent: b; child: c; type: continuous; }\n" + text + "}")
    issue, = result["diagnostics"]
    assert issue["line"] == 3 and issue["col"] > 0


def test_project_diagnostics_keep_declaration_and_version(tmp_path):
    path = tmp_path / "cell.rss"
    req = {"path": path.name, "workspace": str(tmp_path)}
    path.write_text(HEADER + """robot arm { link b {} }
robot cell { project_assembly station {
    robot_instance a { robot: arm; }
    attachment_point x { instance: a; frame: missing; }
    assembly_connection pose { parent: world; child: x; origin: [0m,0m,0m,0deg,0deg,0deg]; }
} }""")
    error, = check_project_request(req)["diagnostics"]
    assert (error["rule"], error["line"]) == ("RSS-REFERENCE", 5)
    path.write_text(path.read_text().replace('"2.0"', '"1.0"'))
    issue, = check_project_request(req)["diagnostics"]
    assert (issue["code"], issue["line"]) == ("RSS-VERSION", 1)
