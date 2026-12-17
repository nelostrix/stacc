"""Coordinate-level bounds and independent joint-motion witnesses."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import ANGLE, LENGTH, RSSModelError, RobotModel, joint_motion, quantity, validate_source
from stacc.rss.geometric_constraints import evaluate_geometric_constraints
from stacc.rss.nonlinear_feasibility import solve_constraint_feasibility

SOURCE = (Path(__file__).parent / "fixtures/rss_phase2_ontology/coordinates.rss").read_text()


def test_ten_joint_layouts_and_motion_after_reload():
    cases = {
        "fixed": (), "revolute": (ANGLE,), "continuous": (ANGLE,), "prismatic": (LENGTH,),
        "spherical": (ANGLE,)*3, "planar": (LENGTH, LENGTH, ANGLE),
        "floating": (LENGTH,)*3 + (ANGLE,)*3, "universal": (ANGLE,)*2,
        "helical": (ANGLE,), "screw": (ANGLE,),
    }
    original = validate_source(SOURCE)
    for robot in (original, RobotModel.from_dict(json.loads(json.dumps(original.to_dict())))):
        joints = {joint.name: joint for joint in robot.ontology.kinematics.joints}
        assert {j.kind: tuple(c.dimension for c in j.coordinates) for j in joints.values()} == cases
        states = {state.joint: state.position for state in robot.ontology.tasks[0].initial_states}
        assert {k: len(q) for k, q in states.items()} == {"table": 3, "ball": 3, "free": 6, "cardan": 2}
        assert [c.representation for c in robot.structure.coordinates if c.field == "position"] == [
            "joint_coordinates"] * 4
        for name, q in states.items():
            assert joints[name].within_limits(q)
            assert not joints[name].within_limits(q[:-1])
            assert not joints[name].within_limits((quantity(0, "kg"), *q[1:]))
        for name, expected in [
            ("table", ((0, -1, 0, .15), (1, 0, 0, .02), (0, 0, 1, 0))),
            ("free", ((0, 1, 0, .1), (-1, 0, 0, .2), (0, 0, 1, .3))),
            ("cardan", ((1, 0, 0, 0), (0, 0, -1, 0), (0, 1, 0, 0))),
            ("ball", ((0, 0, 1, 0), (0, 1, 0, 0), (-1, 0, 0, 0))),
        ]:
            transform = joint_motion(joints[name], states[name])
            for i, row in enumerate(expected):
                assert transform[i] == pytest.approx(row, abs=1e-12)
        for name, translation in (("helix", .005), ("screw_joint", -.004)):
            assert joint_motion(joints[name], (quantity(1, "rad"),))[2][3] == pytest.approx(translation)
        assert joints["hinge"].bounds[0][0].magnitude == -1
        assert joints["slide"].bounds[0][1].magnitude == .1
        assert joints["table"].bounds[2][1].magnitude == pytest.approx(math.pi/2)


@pytest.mark.parametrize("before,after,reason", [
    ("[100mm, 200mm]", "[0deg, 1deg]", "coordinate's units"),
    ("[100mm, 200mm]", "[20cm, 20cm]", "increasing"),
    ("[100mm, 200mm]", "100mm", "coordinate's units"),
    ("[100mm, 200mm], ", "", "3 coordinate limit pairs"),
    ("type: continuous;", "type: continuous; coordinate_limits: [[0rad, 1rad]];", "multi-coordinate"),
    ("15cm, 20mm, 90deg", "15cm, 20mm, 1m", "coordinate count and units"),
    ("15cm, 20mm, 90deg", "15cm, 20mm", "coordinate count and units"),
    ("15cm, 20mm, 90deg", "15cm, 20mm, 91deg", "outside joint limits"),
    ("[90deg, 0rad]", "[90deg, 46deg]", "outside joint limits"),
])
def test_invalid_bounds_and_states_have_locations(before, after, reason):
    with pytest.raises(RSSModelError, match=reason) as error:
        validate_source(SOURCE.replace(before, after, 1), file="coords.rss")
    assert error.value.span.source_name == "coords.rss" and error.value.span.start_line > 1


def test_corrupt_interval_is_revalidated_on_reload():
    record = validate_source(SOURCE).to_dict()
    planar = next(item for item in record["elements"] if item["name"] == "table")
    planar["properties"]["coordinate_limits"][0][1]["magnitude"] = .07
    with pytest.raises(RSSModelError, match="increasing"):
        RobotModel.from_dict(record)


PLANE = """rss_version: "2.0";
robot rig {
  link base {} link slide {}
  joint table { type: planar; parent: base; child: slide; axis: z;
    origin: [0m, 0m, 0m, 0rad, 0rad, 0rad];
    coordinate_limits: [[100mm, 200mm], [-50mm, 50mm], [-90deg, 90deg]]; }
  frame goal { parent: base; origin: [150mm, 20mm, 0m, 0deg, 0deg, 45deg]; }
  frame tip { parent: slide; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
  constraint reach { type: frame; frames: [goal, tip]; }
}"""


def test_bounded_solver_rechecks_witness_and_never_infers_infeasibility_from_nonconvergence():
    plane = validate_source(PLANE)
    bad = (quantity(.21, "m"), quantity(0, "m"), quantity(0, "rad"))
    with pytest.raises(ValueError, match="limits"):
        joint_motion(plane.kinematics.joints[0], bad)
    with pytest.raises(ValueError, match="limits"):
        evaluate_geometric_constraints(plane, {"table": bad})
    with pytest.raises(ValueError, match="limits"):
        solve_constraint_feasibility(plane, locked={"table": bad})
    solution = solve_constraint_feasibility(plane, initial={"table": bad})
    assert solution.status == "feasible"
    assert [q.magnitude for q in solution.coordinates["table"]] == pytest.approx([.15, .02, math.pi/4], abs=1e-7)
    assert all(r.status == "satisfied" for r in evaluate_geometric_constraints(plane, solution.coordinates))
    outside = validate_source(PLANE.replace("150mm", "300mm"))
    local = solve_constraint_feasibility(outside)
    assert local.status == "indeterminate"
    assert local.coordinates["table"][0].magnitude <= .2
    assert solve_constraint_feasibility(outside, locked=solution.coordinates).status == "infeasible"
