"""Independent numerical acceptance for bounded nonlinear RSS feasibility."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import RobotModel, build_model, parse, quantity
from stacc.rss.geometric_constraints import evaluate_geometric_constraints, rotation_vector
from stacc.rss.nonlinear_feasibility import FeasibilityOptions, solve_constraint_feasibility

FIXTURES = Path(__file__).parent / "fixtures" / "rss_nonlinear_feasibility"


def load(name, source=None):
    path = FIXTURES / (name + ".rss")
    return build_model(parse(source if source is not None else path.read_text(), source_name=str(path)))


def angle(value):
    return (quantity(value, "deg"),)


def pose(x, y=0, z=0, yaw=0):
    return tuple(quantity(v, u) for v, u in zip((x, y, z, 0, 0, yaw), ("m", "m", "m", "deg", "deg", "deg")))


def test_joint_loop_frame_and_coupling_solve_together_and_survive_reload():
    model = load("linkage")
    # Independent geometry: A=(3,0), B=(3.5,sqrt(3)/2),
    # C=(0.5,sqrt(3)/2), D=(0,0).
    initial = {"a": angle(40), "b": angle(-50), "c": angle(-100), "d": angle(100)}
    result = solve_constraint_feasibility(model, initial=initial)
    assert result.status == "feasible", result
    assert all(r.status == "satisfied" for r in result.residuals)
    assert result.coordinates["a"][0].magnitude == pytest.approx(math.pi / 3, abs=1e-7)
    assert result.coordinates["b"][0].magnitude == pytest.approx(-math.pi / 3, abs=1e-7)
    assert result.coordinates["c"][0].magnitude == pytest.approx(-2*math.pi / 3, abs=1e-7)
    checked = evaluate_geometric_constraints(model, result.coordinates)
    assert all(r.status == "satisfied" for r in checked if r.kind != "joint_transform")
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert solve_constraint_feasibility(restored, initial=initial) == result


def test_wrong_branch_and_locked_configuration_are_not_feasible():
    source = (FIXTURES / "linkage.rss").read_text().replace("branch: negative", "branch: positive")
    model = load("linkage", source)
    locked = {"a": angle(60), "b": angle(-60), "c": angle(-120), "d": angle(120)}
    result = solve_constraint_feasibility(model, locked=locked)
    assert result.status == "infeasible"
    assert any(r.kind == "four_bar_branch" and r.status == "violated" for r in result.residuals)


def test_world_anchors_resolve_disconnected_frames():
    model = load("world")
    assert solve_constraint_feasibility(model).status == "indeterminate"
    aligned = {"left": pose(2), "right": pose(3)}
    result = solve_constraint_feasibility(model, world_poses=aligned)
    assert result.status == "feasible"
    shifted = {"left": pose(2), "right": pose(3.25)}
    result = solve_constraint_feasibility(model, world_poses=shifted)
    assert result.status == "infeasible"
    frame = next(r for r in result.residuals if r.kind == "frame")
    assert frame.position_error == pytest.approx(0.25)


def test_unreachable_dynamic_frame_is_indeterminate_not_global_infeasibility():
    source = '''rss_version: "2.0"; robot unreachable {
      link base {} link arm {}
      joint hinge { parent: base; child: arm; type: revolute; axis: z;
        origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
      frame target { parent: base; origin: [2m, 0m, 0m, 0deg, 0deg, 0deg]; }
      frame tip { parent: arm; origin: [1m, 0m, 0m, 0deg, 0deg, 0deg]; }
      constraint align { type: frame; frames: [target, tip]; }
    }'''
    result = solve_constraint_feasibility(load("world", source))
    assert result.status == "indeterminate"
    assert "converge" in result.reason
    assert any(r.status == "violated" for r in result.residuals)


def test_missing_geometry_and_unsupported_constraints_are_indeterminate():
    source = (FIXTURES / "linkage.rss").read_text().replace("axis: z;", "", 1)
    result = solve_constraint_feasibility(load("linkage", source))
    assert result.status == "indeterminate"
    assert any(r.status == "indeterminate" for r in result.residuals)
    source = (FIXTURES / "world.rss").read_text().replace(
        "constraint alignment", "rigid_loop unsupported { links: [left, right]; }\n  constraint alignment")
    result = solve_constraint_feasibility(load("world", source), world_poses={"left": pose(2), "right": pose(3)})
    assert result.status == "indeterminate"
    assert any(r.kind == "rigid_loop" and r.status == "indeterminate" for r in result.residuals)


def test_budgets_limits_and_invalid_inputs():
    model = load("linkage")
    result = solve_constraint_feasibility(model, options=FeasibilityOptions(max_variables=2))
    assert result.status == "indeterminate" and "budget" in result.reason
    with pytest.raises(ValueError, match="outside limits"):
        solve_constraint_feasibility(model, locked={"a": angle(100)})
    with pytest.raises(ValueError, match="dimensions"):
        solve_constraint_feasibility(model, initial={"a": (quantity(1, "m"),)})
    with pytest.raises(ValueError, match="both"):
        solve_constraint_feasibility(model, initial={"a": angle(0)}, locked={"a": angle(0)})
    with pytest.raises(ValueError, match="unknown links"):
        solve_constraint_feasibility(model, world_poses={"missing": pose(0)})
    with pytest.raises(ValueError):
        FeasibilityOptions(difference_step=0)


def test_rotation_vector_at_half_turn():
    # A 180-degree rotation must retain its axis and magnitude.
    rotation = ((-1., 0., 0., 0.), (0., -1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))
    v = rotation_vector(rotation)
    assert math.hypot(*v) == pytest.approx(math.pi)
    assert abs(v[2]) == pytest.approx(math.pi)
