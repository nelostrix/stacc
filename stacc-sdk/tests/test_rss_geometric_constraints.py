"""Independent numerical checks for geometric RSS constraints."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse, quantity
from stacc.rss.geometric_constraints import (
    GeometryTolerance, evaluate_geometric_constraints, inverse, multiply, pose_transform,
    transform_error,
)
from stacc.rss.kinematic_equations import analyze_kinematics, solve_four_bar
from stacc.rss.validation import validation_diagnostic

FIXTURES = Path(__file__).parent / "fixtures" / "rss_geometric_constraints"


def load(name, source=None):
    path = FIXTURES / (name + ".rss")
    return build_model(parse(source if source is not None else path.read_text(), source_name=str(path)))


def angles(**values):
    return {key: (quantity(value, "deg"),) for key, value in values.items()}


def by_kind(results, kind):
    return [result for result in results if result.kind == kind]


def test_four_bar_closure_and_nonclosure_at_independent_coordinates():
    model = load("four_bar")
    assert not analyze_kinematics(model).unverified_constraints
    # A=(3,0), B=A+(cos 60,sin 60), C=B-(3,0), D=C-(cos 60,sin 60).
    coords = angles(a=60, b=-60, c=240, d=-240)
    results = evaluate_geometric_constraints(model, coords)
    loop, = by_kind(results, "joint_loop")
    assert loop.status == "satisfied"
    assert loop.position_error < 1e-12 and loop.angle_error < 1e-12
    broken = evaluate_geometric_constraints(model, angles(a=60, b=-60, c=230, d=-230))
    loop, = by_kind(broken, "joint_loop")
    assert loop.status == "violated"
    assert loop.position_error == pytest.approx(2 * math.sin(math.radians(5)))
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    assert evaluate_geometric_constraints(restored, coords) == results


@pytest.mark.parametrize("before,after,message", [
    ("[1m, 3m, 1m, 3m]", "[1m, 2m, 1m, 3m]", "pivot spacing"),
    ("axis: z;\n    origin: [-3m", "axis: y;\n    origin: [-3m", "nonparallel"),
    ("[-3m, 0m, 0m,", "[-3m, 0m, 1m,", "outside the planar"),
])
def test_explicit_four_bar_geometry_is_validated(before, after, message):
    source = (FIXTURES / "four_bar.rss").read_text()
    assert before in source
    with pytest.raises(RSSModelError, match=message) as error:
        load("four_bar", source.replace(before, after))
    diag = validation_diagnostic(error.value)
    assert diag["rule"] == "RSS-CLOSURE"
    assert diag["file"].endswith("four_bar.rss") and diag["line"] > 0


def test_nonparallelogram_ideal_solution_independent_triangle():
    source = (FIXTURES / "four_bar.rss").read_text()
    # Remove joint origins to test the ideal solver independently of placement.
    import re
    source = re.sub(r"origin: \[[^\]]+\];", "", source)
    source = source.replace("[1m, 3m, 1m, 3m]", "[3m, 5m, 6m, 4m]")
    source = source.replace("lengths: [3m, 5m, 6m, 4m];", "lengths: [3m, 5m, 6m, 4m]; input_angle: 90deg;")
    model = load("four_bar", source)
    analysis = analyze_kinematics(model)
    assert analysis.unverified_constraints
    pose = solve_four_bar(analysis.four_bars[0])
    # A=(0,0), B=(0,3), C=(4,6), D=(4,0).
    assert pose.pivots[2] == pytest.approx((4, 6))
    assert pose.residual < 1e-12


def test_frame_alignment_moving_frame_and_missing_coordinates():
    model = load("frames")
    unknown = by_kind(evaluate_geometric_constraints(model, {}), "frame")
    assert all(result.status == "indeterminate" for result in unknown)
    aligned = by_kind(evaluate_geometric_constraints(model, angles(hinge=90)), "frame")
    assert all(result.status == "satisfied" for result in aligned)
    wrong, marker = by_kind(evaluate_geometric_constraints(model, angles(hinge=0)), "frame")
    assert wrong.status == "violated"
    assert marker.status == "violated" and marker.position_error == pytest.approx(0)
    assert marker.angle_error == pytest.approx(math.pi / 2)
    assert wrong.position_error == pytest.approx(math.sqrt(2))
    assert wrong.angle_error == pytest.approx(math.pi / 2)
    assert next(frame for frame in model.kinematics.frames if frame.name == "marker").motion_joint == "hinge"
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert evaluate_geometric_constraints(restored, angles(hinge=90)) == evaluate_geometric_constraints(model, angles(hinge=90))


def test_fixed_frame_contradiction_is_rejected_at_source():
    source = '''rss_version: "2.0"; robot fixed_frames {
      link base {}
      frame one { parent: base; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
      frame two { parent: base; origin: [2cm, 0m, 0m, 0deg, 0deg, 0deg]; }
      constraint alignment { type: frame; frames: [one, two]; }
    }'''
    with pytest.raises(RSSModelError, match="geometric closure") as error:
        load("frames", source)
    assert validation_diagnostic(error.value)["rule"] == "RSS-CLOSURE"
    assert validation_diagnostic(error.value)["line"] == 5
    valid = load("frames", source.replace("2cm", "0cm"))
    result, = by_kind(evaluate_geometric_constraints(valid, {}), "frame")
    assert result.status == "satisfied"


def test_disconnected_frames_are_indeterminate():
    source = '''rss_version: "2.0"; robot separated {
      link a {} link b {}
      frame one { parent: a; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
      frame two { parent: b; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
      constraint alignment { type: frame; frames: [one, two]; }
    }'''
    result, = by_kind(evaluate_geometric_constraints(load("frames", source), {}), "frame")
    assert result.status == "indeterminate"


def test_fixed_loop_and_unsupported_constraint_are_reported():
    source = '''rss_version: "2.0"; robot fixed_loop {
      link a {} link b {} link c {}
      joint ab { parent: a; child: b; type: fixed; origin: [1m, 0m, 0m, 0deg, 0deg, 0deg]; }
      joint cb { parent: c; child: b; type: fixed; origin: [-1m, 0m, 0m, 0deg, 0deg, 0deg]; }
      joint ca { parent: c; child: a; type: fixed; origin: [-2m, 0m, 0m, 0deg, 0deg, 0deg]; }
      loop_constraint closure { joints: [ab, ca, cb]; }
      rigid_loop unspecified { links: [a, b]; }
    }'''
    model = load("four_bar", source)
    results = evaluate_geometric_constraints(model, {})
    assert by_kind(results, "loop")[0].status == "satisfied"
    assert by_kind(results, "rigid_loop")[0].status == "indeterminate"
    with pytest.raises(RSSModelError, match="geometric closure"):
        load("four_bar", source.replace("[-2m", "[-3m"))


def test_tolerance_controls_configuration_residual():
    model = load("frames")
    coords = angles(hinge=90 + 1e-5)
    strict = by_kind(evaluate_geometric_constraints(model, coords), "frame")
    loose = by_kind(evaluate_geometric_constraints(model, coords, GeometryTolerance(position=1e-5, angle=1e-5)), "frame")
    assert all(r.status == "violated" for r in strict)
    assert all(r.status == "satisfied" for r in loose)


def test_coordinate_coupling_residual_and_invalid_input():
    model = load("coupling")
    good, = by_kind(evaluate_geometric_constraints(model, angles(input=20, output=-30)), "gear_constraint")
    bad, = by_kind(evaluate_geometric_constraints(model, angles(input=20, output=-20)), "gear_constraint")
    assert good.status == "satisfied"
    assert bad.status == "violated" and bad.angle_error == pytest.approx(math.radians(10))
    missing, = by_kind(evaluate_geometric_constraints(model, angles(input=20)), "gear_constraint")
    assert missing.status == "indeterminate"
    absent, = by_kind(evaluate_geometric_constraints(model, {}), "gear_constraint")
    assert absent.status == "indeterminate"
    with pytest.raises(ValueError, match="dimensions"):
        evaluate_geometric_constraints(model, {"input": (quantity(1, "m"),)})
    with pytest.raises(ValueError, match="unknown"):
        evaluate_geometric_constraints(model, angles(unknown=0))


def test_transform_and_tolerance_contract():
    pose = pose_transform(tuple(quantity(v, u) for v, u in zip(
        (1, 2, 3, 0, 0, 90), ("m", "m", "m", "deg", "deg", "deg"))))
    product = multiply(pose, inverse(pose))
    distance, angle = transform_error(product, ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1)))
    assert distance < 1e-12 and angle < 1e-12
    with pytest.raises(ValueError):
        GeometryTolerance(position=0)
    with pytest.raises(ValueError):
        GeometryTolerance(angle=float("nan"))
