"""Numerical acceptance for the supported backend-independent kinematics."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse, quantity
from stacc.rss.kinematic_equations import (
    analyze_kinematics, coordinate_dependencies, joint_motion, solve_four_bar,
)
from stacc.rss.validation import validation_diagnostic

FIXTURE = Path(__file__).parent / "fixtures" / "kinematics_semantic" / "four_bar_numeric.rss"


def model(source=None):
    return build_model(parse(source or FIXTURE.read_text(), source_name=str(FIXTURE)))


def test_four_bar_numerical_closure_and_round_trip():
    original = model()
    analysis = analyze_kinematics(original)
    assert analysis.components[0].cycle_rank == 1
    bar, = analysis.four_bars
    positive = solve_four_bar(bar)
    assert positive.pivots[1] == pytest.approx((0.5, math.sqrt(3)/2))
    assert positive.pivots[2] == pytest.approx((3.5, math.sqrt(3)/2))
    assert positive.coupler_angle == pytest.approx(0)
    assert positive.output_angle == pytest.approx(math.pi/3)
    assert positive.residual < 1e-12
    negative = solve_four_bar(analyze_kinematics(model(
        FIXTURE.read_text().replace("branch: positive", "branch: negative")
    )).four_bars[0])
    assert negative.pivots[2] != pytest.approx(positive.pivots[2])
    assert negative.residual < 1e-12
    assert solve_four_bar(bar, 0).singular
    restored = RobotModel.from_dict(json.loads(json.dumps(original.to_dict())))
    assert analyze_kinematics(restored) == analysis
    assert any("world-pose" in item for item in analysis.unverified_constraints)


@pytest.mark.parametrize("before,after,rule", [
    ("[1m, 3m, 1m, 3m]", "[1m, 1m, 1m, 5m]", "RSS-CLOSURE"),
    ("[1m, 3m, 1m, 3m]", "[2m, 1m, 2m, 2m]", "RSS-CLOSURE"),
    ("[1m, 3m, 1m, 3m]", "[1m, 3kg, 1m, 3m]", "RSS-UNIT"),
    ("[1m, 3m, 1m, 3m]", "[0m, 3m, 1m, 3m]", "RSS-CLOSURE"),
    ("[a, b, c, d]", "[a, c, b, d]", "RSS-CLOSURE"),
    ("input_angle: 60deg", "input_angle: 2m", "RSS-UNIT"),
    ("branch: positive", "branch: 42", "RSS-CLOSURE"),
    ("mechanism: four_bar;", "", "RSS-CLOSURE"),
])
def test_four_bar_invalid_geometry_has_source_diagnostics(before, after, rule):
    source = FIXTURE.read_text().replace(before, after)
    if after == "[2m, 1m, 2m, 2m]":
        source = source.replace("60deg", "180deg")
    with pytest.raises(RSSModelError) as error:
        model(source)
    diagnostic = validation_diagnostic(error.value)
    assert diagnostic["rule"] == rule
    assert diagnostic["file"] == str(FIXTURE)
    assert diagnostic["line"] > 0 and diagnostic["col"] > 0


def test_linear_equations_detect_conflicting_mimic_and_limits():
    source = '''rss_version: "2.0";
robot gears {
  link base {} link one {} link two {}
  joint a { parent: base; child: one; type: revolute; limits: [1rad, 2rad]; }
  joint b { parent: base; child: two; type: revolute;
    mimic: a; mimic_multiplier: 2; mimic_offset: 1rad; limits: [0rad, 1rad]; }
}'''
    with pytest.raises(RSSModelError) as error:
        model(source)
    assert validation_diagnostic(error.value)["rule"] == "RSS-CONSTRAINT"
    valid = model(source.replace("[0rad, 1rad]", "[2rad, 5rad]"))
    equation, = analyze_kinematics(valid).equations
    assert equation.offset == pytest.approx(1)
    assert [(t.joint, t.coefficient) for t in equation.terms] == [("b", 1), ("a", -2)]


def test_affine_conflict_across_equations():
    source = '''rss_version: "2.0";
robot relation {
 link base {} link one {} link two {}
 joint a { parent: base; child: one; type: prismatic; }
 joint b { parent: base; child: two; type: prismatic; }
 coupling_constraint first { joints: [a, b]; coefficients: [1, -1]; offset: 1m; }
 coupling_constraint second { joints: [a, b]; coefficients: [1, -1]; offset: 2m; }
}'''
    with pytest.raises(RSSModelError) as error:
        model(source)
    assert validation_diagnostic(error.value)["rule"] == "RSS-CONSTRAINT"
    with pytest.raises(RSSModelError) as error:
        model(source.replace("offset: 2m", "offset: 2deg"))
    assert validation_diagnostic(error.value)["rule"] == "RSS-UNIT"


def test_joint_limits_can_be_jointly_infeasible():
    # Each equation and each reduced row separately intersects its bounds.
    # The two equations together have no point in the four-dimensional box.
    source = '''rss_version: "2.0";
robot bounded {
 link base {} link l1 {} link l2 {} link l3 {} link l4 {}
 joint a { parent: base; child: l1; type: prismatic; limits: [0m, 1m]; }
 joint b { parent: base; child: l2; type: prismatic; limits: [0m, 1m]; }
 joint c { parent: base; child: l3; type: prismatic; limits: [0m, 1m]; }
 joint d { parent: base; child: l4; type: prismatic; limits: [0m, 1m]; }
 coupling_constraint one { joints: [a, b, c, d]; coefficients: [-1, -1, -2, 1]; offset: 0.5m; }
 coupling_constraint two { joints: [a, b, c, d]; coefficients: [1, 0, -2, 2]; offset: 0.5m; }
}'''
    with pytest.raises(RSSModelError, match="jointly inconsistent") as error:
        model(source)
    assert validation_diagnostic(error.value)["rule"] == "RSS-CONSTRAINT"
    assert validation_diagnostic(error.value)["line"] == 9


def test_mimic_parameters_require_a_mimic_reference():
    source = '''rss_version: "2.0";
robot orphan { link a {} link b {}
 joint j { parent: a; child: b; type: revolute; mimic_multiplier: 2; }
}'''
    with pytest.raises(RSSModelError, match="requires a mimic joint") as error:
        model(source)
    assert validation_diagnostic(error.value)["rule"] == "RSS-CONSTRAINT"


def test_coordinate_dependencies_are_a_deterministic_free_basis():
    path = FIXTURE.with_name("coupled.rss")
    original = build_model(parse(path.read_text(), source_name=str(path)))
    basis = coordinate_dependencies(original)
    assert [q.joint for q in basis.free] == ["output"]
    dependent, = basis.dependent
    assert dependent.joint == "input"
    assert dependent.offset == pytest.approx(0)
    assert [(t.joint, t.coefficient) for t in dependent.terms] == [("output", -0.5)]
    assert coordinate_dependencies(RobotModel.from_dict(original.to_dict())) == basis


@pytest.mark.parametrize("kind,axis,coordinates,expected", [
    ("fixed", "", (), ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0))),
    ("revolute", "axis: z;", ("90deg",), ((0, -1, 0, 0), (1, 0, 0, 0), (0, 0, 1, 0))),
    ("prismatic", "axis: x;", ("20cm",), ((1, 0, 0, .2), (0, 1, 0, 0), (0, 0, 1, 0))),
    ("spherical", "", ("0rad", "90deg", "0rad"), ((0, 0, 1, 0), (0, 1, 0, 0), (-1, 0, 0, 0))),
    ("planar", "axis: z;", ("10cm", "20cm", "90deg"), ((0, -1, 0, .1), (1, 0, 0, .2), (0, 0, 1, 0))),
])
def test_joint_local_motion(kind, axis, coordinates, expected):
    source = f'rss_version: "2.0"; robot r {{ link a {{}} link b {{}} joint j {{ parent: a; child: b; type: {kind}; {axis} }} }}'
    joint, = model(source).kinematics.joints
    def parse_quantity(text):
        import re
        match = re.fullmatch(r"(-?[0-9.]+)(.*)", text)
        return quantity(float(match[1]), match[2])
    matrix = joint_motion(joint, tuple(parse_quantity(v) for v in coordinates))
    for actual, target in zip(matrix[:3], expected):
        assert actual == pytest.approx(target, abs=1e-12)
    assert matrix[3] == (0, 0, 0, 1)


def test_joint_motion_rejects_invalid_coordinates_and_limits():
    joint = model(FIXTURE.read_text()).kinematics.joints[0]
    with pytest.raises(ValueError, match="dimensions"):
        joint_motion(joint, [quantity(1, "m")])
    source = 'rss_version: "2.0"; robot r { link a {} link b {} joint j { parent: a; child: b; type: revolute; axis: z; limits: [0deg, 90deg]; } }'
    with pytest.raises(ValueError, match="limits"):
        joint_motion(model(source).kinematics.joints[0], [quantity(180, "deg")])
