# RSS 2.0 kinematic analysis

RSS retains the declared link and joint graph, including disconnected roots,
branches, parallel edges and cycles. A valid graph does not imply that a
simulator can execute it. Runtime conversion has its own capability checks.

## Public API

```python
from stacc.rss import build_model, parse, quantity
from stacc.rss.kinematic_equations import (
    analyze_kinematics, coordinate_dependencies, joint_motion, solve_four_bar,
)

model = build_model(parse(source, source_name="design.rss"))
analysis = analyze_kinematics(model)
for component in analysis.components:
    print(component.links, component.cycle_rank, component.directed_roots)
for bar in analysis.four_bars:
    pose = solve_four_bar(bar, input_angle=1.0)  # radians
    print(pose.pivots, pose.residual, pose.singular)
print(analysis.unverified_constraints)
print(coordinate_dependencies(model))

joint = model.kinematics.joints[0]
# For a revolute joint with an explicit axis
motion = joint_motion(joint, [quantity(30, "deg")])
```

`joint_motion` returns the right-handed local 4×4 motion transform, excluding
the joint origin. Coordinates have the dimensions and order given by
`JointView.coordinates`. Fixed joints take no coordinates, revolute and
continuous joints take an angle, and prismatic joints take a displacement.
Spherical rotations use a rotation vector. Planar motion uses two tangent
translations and a rotation about the normal. Its default normal is local z,
with a deterministic tangent basis. Rotary and prismatic motion requires an
explicit axis. Universal, helical and floating motion are also supported when
their required parameters are declared. Scalar joint limits are checked.

## Coordinate equations

A mimic declaration gives `q_slave = multiplier * q_master + mimic_offset`.
The multiplier defaults to one and the offset to zero. Coordinates must
have compatible dimensions. A gear declaration with `joints: [a, b]`,
`ratio: r` and optional `offset` gives `q_b = r * q_a + offset`.
A coupling declaration gives `sum(coefficients[i] * q_joints[i]) = offset`.
Offsets use the coordinate dimension and default to zero. Coefficients and
ratios are dimensionless. Scalar angular and linear coordinates cannot be
mixed in these equations.

Validation checks references, dimensional compatibility, mimic cycles,
affine consistency and joint-limit contradictions. Bounded feasibility uses
numerical Fourier–Motzkin elimination for up to 32 variables with a 2048-row
budget. Larger intermediate systems are reported in
`unverified_constraints`. The checks use normalized coefficients and numerical
tolerances, so near-degenerate systems require independent verification.

`coordinate_dependencies` returns a deterministic free basis and affine
expressions for dependent scalar joints. A dependency represents its joint
coordinate as an SI offset plus the weighted free coordinates. Bounds still
apply to all coordinates and may restrict the free basis. Multi-coordinate
joints are not included in this scalar basis.

## Four-bar closure

The numerical fixture in
`tests/fixtures/kinematics_semantic/four_bar_numeric.rss` declares an ideal
planar mechanism using a `loop_constraint` with `mechanism: four_bar`.
The four distinct rotary joints must follow the cycle in order. The lengths
are the distances AB, BC, CD and DA in that order. The first joint is A,
the second B, the third C and the fourth D. `input_angle` is the geometric
angle of AB from the positive ground direction. `branch` selects the signed
side of the directed line from B to D and defaults to `positive`.

The validator checks positive length units and the quadrilateral inequality.
When an input angle is supplied it also checks circle intersection at that
angle. The solver places A at the origin and D on the positive x axis,
returns both pivot positions and link angles, and reports a closure residual
and tangency flag. Coincident circle centers have no unique solution and are
rejected. A different angle may be passed to `solve_four_bar`.

When all joint origins and axes are explicit, the checker verifies pivot
spacing and planarity against the declared lengths. Missing geometry remains
unverified in the analysis. The configuration evaluator checks composed loop
transforms, frame coincidence and scalar coupling residuals. See
[geometric constraints](rss-geometric-constraints.md) for the API and tolerances.
General contact, parallel and tendon feasibility, collision, dynamics and
hardware execution remain unverified. Validation does not establish a full
configuration space or prove closure at every angle.

## Persistence and diagnostics

The canonical semantic record retains the original graph, fields, quantities
and source spans. Loading a record revalidates the declarations. No runtime
tree is required. Failures expose source spans through `validation_diagnostic`
with specific rules such as `RSS-CLOSURE`, `RSS-CONSTRAINT` and `RSS-UNIT`
when applicable. Legacy RSS 1.0 retains its existing validation behavior.

Run the numerical tests from the SDK directory with
`python -m pytest tests/test_rss_kinematic_equations.py tests/test_rss_kinematic_semantics.py`.
