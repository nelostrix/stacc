# RSS 2.0 geometric constraints

The semantic model validates declared geometry without selecting a backend.
These checks establish the stated properties at the declared geometry or at
one supplied configuration. They do not prove general nonlinear feasibility.

## Four-bar geometry

A `loop_constraint` with `mechanism: four_bar` names four ordered rotary
joints and four positive link lengths. Lengths correspond to the shared
links between consecutive joints, including the last and first joints.
The ideal planar circle-intersection solver remains available through
`solve_four_bar`. A declared input angle checks reachability at that angle.

When every joint has an explicit origin and axis, the validator also checks
each link's pivot spacing, parallel hinge axes and displacement perpendicular
to the hinge axis. A contradiction is a source-located `RSS-CLOSURE` error.
If any required geometry is missing, the ideal length check still runs and
the placement agreement remains in `unverified_constraints`. The ideal
input angle is measured from A-to-D to A-to-B about the first joint's
positive axis. The optional [nonlinear feasibility API](rss-nonlinear-feasibility.md)
checks that angle and the branch against the placed mechanism.

A joint origin is the parent-to-child transform at zero coordinate. Its axis
is expressed in the joint frame. XYZ/RPY uses metres and radians internally,
with rotation Rz(yaw) Ry(pitch) Rx(roll).

## Frame coincidence

A frame constraint requires two distinct named frames:

```rss
constraint alignment { type: frame; frames: [target, tool_tip]; }
```

The two frames must coincide in position and orientation. Express an offset
by declaring an additional frame with its own origin. Frame origins are
parent-relative. A moving frame applies the named joint's motion after its
declared origin. The joint's own origin is not applied to that motion.

Fixed contradictions that can be established without selecting coordinates
are rejected during model validation. Dynamic alignments are evaluated at
supplied coordinates. Frames in disconnected reference systems, or frames
with missing poses, remain indeterminate.

## Configuration evaluation

```python
from stacc.rss import build_model, parse, quantity
from stacc.rss.geometric_constraints import evaluate_geometric_constraints

model = build_model(parse(source, source_name="design.rss"))
results = evaluate_geometric_constraints(model, {
    "input": (quantity(20, "deg"),),
    "output": (quantity(-30, "deg"),),
})
for result in results:
    print(result.name, result.status, result.position_error, result.angle_error)
```

The evaluator checks declared joint cycles using composed rigid transforms,
frame coincidence, four-bar input and branch, and scalar mimic, gear and coupling equations. Results
are `satisfied`, `violated` or `indeterminate`. Position errors are in
metres and angular errors in radians. Missing coordinates, axes or origins
are never replaced with guessed values. Fixed joints need no coordinates.
Coordinates must match the joint's declared dimension and limits.

Other constraint types, including contact, rigid-loop and parallel
constraints, are reported as indeterminate. No collision, force, rank or
global nonlinear feasibility solver is implied. A satisfied configuration
does not establish closure over a motion range.

## Numerical tolerances

`GeometryTolerance` defaults to 1e-8 m position, 1e-8 rad angle and
1e-9 relative length. Four-bar pivot spacing uses the absolute position
tolerance plus relative length times the declared length. Axis parallelism
uses the angular tolerance and allows opposite axis directions. Configuration
residuals use the absolute position and angular tolerances. Custom positive,
finite tolerances may be supplied to the evaluator.

The ideal solver uses 1e-12 in normalized length coordinates for its
intersection tests. Scalar elimination uses 1e-12 for normalized pivots and
1e-10 for residual comparisons. Bounded elimination can return an
unverified result when its size budget is exceeded. Near-singular or
poorly scaled systems require independent numerical review.

The canonical model retains declarations and source spans on JSON reload,
which revalidates them. The evaluator does not change the model.

Run `python -m pytest tests/test_rss_geometric_constraints.py
tests/test_rss_kinematic_equations.py tests/test_rss_kinematic_semantics.py`
from the SDK directory. Numerical fixtures are in
`tests/fixtures/rss_geometric_constraints/`.
