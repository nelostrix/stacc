# RSS 2.0 nonlinear feasibility

The optional feasibility API searches for a configuration of the backend-independent
semantic model. It does not change model validity or establish simulator support.

```python
from stacc.rss import build_model, parse, quantity
from stacc.rss.nonlinear_feasibility import (
    FeasibilityOptions, solve_constraint_feasibility,
)

model = build_model(parse(source, source_name="design.rss"))
result = solve_constraint_feasibility(
    model,
    initial={"hinge": (quantity(20, "deg"),)},
    options=FeasibilityOptions(max_iterations=100),
)
print(result.status, result.reason, result.coordinates, result.residuals)
```

`initial` supplies guesses. Scalar limits project guesses into the allowed
interval. `locked` fixes named joint coordinates throughout the search.
Coordinates carry RSS dimensions. Optional `world_poses` maps link names to
six dimensioned XYZ/RPY values. These poses act as world anchors. Without
anchors, separate connected components have independent coordinate systems
and their relative poses cannot be inferred. Multiple anchors in one connected
component are checked against the composed transforms.

## Supported checks

* Joint cycles use parent-to-child transforms at the supplied coordinates,
  including joint origins and axes. Reverse edges use inverse transforms.
* Frame coincidence compares position and orientation, including moving frames.
* Scalar mimic, gear and coupling equations are checked simultaneously with
  geometric constraints and scalar joint limits.
* An explicitly placed planar four-bar checks pivot spacing and hinge axes
  during model validation. At a candidate configuration it also checks the
  declared input angle and branch. The angle is measured from A-to-D to A-to-B
  about the first joint's positive axis. The branch is the signed side of
  B-to-D containing C, measured about that axis. Tangency permits either branch.

The evaluator in `stacc.rss.geometric_constraints` can check a supplied
configuration without searching. Its signed rotation residual uses the shortest
rotation vector. The solver does not assume missing origins or axes are zero.

## Numerical method and outcomes

The solver uses bounded, damped least squares with finite-difference Jacobians
and deterministic restarts. Defaults are 32 free scalar coordinates, 100
iterations per start, and 4 starts. The finite-difference step is 1e-6 in scaled
coordinates. The step termination threshold is 1e-12 times one plus the scaled
coordinate norm. Relative cost improvement below 1e-14 can terminate a start.
The damping starts at 1e-3 and adapts to accepted or rejected steps.

Length and angle scales default to 1 m and 1 rad. They scale both variables
and residuals. Geometry acceptance uses 1e-8 m and 1e-8 rad by default.
Four-bar spacing checks additionally use 1e-9 relative length tolerance.
The Jacobian rank uses an absolute 1e-10 threshold and is diagnostic only.
Options allow explicit budgets, scales and acceptance tolerances.

* `feasible` supplies a witness whose supported residuals all satisfy the
  tolerances and whose constraints have no indeterminate results.
* `infeasible` is limited to a fully fixed configuration with a known
  violated constraint. It applies to that restricted problem.
* `indeterminate` covers nonconvergence, exhausted budgets, missing geometry,
  disconnected unanchored frames, and unsupported constraint types. A local
  search failure does not prove global infeasibility.

Rigid-loop declarations without a defined target transform, parallel,
contact and tendon constraints remain indeterminate. This is a local search,
not a proof of closure over a motion range, collision freedom, dynamic
feasibility or uniqueness.

## Evidence

`tests/test_rss_nonlinear_feasibility.py` exercises a combined four-bar,
frame and coupling fixture, independent world anchors, locked contradictions,
missing geometry, unsupported constraints, budgets and rotation near pi.
Fixtures live in `tests/fixtures/rss_nonlinear_feasibility/`. Tests compare
known pivot coordinates and verify JSON reload and repeated solving.
