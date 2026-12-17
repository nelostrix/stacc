# RSS 2.0 rolling contact and power scenarios

These contracts are language-level models. They do not simulate terrain,
establish controller stability, or certify hardware. See
`tests/fixtures/rss_physics/powered_drive.rss` for a complete source.

## Rolling contact

A top-level `mobility_physics name` references one detailed wheeled or tracked
drive with `drive`. Its `rolling_contact` children name each wheel or track
exactly once using `element`. Each contact declares the following in the
drive's `base_frame` coordinates.

- `position` is a three-length vector.
- `direction` is a unit vector in the base XY plane along the effective
  rolling constraint.
- `friction` is a nonnegative isotropic Coulomb coefficient.
- `normal_load` is an explicit nonnegative force.
- `slip_fraction` is the fraction of signed surface speed lost, in [0, 1].
- `tangential_force`, when supplied, is a two-force vector along and
  perpendicular to the rolling direction. Its magnitude cannot exceed
  `friction * normal_load`.
- `rolling_gain` scales radius times angular speed. It defaults to one for
  differential, Ackermann and tracked drives. Omni and mecanum drives require
  an explicit gain in (0, 1] to describe the effective rolling projection.

`mobility_physics_views(model)` validates and returns the typed declarations.
`friction_capacity(contact)` returns the force bound. The
`rolling_residuals(physics, vx=..., vy=..., yaw_rate=..., wheel_speeds=...)`
API accepts dimensioned quantities and returns longitudinal residual and
lateral velocity for each named rolling element. The longitudinal equation is
the projected base velocity at the contact minus
`radius * angular_speed * rolling_gain * (1 - slip_fraction)`.
The lateral velocity is reported without imposing a lateral constraint, since
rollers can allow lateral motion. Angular speeds are signed in the declared
rolling direction. Track speed uses sprocket radius and angular speed.

`contact_wrench(physics)` sums declared tangential forces and yaw moments
about the base origin. Every contact must explicitly supply its tangential
force. Missing forces raise an error. Contact normal forces and roll/pitch
moments are outside this planar calculation.

Normal loads and slip are supplied by the author. Suspension, deformable
terrain, anisotropic friction, contact dynamics and load distribution are not
solved by this contract.

## Shared power

A top-level `power_budget name` references one `source` and can declare
nonnegative `reserve` in watts. Each `power_load` names exactly one sensor,
actuator, or propulsor. Sensor and actuator loads use the device's
`required_power` and must reference the same source. Propulsor loads specify
both `drive` and `propulsor` and an explicit electrical input `power`.
That electrical input is separate from a mechanical propulsor rating.
Every load requires `fraction` in [0, 1], the simultaneous fraction of its
full electrical demand. A target may occur once per budget.

The capacity is the lesser of the declared source power rating and nominal
voltage times current limit when both are available. At least one of those
ratings is required. Reserve plus simultaneous load must fit the capacity.
Separate budgets represent independent scenarios and are not added together.
`power_budget_views(model)` exposes capacity, total and headroom as quantities.
Derived friction and electrical limits must remain within finite numeric range.

This is a nominal static budget. Voltage sag, transients, thermal derating,
battery state and conversion losses require separately supplied demands or
additional models.
