# RSS core ontology

RSS 2.0 validation describes a design independently of simulator and hardware
capabilities. A valid model may still require an adapter to reject unsupported
features. The element tree in `RobotModel.to_dict()` remains the serialization
authority. Typed views retain source quantities and optional values without
inferring missing physical properties.

```python
from stacc.rss import validate_source, core_ontology

model = validate_source(source, file="robot.rss")
core = core_ontology(model)  # also model.ontology
for link in core.links:
    print(link.name, link.mass, link.inertia, link.visual, link.collision)
record = model.to_dict()
```

The same view now includes identity, design profiles, declared assets and
texture bindings, mobility and contact models, segmented and spatial
deformables, both reduced models, tendons, mounted parts, hybrid modes and
connectors, controller mappings, budgets, cycles, tasks and environments.
Use `model.ontology.interactions` or `stacc.rss.interaction_views(model)`
for the coupled calculations below. Rebuilding from JSON rechecks inputs
and recomputes the results. No cached response is authoritative.

See the [coordinate lab](../tests/fixtures/rss_phase2_ontology/coordinates.rss),
[tracked assist rig](../tests/fixtures/rss_phase2_ontology/coupled.rss) and
[survey instrument](../tests/fixtures/rss_phase2_ontology/survey.rss).

## Coordinates and geometry

The supported explicit root convention is `coordinate_system: right_handed_z_up`.
An omitted convention or gravity remains unspecified in the view. Gravity is
an XYZ acceleration vector. Poses use parent-relative XYZ translation and
roll, pitch, yaw in that order, with lengths and angles stored as quantities.
`model.kinematics` exposes joints, coordinate dimensions, frames, mimic
relations and constraints. The built-in `world` reference is available.
`analyze_kinematics`, `joint_motion` and `solve_four_bar` provide the
backend-independent analysis APIs.

For multi-coordinate joints, `coordinate_limits` is an ordered array of
strictly increasing [lower, upper] pairs. Bounds are inclusive. Declare
one pair per coordinate or omit the whole field. The order matches
`JointView.coordinates` and the `position` vector of an
`initial_joint_state`. The scalar `limits` and scalar initial position
contracts remain unchanged.

| Joint | Coordinate order |
| --- | --- |
| Planar | Two lengths along the local tangent basis, then an angle around the normal |
| Universal | Angles around the first and second joint axes, in order |
| Spherical | Three components of the rotation vector, in radians after conversion |
| Floating | Local XYZ translation, then three rotation-vector components |

The component intervals form a box in that parameterization. They do
not specify a cone or an Euler-angle range. `JointView.bounds` returns
an empty tuple for unspecified bounds. Motion evaluation, task validation,
geometric residuals and locked solver coordinates reject out-of-range
values. The solver clips free starting guesses and searches inside the
declared box. Local nonconvergence is indeterminate.

## Coupled operating points

These optional named robot-level blocks describe conditions at specified
loads. Their ordered children have local names. The schema command reports
their field lists, coordinate order and interaction rules.

### Track routing

`belt_route` binds `drive` and a local `track` to a closed pitch polygon
in track-local XZ. Each `path` row holds two lengths. Start at (0, 0),
continue to (contact_length, 0) and list the remaining vertices once in
strictly convex counterclockwise order. Closure is implicit. If the track
declares pitch and shoe count, the perimeter must match their product
to relative tolerance 1e-9. This idealized polygon excludes curved pulley
wrap, belt stretch and concave return paths.

The `profile` rows hold station length, normal pressure and signed
longitudinal shear stress. Stations strictly increase from zero to
contact_length. Normal pressure p is nonnegative and the absolute shear
is at most `friction` times p. The view integrates piecewise-linear stresses
over the full constant width. The center of pressure is the first moment
of normal load divided by total normal load, or absent at zero load.
The profile is supplied explicitly. It does not predict soil response.

### Compliant attachment

`compliant_attachment` acts across a named joint's parent and child.
Each `attachment_sample` supplies `coordinate` and `rate` in the joint basis.
Prismatic rows use m, m/s, N/m and Ns/m. Revolute and continuous rows use
rad, rad/s, Nm/rad and Nms/rad. Stiffness k is positive and damping b is
nonnegative. For displacement d from `neutral` and rate v, restoring effort
is −kd − bv, stored energy is kd²/2 and dissipation rate is bv². Angular
deflections are unwrapped. Rotary joints require a perpendicular
`lever_arm` to convert torque magnitude to load. Prismatic loads act
directly. Divide by positive `pad_area` to check mean pressure against the
declared `pressure_limit`. No local tissue distribution, tolerable exposure
or medical safety is inferred.

### Gearing and temperature-dependent drive limits

`gear_train` references one transmission with a matching rotary actuator
and joint. Each ordered `gear_stage` declares integer input and output
tooth counts of at least two, `mesh` and efficiency in (0, 1]. External
meshing reverses rotation. Internal meshing preserves direction and
requires distinct tooth counts. Signed reduction R is the product of
signed output/input tooth ratios. A declared `ratio` is signed and
`gear_ratio` is its magnitude. Stage efficiencies multiply to η.
The output speed is shaft speed divided by R and output torque is shaft
torque times Rη. The checks assume rigid fixed-ratio stages under
forward power flow. They do not model clutching, backlash or tooth stress.

`thermal_drive` references one actuator and power cycle. Supply a `train`
for gearing. Each `drive_point` names the corresponding interval in order
and declares nonnegative `shaft_speed` and `shaft_torque`. Each budget
must name the actuator even for zero draw. The continuous torque-speed
envelope is interpolated without extrapolation. The hotter of the two
interval endpoint supply temperatures limits the allowed torque. Under
constant load and one-pole cooling the temperature is monotone. The
multiplier is one through `derate_start`, decreases linearly to zero at
`cutoff` and stays zero above it. This is a declared supply-temperature
policy, not an estimate of motor winding temperature. Mechanical output
cannot exceed the allocated electrical input times any declared motor
efficiency. Motor input ratings, transmission and joint limits also apply.

When hybrid modes exist, begin in the initial mode. Supply `mode` on each
point and `transition` exactly when the mode changes. The transition must
join the consecutive modes and satisfy minimum dwell across all preceding
intervals in that mode. An inactive drive requires zero draw, torque and
speed. All drives sharing a cycle must use the same mode schedule. This
evaluates a proposed schedule without delivering events, running a
controller, inferring battery chemistry or solving a coupled trajectory.

Visual and collision geometry have separate roles and may reference named
materials and assets. Primitive dimensions use length units. Mesh scale is
dimensionless. Collision group and mask are unsigned 32-bit bit masks.
Appearance color and emission accept RGB(A) values, supported color names or
hex colors. Opacity, transparency, metallic and roughness are dimensionless
values in [0, 1]. Opacity and transparency are mutually exclusive.

## Physical properties

Link mass uses kg, density kg/m³, center of mass length units and inertia
kg·m². The inertial origin specifies the tensor pose relative to the link.
The tensor must be positive semidefinite and satisfy rigid-body moment
inequalities. A massless link cannot have nonzero inertia. Material moduli
and strengths use pressure units, Poisson ratio is dimensionless, and named
material and asset references are checked. Missing fields remain unspecified.

## Equipment and reuse

Sensor, actuator, transmission, power and interface views expose their fields,
references, children and field contracts. The equipment schema defines field
dimensions, bounds and reference kinds. For example, sample rate uses Hz,
latency seconds, torque Nm, voltage V and energy capacity J or Wh. A reference
names a model entity and does not establish runtime connectivity.

Component expansion and parameter binding retain their scoped values in the
semantic record. `parameter_scopes` identifies scopes by element path.
`model.ontology.assemblies` exposes explicit assembly members and mounts.
See [assembly reuse](rss-reuse-assemblies.md) for project placement and
[semantic serialization](rss-semantic-model.md) for schema migration.

RSS 1.0 views are best effort. Consult the original element properties for
legacy values. Adapter support and execution acceptance are separate from
ontology validation.

## Material texture bindings

`stacc.rss.material_textures.material_texture_bindings(model)` returns
ordered, source-located bindings for material texture slots. `texture` and
`albedo_map` name the same albedo slot and cannot both be declared.
Albedo and emission use sRGB interpretation. Normal, roughness, metallic,
displacement and height maps use linear interpretation. References may name
a generic asset or texture, while explicit mesh and collision assets are
rejected. This check does not decode image files or establish renderer support.
