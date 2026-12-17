# RSS semantic model and kinematics

`build_model(parse(source))` returns a backend-independent `RobotModel`.
`model.structure` exposes named entities, reference targets and coordinate
values with source spans. `model.kinematics` exposes joint coordinate layouts,
frames, mimic relations, graph roots and constraint declarations. These views
never construct a STACC runtime robot.

## Serialization

`RobotModel.to_dict()` writes `rss-semantic-model/0.5`. The record contains
the RSS version, robot name, properties, element tree, source name, extension
keys, root metadata, structure index, extension manifest and optional
dependency snapshot. The element tree is authoritative. Tagged quantities
retain SI magnitude, dimension powers and source unit. Symbols, expressions,
parameters, selectors, child order and source spans are retained.

The structure index contains entity paths, reference owner/target paths and
coordinate records. Paths are zero-based child indices within a snapshot and
can change after edits. A null reference target represents the built-in world
or an unresolved legacy reference. Only known reference fields are indexed.
Extension payloads remain in the element tree. The loader regenerates and
checks the index against the tree, validates the model and verifies the
extension manifest against the supplied schemas. A manifest fingerprint
identifies rules and declared provenance without authenticating a publisher.

`RobotModel.from_dict` reads schemas 0.1 through 0.5. Schema 0.1 has no
extension list or RSS version. Schema 0.2 adds extension keys. Schemas 0.3
and 0.4 include the RSS version. Older records retain their declared RSS
version, or use RSS 1.0 when it was absent. Migration computes the new index
and manifests from the validated tree and registered schemas. Missing root
source metadata and dependency records remain absent. Earlier formats cannot
prove the historical extension rules or recover metadata they never stored.
`migrate_semantic_record(record, extension_schemas=...)` validates and writes
the current format. Unknown schemas and mismatched indexes or manifests fail.

## Kinematic declarations

Links and joints form a general graph, including disconnected roots and cycles.
A joint names its parent and child links and its type. Fixed joints have no
coordinates. Revolute, continuous, helical and screw joints use an angular
coordinate; prismatic joints use displacement. Universal joints have two
angles, planar joints have two translations and one angle, spherical joints
have a three-component rotation vector, and floating joints have translation
and rotation-vector coordinates. Unknown extension joint kinds retain their
declarations without an inferred coordinate layout.

`origin` is the six-value XYZ/RPY pose in the parent coordinates. Axes are
dimensionless vectors or the symbols x, y and z. Omitted axes and poses remain
unspecified in the typed view. Universal joints may declare a nonparallel
`second_axis`. Helical and screw joints require nonzero pitch in length per
angle. Scalar limits use a lower/upper pair in the joint coordinate dimension.
Mimic joints reference another scalar joint of the same coordinate dimension.
Their optional multiplier and offset are retained; mimic cycles are rejected.

A `frame` names a parent link, frame, joint or world. A `moving_frame` also
names a joint through `joint` and requires an explicit `origin`. Its origin
is the parent-relative zero-motion pose and the named joint supplies the
motion coordinates and axes. The joint's own origin is not applied again.
Frame-parent cycles and unknown motion joints are rejected.

`loop_constraint` lists joints forming one connected cycle. `gear_constraint`
names two rotary joints and a nonzero ratio. `coupling_constraint` names
scalar joints of compatible dimensions and one dimensionless coefficient per
joint. `tendon_constraint` names anchors and declares linear stiffness.
`contact_constraint`, `rigid_loop` and `parallel_constraint` retain their
validated references. Detailed tendon routes can use segment, frame and
deformable-node anchors through `tendon_route_views`.

These declarations do not solve closure, evaluate transforms, enforce
constraint rank, simulate contact or establish dynamic feasibility. General
constraint equations, mixed-dimension coupling coefficients, frictional
contact laws and runtime execution remain outside this contract.
