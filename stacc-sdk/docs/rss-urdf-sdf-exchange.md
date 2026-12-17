# Strict RSS exchange with URDF and SDF

The portable profile exchanges validated RSS 2.0 models with classic URDF XML
and SDFormat 1.8 XML. It does not run a simulator or configure hardware.

```python
from stacc.converters.rss_compat import (
    assess_exchange, exchange_field_capabilities, export_exchange, import_exchange,
)

model = import_exchange(xml_text, "sdf", source_name="robot.sdf")
fields = exchange_field_capabilities("sdf")
report = assess_exchange(model, "urdf")
if report.allowed():
    urdf, report = export_exchange(model, "urdf")
else:
    for diagnostic in report.diagnostics:
        print(diagnostic.code, diagnostic.path, diagnostic.message)
```

Import consumes every XML element and attribute in the supported profile.
Unknown fields, unsupported values, DTDs and entity declarations are rejected.
The importer builds and validates an RSS model, then checks that it can be
exported through the same profile. Errors raise `ConversionError` with a
`ConversionReport`. Export never opts into loss. XML parsing does not supply
source line numbers. When provided, `source_name` labels the generated RSS
as `<source_name>.generated.rss` so generated line numbers cannot be mistaken
for XML positions.

| Field | URDF | SDF 1.8 |
| --- | --- | --- |
| Links and inertia | Explicit mass, full symmetric tensor and inertial pose | Same |
| Visual and collision | One of each per link, independent poses, box, sphere, cylinder or inline mesh URI and XYZ scale | Same |
| Color | Inline RGBA with the adapter's material name | Inline diffuse RGBA |
| Joints | Fixed, revolute, continuous and prismatic | Fixed, revolute and prismatic |
| Limits and dynamics | Explicit effort, velocity, position bounds for bounded joints, damping and friction | Same |
| Fixed frames | Empty links and reserved fixed-joint markers | Native attached frames |
| Sensors | Rejected | Camera and IMU, local pose and optional update rate |
| Camera | Rejected | Horizontal FOV in (0, π), integer RGB resolution and explicit 0 < near < far clipping |
| Actuation | Unit-reduction effort SimpleTransmission | Rejected |
| Mobile base | Unanchored root and mechanical wheel joints | Same |
| Drive controllers | Rejected | Rejected |

A fixed root uses the reserved `__rss_root` world anchor. An unanchored root
maps to `base: free`. URDF has no native free-base joint or controller
contract in this profile. Empty URDF links are accepted as frames only with
the reserved `__rss_frame__<name>` fixed-joint marker. Names must be RSS
identifiers. The profile rejects nonidentity SDF root poses, joint poses
offset from the child frame, unsupported pose reference frames, named/shared
URDF materials, mesh asset manifests, multiple geometries of one role,
moving frames, general constraints, explicit drive systems, extensions,
and unrepresented actuator or sensor fields. SDF sensor poses may refer to
their enclosing link or a fixed frame attached to it. Mesh URIs are preserved
as strings and are never fetched or verified.

The supported mobile representation describes mechanical topology only.
Differential-drive, steering, contact and controller semantics require a
separate mapping and are rejected. Transmission metadata does not establish
controller or hardware support. SDF velocity fields are descriptive and do
not establish enforcement by a simulator.

The older `export_model` and `read_exported` APIs retain their own profiles.
Use `import_exchange` and `export_exchange` for the portable URDF/SDF profile.
The field report describes this adapter's scope, with model-specific reasons
in `assess_exchange`.

Run `python -m pytest -q tests/test_rss_urdf_sdf_exchange.py` from the SDK
directory. The independent fixtures exercise XML import, RSS validation,
export, cross-format round trips and rejection. Native Gazebo and ROS 2
execution are outside these tests.
