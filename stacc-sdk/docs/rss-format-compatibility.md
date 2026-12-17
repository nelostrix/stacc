# RSS 2.0 format exchange

The strict exchange API starts with a validated `RobotModel` from
`stacc.rss.build_model`. RSS validity remains independent of backend support.

## MJCF and OpenUSD

```python
from stacc.converters.rss_compat import (
    assess_features, assess_model, capability_map, export_model, import_exchange, read_exported,
)

features, report = assess_features(model, "mjcf", workspace=workspace)
for feature in features:
    print(feature.feature, feature.capability, feature.status, feature.diagnostics)
for diagnostic in report.diagnostics:
    print(diagnostic.code, diagnostic.path, diagnostic.message)

# Review every warning before explicitly opting in.
if report.allowed():
    output, report = export_model(model, "mjcf", workspace=workspace)
    exchange = read_exported(output, "mjcf", workspace=workspace)
    restored = import_exchange(output, "mjcf", workspace=workspace)
```

`assess_model` returns the complete diagnostic report. Errors always block
export. Warnings require `allow_lossy=True` and remain in the report.
`capability_map` describes the adapter profile. `assess_features` adds
model-specific diagnostics grouped by feature. `project_model` returns the
immutable exchange representation and report. Advanced MJCF and all USD
projections use `SceneModel`, whose robot, frames, materials, mesh bindings
and material bindings are available separately.

Install the optional USD bindings with `pip install '.[usd]'` from the SDK
directory. MJCF authoring does not require MuJoCo. Native acceptance tests
require the `mujoco` package. The USD tests require `pxr` and run
`usdchecker` when it is available.

| Feature | MJCF | OpenUSD |
| --- | --- | --- |
| Fixed rooted tree | Supported | Supported |
| Fixed, revolute, continuous, prismatic | Supported | Supported |
| Joint position limits | Native | Native, angular values converted to degrees |
| Velocity limits | Custom metadata, warning | Custom metadata, warning |
| Effort limits and motors | Native force limits and unit-ratio effort motors | Metadata only, warning |
| Damping and friction | Native damping and friction loss | Drive damping, friction metadata with warning |
| Mass, center of mass, full rotated inertia | Native tensor in body coordinates | Mass API with principal axes |
| Box, sphere, cylinder | Native visual and collision geometry | Native geometry and collision APIs |
| Named OBJ meshes | Native asset references, positive scale | Mesh points and faces, source and digest metadata |
| Mesh collision | MuJoCo convex hull; general mesh requests warn | Collision API, convex hull or no approximation |
| RGBA, named metallic/roughness materials | Native materials | UsdPreviewSurface |
| Fixed and nested frames | Named sites | Transformed Xforms |
| Sensors, constraints, soft bodies, assemblies, extensions | Rejected when unmapped | Rejected when unmapped |

The profile requires explicit positive mass and positive-definite physical
inertia, a single fixed-base tree, explicit unit joint axes and positive
velocity and effort limits for moving joints. It accepts at most one visual
and one collision per link. Named materials require RGBA and support optional
metallic and roughness values. Unsupported fields are errors. Frames may
reference world, links, joints or other fixed frames.

Mesh assets must resolve inside the supplied workspace, including after
symlink resolution. The local asset resolver verifies declared SHA-256 and
size when present. The scene records the verified digest and absolute local
path. Only UTF-8 polygonal OBJ files with plain vertices and positive face
indices are supported. Textures, normals, texture coordinates, material
libraries and other OBJ statements are rejected. Mesh readback requires
the workspace again and verifies the file digest. Moving assets requires
re-exporting from the source model.

`read_exported` accepts the emitted MJCF or USDA dialect and checks the
entire document against re-emission. It rejects added or changed native
fields. `import_exchange` also accepts the bounded independent scene profiles
described below. USD stages use SI units and Z up. A core USD physics schema
cannot guarantee a particular simulator's motor, friction or mesh collision
implementation. No hardware execution is certified.

## Independent scene import

`import_exchange(text, "mjcf" | "usd", source_name=...)` builds and validates
an RSS model. It does not run a simulator or infer missing physical limits.
Generated RSS locations are labeled `<source_name>.generated.rss`.
Unsupported input raises `ConversionError` with a format, property path,
reason and source name where available. Canonical RSS scene records still
require exact checked readback.

| Input | Accepted independent subset |
| --- | --- |
| MJCF | One explicit fixed-root body tree, explicit mass and diagonal or full inertia, quaternion poses, box/sphere/cylinder geoms, hinge/slide joints at the child origin, symmetric joint force limits, damping, friction loss and unit-gear effort motors. Degree and radian compiler angles are supported. |
| USDA | One SI, Z-up Xform root with flat rigid bodies, explicit mass/center of mass/principal inertia, translate/orient poses, box/sphere/Z-cylinder geometry, fixed/revolute/prismatic joints with matching zero-coordinate body poses, and an optional fixed world anchor named `__rss_root`. Constant display colors and collision roles are retained. |

Names of authored geometry are retained in RSS. The export profiles can still
reject a valid imported model, including named geometry in MJCF/USD or missing
explicit velocity/effort limits. Add engineering values only when known.
Independent MJCF input requires an explicit `model` identifier. The native
default model name cannot serve as an RSS identifier.
Independent MJCF defaults, includes, assets, non-unit gears, other actuators,
constraints and unsupported joint offsets are rejected. Independent USD
composition arcs, animation, meshes, materials, drives, non-SI stages and
other schemas are rejected. These inputs are never silently flattened or
resolved. The independent profiles do not offer a lossy-import mode.

URDF/SDF mesh URIs remain strings without fetching. MJCF/USD export requires
workspace-verified OBJ assets. Native simulator support for imported
constraints, controller behavior and hardware is unverified.

## Acceptance evidence

Run `python -m pytest -q tests/test_rss_format_compat.py
tests/test_rss_mjcf_usd_scene.py tests/test_rss_urdf_sdf_exchange.py
tests/test_rss_external_scenes.py` from the SDK directory.

The native tests were run with MuJoCo **4.1.0** and OpenUSD Python
`usd-core` **26.11**. MuJoCo compiles the models and checks forward
kinematics, sites, mass, inertia, joint ranges and motors. OpenUSD opens the
stage, checks schemas and materials, and parses physics descriptors with
`UsdPhysicsLoadStageFromPrimRange`. The available Apple `usdchecker`
**0.25.11** also passed the scene. Optional native tests skip when their
bindings are unavailable. Simulator-specific USD execution and physical
hardware remain unverified.

The independent fixtures in `tests/fixtures/rss_external_scenes` were
authored separately from the exporter. Their import tests compare mass,
inertia, joint limits and geometry roles with MuJoCo 4.1.0 and OpenUSD
26.11. MuJoCo checks also cover axes and primitive dimensions. The suite
checks RSS serialization and rejection of unsupported
fields, invalid references and non-SI stages. Native bindings are optional
for MJCF import and required for USDA import.

## Other formats

The fixed-arm `urdf`, `sdf` and `ros2` paths remain available through
`assess_model`, `export_model` and `read_exported`. Portable URDF/SDF
exchange also has `assess_exchange`, `export_exchange` and
`import_exchange`. ROS 2 description generation does not configure
hardware or controllers. Gazebo, ROS 2 and hardware acceptance remain
unverified. Legacy Robot-based converters remain available and have separate
limitations.

See NELO Studio's `docs/RSS_FORMAT_COMPATIBILITY.md` for integration guidance.
