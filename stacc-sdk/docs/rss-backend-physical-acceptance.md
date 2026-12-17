# Physical field acceptance

RSS validity and backend compatibility remain separate. An accepted offline
record covers its model digest, adapter, named target and recorded artifacts.
It does not certify a simulator controller or physical hardware.

## Native checks

The MuJoCo 4.1.0 load target compares the compiled body transforms, mass,
center of mass, inertia tensor, primitive geometry, collision masks, scalar
joint axes and limits, damping, friction, and motor bindings and limits with
the projected model. Mesh identity is checked in the compiled model; source
bytes are checked during export. Compiled mesh vertex ordering and contact
behavior are not certified.

The OpenUSD 26.11 Python target checks stage units, body world transforms,
mass and reconstructed inertia, primitive dimensions and transforms, mesh
vertices and topology, collision roles, and joint frames, axes and bounds.
It checks material bindings, frame transforms, and motor metadata as well as
loading physics descriptors. Simulator-specific drive enforcement,
collision behavior and rendering remain unverified.

Independent USD imports require authored mass properties and primitive sizes.
Both independent scene importers and the strict exchange profiles reject
inertia tensors whose principal moments cannot describe a positive-definite
rigid body. These checks do not infer missing physical properties.

## Evidence and limitations

Use `python -m stacc.backends verify` with the original model, saved record
and artifact directory. Verification replays the target and compares the
complete artifact inventory and digests. A record made before the additional
native field checks is stale and must be regenerated. Hashes establish
integrity, not publisher identity.

ROS 2 Humble build and launch require a sourced POSIX Humble environment,
`ros2`, `colcon`, and the state publisher. Without them, runtime acceptance
is unverified. CMake stub configuration and offline package validation do
not establish native ROS execution. Unsupported features and combinations
produce diagnostics before generation. No hardware is connected or commanded.

Run the focused tests from the SDK directory with
`python -m pytest -q tests/test_rss_backend_physical_profiles.py
tests/test_rss_backend_evidence.py tests/test_rss_backend_contracts.py
tests/test_rss_mjcf_usd_scene.py tests/test_rss_external_scenes.py
tests/test_rss_urdf_sdf_exchange.py tests/test_rss_ros2_acceptance.py`.
Native tests skip when the required bindings are unavailable.

Reduced-order and reduced-deformable declarations remain outside these
rigid-tree profiles. Export rejects them and unknown physical fields, including
when they coexist with otherwise supported geometry and joints.
