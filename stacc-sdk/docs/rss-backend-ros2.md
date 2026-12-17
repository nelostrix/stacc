# RSS backend acceptance and ROS 2

RSS validation remains backend independent. The backend API assesses a
validated model against a named adapter. A compatible description is not
evidence of simulator, ROS runtime or hardware execution.

## Reports and targets

[The registry](rss-backend-capabilities.json) uses
`rss-backend-registry/2.0`. It contains versioned
`rss-backend-capabilities/2.0` manifests, field contracts, offline targets and
the target catalog. `assess_backend` returns
`rss-adapter-compatibility/2.0` with the model digest, observed features,
diagnostics and unverified execution status.

`run_offline_acceptance` returns `rss-target-acceptance/2.0`. Its checks,
artifact hashes, model digest, target and adapter versions identify the
specific evidence. A passed record is verified only within its named scope.
Failed checks remain unverified. Unsupported models or targets are reported
as unsupported. Missing tools or pinned versions leave acceptance unverified.
`verify_acceptance_record` replays verified offline records and rejects
changed artifacts, models, versions or evidence. Hardware acceptance always
remains unverified.

```sh
python -m stacc.backends manifest ros2-interfaces
python -m stacc.backends targets
python -m stacc.backends assess ros2-interfaces robot.rss
python -m stacc.backends accept ros2-interfaces-offline robot.rss
python -m stacc.backends accept ros2-interfaces-cmake-offline robot.rss
python -m stacc.backends ros2-interfaces robot.rss ./robot_interfaces \
  --package robot_interfaces --maintainer "Robot Team" \
  --email team@example.com --license Apache-2.0
```

The CLI accepts `--workspace` for asset-backed assessments and acceptance.
Generation requires a new output directory. A failed, unsupported or
unverified acceptance exits nonzero. The catalog includes
`ros2-humble-runtime` as unverified and `ros2-control-hardware` as
unsupported. Neither target launches a process or opens a device.

## ROS packages

`generate_ros2_interfaces` creates an ament message package and
`rss_mappings.json`. Explicit joint command/state channels map scalar
position, velocity and effort to SI values. Bounds are metadata. Known
sensors map to native message fields, including Image, Imu, PointCloud2,
NavSatFix, WrenchStamped and Range. The mapping records logical topics and
frames. Sensor calibration, timing, encoding and publication remain external.
Unsupported coordinates and sensor types produce errors. Partial generation
requires an explicit opt-in and retains diagnostics.

`ros2_description` creates a separate description package with URDF and a
launch file for `robot_state_publisher`. It does not create joint-state
publishers, sensor drivers, controllers or hardware plugins. Supply those
externally when appropriate. Device addresses, credentials, bus settings and
firmware configuration belong in a separate `ExternalTargetConfig` record.
The generator never resolves its configuration references.

`validate_ros2_package(files, model, kind="interfaces" | "description")`
returns a versioned offline validation report. It checks package XML, CMake
dependencies and installed files, joint channel and sensor mappings, message
fields, URDF joints and the launch AST. Launch code is parsed and compiled
without execution. The optional CMake targets configure generated projects
against local ament and rosidl stubs. This checks CMake structure and message
paths, not a real ROS build.

## Evidence

[Recorded acceptance](../tests/fixtures/rss_backend/acceptance_records.json)
uses reproducible fixture models. The offline checks were run with Python
3.12.16, CMake 4.5.1, MuJoCo 4.1.0 and OpenUSD 26.11. CMake stub configuration
requires a local CMake and C/C++ toolchain. Native MuJoCo acceptance loads
the model without stepping it. OpenUSD acceptance opens the stage and
checks physics descriptors. No ROS distribution build, live message
delivery, controller execution or hardware acceptance was performed.
The `ros2` and `colcon` executables were unavailable in this environment.

Run `python -m pytest -q tests/test_rss_backend_contracts.py
tests/test_rss_ros2_acceptance.py` from the SDK directory. Replay tests skip
pinned evidence when the recorded tool version is unavailable. Regenerate
records by calling `run_offline_acceptance` with the fixture parsed without
a source name and the exact recorded target. The model digest includes source
provenance. CMake records also depend on the recorded CMake version.
