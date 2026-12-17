# RSS backend evidence verification

Backend support is scoped to a named adapter, target, model and check.
The registry describes conditional capabilities. A successful offline
record verifies the named exchange or package contract, including any
diagnostics about projected fields. It does not verify runtime behavior
or hardware.

Adapter 1.1.0 and acceptance record 2.0 separate offline projection from
full-model verification. Inspect the warning list before using
`--allow-lossy` on description acceptance and on replay. Approval applies
only to warnings. An unsupported mapping still blocks conversion. A
permitted projection keeps `full_model_verification` unverified.
The ROS interface package has its own schema-only scope. It never verifies
the physical robot. Native checks for the pinned scene profiles require
MuJoCo 4.1.0 and OpenUSD 0.26.11 respectively. Other versions require
their own evidence.

## Verify a package against the record

From the SDK directory, use the same source path and options throughout.
The model digest includes source provenance. These commands create a new
package directory and a record outside it.

```sh
python -m stacc.backends verify-registry docs/rss-backend-capabilities.json
python -m stacc.backends accept ros2-interfaces-offline tests/fixtures/rss_backend/interfaces.rss > /tmp/rss-record.json
python -m stacc.backends ros2-interfaces tests/fixtures/rss_backend/interfaces.rss /tmp/rss-interfaces \
  --package offline_interfaces --maintainer "Offline acceptance" \
  --email offline@example.com --license Apache-2.0
python -m stacc.backends verify tests/fixtures/rss_backend/interfaces.rss /tmp/rss-record.json /tmp/rss-interfaces
```

The verifier replays the offline target and compares the model digest,
target version, checks and evidence. It then compares the complete set of
actual files and their SHA-256 digests. Missing, extra, changed and symbolic
link files are rejected. A record's hashes establish integrity against the
replayed contract, not publisher identity or a signature.

Python callers can use `verify_acceptance_artifacts(model, record, directory)`
or supply a mapping of relative POSIX paths to bytes or UTF-8 text.
`verify_artifact_digests` checks file integrity alone. Registry and individual
manifest checks are available through `verify_backend_registry` and
`verify_backend_manifest`.

## ROS 2 Humble runtime acceptance

With a sourced Humble environment, `ros2`, `colcon`, `bash` and
`robot_state_publisher` installed, explicitly opt in with
`python -m stacc.backends accept-runtime robot.rss`. The runner builds only
its generated description in a temporary workspace, checks installed files,
launches the generated state publisher inside a unique namespace and compares
its `robot_description` parameter with the generated URDF. It uses a
random local ROS domain, disables CLI daemon use for graph queries, and
stops its launch process on exit. Use an isolated development environment.
No controller, hardware plugin, driver or user-supplied launch is started.
The temporary workspace is removed after the run.

To retain the exact generated package, generate it with `ros2-description`
using package `rss_acceptance_description`, maintainer `Offline acceptance`,
email `offline@example.com` and license `Apache-2.0`. Save the runtime JSON
record separately. `verify-runtime` checks those artifacts and explicitly
repeats the build and launch before trusting the record. Runtime verification
is never performed by the offline `accept` command.

Missing tools or an unsourced or different ROS distribution leave runtime
acceptance unverified. Unsupported model features are reported separately.
The Humble check covers the description and state publisher only. It does
not establish interface message delivery, controller behavior, dynamics,
other ROS distributions or hardware compatibility. The interface package
has separate offline and CMake-stub checks.
