# RSS 2.0 validation contracts

The canonical entry points are `validate_source`, `check_source` and
`RobotModel.from_dict`. The latter revalidates the semantic tree and checks
its structure and extension manifests. The CLI and service use the same
backend-independent model checks. Runtime compatibility is evaluated separately.

## Core declarations

RSS 2.0 rejects unknown structural fields and blocks. See
`stacc/rss/core_schema.py` for the structural field registry. Equipment,
kinematics, mobility, deformable bodies and assemblies have additional domain
contracts. Use a registered namespaced block for vendor data. Presentation
selectors retain their separate style semantics.

The canonical coordinate convention is right-handed, Z-up. An explicit
`coordinate_system: right_handed_z_up;` records it. Convert other conventions
before importing. Origins contain three lengths followed by three angles.
Visual and collision roles are distinct. Geometry accepts the parameters
appropriate to its shape. RGB/RGBA arrays contain dimensionless values in
[0, 1], as do opacity, metallic and roughness. Collision group and mask are
unsigned 32-bit integers.

## Assets

`resolve_model_assets(model, workspace, package_roots=...)` resolves local
files beside the declaring source, following symlinks before checking workspace
containment. Package paths are resolved within their declared package roots.
Network URLs are never fetched. Optional SHA-256 and byte-size declarations
are verified against file contents. `asset_dependency_record` produces a
portable inventory and `verify_asset_dependency_record` checks it against
current files. Model validation alone does not read asset files.

## Extensions

`parse_extension_schemas` and `load_extension_schemas` in
`stacc.rss.extension_schema_io` load explicit JSON data. For example

```json
{
  "schema_id": "example.range",
  "version": "1.2",
  "block_kind": "example::range",
  "rss_versions": ["2.0"],
  "provenance": "urn:example:range",
  "fields": {
    "distance": {
      "kind": "number",
      "dimension": [1, 0, 0, 0, 0, 0],
      "required": true,
      "minimum": 0
    }
  }
}
```

Dimension powers are ordered length, mass, time, current, temperature and
angle. Fields can also describe strings, symbols, booleans, arrays, choices and
named references. Each nested extension requires a registered namespaced
schema and must appear in its parent's `child_kinds`. Unknown fields are
rejected unless explicitly allowed. Schema versions and supported RSS
versions are checked. The serialized manifest fingerprints schema rules,
version and provenance. A fingerprint detects changes; it does not
authenticate a publisher.

For CLI validation, pass `--schema path/to/schema.json` for each schema file.
The daemon operator configures the same local files using
`STACC_RSS_SCHEMAS`, separated by the platform path separator. Studio uses
the daemon's configured registry. HTTP clients cannot supply filesystem
schema paths. Use matching registry files for reproducible validation.

## Diagnostics

`validation_diagnostic` returns a stable top-level code, optional rule code,
severity, category, source file, line and column when available. Errors in
imported files retain their source locations. Unsupported backend mappings
have their own category. Missing schemas and invalid input never imply
hardware support.
