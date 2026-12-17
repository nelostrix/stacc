# RSS tooling

The `stacc rss` commands share `stacc.rss.validation.validate_source`
and `stacc.rss.model_check.check_source` with the daemon.

```sh
stacc rss validate design.rss --json
stacc rss format design.rss --check
stacc rss format design.rss --write
stacc rss migrate design.rss --unit mass=kg --json
stacc rss migrate design.rss --unit mass=kg --apply
stacc rss compatibility design.rss --json
```

## Validation and compatibility

```sh
stacc rss validate design.rss --robot arm --rss-path ./components --json
stacc rss model-check design.rss --verify-assets --package-root parts=./parts
stacc rss compatibility design.rss --robot arm --rss-path ./components --json
```

`validate` checks language semantics and returns exit status 1 on invalid
input. Select a robot when the file contains several. `model-check` can also
verify local assets using `--verify-assets`; package roots are explicit.
`compatibility` reports adapter profile restrictions after validation.
`profile_compatible` describes the assessed profile only. Simulation and
hardware acceptance remain separate, and hardware is reported as unverified.
An invalid model produces diagnostics without a compatibility claim.

## Formatting

```sh
stacc rss format design.rss
stacc rss format design.rss --check
stacc rss format design.rss --write
```

The default prints formatted source. `--check` exits 1 when formatting would
change the file. Formatting preserves token spelling and comments, expands
inline blocks and adjusts indentation. It checks syntax and token equivalence.
Use `validate` for semantic checks. Embedded host files require extraction
before formatting or migration.

## Migration

```sh
stacc rss migrate legacy.rss --json
stacc rss migrate legacy.rss --unit mass=kg --unit radius=mm
stacc rss migrate legacy.rss --unit origin.translation=mm --unit origin.rotation=deg
stacc rss migrate legacy.rss --rss-path ./components --unit mass=kg --json
stacc rss migrate legacy.rss --unit mass=kg --apply
```

The default is a read-only preview with a diff and diagnostics. Each
`--unit FIELD=UNIT` applies to bare numeric literals for that field throughout
the standalone source. Choose units from the original design knowledge.
Core unit mappings leave namespaced extension blocks unchanged, even when
their fields share names with core fields. Convert extension values according
to their registered schema in a separately reviewed edit.
Pose translation and rotation can be mapped separately. Review the diff before
applying. Exit status 1 means the preview is blocked or the operation failed.

The migration validates the legacy source and the RSS 2.0 candidate. It expands
simple dimensioned box, sphere and cylinder link shorthand into visual,
collision and inertia declarations. It also handles a standalone stationary
primitive body or chassis. Other legacy body/limb shorthand and style rules
require manual conversion. Expressions, parameter declarations and ambiguous
physical values may require manual edits. A successful preview establishes
model validity for the candidate, with the supplied unit choices. It does not
prove equivalence to every legacy runtime default or certify execution.

Imports are resolved relative to the source and optional repeated
`--rss-path` directories. Imported files are never rewritten. A library
version mismatch blocks application. Migrate the library separately and update
the import in a reviewed copy, then validate the resulting RSS 2.0 project.
There is currently no multi-file atomic migration.

`--apply` writes only a ready preview. Both it and `format --write` create
an exclusive `FILE.bak` with the original bytes and owner-only permissions,
then replace the source using a temporary file in the same directory. Existing
backups and symlink inputs are rejected. A source change detected during the
write aborts the replacement and retains any backup already created. Keep
independent version control or backups for concurrent editing.

The CLI accepts repeated `--schema FILE` for validation, migration and
compatibility. The daemon reads the operator-controlled `STACC_RSS_SCHEMAS`
environment variable as a platform-separated list of local schema paths.
The CLI reads the same variable and adds any explicit `--schema` files.
HTTP requests cannot select schemas. Use identical schema files and import
paths when comparing results.

`stacc.rss.compatibility.compatibility_source` reports profile restrictions
without loading a runtime. Hardware remains unverified. Asset verification
is confined to the supplied workspace or the source directory.
