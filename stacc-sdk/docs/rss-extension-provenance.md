# RSS extension provenance

Register data-only `ExtensionSchema` objects with `validate_source` and
`RobotModel.from_dict`, or load them with `load_extension_schemas`.
Each schema declares its ID, version, qualified block kind, field rules,
optional child kinds and supported RSS versions. The optional `provenance`
is non-empty text when supplied. An absent origin is recorded as null.

The 0.5 semantic record includes a sorted manifest for the schemas actually
used. Each entry records the schema identity, origin and a SHA-256 fingerprint
of the canonical schema declaration. The fingerprint includes field rules
and compatibility restrictions. Reloading requires the matching registered
schemas and rejects changed, missing, duplicated or reordered manifest entries.
An empty manifest is expected when no extensions are used.

The fingerprint detects changes relative to the supplied registry. It does
not authenticate publishers, verify signatures or establish backend support.
It also does not authenticate the model payload. Keep trusted schema files
separately when provenance matters.

Older records do not contain schema fingerprints. Loading them validates
against the supplied registry and creates a new manifest from that registry.
The original schema origin cannot be recovered or verified from those records.
Retain the original schema files when migrating older records.

Schema declaration checks reject invalid field identifiers, duplicate choices,
numeric fields with textual choices, and unitless allowances without a
dimension. Reference-kind names must be syntactically valid block kinds.
Payload validation still checks the actual references and units.
