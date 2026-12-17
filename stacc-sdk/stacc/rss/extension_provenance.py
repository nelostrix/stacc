"""Canonical fingerprints for data-only RSS extension schemas."""
from __future__ import annotations

from dataclasses import asdict
import hashlib
import json
import re
from typing import Any, Mapping, Sequence, TYPE_CHECKING

from stacc.rss.errors import RSSModelError

if TYPE_CHECKING:
    from stacc.rss.model import ExtensionSchema


def validate_package_provenance(value: Any) -> None:
    """Validate the receipt shape. Authenticity requires the package loader."""
    if (not isinstance(value, Mapping) or set(value) != {"publisher", "package_id", "version", "manifest_sha256"}
            or any(not isinstance(value[k], str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", value[k])
                   for k in ("publisher", "package_id", "version"))
            or not isinstance(value["manifest_sha256"], str)
            or not re.fullmatch(r"[0-9a-f]{64}", value["manifest_sha256"])):
        raise RSSModelError("invalid extension package provenance", code="RSS-EXTENSION-TRUST")


def extension_manifest(
    schemas: Sequence["ExtensionSchema"], used_keys: Sequence[str]
) -> list[dict[str, Any]]:
    """Describe the exact schemas used by a model, in stable key order.

    The digest identifies the declared rules and origin. It does not authenticate
    the publisher or imply that a backend supports the extension.
    """
    by_key = {}
    for schema in schemas:
        if schema.key in by_key:
            raise RSSModelError(f"duplicate extension schema id {schema.key!r}")
        by_key[schema.key] = schema
    result = []
    for key in sorted(set(used_keys)):
        schema = by_key.get(key)
        if schema is None:
            raise RSSModelError(f"missing extension schema {key!r}")
        provenance = getattr(schema, "provenance", None)
        if provenance is not None and (not isinstance(provenance, str) or not provenance.strip()):
            raise RSSModelError(f"extension schema {key!r} provenance must be non-empty text")
        declaration = {
            "schema_id": schema.schema_id, "version": schema.version,
            "block_kind": schema.block_kind, "provenance": provenance,
            "allow_unknown_fields": schema.allow_unknown_fields,
            "child_kinds": schema.child_kinds,
            "fields": {name: asdict(rule) for name, rule in schema.fields.items()},
        }
        versions = getattr(schema, "rss_versions", ("1.0", "2.0"))
        # Preserve fingerprints of schemas created before version restrictions
        # were introduced. Restricted schemas include their compatibility rule.
        if versions != ("1.0", "2.0"):
            declaration["rss_versions"] = versions
        package = getattr(schema, "package_provenance", None)
        if package is not None:
            validate_package_provenance(package)
            declaration["package_provenance"] = dict(package)
        try:
            encoded = json.dumps(declaration, sort_keys=True, separators=(",", ":"),
                                 ensure_ascii=False, allow_nan=False).encode("utf-8")
        except (TypeError, ValueError) as exc:
            raise RSSModelError(f"extension schema {key!r} is not canonical JSON") from exc
        entry = {
            "schema_id": schema.schema_id, "version": schema.version,
            "block_kind": schema.block_kind, "provenance": provenance,
            "sha256": hashlib.sha256(encoded).hexdigest(),
        }
        if package is not None:
            entry["package_provenance"] = dict(package)
        result.append(entry)
    return result


def verify_extension_manifest(
    manifest: Any, schemas: Sequence["ExtensionSchema"], used_keys: Sequence[str]
) -> None:
    """Reject missing, modified, or reordered schema provenance records."""
    expected = extension_manifest(schemas, used_keys)
    try:
        actual_json = json.dumps(manifest, sort_keys=True, separators=(",", ":"), allow_nan=False)
        expected_json = json.dumps(expected, sort_keys=True, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise RSSModelError("extension manifest must be JSON data", code="RSS-EXTENSION-TRUST") from exc
    if actual_json != expected_json:
        raise RSSModelError("extension manifest does not match the registered schemas", code="RSS-EXTENSION-TRUST")
