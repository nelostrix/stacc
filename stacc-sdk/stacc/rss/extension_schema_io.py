"""Strict, data-only JSON schema loading shared by RSS validation clients."""
from __future__ import annotations

from dataclasses import fields
from pathlib import Path
import re

from stacc.rss.errors import RSSModelError


def parse_extension_schemas(payload):
    """Decode one schema or a list of schemas. Registry validation is shared."""
    from stacc.rss.model import ExtensionField, ExtensionSchema, _extension_registry

    items = payload if isinstance(payload, list) else [payload]
    result = []
    schema_keys = {f.name for f in fields(ExtensionSchema)} - {"package_provenance"}
    field_keys = {f.name for f in fields(ExtensionField)}
    for item in items:
        if not isinstance(item, dict) or set(item) - schema_keys or not {
            "schema_id", "version", "block_kind", "fields"
        }.issubset(item):
            raise ValueError("extension schema must contain schema_id, version, block_kind and fields")
        if not isinstance(item["fields"], dict):
            raise ValueError("extension schema fields must be an object")
        rules = {}
        for name, raw in item["fields"].items():
            if not isinstance(name, str) or not name or not isinstance(raw, dict) or set(raw) - field_keys:
                raise ValueError(f"invalid extension field {name!r}")
            rule = dict(raw)
            for key in ("dimension", "choices"):
                if key in rule and rule[key] is not None:
                    if not isinstance(rule[key], list):
                        raise ValueError(f"extension field {name!r} {key} must be a list")
                    rule[key] = tuple(rule[key])
            rules[name] = ExtensionField(**rule)
        options = {k: v for k, v in item.items() if k != "fields"}
        for key in ("child_kinds", "rss_versions"):
            if key in options and options[key] is not None:
                if not isinstance(options[key], list):
                    raise ValueError(f"extension schema {key} must be a list")
                options[key] = tuple(options[key])
        result.append(ExtensionSchema(fields=rules, **options))
    _extension_registry(result)
    _validate_declarations(result)
    return tuple(result)


def _validate_declarations(schemas):
    for schema in schemas:
        qualified = r"[A-Za-z_][A-Za-z0-9_-]*(?:::[A-Za-z_][A-Za-z0-9_-]*)+"
        if not isinstance(schema.block_kind, str) or not re.fullmatch(qualified, schema.block_kind):
            raise RSSModelError("extension block_kind must be a qualified name such as vendor::kind")
        if not isinstance(schema.schema_id, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.-]*", schema.schema_id):
            raise RSSModelError("extension schema_id must be a non-empty identifier")
        if schema.child_kinds is not None and (
            any(not re.fullmatch(qualified, child) for child in schema.child_kinds) or
            len(set(schema.child_kinds)) != len(schema.child_kinds)
        ):
            raise RSSModelError("extension child_kinds must contain distinct qualified names")
        if not isinstance(schema.version, str) or not re.fullmatch(
            r"[0-9]+(?:\.[0-9]+)*(?:-[A-Za-z0-9.-]+)?", schema.version
        ):
            raise RSSModelError("extension schema version must be a numeric version such as 1 or 1.2")
        versions = getattr(schema, "rss_versions", ("1.0", "2.0"))
        if not isinstance(versions, tuple) or not versions or any(
            v not in ("1.0", "2.0") for v in versions
        ) or len(set(versions)) != len(versions):
            raise RSSModelError("extension rss_versions must list distinct supported RSS versions")
        for name, rule in schema.fields.items():
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]*", name):
                raise RSSModelError(f"invalid extension field identifier {name!r}")
            numeric = rule.kind == "number" or rule.kind == "array" and rule.item_kind == "number"
            if (rule.dimension is not None or rule.minimum is not None or rule.maximum is not None or
                    rule.allow_unitless) and not numeric:
                raise RSSModelError(f"extension field {name!r} needs a numeric type for dimensions or bounds")
            if (rule.min_items is not None or rule.max_items is not None) and rule.kind != "array":
                raise RSSModelError(f"extension field {name!r} item bounds require an array")
            if rule.allow_unitless and rule.dimension is None:
                raise RSSModelError(f"extension field {name!r} allow_unitless requires a dimension")
            if rule.choices:
                choice_kind = rule.item_kind if rule.kind == "array" else rule.kind
                if choice_kind not in {None, "any", "string", "symbol", "boolean"}:
                    raise RSSModelError(f"extension field {name!r} choices require textual values")
                if len(set(rule.choices)) != len(rule.choices):
                    raise RSSModelError(f"extension field {name!r} choices must be distinct")
            if rule.reference_kind is not None and not re.fullmatch(
                r"[A-Za-z_][A-Za-z0-9_-]*(?:::[A-Za-z_][A-Za-z0-9_-]*)*", rule.reference_kind
            ):
                raise RSSModelError(f"extension field {name!r} reference_kind must name a block kind")


def load_extension_schemas(paths):
    """Load explicitly supplied local schema files and reject duplicate registrations."""
    from stacc.rss.model import _extension_registry
    from stacc.rss.dependencies import read_workspace_bytes
    from stacc.rss.errors import RSSCompileError
    from stacc.rss.extension_packages import MAX_PACKAGE_JSON_BYTES, read_strict_json

    schemas = []
    for path in paths:
        try:
            resolved = Path(path).resolve(strict=True)
            payload = read_strict_json(read_workspace_bytes(resolved, resolved.parent,
                                                           max_bytes=MAX_PACKAGE_JSON_BYTES))
            schemas.extend(parse_extension_schemas(payload))
        except (ValueError, RSSModelError, RSSCompileError, OSError, RuntimeError) as exc:
            raise ValueError(f"extension schema {path}: {exc}") from exc
    _extension_registry(schemas)
    return tuple(schemas)


def validate_extension_versions(model, schemas):
    """Check version compatibility for schemas actually used by this model."""
    from stacc.rss.model import _walk, _extension_registry

    by_kind = _extension_registry(schemas)
    _validate_declarations(schemas)
    for element in _walk(model.elements):
        schema = by_kind.get(element.kind)
        if schema is not None and model.rss_version not in getattr(schema, "rss_versions", ("1.0", "2.0")):
            raise RSSModelError(
                f"extension {schema.key!r} does not support RSS {model.rss_version}",
                span=element.span, code="RSS-EXTENSION-VERSION",
            )
        if schema is not None:
            for child in element.children:
                if "::" not in child.kind or child.kind not in by_kind:
                    raise RSSModelError(
                        f"extension child {child.kind!r} requires its own registered namespaced schema",
                        span=child.span, code="RSS-EXTENSION-SCHEMA",
                    )
                if schema.child_kinds is None or child.kind not in schema.child_kinds:
                    raise RSSModelError(
                        f"extension {element.kind!r} does not declare child {child.kind!r}",
                        span=child.span, code="RSS-EXTENSION-SCHEMA",
                    )
