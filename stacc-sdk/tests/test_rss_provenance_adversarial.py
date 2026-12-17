"""Provenance integrity at the public model and schema boundaries."""
from copy import deepcopy
from dataclasses import replace
import json

import pytest

from stacc.rss import ExtensionField, ExtensionSchema, LENGTH, RobotModel, validate_source
from stacc.rss.errors import RSSModelError
from stacc.rss.extension_schema_io import parse_extension_schemas


SCHEMAS = (
    ExtensionSchema("example.range", "1.2", "example::range",
                    {"distance": ExtensionField(kind="number", dimension=LENGTH, required=True)},
                    provenance="urn:example:range"),
    ExtensionSchema("example.flag", "1", "example::flag",
                    {"enabled": ExtensionField(kind="boolean", required=True)}),
)
SOURCE = '''rss_version: "2.0";
robot test {
    link base {}
    example::range probe { distance: 25mm; }
    example::flag indicator { enabled: true; }
}'''


def record():
    return json.loads(json.dumps(validate_source(SOURCE, extension_schemas=SCHEMAS).to_dict()))


def test_manifest_order_and_absent_origin_are_explicit():
    data = record()
    assert [entry["schema_id"] for entry in data["extension_manifest"]] == [
        "example.flag", "example.range",
    ]
    assert data["extension_manifest"][0]["provenance"] is None
    assert RobotModel.from_dict(data, extension_schemas=SCHEMAS[::-1]).to_dict() == data


@pytest.mark.parametrize("mutate", [
    lambda m: m.reverse(),
    lambda m: m.pop(),
    lambda m: m.append(deepcopy(m[0])),
    lambda m: m[1].update(provenance=None),
    lambda m: m[1].update(block_kind="example::other"),
    lambda m: m[1].update(version="2"),
    lambda m: m[1].update(sha256="f" * 64),
    lambda m: m[0].update(extra=True),
])
def test_modified_manifest_is_rejected(mutate):
    data = record()
    mutate(data["extension_manifest"])
    with pytest.raises(RSSModelError, match="manifest"):
        RobotModel.from_dict(data, extension_schemas=SCHEMAS)


@pytest.mark.parametrize("change", [
    {"provenance": "urn:other"},
    {"allow_unknown_fields": True},
    {"rss_versions": ("2.0",)},
    {"fields": {"distance": ExtensionField(kind="number", dimension=LENGTH, required=True, minimum=0)}},
])
def test_changed_registered_rules_are_rejected_even_if_payload_still_valid(change):
    changed = (replace(SCHEMAS[0], **change), SCHEMAS[1])
    with pytest.raises(RSSModelError, match="manifest"):
        RobotModel.from_dict(record(), extension_schemas=changed)


@pytest.mark.parametrize("field", [
    {"kind": "number", "choices": ["one"]},
    {"kind": "symbol", "choices": ["near", "near"]},
    {"kind": "number", "allow_unitless": True},
    {"kind": "symbol", "reference_kind": "bad kind"},
])
def test_incoherent_schema_declarations_fail_before_use(field):
    declaration = {"schema_id": "example", "version": "1", "block_kind": "example::probe",
                   "fields": {"value": field}}
    with pytest.raises(RSSModelError):
        parse_extension_schemas(declaration)


def test_invalid_field_identifier_and_origin_are_rejected():
    declaration = {"schema_id": "example", "version": "1", "block_kind": "example::probe",
                   "fields": {"bad field": {"kind": "string"}}}
    with pytest.raises(RSSModelError, match="identifier"):
        parse_extension_schemas(declaration)
    declaration["fields"] = {}
    declaration["provenance"] = "  "
    with pytest.raises(RSSModelError, match="provenance"):
        parse_extension_schemas(declaration)


def test_legacy_record_cannot_authenticate_original_schema():
    current = record()
    legacy = deepcopy(current)
    legacy["schema"] = "rss-semantic-model/0.4"
    for key in ("structure", "extension_manifest", "dependencies", "root"):
        del legacy[key]
    restored = RobotModel.from_dict(legacy, extension_schemas=SCHEMAS).to_dict()
    assert restored["extension_manifest"] == current["extension_manifest"]
    assert restored["root"] == {"span": None, "property_spans": {}, "parameters": {}}
    replacement = (replace(SCHEMAS[0], provenance="urn:replacement"), SCHEMAS[1])
    migrated = RobotModel.from_dict(legacy, extension_schemas=replacement).to_dict()
    assert migrated["extension_manifest"][1]["provenance"] == "urn:replacement"
    assert migrated["extension_manifest"] != current["extension_manifest"]
