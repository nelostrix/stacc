"""Strict schema configuration, provenance and version compatibility."""
import copy
import json
from dataclasses import replace

import pytest

from stacc.rss import RobotModel, check_source, validate_source
from stacc.rss.errors import RSSModelError
from stacc.rss.extension_schema_io import load_extension_schemas, parse_extension_schemas

DECL = {
    "schema_id": "example.range", "version": "1.2", "block_kind": "example::range",
    "provenance": "urn:example:range", "rss_versions": ["2.0"],
    "fields": {
        "distance": {"kind": "number", "dimension": [1, 0, 0, 0, 0, 0], "required": True, "minimum": 0},
        "mode": {"kind": "symbol", "choices": ["near", "far"]},
        "targets": {"kind": "array", "item_kind": "symbol", "reference_kind": "link", "min_items": 1},
    },
}
SOURCE = 'rss_version: "2.0"; robot r { link base {} example::range p { distance: 2mm; mode: near; targets: [base]; } }'


def test_loaded_schema_round_trip_and_exact_version(tmp_path):
    path = tmp_path / "schema.json"
    path.write_text(json.dumps(DECL))
    schemas = load_extension_schemas([path])
    model = validate_source(SOURCE, file="design.rss", extension_schemas=schemas)
    record = json.loads(json.dumps(model.to_dict()))
    assert RobotModel.from_dict(record, extension_schemas=schemas).to_dict() == record
    assert record["extension_manifest"][0]["provenance"] == DECL["provenance"]
    old = SOURCE.replace('"2.0"', '"1.0"')
    result = check_source(old, file="old.rss", extension_schemas=schemas)
    assert not result["ok"]
    assert result["diagnostics"][0]["rule"] == "RSS-EXTENSION-VERSION"
    changed = (replace(schemas[0], rss_versions=("1.0", "2.0")),)
    with pytest.raises(RSSModelError, match="manifest"):
        RobotModel.from_dict(record, extension_schemas=changed)


@pytest.mark.parametrize("change", [
    lambda d: d.update(version="latest"),
    lambda d: d.update(rss_versions=["3.0"]),
    lambda d: d.update(rss_versions=["2.0", "2.0"]),
    lambda d: d.update(provenance=42),
    lambda d: d.update(unknown=True),
    lambda d: d["fields"]["distance"].update(dimension=[1, 0]),
    lambda d: d["fields"]["distance"].update(minimum=3, maximum=2),
    lambda d: d["fields"]["mode"].update(dimension=[1, 0, 0, 0, 0, 0]),
    lambda d: d["fields"]["targets"].update(item_kind="number"),
])
def test_invalid_schema_rejected(change):
    item = copy.deepcopy(DECL)
    change(item)
    with pytest.raises((RSSModelError, ValueError)):
        parse_extension_schemas(item)


def test_duplicate_keys_and_registrations_rejected(tmp_path):
    path = tmp_path / "bad.json"
    path.write_text('{"schema_id":"a","schema_id":"b"}')
    with pytest.raises(ValueError, match="duplicate JSON key"):
        load_extension_schemas([path])
    with pytest.raises(RSSModelError, match="duplicate"):
        parse_extension_schemas([DECL, DECL])


@pytest.mark.parametrize("before,after", [
    ("2mm", "2kg"), ("near", "unknown"), ("[base]", "[missing]"),
    ("distance: 2mm;", "distance: -1mm;"), ("distance: 2mm;", "typo: 2mm;"),
])
def test_extension_payload_errors_are_located(before, after):
    schemas = parse_extension_schemas(DECL)
    result = check_source(SOURCE.replace(before, after), file="design.rss", extension_schemas=schemas)
    assert not result["ok"]
    assert result["diagnostics"][0]["file"] == "design.rss"
    assert result["diagnostics"][0]["line"] > 0


def test_extension_children_require_registered_typed_schema():
    parent = copy.deepcopy(DECL)
    parent["child_kinds"] = ["example::sample"]
    parent["fields"] = {}
    source = 'rss_version: "2.0"; robot r { link base {} example::range p { example::sample s { value: 1; } } }'
    assert not check_source(source, extension_schemas=parse_extension_schemas(parent))["ok"]
    child = {"schema_id": "example.sample", "version": "1", "block_kind": "example::sample",
             "fields": {"value": {"kind": "number", "required": True}}}
    schemas = parse_extension_schemas([parent, child])
    model = validate_source(source, extension_schemas=schemas)
    assert RobotModel.from_dict(model.to_dict(), extension_schemas=schemas).to_dict() == model.to_dict()
