"""Cross-cutting language validation and provenance contracts."""
import hashlib
import json
from dataclasses import replace

import pytest

from stacc.rss import ExtensionField, ExtensionSchema, RobotModel, check_source, compile_document, parse
from stacc.rss.assets import resolve_model_assets
from stacc.rss.errors import RSSBackendUnsupportedError, RSSModelError
from stacc.rss.units import LENGTH, MASS
from stacc.rss.validation import validate_source, validation_diagnostic


def source(body):
    return 'rss_version: "2.0";\nrobot test {\n' + body + '\n}'


@pytest.mark.parametrize("body, message", [
    ("link base { mass: 2m; }", "units"),
    ("link base { mass: 2; }", "units"),
    ("link base { mass: nope; }", "numeric"),
    ("link base { mass: -1kg; }", "negative"),
    ("link base { visual { shape: box; dimensions: [1m, 2m, 0m]; } }", "greater than zero"),
    ("link base { visual { shape: sphere; } }", "radius"),
    ("link base { inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 4kgm2; } }", "triangle"),
    ("link base { inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; ixy: 2kgm2; } }", "semidefinite"),
    ("link base {} joint j { parent: base; child: absent; type: fixed; }", "unknown child"),
    ("link a {} rigid_loop loop { links: [a, missing]; }", "unknown"),
    ('link base {} asset a { path: "mesh.stl"; sha256: "not-a-hash"; }', "SHA-256"),
])
def test_invalid_models_are_source_located(body, message):
    result = check_source(source(body), file="design.rss")
    assert not result["ok"], result
    diagnostic = result["diagnostics"][0]
    assert diagnostic["category"] == "invalid_rss"
    assert diagnostic["severity"] == "error"
    assert diagnostic["file"] == "design.rss"
    assert diagnostic["line"] > 0 and diagnostic["col"] > 0
    assert message.lower() in diagnostic["message"].lower()


def test_valid_units_inertia_and_geometry_round_trip():
    model = validate_source(source("""
      link base {
        mass: 500g;
        visual { shape: box; dimensions: [100mm, 200mm, 300mm]; }
        inertia { ixx: 2kgm2; iyy: 3kgm2; izz: 4kgm2; ixy: -0.1kgm2; }
      }
    """))
    assert model.links[0].properties["mass"].dimension == MASS
    record = json.loads(json.dumps(model.to_dict()))
    assert RobotModel.from_dict(record).to_dict() == record


def test_asset_integrity_and_declaring_file_location(tmp_path):
    asset = tmp_path / "mesh.stl"
    asset.write_bytes(b"mesh test")
    digest = hashlib.sha256(asset.read_bytes()).hexdigest()
    body = f'link base {{}} asset mesh {{ path: "mesh.stl"; sha256: "{digest}"; }}'
    model = validate_source(source(body), file=str(tmp_path / "design.rss"))
    resolved = resolve_model_assets(model, tmp_path)
    assert resolved[0].sha256 == digest
    asset.write_bytes(b"changed")
    with pytest.raises(RSSModelError, match="SHA-256 mismatch") as error:
        resolve_model_assets(model, tmp_path)
    assert validation_diagnostic(error.value)["file"] == str(tmp_path / "design.rss")


def test_extension_manifest_detects_rule_and_origin_changes():
    schema = ExtensionSchema(
        schema_id="example.sensor", version="1.2", block_kind="example::probe",
        fields={"distance": ExtensionField(kind="number", dimension=LENGTH, required=True, minimum=0)},
        provenance="urn:example:schema:probe",
    )
    text = source("link base {} example::probe p { distance: 25mm; }")
    model = validate_source(text, extension_schemas=[schema])
    record = json.loads(json.dumps(model.to_dict()))
    manifest = record["extension_manifest"]
    assert manifest[0]["provenance"] == schema.provenance
    assert len(manifest[0]["sha256"]) == 64
    assert RobotModel.from_dict(record, extension_schemas=[schema]).to_dict() == record
    for changed in (
        replace(schema, provenance="urn:other"),
        replace(schema, fields={"distance": ExtensionField(
            kind="number", dimension=LENGTH, required=True, minimum=0.001)}),
    ):
        with pytest.raises(RSSModelError, match="manifest"):
            RobotModel.from_dict(record, extension_schemas=[changed])
    record["extension_manifest"][0]["sha256"] = "0" * 64
    with pytest.raises(RSSModelError, match="manifest"):
        RobotModel.from_dict(record, extension_schemas=[schema])
    assert not check_source(text.replace("25mm", "25kg"), extension_schemas=[schema])["ok"]
    assert not check_source(text.replace("distance:", "typo:"), extension_schemas=[schema])["ok"]


def test_empty_manifest_and_legacy_record():
    record = validate_source(source("link base { mass: 1kg; }")).to_dict()
    assert record["extension_manifest"] == []
    legacy = dict(record)
    legacy["schema"] = "rss-semantic-model/0.4"
    del legacy["structure"]
    del legacy["extension_manifest"]
    del legacy["dependencies"]
    legacy.pop("root", None)
    record["root"] = {"span": None, "property_spans": {}, "parameters": {}}
    assert RobotModel.from_dict(legacy).to_dict() == record


def test_imported_syntax_retains_imported_file_and_line(tmp_path):
    parts = tmp_path / "parts.rss"
    parts.write_text('rss_version: "2.0";\ncomponent broken {\n mass: ;\n}')
    result = check_source(source('use "parts.rss:broken";'), file=str(tmp_path / "main.rss"))
    assert not result["ok"]
    diagnostic = result["diagnostics"][0]
    assert diagnostic["code"] == "RSS-SYNTAX"
    assert diagnostic["file"] == str(parts)
    assert diagnostic["line"] == 3
    assert diagnostic["col"] > 0


def test_backend_unsupported_only_after_language_validation():
    valid = source("link base { mass: 1kg; }")
    assert check_source(valid)["ok"]
    with pytest.raises(RSSBackendUnsupportedError) as error:
        compile_document(parse(valid, source_name="valid.rss"))
    diagnostic = validation_diagnostic(error.value)
    assert diagnostic["category"] == "backend_unsupported"
    assert diagnostic["backend"] == "stacc-runtime"
    assert diagnostic["file"] == "valid.rss"
    with pytest.raises(RSSModelError) as invalid:
        compile_document(parse(source("link base { mass: 1m; }"), source_name="bad.rss"))
    assert validation_diagnostic(invalid.value)["category"] == "invalid_rss"


def test_scalar_shape_and_bounds_have_stable_rule_diagnostics():
    shape = check_source(source("link base { mass: [1kg, 2kg]; }"), file="r.rss")
    assert not shape["ok"]
    assert shape["diagnostics"][0]["code"] == "RSS-MODEL"
    assert shape["diagnostics"][0]["rule"] == "RSS-TYPE"
    bounds = check_source(source("link base {} sensors { camera c { frame: world; min_range: 5m; max_range: 2m; } }"))
    assert not bounds["ok"]
    assert bounds["diagnostics"][0].get("rule") == "RSS-BOUNDS"


def test_extension_fields_do_not_inherit_core_dimensions():
    schema = ExtensionSchema(
        schema_id="example.mass", version="1", block_kind="example::mass_sensor",
        fields={"mass": ExtensionField(kind="number", dimension=LENGTH, required=True)},
    )
    result = check_source(source("link base {} example::mass_sensor p { mass: 2mm; }"), extension_schemas=[schema])
    assert result["ok"], result
