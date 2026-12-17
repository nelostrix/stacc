"""Backend-independent kinematics and semantic record acceptance."""
import copy
import json
from pathlib import Path

import pytest

from stacc.rss import (
    ANGLE, LENGTH, RSSModelError, RobotModel, build_model, migrate_semantic_record, parse,
)
from stacc.rss.validation import validation_diagnostic

FIXTURES = Path(__file__).parent / "fixtures" / "kinematics_semantic"


def load(name):
    path = FIXTURES / (name + ".rss")
    return build_model(parse(path.read_text(), source_name=str(path)))


@pytest.mark.parametrize("name", ["branched", "multi_root", "coupled", "closed"])
def test_kinematic_graph_round_trip(name):
    model = load(name)
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    assert record["schema"] == "rss-semantic-model/0.5"
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert restored.kinematics == model.kinematics
    assert restored.structure == model.structure
    assert all(entity.span.source_name.endswith(name + ".rss") for entity in restored.structure.entities)


def test_typed_graph_views():
    branch = load("branched").kinematics
    assert branch.roots == ("base",)
    assert branch.joints[0].coordinates[0].dimension == ANGLE
    assert branch.joints[1].coordinates[0].dimension == LENGTH
    assert branch.frames[0].motion_joint == "left_joint"
    assert branch.frames[1].parent == "tool"
    assert load("multi_root").kinematics.roots == ("base_a", "base_b")
    coupled = load("coupled").kinematics
    assert coupled.joints[1].mimic.joint == "input"
    assert [c.kind for c in coupled.constraints] == ["gear_constraint", "coupling_constraint", "tendon_constraint"]
    assert len(load("closed").kinematics.joints) == 3


@pytest.mark.parametrize("name,before,after,code", [
    ("branched", "joint: left_joint", "joint: missing", "RSS-MODEL"),
    ("branched", "parent: tool", "parent: absent", "RSS-REFERENCE"),
    ("branched", "limits: [0mm, 100mm]", "limits: [0deg, 100deg]", "RSS-UNIT"),
    ("coupled", "mimic: input", "mimic: absent", "RSS-MODEL"),
    ("closed", "joints: [ab, bc, ca]", "joints: [ab, bc]", "RSS-MODEL"),
])
def test_invalid_kinematics_have_source_diagnostics(name, before, after, code):
    path = FIXTURES / (name + ".rss")
    source = path.read_text()
    assert before in source
    with pytest.raises(RSSModelError) as error:
        build_model(parse(source.replace(before, after), source_name=str(path)))
    diag = validation_diagnostic(error.value)
    assert diag.get("rule", diag["code"]) == code
    assert diag["file"] == str(path)
    assert diag["line"] > 0 and diag["col"] > 0


@pytest.mark.parametrize("version", ["0.1", "0.2", "0.3", "0.4"])
def test_legacy_records_migrate_without_changing_rss_semantics(version):
    model = build_model(parse("robot legacy { link base { mass: 1kg; } }", source_name="legacy.rss"))
    current = model.to_dict()
    legacy = copy.deepcopy(current)
    legacy["schema"] = "rss-semantic-model/" + version
    for key in ("structure", "extension_manifest", "dependencies", "root"):
        legacy.pop(key)
    if version in {"0.1", "0.2"}:
        legacy.pop("rss_version")
    if version == "0.1":
        legacy.pop("extensions")
    current["root"] = {"span": None, "property_spans": {}, "parameters": {}}
    assert migrate_semantic_record(legacy) == current


@pytest.mark.parametrize("section", ["entities", "references", "coordinates"])
def test_structural_index_tampering_is_rejected(section):
    record = load("branched").to_dict()
    assert record["structure"][section]
    record["structure"][section].pop()
    with pytest.raises(RSSModelError, match="structure does not match"):
        RobotModel.from_dict(record)


def test_references_and_coordinates_keep_source_and_targets():
    structure = load("branched").structure
    reference = next(r for r in structure.references if r.field == "joint" and r.target_name == "left_joint")
    assert reference.target_path is not None
    assert reference.span.start_line > 0
    origin = next(c for c in structure.coordinates if c.field == "origin")
    assert origin.representation == "xyz_rpy"
    assert len(origin.values) == 6


def test_root_metadata_survives_serialization():
    model = build_model(parse(
        'rss_version: "2.0";\nrobot annotated {\n'
        '  description: "test design";\n  --length: 20mm;\n'
        '  link base { mass: 1kg; }\n}', source_name="annotated.rss",
    ))
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert restored.source_span == model.source_span
    assert restored.property_spans == model.property_spans
    assert restored.parameters == model.parameters
    assert restored.source_span.source_name == "annotated.rss"
    assert restored.property_spans["description"].start_line == 3


def test_malformed_serialized_maps_and_nonfinite_values_fail_cleanly():
    record = load("branched").to_dict()
    record["properties"] = {"$type": "symbol", "value": "bad"}
    with pytest.raises(RSSModelError, match="robot properties"):
        RobotModel.from_dict(record)
    record = load("branched").to_dict()
    record["properties"]["bad"] = float("nan")
    with pytest.raises(RSSModelError, match="finite"):
        RobotModel.from_dict(record)
