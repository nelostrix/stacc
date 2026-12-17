"""Acceptance tests for language-level segmented soft bodies."""
import json

import pytest

from stacc.rss import RSSCompileError, RSSModelError, RobotModel, build_model, compile_document, parse, soft_body_views


SOURCE = '''
rss_version: "2.0";
robot soft {
    link base { mass: 1kg; }
    frame mount { parent: base; }
    material rubber { law: neo_hookean; density: 1100kg/m3; shear_modulus: 100kPa; bulk_modulus: 2MPa; }
    material tip { law: linear_elastic; density: 1000kg/m3; young_modulus: 200kPa; poisson_ratio: 0.45; }
    soft_body finger {
        frame: mount;
        material: rubber;
        soft_segment proximal { length: 40mm; radius: 8mm; }
        soft_segment distal { length: 25mm; radius: 6mm; material: tip; }
    }
}
'''


def test_soft_model_round_trip_without_backend():
    doc = parse(SOURCE, source_name="soft.rss")
    model = build_model(doc)
    body, = soft_body_views(model)
    assert body.frame == "mount"
    assert [segment.name for segment in body.segments] == ["proximal", "distal"]
    assert [segment.material.law for segment in body.segments] == ["neo_hookean", "linear_elastic"]
    assert body.segments[0].length.magnitude == pytest.approx(0.04)
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert restored.to_dict() == model.to_dict()
    assert soft_body_views(restored) == (body,)
    with pytest.raises(RSSCompileError):
        compile_document(doc)


@pytest.mark.parametrize(("old", "new", "message"), [
    ("frame: mount;", "frame: absent;", "unknown frame"),
    ("material: rubber;", "material: absent;", "unknown material"),
    ("material: tip;", "material: absent;", "unknown material"),
    ("radius: 8mm;", "radius: 0mm;", "greater than zero|positive"),
    ("length: 40mm;", "length: 40;", "units"),
    ("bulk_modulus: 2MPa;", "", "bulk_modulus"),
    ("law: neo_hookean;", "law: unknown;", "unsupported soft material law"),
    ("poisson_ratio: 0.45;", "poisson_ratio: 0.5;", "poisson_ratio"),
    ("shear_modulus: 100kPa;", "shear_modulus: 100kPa; young_modulus: 200kPa;", "does not define"),
    ("radius: 8mm;", "radius: 8mm; mystery: 1;", "unknown soft_segment property"),
    ("soft_segment distal", "soft_segment proximal", "unique name|duplicate"),
])
def test_soft_model_rejects_invalid_contracts_with_location(old, new, message):
    with pytest.raises(RSSModelError, match=message) as error:
        build_model(parse(SOURCE.replace(old, new), source_name="soft.rss"))
    assert error.value.span is not None
    assert "soft.rss:" in str(error.value)


def test_legacy_soft_body_remains_legacy_data():
    model = build_model(parse('robot old { soft_body bellows { material: unspecified; thickness: 2mm; } }'))
    assert len(model.soft_bodies) == 1
    assert soft_body_views(model) == ()


def test_deserialization_revalidates_soft_material_references():
    record = build_model(parse(SOURCE)).to_dict()
    body = next(item for item in record["elements"] if item["kind"] == "soft_body")
    body["properties"]["material"]["value"] = "missing"
    with pytest.raises(RSSModelError, match="unknown material"):
        RobotModel.from_dict(record)
