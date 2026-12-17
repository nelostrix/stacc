"""Structural anchors are a language contract, independent of tree backends."""

import json

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse, validate_source


def test_named_disconnected_links_are_language_valid():
    model = validate_source('rss_version: "2.0"; robot graph { link a {} link b {} }')
    assert {link.name for link in model.links} == {"a", "b"}
    assert RobotModel.from_dict(json.loads(json.dumps(model.to_dict()))).to_dict() == model.to_dict()


def test_empty_serialized_model_is_revalidated():
    model = build_model(parse('rss_version: "2.0"; robot graph { link a {} }'))
    record = model.to_dict()
    record["elements"] = []
    with pytest.raises(RSSModelError, match="requires a named link") as error:
        RobotModel.from_dict(record)
    assert error.value.code == "RSS-ROOT"


def test_project_declaration_uses_project_loader():
    source = '''rss_version: "2.0"; robot cell {
        project_assembly station { robot_instance arm { robot: "arm.rss:arm"; } }
    }'''
    with pytest.raises(RSSModelError) as error:
        validate_source(source)
    assert error.value.code == "RSS-PROJECT-CONTEXT"
