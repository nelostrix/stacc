"""Public source validation contract, independent of execution backends."""

import json

import pytest

from stacc.rss import (
    RSSCompileError, RSSModelError, RobotModel, compile_document, parse,
    validate_source, validation_diagnostic,
)


def test_closed_graph_round_trip_without_runtime_projection():
    source = '''rss_version: "2.0";
robot loop {
    link a { mass: 1kg; }
    link b { mass: 500g; }
    link c { mass: 500g; }
    joint ab { type: revolute; parent: a; child: b; }
    joint bc { type: revolute; parent: b; child: c; }
    joint ca { type: revolute; parent: c; child: a; }
}'''
    model = validate_source(source, file="loop.rss")
    assert model.rss_version == "2.0"
    assert len(model.joints) == 3
    record = json.loads(json.dumps(model.to_dict()))
    assert RobotModel.from_dict(record).to_dict() == record
    with pytest.raises(RSSCompileError):
        compile_document(parse(source))


def test_model_diagnostic_preserves_source_location():
    with pytest.raises(RSSModelError) as caught:
        validate_source('rss_version: "2.0";\nrobot bad {\n link a { mass: 2m; }\n}', file="bad.rss")
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["code"] == "RSS-MODEL"
    assert diagnostic["file"] == "bad.rss"
    assert diagnostic["line"] == 3
    assert diagnostic["col"] > 0


def test_embedded_syntax_diagnostic_uses_host_coordinates():
    from stacc.rss import RSSSyntaxError

    host = '# header\n# <<<RSS>>>\n# robot broken {\n# mass: ;\n# }\n# <<</RSS>>>'
    with pytest.raises(RSSSyntaxError) as caught:
        validate_source(host, file="controller.py")
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["code"] == "RSS-SYNTAX"
    assert diagnostic["file"] == "controller.py"
    assert diagnostic["line"] == 4


def test_relative_components_resolve_beside_source(tmp_path):
    (tmp_path / "parts.rss").write_text('rss_version: "2.0"; component motor { link base { mass: 1kg; } }')
    source = 'rss_version: "2.0"; robot bot { use "parts.rss:motor"; }'
    model = validate_source(source, file=str(tmp_path / "design.rss"))
    assert len(model.links) == 1
    assert model.links[0].name == "base"


def test_robot_selection_and_empty_source():
    source = 'rss_version: "2.0"; robot first {} robot second { link base {} }'
    with pytest.raises(RSSModelError):
        validate_source(source)
    assert validate_source(source, robot_name="second").name == "second"
    with pytest.raises(ValueError):
        validate_source(" ")
