"""Acceptance checks for language-only assembly placement trees."""

import json

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse
from stacc.rss.assembly_model import assembly_views


SOURCE = '''rss_version: "2.0";
robot cell {
    link pedestal { mass: 10kg; }
    frame flange { parent: pedestal; origin: [0m, 0m, 1m, 0deg, 0deg, 0deg]; }
    frame tool_tip { parent: flange; origin: [0m, 0m, 20mm, 0deg, 0deg, 0deg]; }
    robot_assembly station {
        root: base_member;
        assembly_member base_member { frame: pedestal; }
        assembly_member flange_member { frame: flange; }
        assembly_member tool_member { frame: tool_tip; }
        assembly_mount flange_mount {
            parent: base_member; child: flange_member;
            origin: [0m, 0m, 1m, 0deg, 0deg, 0deg];
        }
        assembly_mount tool_mount {
            parent: flange_member; child: tool_member;
            origin: [0m, 0m, 20mm, 0deg, 0deg, 0deg];
        }
    }
}'''


def test_assembly_views_and_round_trip():
    model = build_model(parse(SOURCE, source_name="cell.rss"))
    view, = assembly_views(model)
    assert view.root == "base_member"
    assert [member.frame for member in view.members] == ["pedestal", "flange", "tool_tip"]
    assert view.mounts[1].origin[2].magnitude == pytest.approx(0.02)
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert assembly_views(restored) == (view,)
    assert restored.to_dict() == model.to_dict()


@pytest.mark.parametrize(("before", "after", "message"), [
    ("frame: tool_tip", "frame: missing", "unknown frame or link"),
    ("root: base_member", "root: absent", "unknown root member"),
    ("child: tool_member", "child: flange_member", "only one"),
    ("parent: flange_member", "parent: missing", "unknown member"),
    ("parent: flange_member", "parent: tool_member", "placement cycle"),
    ("origin: [0m, 0m, 20mm, 0deg, 0deg, 0deg];", "", "explicit six-value origin"),
])
def test_invalid_assembly_has_source_location(before, after, message):
    with pytest.raises(RSSModelError, match=message) as error:
        build_model(parse(SOURCE.replace(before, after), source_name="cell.rss"))
    assert error.value.span.source_name == "cell.rss"


def test_deserialized_assembly_is_revalidated():
    record = build_model(parse(SOURCE)).to_dict()
    assembly = next(item for item in record["elements"] if item["kind"] == "robot_assembly")
    assembly["properties"]["root"] = {"$type": "symbol", "value": "absent"}
    with pytest.raises(RSSModelError):
        RobotModel.from_dict(record)
