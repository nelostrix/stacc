"""Independent placement, phased coordination and reconfiguration contracts."""
import json
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, quantity, validate_source, validation_diagnostic
from stacc.rss.assembly_model import project_placements
from stacc.rss.coordination_contracts import (
    coordination_transition_plan, coordination_views, hybrid_transition_plan,
)
from stacc.rss.project_assembly import ProjectAssembly, load_project

FIXTURES = Path(__file__).parent / "fixtures" / "rss_assembly_semantics"


def project(tmp_path, source=None):
    (tmp_path / "cell.rss").write_text(source or (FIXTURES / "cell.rss").read_text())
    return load_project("cell.rss", tmp_path)


def test_composed_rotated_attachment_poses_and_phases(tmp_path):
    model = project(tmp_path)
    assert [(p.name, p.group, p.initial) for p in model.coordination_phases] == [
        ("approach", "leader", True), ("inspect", "peers", False)]
    assert model.coordination_transitions[0].min_dwell == pytest.approx(0.1)
    placements = project_placements(model, coordinates={"first": {"slide": (quantity(.5, "m"),)}})
    first, second = placements
    assert [first.world_from_root[i][3] for i in range(3)] == pytest.approx([1, 0, 0])
    # Table rotates local x into world y. Tip contributes .2 m plus .1 m in z.
    assert [second.world_from_root[i][3] for i in range(3)] == pytest.approx([1, .5, .3])
    assert second.world_from_root[1][0] == pytest.approx(1)
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    assert record["schema"] == "rss-project-assembly/3"
    restored = ProjectAssembly.from_dict(record)
    assert restored.to_dict() == record
    assert project_placements(restored, coordinates={"first": {"slide": (quantity(.5, "m"),)}}) == placements


def test_missing_joint_state_does_not_invent_attachment_pose(tmp_path):
    first, second = project_placements(project(tmp_path))
    assert first.world_from_root is not None
    assert second.world_from_root is None and "attachment" in second.reason


@pytest.mark.parametrize("before,after,message", [
    ("group: peers; initial: false", "group: absent; initial: false", "known group"),
    ("target: inspect; event: ready", "target: absent; event: ready", "known phases"),
    ("min_dwell: 100ms", "min_dwell: -1s", "nonnegative"),
    ("source: inspect; target: approach", "source: approach; target: inspect", "unique per source"),
    ("group: leader; initial: true", "group: leader; initial: false", "exactly one"),
    ("source: approach; target: inspect", "source: inspect; target: approach", "unique per source"),
])
def test_invalid_phase_graphs_have_source_locations(tmp_path, before, after, message):
    source = (FIXTURES / "cell.rss").read_text()
    if message == "unique per source":
        # Add a second transition with the same source/event.
        source = source.replace("coordination_transition reset", 
            "coordination_transition duplicate { source: approach; target: inspect; event: ready; min_dwell: 0s; }\n    coordination_transition reset")
    else:
        source = source.replace(before, after)
    with pytest.raises(RSSModelError, match=message) as error:
        project(tmp_path, source)
    assert validation_diagnostic(error.value)["line"] > 0


def test_phase_reload_revalidates_transitions(tmp_path):
    record = project(tmp_path).to_dict()
    record["coordination_transitions"][0]["target"] = "missing"
    with pytest.raises(RSSModelError, match="known phases"):
        ProjectAssembly.from_dict(record)


def test_scenario_goal_must_be_inside_declared_workspace(tmp_path):
    source = (FIXTURES / "cell.rss").read_text().split("robot cell")[0]
    with pytest.raises(RSSModelError, match="outside environment workspace"):
        validate_source(source.replace("origin: [1m, 0m, 0m", "origin: [6m, 0m, 0m"))


@pytest.mark.parametrize("url", ["https://example.org:99999/path", "https://bad host/path", "https://user@example.org"])
def test_identity_links_reject_invalid_authorities(url):
    source = f'''rss_version: "2.0"; robot r {{
      description_links: ["{url}"]; link base {{}}
    }}'''
    with pytest.raises(RSSModelError, match="description links"):
        validate_source(source)


def test_initial_state_respects_alternate_limit_fields():
    source = (FIXTURES / "cell.rss").read_text().split("robot cell")[0]
    source = source.replace("limits: [0m, 1m];", "lower: 0m; upper: 1m;")
    with pytest.raises(RSSModelError, match="outside joint limits"):
        validate_source(source.replace("position: 0.5m", "position: 2m"))


def test_reconfiguration_scopes_connector_occupancy():
    path = Path(__file__).parent / "fixtures/rss_coordination_contracts/positive/hybrid_dock.rss"
    source = path.read_text()
    source = source.replace("initial: true;", "initial: true; connections: [tool_dock];")
    source = source.replace("initial: false;", "initial: false; connections: [];")
    source = source.replace("latch: releasable;", "latch: releasable;")
    model = validate_source(source)
    view = coordination_views(model)
    assert view.modes[0].connections == ("tool_dock",)
    assert view.modes[1].connections == ()
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert coordination_views(restored) == view
    with pytest.raises(RSSModelError, match="fixed modular connections cannot be released"):
        validate_source(source.replace("latch: releasable", "latch: fixed"))


def test_transition_plans_are_dwell_aware_and_do_not_execute(tmp_path):
    cell = project(tmp_path)
    waiting = coordination_transition_plan(cell, "approach", "ready", quantity(50, "ms"))
    assert waiting.status == "waiting" and waiting.remaining_seconds == pytest.approx(.05)
    assert coordination_transition_plan(cell, "approach", "ready", quantity(100, "ms")).target == "inspect"
    assert coordination_transition_plan(cell, "approach", "other", quantity(1, "s")).status == "unhandled"
    model = validate_source((FIXTURES / "reconfigure.rss").read_text())
    view = coordination_views(model)
    plan = hybrid_transition_plan(view, "rolling", "takeoff_requested", quantity(1, "s"))
    assert plan.status == "ready"
    assert plan.disconnect == ("tool_dock",) and plan.connect == ("alternate_dock",)
    assert hybrid_transition_plan(view, "rolling", "takeoff_requested", quantity(0, "s")).status == "waiting"
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert hybrid_transition_plan(coordination_views(restored), "rolling", "takeoff_requested", quantity(1, "s")) == plan
    with pytest.raises(ValueError, match="time quantity"):
        coordination_transition_plan(cell, "approach", "ready", quantity(1, "m"))


def test_reconfiguration_rejects_simultaneous_occupancy_and_missing_mode_scope():
    source = (FIXTURES / "reconfigure.rss").read_text()
    with pytest.raises(RSSModelError, match="already connected"):
        validate_source(source.replace("connections: [tool_dock]", "connections: [tool_dock, alternate_dock]"))
    with pytest.raises(RSSModelError, match="all hybrid modes"):
        validate_source(source.replace("connections: [alternate_dock];", ""))
