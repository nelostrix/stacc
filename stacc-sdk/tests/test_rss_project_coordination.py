"""Static project coordination contracts, independent of transport execution."""
import json
from pathlib import Path

import pytest

from stacc.rss.errors import RSSModelError
from stacc.rss.project_assembly import ProjectAssembly, load_project


SOURCE = (Path(__file__).parent / "fixtures/rss_project_coordination/team.rss").read_text()


def test_project_topology_round_trip(tmp_path):
    (tmp_path / "team.rss").write_text(SOURCE)
    project = load_project("team.rss", tmp_path)
    assert [(link.source, link.target) for link in project.communication_links] == [
        ("a", "b"), ("b", "c"), ("c", "a")
    ]
    assert project.communication_links[0].latency == pytest.approx(0.02)
    assert project.communication_links[0].reliability == pytest.approx(0.99)
    formation, voting = project.coordination_groups
    assert (formation.mode, formation.leader, formation.members, formation.links) == (
        "leader_follower", "a", ("a", "b", "c"), ("ab", "bc")
    )
    assert (voting.mode, voting.leader, voting.links) == ("consensus", None, ("ab", "bc", "ca"))
    record = json.loads(json.dumps(project.to_dict(), allow_nan=False))
    assert record["schema"] == "rss-project-assembly/2"
    assert ProjectAssembly.from_dict(record).to_dict() == record


@pytest.mark.parametrize(("before", "after", "message"), [
    ("target: b; latency: 20ms", "target: missing; latency: 20ms", "unknown instance"),
    ("target: b; latency: 20ms", "target: a; latency: 20ms", "distinct, unique endpoints"),
    ("latency: 20ms", "latency: -20ms", "nonnegative"),
    ("latency: 20ms", "latency: 20kg", "dimension"),
    ("reliability: 0.99", "reliability: 0", "reliability"),
    ("reliability: 0.99", "reliability: 2", "reliability"),
    ("leader: a;", "leader: c;", "reachable"),
    ("members: [a, b, c];", "members: [a, b, b];", "distinct instances"),
    ("links: [ab, bc];", "links: [ab, missing];", "distinct communication links"),
    ("links: [ab, bc, ca];", "links: [ab, bc];", "strongly connected"),
    ("mode: consensus;", "mode: consensus; leader: a;", "does not declare a leader"),
    ("mode: consensus;", "mode: unknown;", "mode must be"),
])
def test_project_rejects_invalid_topology_with_source_location(tmp_path, before, after, message):
    assert before in SOURCE
    (tmp_path / "team.rss").write_text(SOURCE.replace(before, after, 1))
    with pytest.raises(RSSModelError, match=message) as caught:
        load_project("team.rss", tmp_path)
    assert caught.value.code == "RSS-COORDINATION"
    assert caught.value.span.start_line > 1
    assert caught.value.span.source_name.endswith("team.rss")


@pytest.mark.parametrize(("section", "key", "value"), [
    ("communication_links", "latency", float("nan")),
    ("communication_links", "reliability", True),
    ("communication_links", "target", "missing"),
    ("coordination_groups", "members", ["a", "a"]),
    ("coordination_groups", "links", ["ab", "missing"]),
    ("coordination_groups", "leader", "c"),
])
def test_record_revalidates_coordination(tmp_path, section, key, value):
    (tmp_path / "team.rss").write_text(SOURCE)
    record = load_project("team.rss", tmp_path).to_dict()
    record[section][0][key] = value
    with pytest.raises(RSSModelError):
        ProjectAssembly.from_dict(record)
