"""Static, directed communication and coordination contracts for RSS projects.

These records describe topology. They do not implement a controller or a
network transport.
"""
from dataclasses import dataclass
import math
from typing import Tuple

from stacc.rss.ast_nodes import NumberValue
from stacc.rss.errors import RSSModelError
from stacc.rss.units import TIME, UnitError, require_dimension


@dataclass(frozen=True)
class CommunicationLink:
    name: str
    source: str
    target: str
    latency: float  # seconds
    reliability: float  # dimensionless probability


@dataclass(frozen=True)
class CoordinationGroup:
    name: str
    mode: str
    members: Tuple[str, ...]
    links: Tuple[str, ...]
    leader: str | None = None


def parse_coordination_block(block):
    """Parse an explicit project-level declaration without inferring values."""
    def fail(message, key=None):
        raise RSSModelError(message, code="RSS-COORDINATION",
                            span=block.property_spans.get(key, block.span))

    if not block.label or block.children or block.uses or block.var_decls or block.selector:
        fail(f"{block.name} requires a name and scalar properties only")
    p = block.properties
    if block.name == "communication_link":
        if set(p) != {"source", "target", "latency", "reliability"}:
            fail("communication_link requires source, target, latency and reliability")
        for key in ("source", "target"):
            if not isinstance(p[key], str) or not p[key]:
                fail(f"{key} must name a robot instance", key)
        latency, reliability = p["latency"], p["reliability"]
        if not isinstance(latency, NumberValue) or not latency.unit:
            fail("latency requires a time unit", "latency")
        try:
            seconds = require_dimension(latency.value, latency.unit, TIME, field="latency").magnitude
        except UnitError as exc:
            fail(str(exc), "latency")
        if not isinstance(reliability, NumberValue) or reliability.unit is not None:
            fail("reliability requires a dimensionless number", "reliability")
        return CommunicationLink(block.label, str(p["source"]), str(p["target"]), seconds, reliability.value)
    if block.name == "coordination_group":
        if not {"mode", "members", "links"} <= set(p) or set(p) - {"mode", "members", "links", "leader"}:
            fail("coordination_group requires mode, members and links, with optional leader")
        if not isinstance(p["mode"], str) or ("leader" in p and not isinstance(p["leader"], str)):
            fail("mode and leader must be names")
        for key in ("members", "links"):
            if not isinstance(p[key], list) or any(not isinstance(v, str) or not v for v in p[key]):
                fail(f"{key} must be an array of names", key)
        return CoordinationGroup(block.label, str(p["mode"]), tuple(map(str, p["members"])),
                                 tuple(map(str, p["links"])), str(p["leader"]) if "leader" in p else None)
    fail("unknown coordination declaration")


def validate_coordination(project, spans=None):
    """Check references and the directed topology of each declared group."""
    spans = spans or {}

    def fail(kind, name, message):
        raise RSSModelError(message, code="RSS-COORDINATION", span=spans.get((kind, name)))

    def index(items, kind):
        result = {}
        for item in items:
            if not isinstance(item.name, str) or not item.name or item.name in result:
                fail(kind, item.name if isinstance(item.name, str) else "", f"{kind} requires unique non-empty names")
            result[item.name] = item
        return result

    instances = {i.name for i in project.instances}
    links = index(project.communication_links, "communication_link")
    groups = index(project.coordination_groups, "coordination_group")
    pairs = set()
    for link in links.values():
        if not isinstance(link.source, str) or not isinstance(link.target, str) or not {link.source, link.target} <= instances:
            fail("communication_link", link.name, f"communication link {link.name!r} references an unknown instance")
        if link.source == link.target or (link.source, link.target) in pairs:
            fail("communication_link", link.name, f"communication link {link.name!r} must have distinct, unique endpoints")
        pairs.add((link.source, link.target))
        if (type(link.latency) not in (int, float) or not math.isfinite(link.latency) or link.latency < 0
                or type(link.reliability) not in (int, float) or not math.isfinite(link.reliability)
                or not 0 < link.reliability <= 1):
            fail("communication_link", link.name, "latency must be nonnegative and reliability must be in (0, 1]")

    def reachable(start, adjacency):
        seen, pending = set(), [start]
        while pending:
            current = pending.pop()
            if current not in seen:
                seen.add(current)
                pending.extend(adjacency[current] - seen)
        return seen

    for group in groups.values():
        def invalid(message):
            fail("coordination_group", group.name, f"coordination group {group.name!r}: {message}")

        if (not isinstance(group.members, tuple) or any(not isinstance(v, str) for v in group.members)
                or len(set(group.members)) != len(group.members) or len(group.members) < 2
                or not set(group.members) <= instances):
            invalid("members must name at least two distinct instances")
        if (not isinstance(group.links, tuple) or any(not isinstance(v, str) for v in group.links)
                or len(set(group.links)) != len(group.links) or not set(group.links) <= set(links)):
            invalid("links must name distinct communication links")
        members = set(group.members)
        adjacency = {member: set() for member in members}
        for name in group.links:
            link = links[name]
            if link.source not in members or link.target not in members:
                invalid(f"link {name!r} leaves the group")
            adjacency[link.source].add(link.target)
        if group.mode == "leader_follower":
            if not isinstance(group.leader, str) or group.leader not in members:
                invalid("leader must be a member")
            if reachable(group.leader, adjacency) != members:
                invalid("every member must be reachable from the leader")
        elif group.mode == "consensus":
            if group.leader is not None:
                invalid("consensus does not declare a leader")
            if any(reachable(member, adjacency) != members for member in members):
                invalid("consensus links must be strongly connected")
        else:
            invalid("mode must be leader_follower or consensus")
