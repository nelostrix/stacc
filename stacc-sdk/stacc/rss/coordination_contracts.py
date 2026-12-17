"""Typed RSS 2.0 hybrid-mode and modular connector contracts.

These declarations describe model relationships. They do not execute transitions,
actuate latches or solve assembly closure.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Optional, Tuple
import math

from stacc.rss.domain_fields import fail, fields, number, reference, text
from stacc.rss.errors import RSSModelError
from stacc.rss.units import CURRENT, FORCE, TIME, TORQUE, VOLTAGE, Quantity


@dataclass(frozen=True)
class CoordinationPhase:
    name: str
    group: str
    initial: bool


@dataclass(frozen=True)
class CoordinationTransition:
    name: str
    source: str
    target: str
    event: str
    min_dwell: float


@dataclass(frozen=True)
class TransitionDecision:
    status: str
    source: str
    target: str | None
    remaining_seconds: float
    disconnect: Tuple[str, ...] = ()
    connect: Tuple[str, ...] = ()


def _elapsed_seconds(elapsed):
    if (not isinstance(elapsed, Quantity) or elapsed.dimension != TIME
            or not math.isfinite(elapsed.magnitude) or elapsed.magnitude < 0):
        raise ValueError("elapsed must be a finite nonnegative time quantity")
    return elapsed.magnitude


def coordination_transition_plan(project, source, event, elapsed):
    """Evaluate a declared transition without sending events or changing a project."""
    validate_coordination_phases(project)
    if source not in {p.name for p in project.coordination_phases}:
        raise ValueError("unknown coordination phase")
    seconds = _elapsed_seconds(elapsed)
    transition = next((t for t in project.coordination_transitions if t.source == source and t.event == event), None)
    if transition is None:
        return TransitionDecision("unhandled", source, None, 0.)
    remaining = max(0., transition.min_dwell - seconds)
    return TransitionDecision("waiting" if remaining else "ready", source, transition.target, remaining)


def hybrid_transition_plan(view, source, event, elapsed):
    """Describe connector changes for a declared mode transition without executing them."""
    modes = {m.name: m for m in view.modes}
    if source not in modes:
        raise ValueError("unknown hybrid mode")
    seconds = _elapsed_seconds(elapsed)
    transition = next((t for t in view.transitions if t.source == source and t.event == event), None)
    if transition is None:
        return TransitionDecision("unhandled", source, None, 0.)
    dwell = transition.min_dwell.magnitude if transition.min_dwell else 0.
    remaining = max(0., dwell - seconds)
    before = set(modes[source].connections or ())
    after = set(modes[transition.target].connections or ())
    return TransitionDecision("waiting" if remaining else "ready", source, transition.target, remaining,
                              tuple(sorted(before - after)), tuple(sorted(after - before)))


def parse_coordination_phase(block):
    """Parse a project-scoped coordination phase or transition."""
    from stacc.rss.ast_nodes import NumberValue
    from stacc.rss.units import UnitError, require_dimension

    def fail(message, key=None):
        raise RSSModelError(message, code="RSS-COORDINATION",
                            span=block.property_spans.get(key, block.span))

    if not block.label or block.children or block.uses or block.var_decls or block.selector:
        fail(f"{block.name} requires a name and scalar properties")
    p = block.properties

    def name(key):
        if not isinstance(p.get(key), str) or not p[key]:
            fail(f"{block.name} requires a name for {key}", key)
        return str(p[key])

    if block.name == "coordination_phase":
        if set(p) != {"group", "initial"} or p["initial"] not in ("true", "false", True, False):
            fail("coordination_phase requires group and boolean initial")
        return CoordinationPhase(block.label, name("group"), p["initial"] in ("true", True))
    if block.name == "coordination_transition":
        if set(p) != {"source", "target", "event", "min_dwell"}:
            fail("coordination_transition requires source, target, event and min_dwell")
        dwell = p["min_dwell"]
        if not isinstance(dwell, NumberValue) or not dwell.unit:
            fail("min_dwell requires a time unit", "min_dwell")
        try:
            seconds = require_dimension(dwell.value, dwell.unit, TIME, field="min_dwell").magnitude
        except UnitError as exc:
            fail(str(exc), "min_dwell")
        return CoordinationTransition(block.label, name("source"), name("target"), name("event"), seconds)
    fail("unknown coordination phase declaration")


def validate_coordination_phases(project, spans=None):
    """Validate a deterministic, reachable project coordination state graph."""
    spans = spans or {}

    def fail(kind, name, message):
        raise RSSModelError(message, code="RSS-COORDINATION", span=spans.get((kind, name)))

    def index(items, kind):
        result = {}
        for item in items:
            if not isinstance(item.name, str) or not item.name or item.name in result:
                fail(kind, "", f"{kind} requires unique nonempty names")
            result[item.name] = item
        return result

    phases = index(project.coordination_phases, "coordination_phase")
    transitions = index(project.coordination_transitions, "coordination_transition")
    groups = {g.name for g in project.coordination_groups}
    if not phases:
        if transitions:
            fail("coordination_transition", next(iter(transitions)), "transitions require coordination phases")
        return
    for phase in phases.values():
        if not isinstance(phase.group, str) or phase.group not in groups or type(phase.initial) is not bool:
            fail("coordination_phase", phase.name, "phase requires a known group and boolean initial")
    initial = [p.name for p in phases.values() if p.initial]
    if len(initial) != 1:
        fail("coordination_phase", next(iter(phases)), "exactly one coordination phase must be initial")
    events, edges = set(), {name: set() for name in phases}
    for transition in transitions.values():
        if (not isinstance(transition.source, str) or not isinstance(transition.target, str)
                or transition.source not in phases or transition.target not in phases
                or transition.source == transition.target):
            fail("coordination_transition", transition.name, "transition requires distinct known phases")
        if (not isinstance(transition.event, str) or not transition.event
                or (transition.source, transition.event) in events):
            fail("coordination_transition", transition.name, "transition event must be unique per source")
        if type(transition.min_dwell) not in (int, float) or not math.isfinite(transition.min_dwell) or transition.min_dwell < 0:
            fail("coordination_transition", transition.name, "min_dwell must be finite and nonnegative")
        events.add((transition.source, transition.event))
        edges[transition.source].add(transition.target)
    reached, pending = set(), list(initial)
    while pending:
        current = pending.pop()
        if current not in reached:
            reached.add(current)
            pending.extend(edges[current] - reached)
    for name in phases.keys() - reached:
        fail("coordination_phase", name, f"coordination phase {name!r} is unreachable")

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


@dataclass(frozen=True)
class HybridMode:
    name: str
    mobility: Tuple[str, ...]
    actuators: Tuple[str, ...]
    initial: Optional[bool]
    connections: Optional[Tuple[str, ...]] = None


@dataclass(frozen=True)
class ModeTransition:
    name: str
    source: str
    target: str
    event: str
    min_dwell: Optional[Quantity]


@dataclass(frozen=True)
class ModularInterface:
    name: str
    frame: str
    standard: str
    polarity: str
    latch: str
    max_force: Quantity
    max_torque: Quantity
    protocol: Optional[str]
    voltage: Optional[Quantity]
    current_limit: Optional[Quantity]


@dataclass(frozen=True)
class ModuleConnection:
    name: str
    parent: str
    child: str
    origin: tuple


@dataclass(frozen=True)
class CoordinationView:
    modes: Tuple[HybridMode, ...]
    transitions: Tuple[ModeTransition, ...]
    interfaces: Tuple[ModularInterface, ...]
    connections: Tuple[ModuleConnection, ...]


def coordination_views(model: "RobotModel") -> CoordinationView:
    """Validate declarations and expose their typed, source-preserving values."""
    if model.rss_version != "2.0":
        return CoordinationView((), (), (), ())
    from stacc.rss.model import _reference_values, _symbol_or_text, _walk

    kinds = ("hybrid_mode", "mode_transition", "modular_interface", "module_connection")
    groups = {kind: {} for kind in kinds}
    top_level = {id(e) for e in model.elements}
    for element in _walk(model.elements):
        if element.kind not in groups:
            continue
        if id(element) not in top_level:
            fail(element, f"{element.kind} must be declared at robot scope")
        if not element.name or element.name in groups[element.kind]:
            fail(element, f"{element.kind} requires a unique name")
        if element.children:
            fail(element, f"{element.kind} cannot contain child blocks")
        groups[element.kind][element.name] = element

    def refs(element, key, known, required=False):
        if key not in element.properties:
            if required:
                fail(element, f"{element.kind} requires {key}", key)
            return ()
        values = _reference_values(element.properties[key], span=element.property_spans.get(key, element.span))
        if not values or len(set(values)) != len(values):
            fail(element, f"{element.kind} {key} requires distinct references", key)
        for value in values:
            if value not in known:
                fail(element, f"{element.kind} references unknown {key} {value!r}", key)
        return values

    mobility = {s.name for s in model.mobility_systems if s.name}
    actuators = {a.name for a in model.actuators if a.name}
    frames = {"world"} | {f.name for f in model.frames} | {l.name for l in model.links}
    modes, transitions, interfaces, connections = [], [], [], []
    for name, e in groups["hybrid_mode"].items():
        fields(e, {"mobility", "actuators", "initial", "connections"})
        initial = None
        if "initial" in e.properties:
            raw = e.properties["initial"]
            value = _symbol_or_text(raw)
            if type(raw) is bool:
                initial = raw
            elif value in {"true", "false"}:
                initial = value == "true"
            else:
                fail(e, "hybrid_mode initial must be boolean", "initial")
        mode_connections = None
        if "connections" in e.properties:
            mode_connections = (() if e.properties["connections"] == () else
                                refs(e, "connections", groups["module_connection"]))
        modes.append(HybridMode(name, refs(e, "mobility", mobility, True),
                                refs(e, "actuators", actuators), initial, mode_connections))
    if modes and sum(m.initial is True for m in modes) != 1:
        fail(next(iter(groups["hybrid_mode"].values())), "hybrid modes require exactly one initial mode", "initial")

    events = set()
    for name, e in groups["mode_transition"].items():
        fields(e, {"source", "target", "event", "min_dwell"})
        source = reference(e, "source", groups["hybrid_mode"])
        target = reference(e, "target", groups["hybrid_mode"])
        event = text(e, "event")
        if source == target:
            fail(e, "mode_transition source and target must differ", "target")
        if (source, event) in events:
            fail(e, "mode_transition event must be unique for each source", "event")
        events.add((source, event))
        dwell = number(e, "min_dwell", TIME, nonnegative=True) if "min_dwell" in e.properties else None
        transitions.append(ModeTransition(name, source, target, event, dwell))
    if modes:
        reached = {next(m.name for m in modes if m.initial)}
        while True:
            expanded = reached | {t.target for t in transitions if t.source in reached}
            if expanded == reached:
                break
            reached = expanded
        for name in groups["hybrid_mode"]:
            if name not in reached:
                fail(groups["hybrid_mode"][name], f"hybrid_mode {name!r} is unreachable from the initial mode")

    for name, e in groups["modular_interface"].items():
        fields(e, {"frame", "standard", "polarity", "latch", "max_force", "max_torque",
                   "protocol", "voltage", "current_limit"})
        frame = reference(e, "frame", frames)
        standard = text(e, "standard")
        polarity = text(e, "polarity", ("male", "female", "neutral"))
        latch = text(e, "latch", ("fixed", "releasable"))
        electrical = {"protocol", "voltage", "current_limit"} & set(e.properties)
        if electrical and len(electrical) != 3:
            fail(e, "electrical connector requires protocol, voltage and current_limit")
        protocol = text(e, "protocol") if electrical else None
        voltage = number(e, "voltage", VOLTAGE, positive=True) if electrical else None
        current = number(e, "current_limit", CURRENT, positive=True) if electrical else None
        interfaces.append(ModularInterface(name, frame, standard, polarity, latch,
            number(e, "max_force", FORCE, positive=True), number(e, "max_torque", TORQUE, positive=True),
            protocol, voltage, current))

    by_name = {i.name: i for i in interfaces}
    occupied = set()
    scoped = any(m.connections is not None for m in modes)
    if scoped and any(m.connections is None for m in modes):
        fail(next(iter(groups["hybrid_mode"].values())), "all hybrid modes must declare connections when reconfiguring")
    active_sets = [set(m.connections) for m in modes] if scoped else None
    if scoped and set().union(*active_sets) != set(groups["module_connection"]):
        fail(next(iter(groups["hybrid_mode"].values())), "every module_connection must be active in a hybrid mode")
    for name, e in groups["module_connection"].items():
        fields(e, {"parent", "child", "origin"})
        parent = reference(e, "parent", by_name)
        child = reference(e, "child", by_name)
        a, b = by_name[parent], by_name[child]
        if parent == child or a.frame == b.frame:
            fail(e, "module_connection requires distinct interfaces on distinct frames", "child")
        if scoped:
            for active in active_sets:
                if name not in active:
                    continue
                for other in connections:
                    if other.name in active and {parent, child} & {other.parent, other.child}:
                        fail(e, "modular interface is already connected in a hybrid mode", "child")
            if a.latch == "fixed" or b.latch == "fixed":
                if any(name not in active for active in active_sets):
                    fail(e, "fixed modular connections cannot be released", "child")
        elif parent in occupied or child in occupied:
            fail(e, "modular interface is already connected", "child")
        if a.standard != b.standard or a.latch != b.latch:
            fail(e, "modular interface standard or latch mismatch", "child")
        if (a.polarity, b.polarity) not in {("male", "female"), ("female", "male"), ("neutral", "neutral")}:
            fail(e, "modular interface polarity mismatch", "child")
        if a.protocol != b.protocol or (a.voltage is None) != (b.voltage is None) or (
            a.voltage is not None and abs(a.voltage.magnitude - b.voltage.magnitude) > 1e-9
        ):
            fail(e, "modular interface electrical mismatch", "child")
        origin = e.properties.get("origin")
        if not isinstance(origin, tuple) or len(origin) != 6:
            fail(e, "module_connection requires an explicit six-value origin", "origin")
        occupied.update((parent, child))
        connections.append(ModuleConnection(name, parent, child, origin))
    return CoordinationView(tuple(modes), tuple(transitions), tuple(interfaces), tuple(connections))
