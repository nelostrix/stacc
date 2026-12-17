"""Independent source-to-model checks for hybrid modes and modular connectors."""
import json
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, validate_source, validation_diagnostic
from stacc.rss.coordination_contracts import coordination_views

FIXTURES = Path(__file__).parent / "fixtures" / "rss_coordination_contracts"


def load(path):
    return validate_source(path.read_text(encoding="utf-8"), file=str(path))


def test_hybrid_modular_source_semantics_and_reload():
    model = load(FIXTURES / "positive" / "hybrid_dock.rss")
    view = coordination_views(model)
    assert [(m.name, m.mobility, m.initial) for m in view.modes] == [
        ("rolling", ("ground",), True), ("flying", ("lift",), False)]
    assert [m.actuators for m in view.modes] == [("wheel_motor",), ("lift_motor",)]
    assert [(t.source, t.target, t.event) for t in view.transitions] == [
        ("rolling", "flying", "takeoff_requested"), ("flying", "rolling", "landed")]
    assert view.transitions[0].min_dwell.magnitude == pytest.approx(0.5)
    chassis, tool = view.interfaces
    assert (chassis.standard, chassis.polarity, tool.polarity) == ("dock-v1", "female", "male")
    assert chassis.max_force.magnitude == 100
    assert tool.max_torque.magnitude == 6
    assert tool.voltage.magnitude == 24
    assert tool.current_limit.magnitude == 5
    connection, = view.connections
    assert (connection.parent, connection.child) == ("chassis_port", "tool_port")
    assert connection.origin[2].magnitude == pytest.approx(0.02)
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert coordination_views(restored) == view


@pytest.mark.parametrize(("name", "message"), [
    ("unknown_mobility", "unknown mobility"),
    ("unreachable_mode", "unreachable"),
    ("duplicate_initial", "exactly one initial"),
    ("connector_polarity", "polarity mismatch"),
    ("connector_voltage", "electrical mismatch"),
    ("connector_units", "compatible units"),
    ("duplicate_event", "event must be unique"),
    ("missing_origin", "explicit six-value origin"),
    ("duplicate_connection", "already connected"),
    ("partial_electrical", "requires protocol, voltage and current_limit"),
    ("negative_dwell", "invalid magnitude"),
    ("unknown_actuator", "unknown actuators"),
])
def test_invalid_coordination_is_source_located(name, message):
    path = FIXTURES / "negative" / f"{name}.rss"
    with pytest.raises(RSSModelError, match=message) as caught:
        load(path)
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["file"] == str(path)
    assert diagnostic["line"] > 0
    assert diagnostic["col"] > 0


def test_passive_neutral_connector_preserves_unspecified_electrical_fields():
    model = load(FIXTURES / "positive" / "mechanical_only.rss")
    view = coordination_views(model)
    assert not view.modes
    assert view.interfaces[0].polarity == "neutral"
    assert view.interfaces[0].voltage is None
    assert view.interfaces[1].current_limit is None
    assert view.connections[0].origin[2].magnitude == 0
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert coordination_views(restored) == view


def test_reload_revalidates_connector_compatibility():
    model = load(FIXTURES / "positive" / "hybrid_dock.rss")
    record = model.to_dict()
    child = next(e for e in record["elements"] if e["kind"] == "modular_interface" and e["name"] == "tool_port")
    child["properties"]["polarity"]["value"] = "female"
    with pytest.raises(RSSModelError, match="polarity mismatch"):
        RobotModel.from_dict(record)
