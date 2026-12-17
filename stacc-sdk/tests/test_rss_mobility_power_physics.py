"""Independent physical expectations for explicit contact and power scenarios."""
import json
from pathlib import Path

import pytest

from stacc.rss import RobotModel, RSSModelError, validate_source, validation_diagnostic
from stacc.rss.mobility_physics import friction_capacity, mobility_physics_views, rolling_residuals
from stacc.rss.power_budget import power_budget_views
from stacc.rss.units import quantity

PATH = Path(__file__).parent / "fixtures/rss_physics/powered_drive.rss"


def load(source=None):
    return validate_source(PATH.read_text() if source is None else source, file=str(PATH))


def test_contact_equations_and_budget_survive_serialization():
    model = load()
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    physics, = mobility_physics_views(restored)
    assert physics == mobility_physics_views(model)[0]
    assert [c.element for c in physics.contacts] == ["left", "right"]
    assert friction_capacity(physics.contacts[0]).magnitude == pytest.approx(50)
    residuals = rolling_residuals(physics, vx=quantity(0.175, "m/s"), vy=quantity(0, "m/s"),
                                  yaw_rate=quantity(1, "rad/s"),
                                  wheel_speeds={"left": quantity(0, "rad/s"),
                                                "right": quantity(4.375, "rad/s")})
    assert [v.magnitude for pair in residuals.values() for v in pair] == pytest.approx([0, 0, 0, 0])
    budget, = power_budget_views(restored)
    assert budget.capacity.magnitude == pytest.approx(240)
    assert budget.total.magnitude == pytest.approx(200)
    assert budget.headroom.magnitude == pytest.approx(40)
    assert budget.loads[2].demand.magnitude == pytest.approx(75)


def test_slip_and_lateral_velocity_are_explicit():
    source = PATH.read_text().replace("slip_fraction: 0;", "slip_fraction: 0.25;", 1)
    physics, = mobility_physics_views(load(source))
    result = rolling_residuals(physics, vx=quantity(0.12, "m/s"), vy=quantity(0.03, "m/s"),
                               yaw_rate=quantity(0, "rad/s"),
                               wheel_speeds={"left": quantity(2, "rad/s"), "right": quantity(2, "rad/s")})
    assert [v.magnitude for v in result["left"]] == pytest.approx([0, 0.03])
    assert [v.magnitude for v in result["right"]] == pytest.approx([-0.04, 0.03])
    with pytest.raises(ValueError, match="every rolling element"):
        rolling_residuals(physics, vx=quantity(0, "m/s"), vy=quantity(0, "m/s"),
                          yaw_rate=quantity(0, "rad/s"), wheel_speeds={})


@pytest.mark.parametrize(("before", "after", "rule"), [
    ("drive: wheels;", "drive: missing;", "RSS-REFERENCE"),
    ("element: right;", "element: left;", "RSS-REFERENCE"),
    ("position: [0mm, 175mm, 0mm]", "position: [0mm, 175kg, 0mm]", "RSS-UNIT"),
    ("direction: [1, 0, 0]", "direction: [1, 0, 1]", "RSS-PHYSICS"),
    ("slip_fraction: 0;", "slip_fraction: 1.1;", "RSS-BOUNDS"),
    ("[30N, 40N]", "[30N, 41N]", "RSS-PHYSICS"),
    ("source: supply;", "source: absent;", "RSS-REFERENCE"),
    ("fraction: 0.5;", "fraction: 1.1;", "RSS-BOUNDS"),
    ("power: 150W; fraction: 0.5;", "power: 300W; fraction: 0.5;", "RSS-POWER-BUDGET"),
    ("propulsor: rotor_unit;", "propulsor: absent;", "RSS-REFERENCE"),
    ("current_limit: 10A;", "current_limit: 7A;", "RSS-POWER-BUDGET"),
    ("sensor: camera; fraction:", "sensor: absent; fraction:", "RSS-REFERENCE"),
    ("sensor: camera; fraction:", "actuator: motor; fraction:", "RSS-REFERENCE"),
])
def test_invalid_physics_is_source_located(before, after, rule):
    source = PATH.read_text()
    assert before in source
    with pytest.raises(RSSModelError) as caught:
        load(source.replace(before, after, 1))
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["rule"] == rule
    assert diagnostic["file"] == str(PATH)
    assert diagnostic["line"] > 0 and diagnostic["col"] > 0


def test_serialized_loads_are_revalidated():
    record = load().to_dict()
    budget = next(e for e in record["elements"] if e["kind"] == "power_budget")
    budget["children"][2]["properties"]["power"]["magnitude"] = 1000
    with pytest.raises(RSSModelError, match="simultaneous demand"):
        RobotModel.from_dict(record)
