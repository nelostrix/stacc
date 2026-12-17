"""Equipment validation through the public model and serialization APIs."""
import json
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, validate_source, validation_diagnostic

FIXTURES = Path(__file__).parent / "fixtures" / "equipment"


def load(name):
    path = FIXTURES / name
    return validate_source(path.read_text(), file=str(path))


def test_equipment_combination_round_trip():
    model = load("servo_station.rss")
    assert len(model.sensors) == len(model.actuators) == len(model.transmissions) == 1
    assert len(model.power_sources) == 1
    assert len(model.interfaces) == 3
    record = json.loads(json.dumps(model.to_dict()))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert model.sensors[0].children[1].properties["stddev"].source_unit == "deg"


@pytest.mark.parametrize("name, line, message", [
    ("invalid_units.rss", 6, "units"),
    ("missing_reference.rss", 5, "absent"),
    ("conflicting_interfaces.rss", 7, "conflicting interface"),
])
def test_invalid_equipment_is_source_located(name, line, message):
    with pytest.raises(RSSModelError) as caught:
        load(name)
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["file"] == str(FIXTURES / name)
    assert diagnostic["line"] == line
    assert diagnostic["col"] > 0
    assert message in diagnostic["message"]


@pytest.mark.parametrize("old,new,message", [
    ("peak_torque: 8Nm", "peak_torque: 2Nm", "peak_torque"),
    ("efficiency: 0.95", "efficiency: 1.2", "efficiency"),
    ("max_voltage: 28V", "max_voltage: 19V", "max_voltage"),
    ("unit: rad; min:", "unit: m; min:", "joint coordinate"),
    ("stddev: 0.1deg", "stddev: 0.1m", "noise unit"),
    ("input: shoulder_drive", "input: missing", "actuator"),
    ("sample_rate: 30Hz", "sample_rate: 0Hz", "zero"),
    ("required_power: 100W", "required_power: 500W", "supply rating"),
    ("min_voltage: 20V", "min_voltage: 25V", "supply voltage"),
])
def test_physical_and_reference_constraints(old, new, message):
    path = FIXTURES / "servo_station.rss"
    source = path.read_text()
    assert old in source
    with pytest.raises(RSSModelError) as caught:
        validate_source(source.replace(old, new), file=str(path))
    assert message in str(caught.value)
    assert caught.value.span is not None


def test_serialized_model_is_revalidated():
    record = load("servo_station.rss").to_dict()
    def edit(elements):
        for element in elements:
            if element["kind"] == "command_interface":
                element["properties"]["unit"] = "m"
                return True
            if edit(element["children"]):
                return True
        return False
    assert edit(record["elements"])
    with pytest.raises(RSSModelError):
        RobotModel.from_dict(record)
