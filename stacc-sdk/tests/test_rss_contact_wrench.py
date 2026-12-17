"""Independent planar wrench and numeric-range checks."""
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, validate_source
from stacc.rss.mobility_physics import contact_wrench, mobility_physics_views

SOURCE = (Path(__file__).parent / "fixtures/rss_physics/powered_drive.rss").read_text()


def physics(source):
    return mobility_physics_views(validate_source(source))[0]


def test_wrench_uses_contact_basis_and_moment_arm():
    source = SOURCE.replace("direction: [1, 0, 0]", "direction: [0, 1, 0]", 1)
    source = source.replace("slip_fraction: 0;\n        }", "slip_fraction: 0; tangential_force: [10N, 0N];\n        }", 1)
    model = validate_source(source)
    view = mobility_physics_views(RobotModel.from_dict(model.to_dict()))[0]
    wrench = contact_wrench(view)
    assert [wrench.force_x.magnitude, wrench.force_y.magnitude, wrench.yaw_torque.magnitude] == pytest.approx(
        [-30, 30, 8.75]
    )


def test_missing_force_is_not_assumed_zero():
    with pytest.raises(ValueError, match="no declared tangential_force"):
        contact_wrench(physics(SOURCE))


@pytest.mark.parametrize(("before", "after", "message"), [
    ("friction: 0.5; normal_load: 100N", "friction: 1e200; normal_load: 1e200N", "friction capacity"),
    ("voltage: 24V; current_limit: 10A", "voltage: 1e200V; current_limit: 1e200A", "voltage times current"),
])
def test_derived_limits_must_be_finite(before, after, message):
    with pytest.raises(RSSModelError, match=message):
        validate_source(SOURCE.replace(before, after), file="range.rss")
