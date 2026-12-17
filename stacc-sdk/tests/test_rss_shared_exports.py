"""Shared package exports must resolve to the validated domain APIs."""

import stacc.rss as rss
from stacc.rss import mobility_physics, power_budget
from stacc.rss.coordination_contracts import coordination_views
from stacc.rss.motor_curves import motor_curves
from stacc.rss.scenario_model import scenario_views


def test_shared_exports_resolve():
    assert rss.mobility_physics_views is mobility_physics.mobility_physics_views
    assert rss.contact_wrench is mobility_physics.contact_wrench
    assert rss.power_budget_views is power_budget.power_budget_views
    assert rss.motor_curve_views is motor_curves
    assert rss.coordination_views is coordination_views
    assert rss.scenario_views is scenario_views
    assert all(name in rss.__all__ for name in (
        "mobility_physics_views", "contact_wrench", "power_budget_views",
        "motor_curve_views", "coordination_views", "scenario_views",
    ))
