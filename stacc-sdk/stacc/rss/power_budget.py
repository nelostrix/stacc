"""Explicit simultaneous electrical load scenarios for RSS 2.0.

Each budget is an independent scenario. Fractions describe coincident draw,
not time-averaged duty cycles. No motor efficiency or battery discharge curve
is inferred.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from stacc.rss.errors import RSSModelError
from stacc.rss.units import DIMENSIONLESS, POWER, Quantity


@dataclass(frozen=True)
class BudgetLoad:
    name: str
    target_kind: str
    target: str
    drive: str | None
    full_power: Quantity
    fraction: Quantity

    @property
    def demand(self):
        return Quantity(self.full_power.magnitude * self.fraction.magnitude, POWER)


@dataclass(frozen=True)
class PowerBudget:
    name: str
    source: str
    capacity: Quantity
    reserve: Quantity
    loads: tuple[BudgetLoad, ...]

    @property
    def total(self):
        return Quantity(self.reserve.magnitude + sum(load.demand.magnitude for load in self.loads), POWER)

    @property
    def headroom(self):
        return Quantity(self.capacity.magnitude - self.total.magnitude, POWER)


def _fail(element, key, message, code="RSS-POWER-BUDGET"):
    raise RSSModelError(message, span=element.property_spans.get(key, element.span), code=code)


def _fields(element, allowed):
    for key in element.properties:
        if key not in allowed:
            _fail(element, key, f"unknown {element.kind} field {key!r}", "RSS-UNKNOWN-FIELD")


def _text(element, key):
    from stacc.rss.model import _symbol_or_text
    value = _symbol_or_text(element.properties.get(key))
    if not value:
        _fail(element, key, f"{element.kind} requires {key}", "RSS-REFERENCE")
    return value


def _number(element, key, dimension, minimum=0, maximum=None, positive=False):
    value = element.properties.get(key)
    if not isinstance(value, Quantity) or value.dimension != dimension or not math.isfinite(value.magnitude):
        _fail(element, key, f"{element.kind} {key} requires compatible units", "RSS-UNIT")
    if value.magnitude < minimum or positive and value.magnitude <= 0 or maximum is not None and value.magnitude > maximum:
        _fail(element, key, f"{element.kind} {key} is outside its physical bounds", "RSS-BOUNDS")
    return value


def power_budget_views(model):
    """Validate named simultaneous budgets using explicitly declared source ratings."""
    if model.rss_version != "2.0":
        return ()
    from stacc.rss.model import _symbol_or_text
    from stacc.rss.units import CURRENT, VOLTAGE
    from stacc.rss.mobility_model import mobility_views

    sources = {e.name: e for e in model.power_sources}
    targets = {"sensor": {e.name: e for e in model.sensors},
               "actuator": {e.name: e for e in model.actuators}}
    drives = {d.name: {p.name for p in d.propulsors} for d in mobility_views(model)}
    budgets, names = [], set()
    for element in model.elements:
        if element.kind != "power_budget":
            continue
        if not element.name or element.name in names:
            _fail(element, "", "power_budget requires a unique name", "RSS-REFERENCE")
        names.add(element.name)
        _fields(element, {"source", "reserve"})
        source_name = _text(element, "source")
        source = sources.get(source_name)
        if source is None:
            _fail(element, "source", f"unknown power source {source_name!r}", "RSS-REFERENCE")
        ratings = []
        if "power" in source.properties:
            ratings.append(_number(source, "power", POWER, positive=True).magnitude)
        if "voltage" in source.properties and "current_limit" in source.properties:
            voltage = _number(source, "voltage", VOLTAGE, positive=True).magnitude
            current = _number(source, "current_limit", CURRENT, positive=True).magnitude
            electrical_limit = voltage * current
            if not math.isfinite(electrical_limit):
                _fail(source, "current_limit", "voltage times current limit exceeds finite numeric range")
            ratings.append(electrical_limit)
        if not ratings:
            _fail(element, "source", "budget source requires a power rating or nominal voltage and current limit")
        capacity = Quantity(min(ratings), POWER)
        reserve = _number(element, "reserve", POWER) if "reserve" in element.properties else Quantity(0.0, POWER)
        loads, used, load_names = [], set(), set()
        for child in element.children:
            if child.kind != "power_load" or not child.name or child.name in load_names or child.children:
                _fail(child, "", "expected a uniquely named power_load leaf", "RSS-CHILD")
            load_names.add(child.name)
            _fields(child, {"sensor", "actuator", "drive", "propulsor", "power", "fraction"})
            kinds = [k for k in ("sensor", "actuator", "propulsor") if k in child.properties]
            if len(kinds) != 1:
                _fail(child, "", "power_load requires exactly one sensor, actuator or propulsor", "RSS-REFERENCE")
            kind = kinds[0]
            target = _text(child, kind)
            drive = None
            if kind == "propulsor":
                drive = _text(child, "drive")
                if target not in drives.get(drive, set()):
                    _fail(child, "propulsor", f"unknown propulsor {target!r} in drive {drive!r}", "RSS-REFERENCE")
                power = _number(child, "power", POWER, positive=True)
            else:
                if "drive" in child.properties or "power" in child.properties:
                    _fail(child, "power" if "power" in child.properties else "drive",
                          "sensor and actuator loads use their declared required_power")
                device = targets[kind].get(target)
                if device is None:
                    _fail(child, kind, f"unknown {kind} {target!r}", "RSS-REFERENCE")
                if _symbol_or_text(device.properties.get("power_source")) != source_name:
                    _fail(child, kind, f"{kind} {target!r} must reference source {source_name!r}", "RSS-REFERENCE")
                power = _number(device, "required_power", POWER, positive=True)
            identity = (kind, drive, target)
            if identity in used:
                _fail(child, kind, f"duplicate load for {target!r}", "RSS-REFERENCE")
            used.add(identity)
            fraction = _number(child, "fraction", DIMENSIONLESS, maximum=1)
            loads.append(BudgetLoad(child.name, kind, target, drive, power, fraction))
        if not loads:
            _fail(element, "", "power_budget requires at least one power_load")
        budget = PowerBudget(element.name, source_name, capacity, reserve, tuple(loads))
        if not math.isfinite(budget.total.magnitude):
            _fail(element, "source", "simultaneous demand exceeds finite numeric range")
        if budget.total.magnitude > capacity.magnitude + 1e-9 * max(1.0, capacity.magnitude):
            _fail(element, "source", f"simultaneous demand {budget.total.magnitude:g} W exceeds "
                  f"source {source_name!r} capacity {capacity.magnitude:g} W")
        budgets.append(budget)
    return tuple(budgets)
