"""Declarative interface bindings and rated constant-load battery intervals.

The lifecycle is an initial model state only. No driver or controller is run.
Each cycle is an independent initial-value problem with explicit parameters.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from stacc.rss.power_budget import _fail, _fields, _number, _text, power_budget_views
from stacc.rss.units import (
    CURRENT, DIMENSIONLESS, ELECTRICAL_RESISTANCE, ENERGY, FREQUENCY,
    HEAT_CAPACITY, POWER, TEMPERATURE, TIME, VOLTAGE, Quantity,
)


@dataclass(frozen=True)
class ControllerMapping:
    name: str
    commands: tuple[str, ...]
    states: tuple[str, ...]
    sample_rate: Quantity
    lifecycle: str
    bus: str | None


def controller_mappings(model) -> tuple[ControllerMapping, ...]:
    """One owner per command channel. Multiple readers may share state."""
    if model.rss_version != "2.0":
        return ()
    from stacc.rss.model import _symbol_or_text
    interfaces = {e.name: e for e in model.interfaces}
    owners, result = {}, []
    for e in model.elements:
        if e.kind != "controller_mapping":
            continue
        _fields(e, {"commands", "states", "sample_rate", "lifecycle", "bus"})
        if not e.name or e.children:
            _fail(e, "", "controller_mapping requires a named leaf", "RSS-EQUIPMENT")
        rate = _number(e, "sample_rate", FREQUENCY, positive=True)
        lifecycle = _text(e, "lifecycle")
        if lifecycle not in {"active", "inactive", "unconfigured"}:
            _fail(e, "lifecycle", "expected active, inactive or unconfigured", "RSS-EQUIPMENT")
        bus = _text(e, "bus") if "bus" in e.properties else None
        if bus and (bus not in interfaces or interfaces[bus].kind != "bus"):
            _fail(e, "bus", f"unknown bus {bus!r}", "RSS-REFERENCE")
        channels = {}
        for key, kind in (("commands", "command_interface"), ("states", "state_interface")):
            values = e.properties.get(key)
            if not isinstance(values, tuple) or not values:
                _fail(e, key, f"{key} must be a nonempty list of {kind} names", "RSS-EQUIPMENT")
            names = tuple(map(_symbol_or_text, values))
            for name in names:
                target = interfaces.get(name)
                if not name or target is None or target.kind != kind:
                    _fail(e, key, f"unknown {kind} {name!r}", "RSS-REFERENCE")
                limit = target.properties.get("sample_rate")
                if limit is not None and rate.magnitude > limit.magnitude:
                    _fail(e, "sample_rate", f"controller rate exceeds {name!r} sample_rate", "RSS-BOUNDS")
                if key == "commands":
                    if name in owners:
                        _fail(e, key, f"command {name!r} already owned by {owners[name]!r}", "RSS-EQUIPMENT")
                    owners[name] = e.name
            if len(set(names)) != len(names):
                _fail(e, key, f"duplicate {kind} in {key}", "RSS-REFERENCE")
            channels[key] = names
        result.append(ControllerMapping(e.name, channels["commands"], channels["states"], rate, lifecycle, bus))
    return tuple(result)


@dataclass(frozen=True)
class PowerInterval:
    name: str
    budget: str
    duration: Quantity
    demand: Quantity
    current: Quantity
    voltage: Quantity
    temperature: Quantity
    remaining_energy: Quantity


@dataclass(frozen=True)
class PowerCycle:
    name: str
    source: str
    internal_resistance: Quantity
    heat_capacity: Quantity
    cooling_time: Quantity
    ambient_temperature: Quantity
    initial_temperature: Quantity
    intervals: tuple[PowerInterval, ...]


def power_cycles(model, *, budgets=None) -> tuple[PowerCycle, ...]:
    """Check low-current operating points, energy and lumped thermal limits.

    Nominal voltage is constant open-circuit voltage. Reserve is headroom,
    never consumed. Heat is I²R only. A separate efficiency or energy model
    would double-count losses or give incompatible initial conditions.
    """
    if model.rss_version != "2.0":
        return ()
    scenarios = {b.name: b for b in (power_budget_views(model) if budgets is None else budgets)}
    sources = {e.name: e for e in model.power_sources}
    devices = {("sensor", e.name): e for e in model.sensors}
    devices.update({("actuator", e.name): e for e in model.actuators})
    result = []
    for cycle in model.elements:
        if cycle.kind != "power_cycle":
            continue
        _fields(cycle, {"source", "internal_resistance", "heat_capacity", "cooling_time",
                        "ambient_temperature", "initial_temperature"})
        if not cycle.name or not cycle.children:
            _fail(cycle, "", "power_cycle requires a name and at least one power_interval")
        source_name = _text(cycle, "source")
        source = sources.get(source_name)
        if source is None:
            _fail(cycle, "source", f"unknown power source {source_name!r}", "RSS-REFERENCE")
        if {"energy", "efficiency"} & source.properties.keys():
            _fail(cycle, "source", "power_cycle uses energy_capacity, state_of_charge and resistive losses only")
        nominal = _number(source, "voltage", VOLTAGE, positive=True).magnitude
        limit = _number(source, "current_limit", CURRENT, positive=True).magnitude
        vmin = _number(source, "min_voltage", VOLTAGE, positive=True).magnitude
        tmax = _number(source, "max_temperature", TEMPERATURE, positive=True).magnitude
        tmin = (_number(source, "min_temperature", TEMPERATURE).magnitude
                if "min_temperature" in source.properties else 0.0)
        energy = (_number(source, "energy_capacity", ENERGY, positive=True).magnitude
                  * _number(source, "state_of_charge", DIMENSIONLESS, maximum=1).magnitude)
        resistance = _number(cycle, "internal_resistance", ELECTRICAL_RESISTANCE)
        capacity = _number(cycle, "heat_capacity", HEAT_CAPACITY, positive=True)
        tau = _number(cycle, "cooling_time", TIME, positive=True)
        ambient = _number(cycle, "ambient_temperature", TEMPERATURE)
        initial = _number(cycle, "initial_temperature", TEMPERATURE)
        temp = initial.magnitude
        if not tmin <= temp <= tmax:
            _fail(cycle, "initial_temperature", "initial temperature outside source ratings")
        intervals, seen = [], set()
        for entry in cycle.children:
            if entry.kind != "power_interval" or entry.children or not entry.name or entry.name in seen:
                _fail(entry, "", "expected uniquely named power_interval leaves", "RSS-CHILD")
            seen.add(entry.name)
            _fields(entry, {"budget", "duration"})
            duration = _number(entry, "duration", TIME, positive=True)
            budget = scenarios.get(_text(entry, "budget"))
            if budget is None or budget.source != source_name:
                _fail(entry, "budget", "expected a power_budget for this source", "RSS-REFERENCE")
            demand = sum(load.demand.magnitude for load in budget.loads)
            disc = nominal * nominal - 4 * resistance.magnitude * demand
            if not math.isfinite(disc) or disc < 0:
                _fail(entry, "budget", "no finite real constant-power operating point")
            # Equivalent to the smaller root, including the ideal R=0 case.
            voltage = (nominal + math.sqrt(disc)) / 2
            if voltage <= 0:
                _fail(entry, "budget", "terminal voltage is below the finite operating range")
            current = demand / voltage
            if not math.isfinite(current) or not math.isfinite(voltage) or current > limit or voltage < vmin:
                _fail(entry, "budget", "operating point violates source current or voltage limits")
            for load in budget.loads:
                device = devices.get((load.target_kind, load.target))
                minimum = device.properties.get("min_voltage") if device else None
                if minimum and load.demand.magnitude > 0 and voltage < minimum.magnitude:
                    _fail(entry, "budget", f"terminal voltage below {load.target!r} min_voltage")
            energy -= nominal * current * duration.magnitude
            heat = current * resistance.magnitude * current
            equilibrium = ambient.magnitude + heat * tau.magnitude / capacity.magnitude
            temp += (equilibrium - temp) * -math.expm1(-duration.magnitude / tau.magnitude)
            if not math.isfinite(energy) or energy < 0:
                _fail(entry, "duration", "power interval exhausts source energy")
            if not tmin <= temp <= tmax:
                _fail(entry, "duration", "power interval violates source temperature limits")
            intervals.append(PowerInterval(entry.name, budget.name, duration, Quantity(demand, POWER),
                                           Quantity(current, CURRENT), Quantity(voltage, VOLTAGE),
                                           Quantity(temp, TEMPERATURE), Quantity(energy, ENERGY)))
        result.append(PowerCycle(cycle.name, source_name, resistance, capacity, tau, ambient, initial,
                                 tuple(intervals)))
    return tuple(result)
