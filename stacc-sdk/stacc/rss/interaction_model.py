"""Coupled RSS 2.0 design checks at declared operating points, without a runtime."""
from __future__ import annotations

from dataclasses import dataclass
import math

from stacc.rss.domain_fields import number, reference, text
from stacc.rss.errors import RSSModelError
from stacc.rss.units import (
    ANGLE, ANGULAR_SPEED, AREA, DIMENSIONLESS, ENERGY, FORCE, LENGTH, LINEAR_DAMPING,
    LINEAR_SPEED, LINEAR_STIFFNESS, POWER, PRESSURE, ROTATIONAL_DAMPING,
    ROTATIONAL_STIFFNESS, TEMPERATURE, TORQUE, Quantity,
)


# Shared with the authoring catalog. Attachment quantities use the referenced
# joint basis. The angular case uses an explicit lever to obtain the pad force.
BELT_COLUMNS = {"path": (LENGTH, LENGTH), "profile": (LENGTH, PRESSURE, PRESSURE)}
ATTACHMENT_DIMENSIONS = {
    "prismatic": (LENGTH, LINEAR_SPEED, LINEAR_STIFFNESS, LINEAR_DAMPING, FORCE),
    "revolute": (ANGLE, ANGULAR_SPEED, ROTATIONAL_STIFFNESS, ROTATIONAL_DAMPING, TORQUE),
    "continuous": (ANGLE, ANGULAR_SPEED, ROTATIONAL_STIFFNESS, ROTATIONAL_DAMPING, TORQUE),
}


@dataclass(frozen=True)
class BeltRoute:
    name: str
    drive: str
    track: str
    path: tuple[tuple[Quantity, Quantity], ...]
    profile: tuple[tuple[Quantity, Quantity, Quantity], ...]
    friction: Quantity
    perimeter: Quantity
    normal_force: Quantity
    shear_force: Quantity
    center_of_pressure: Quantity | None


@dataclass(frozen=True)
class AttachmentSample:
    name: str
    coordinate: Quantity
    rate: Quantity
    effort: Quantity
    pressure: Quantity
    elastic_energy: Quantity
    dissipated_power: Quantity


@dataclass(frozen=True)
class CompliantAttachment:
    name: str
    joint: str
    parent: str
    child: str
    neutral: Quantity
    stiffness: Quantity
    damping: Quantity
    lever_arm: Quantity | None
    pad_area: Quantity
    pressure_limit: Quantity
    samples: tuple[AttachmentSample, ...]


@dataclass(frozen=True)
class GearStage:
    name: str
    mesh: str
    input_teeth: int
    output_teeth: int
    efficiency: Quantity


@dataclass(frozen=True)
class GearTrain:
    name: str
    transmission: str
    actuator: str
    joint: str
    stages: tuple[GearStage, ...]
    ratio: Quantity
    efficiency: Quantity


@dataclass(frozen=True)
class DrivePoint:
    name: str
    interval: str
    mode: str | None
    transition: str | None
    shaft_speed: Quantity
    shaft_torque: Quantity
    limiting_temperature: Quantity
    available_torque: Quantity
    electrical_input: Quantity
    output_speed: Quantity
    output_torque: Quantity


@dataclass(frozen=True)
class ThermalDrive:
    name: str
    actuator: str
    cycle: str
    train: str | None
    derate_start: Quantity
    cutoff: Quantity
    points: tuple[DrivePoint, ...]


@dataclass(frozen=True)
class InteractionView:
    belts: tuple[BeltRoute, ...]
    attachments: tuple[CompliantAttachment, ...]
    trains: tuple[GearTrain, ...]
    drives: tuple[ThermalDrive, ...]


def _fail(e, field, message, code="RSS-PHYSICS"):
    raise RSSModelError(f"{e.kind} {e.name!r}: {message}", code=code,
                        span=e.property_spans.get(field, e.span))


def _children(e, kind):
    if not e.name or not e.children:
        _fail(e, "", f"requires a name and at least one {kind}", "RSS-CHILD")
    names = set()
    for child in e.children:
        if child.kind != kind or not child.name or child.name in names or child.children:
            _fail(child, "", f"expected uniquely named {kind} leaves", "RSS-CHILD")
        names.add(child.name)
    return e.children


def _finite(e, field, *values):
    if not all(math.isfinite(v) for v in values):
        _fail(e, field, "calculation exceeds finite numeric range")


def _rows(e, key, dimensions, minimum):
    values = e.properties.get(key)
    if not isinstance(values, tuple) or len(values) < minimum:
        _fail(e, key, f"{key} requires at least {minimum} rows", "RSS-TYPE")
    for row in values:
        if not isinstance(row, tuple) or len(row) != len(dimensions) or any(
            not isinstance(v, Quantity) or v.dimension != dim or not math.isfinite(v.magnitude)
            for v, dim in zip(row, dimensions)
        ):
            _fail(e, key, f"{key} requires {len(dimensions)} finite quantities per row in compatible units", "RSS-UNIT")
    return values


def _belt(e, mobility):
    """Convex pitch polygon in the local XZ plane, contact along the first edge."""
    from stacc.rss.mobility_model import track_pitch_length
    if not e.name or e.children:
        _fail(e, "", "requires a named leaf", "RSS-CHILD")
    drive = reference(e, "drive", mobility)
    tracks = {t.name: t for t in mobility[drive].tracks}
    track = tracks[reference(e, "track", tracks)]
    mu = number(e, "friction", DIMENSIONLESS, nonnegative=True)
    path = _rows(e, "path", BELT_COLUMNS["path"], 3)
    vertices = [(x.magnitude, z.magnitude) for x, z in path]
    length = track.contact_length.magnitude
    if vertices[0] != (0, 0) or vertices[1][1] != 0 or not math.isclose(vertices[1][0], length, rel_tol=1e-12):
        _fail(e, "path", "first edge must run from (0, 0) to (contact_length, 0)")
    # Strictly positive turns plus one winding exclude concave and
    # self-intersecting routes without a quadratic edge-pair search.
    perimeter = 0.0
    turn = 0.0
    for i, (x, z) in enumerate(vertices):
        j = (i + 1) % len(vertices)
        dx, dz = vertices[j][0] - x, vertices[j][1] - z
        perimeter += math.hypot(dx, dz)
        u, v = x - vertices[i-1][0], z - vertices[i-1][1]
        cross, dot = u * dz - v * dx, u * dx + v * dz
        _finite(e, "path", cross, dot)
        if cross <= 0:
            _fail(e, "path", "requires a strictly convex counterclockwise pitch polygon")
        turn += math.atan2(cross, dot)
    if not math.isclose(turn, 2 * math.pi, rel_tol=1e-9):
        _fail(e, "path", "pitch polygon must wind exactly once")
    _finite(e, "path", perimeter)
    if track.shoe_count is not None:
        try:
            pitch = track_pitch_length(track).magnitude
        except (ValueError, OverflowError) as exc:
            _fail(e, "path", str(exc))
        if not math.isclose(perimeter, pitch, rel_tol=1e-9):
            _fail(e, "path", "pitch polygon perimeter disagrees with shoe_pitch times shoe_count")

    profile = _rows(e, "profile", BELT_COLUMNS["profile"], 2)
    if profile[0][0].magnitude != 0 or not math.isclose(profile[-1][0].magnitude, length, rel_tol=1e-12):
        _fail(e, "profile", "profile stations must span zero to contact_length")
    normal = shear = moment = 0.0
    previous = None
    for row in profile:
        x, p, s = (v.magnitude for v in row)
        capacity = mu.magnitude * p
        _finite(e, "profile", capacity)
        if p < 0 or abs(s) > capacity:
            _fail(e, "profile", "require nonnegative pressure and shear within the friction cone")
        if previous is not None:
            x0, p0, s0 = previous
            if x <= x0:
                _fail(e, "profile", "profile stations must be strictly increasing")
            area = (x - x0) * track.width.magnitude
            # Exact zeroth and first moments of the piecewise-linear pressure.
            normal += area * (p0 + p) / 2
            shear += area * (s0 + s) / 2
            moment += area * ((2*x0 + x)*p0 + (x0 + 2*x)*p) / 6
        previous = (x, p, s)
    _finite(e, "profile", normal, shear, moment)
    center = Quantity(moment / normal, LENGTH) if normal > 0 else None
    if center:
        _finite(e, "profile", center.magnitude)
    return BeltRoute(e.name, drive, track.name, path, profile, mu, Quantity(perimeter, LENGTH),
                     Quantity(normal, FORCE), Quantity(shear, FORCE), center)


def _attachment(e, joints):
    """Kelvin–Voigt cuff on a joint. Pressure is the pad-average magnitude."""
    joint = joints[reference(e, "joint", joints)]
    linear = joint.kind == "prismatic"
    if joint.kind not in ATTACHMENT_DIMENSIONS:
        _fail(e, "joint", "requires a prismatic, revolute or continuous joint")
    position_dim, rate_dim, spring_dim, damping_dim, effort_dim = ATTACHMENT_DIMENSIONS[joint.kind]
    if linear and "lever_arm" in e.properties:
        _fail(e, "lever_arm", "a prismatic attachment acts directly on its pad")
    lever = None if linear else number(e, "lever_arm", LENGTH, positive=True)
    k = number(e, "stiffness", spring_dim, positive=True)
    b = number(e, "damping", damping_dim, nonnegative=True)
    area = number(e, "pad_area", AREA, positive=True)
    limit = number(e, "pressure_limit", PRESSURE, positive=True)
    neutral = number(e, "neutral", position_dim)
    samples = []
    for sample in _children(e, "attachment_sample"):
        q = number(sample, "coordinate", neutral.dimension)
        rate = number(sample, "rate", rate_dim)
        if not joint.within_limits((q,)):
            _fail(sample, "coordinate", "sample outside joint limits")
        delta = q.magnitude - neutral.magnitude
        effort = -k.magnitude * delta - b.magnitude * rate.magnitude
        load = abs(effort) / lever.magnitude if lever else abs(effort)
        pressure = load / area.magnitude
        energy = 0.5 * k.magnitude * delta * delta
        dissipation = b.magnitude * rate.magnitude * rate.magnitude
        _finite(sample, "coordinate", effort, pressure, energy, dissipation)
        if pressure > limit.magnitude:
            _fail(sample, "coordinate", "pad pressure exceeds pressure_limit")
        samples.append(AttachmentSample(sample.name, q, rate, Quantity(effort, effort_dim),
                                        Quantity(pressure, PRESSURE), Quantity(energy, ENERGY),
                                        Quantity(dissipation, POWER)))
    return CompliantAttachment(e.name, joint.name, joint.parent, joint.child, neutral, k, b, lever,
                               area, limit, tuple(samples))

def _train(e, transmissions, actuators, joints):
    t = transmissions[reference(e, "transmission", transmissions)]
    actuator = actuators[text(t, "input" if "input" in t.properties else "actuator")]
    joint = joints[text(t, "output" if "output" in t.properties else "joint")]
    if joint.kind not in {"revolute", "continuous"} or text(actuator, "joint") != joint.name:
        _fail(e, "transmission", "gear train needs matching rotary actuator and transmission output")
    if "transmission" in actuator.properties and text(actuator, "transmission") != t.name:
        _fail(e, "transmission", "actuator selects a different transmission")
    stages = []
    ratio = efficiency = 1.0
    for stage in _children(e, "gear_stage"):
        mesh = text(stage, "mesh", ("external", "internal"))
        counts = []
        for key in ("input_teeth", "output_teeth"):
            n = number(stage, key, DIMENSIONLESS).magnitude
            if not 2 <= n <= 2**53 - 1 or not float(n).is_integer():
                _fail(stage, key, "teeth must be an exactly representable integer of at least two")
            counts.append(int(n))
        if mesh == "internal" and counts[0] == counts[1]:
            _fail(stage, "output_teeth", "internal mesh requires unequal tooth counts")
        eta = number(stage, "efficiency", DIMENSIONLESS, positive=True)
        ratio *= (-1 if mesh == "external" else 1) * counts[1] / counts[0]
        efficiency *= eta.magnitude
        _finite(stage, "output_teeth", ratio, efficiency)
        if ratio == 0 or efficiency == 0:
            _fail(stage, "output_teeth", "stage product underflows")
        stages.append(GearStage(stage.name, mesh, *counts, eta))
    # ratio is signed input speed / output speed. gear_ratio is its magnitude.
    for owner in (t, actuator):
        for key, expected in (("ratio", ratio), ("gear_ratio", abs(ratio))):
            if key in owner.properties and not math.isclose(owner.properties[key].magnitude, expected, rel_tol=1e-10):
                _fail(e, "transmission", f"stage product disagrees with {owner.name} {key}")
    if "efficiency" in t.properties and not math.isclose(t.properties["efficiency"].magnitude, efficiency, rel_tol=1e-10):
        _fail(e, "transmission", "stage efficiency disagrees with transmission efficiency")
    return GearTrain(e.name, t.name, actuator.name, joint.name, tuple(stages),
                     Quantity(ratio, DIMENSIONLESS), Quantity(efficiency, DIMENSIONLESS))


def _thermal(e, actuator, cycle, train, budgets, modes, transitions, output, transmission):
    from stacc.rss.motor_curves import motor_curves
    if text(actuator, "power_source") != cycle.source:
        _fail(e, "cycle", "actuator and cycle must use the same source", "RSS-REFERENCE")
    start = number(e, "derate_start", TEMPERATURE, nonnegative=True)
    cutoff = number(e, "cutoff", TEMPERATURE, positive=True)
    if start.magnitude >= cutoff.magnitude:
        _fail(e, "cutoff", "cutoff must exceed derate_start")
    curves = [curve for m in actuator.children if m.kind == "motor"
              for curve in motor_curves(m) if curve.regime == "continuous"]
    if len(curves) != 1:
        _fail(e, "actuator", "requires one continuous torque-speed curve")
    motor = next(m for m in actuator.children if m.kind == "motor")
    ratings = {**actuator.properties, **motor.properties}
    points = _children(e, "drive_point")
    if len(points) != len(cycle.intervals):
        _fail(e, "cycle", "requires one drive_point per power interval")
    previous = None
    dwell = 0.0
    initial = cycle.initial_temperature.magnitude
    results = []
    for point, interval in zip(points, cycle.intervals):
        if text(point, "interval") != interval.name:
            _fail(point, "interval", f"expected interval {interval.name!r} in cycle order", "RSS-REFERENCE")
        speed = number(point, "shaft_speed", ANGULAR_SPEED, nonnegative=True)
        torque = number(point, "shaft_torque", TORQUE, nonnegative=True)
        load = next((v for v in budgets[interval.budget].loads
                     if v.target_kind == "actuator" and v.target == actuator.name), None)
        if load is None:
            _fail(point, "interval", "budget must explicitly include the actuator, even at zero draw")
        demand = load.demand.magnitude
        mode = transition = None
        if modes:
            mode = reference(point, "mode", modes)
            if previous is None and not modes[mode].initial:
                _fail(point, "mode", "first interval requires the initial hybrid mode")
            if previous is not None and previous != mode:
                transition = reference(point, "transition", transitions)
                edge = transitions[transition]
                if (edge.source, edge.target) != (previous, mode):
                    _fail(point, "transition", "transition does not connect successive modes")
                if edge.min_dwell and dwell < edge.min_dwell.magnitude:
                    _fail(point, "transition", "mode change violates min_dwell")
                dwell = 0.0
            elif "transition" in point.properties:
                _fail(point, "transition", "transition is only valid on entry to another mode")
            if actuator.name not in modes[mode].actuators and (demand or speed.magnitude or torque.magnitude):
                _fail(point, "mode", "inactive actuator must be stationary with zero torque and demand")
            previous = mode
            dwell += interval.duration.magnitude
            _finite(point, "interval", dwell)
        elif "mode" in point.properties or "transition" in point.properties:
            _fail(point, "mode", "drive points require declared hybrid modes for mode changes")

        # A constant-load thermal interval is monotone. The hotter endpoint
        # determines the smallest permitted torque throughout the interval.
        peak = max(initial, interval.temperature.magnitude)
        initial = interval.temperature.magnitude
        fraction = min(1.0, max(0.0, (cutoff.magnitude - peak) / (cutoff.magnitude - start.magnitude)))
        try:
            available = curves[0].torque_at(speed).magnitude * fraction
        except ValueError as exc:
            _fail(point, "shaft_speed", str(exc))
        if torque.magnitude > available:
            _fail(point, "shaft_torque", "requested torque exceeds the thermally derated envelope")
        if not demand and (torque.magnitude or speed.magnitude):
            _fail(point, "interval", "an unpowered drive requires a stationary zero-effort point")
        efficiency = ratings.get("efficiency")
        if speed.magnitude * torque.magnitude > demand * (efficiency.magnitude if efficiency else 1):
            _fail(point, "shaft_torque", "mechanical power exceeds the available electrical input")
        if "power" in ratings and demand > ratings["power"].magnitude:
            _fail(point, "interval", "load exceeds motor power rating")
        if "current_limit" in ratings and demand / interval.voltage.magnitude > ratings["current_limit"].magnitude:
            _fail(point, "interval", "load exceeds motor current limit")
        out_speed = speed.magnitude / train.ratio.magnitude if train else speed.magnitude
        out_torque = torque.magnitude * train.ratio.magnitude * train.efficiency.magnitude if train else torque.magnitude
        _finite(point, "shaft_torque", available, out_speed, out_torque)
        for key in ("max_velocity", "max_speed"):
            if key in output.properties and abs(out_speed) > output.properties[key].magnitude:
                _fail(point, "shaft_speed", f"joint {key} exceeded")
        if "max_effort" in output.properties and abs(out_torque) > output.properties["max_effort"].magnitude:
            _fail(point, "shaft_torque", "joint max_effort exceeded")
        if transmission and "max_torque" in transmission.properties and abs(out_torque) > transmission.properties["max_torque"].magnitude:
            _fail(point, "shaft_torque", "transmission max_torque exceeded")
        results.append(DrivePoint(point.name, interval.name, mode, transition, speed, torque,
                                  Quantity(peak, TEMPERATURE), Quantity(available, TORQUE), load.demand,
                                  Quantity(out_speed, ANGULAR_SPEED), Quantity(out_torque, TORQUE)))
    return ThermalDrive(e.name, actuator.name, cycle.name, train.name if train else None, start, cutoff, tuple(results))


def interaction_views(model) -> InteractionView:
    """Rebuild derived evidence solely from validated canonical declarations."""
    return _interaction_views(model)


def _interaction_views(model, *, mobility=None, coordination=None, budgets=None, cycles=None) -> InteractionView:
    from stacc.rss.coordination_contracts import coordination_views
    from stacc.rss.mobility_model import mobility_views
    from stacc.rss.operating_model import power_cycles
    from stacc.rss.power_budget import power_budget_views

    def declarations(kind):
        return (e for e in model.elements if e.kind == kind)

    if model.rss_version != "2.0" or not any(e.kind in {
        "belt_route", "compliant_attachment", "gear_train", "thermal_drive"
    } for e in model.elements):
        return InteractionView((), (), (), ())
    systems = {s.name: s for s in (mobility_views(model) if mobility is None else mobility)}
    joints = {j.name: j for j in model.kinematics.joints}
    actuators = {a.name: a for a in model.actuators}
    transmissions = {t.name: t for t in model.transmissions}
    belts = tuple(_belt(e, systems) for e in declarations("belt_route"))
    attachments = tuple(_attachment(e, joints) for e in declarations("compliant_attachment"))
    trains, owned = {}, set()
    for e in declarations("gear_train"):
        train = _train(e, transmissions, actuators, joints)
        if train.transmission in owned:
            _fail(e, "transmission", "transmission already has a gear train")
        owned.add(train.transmission)
        trains[train.name] = train
    if budgets is None:
        budgets = power_budget_views(model)
    if cycles is None:
        cycles = power_cycles(model, budgets=budgets)
    coordination = coordination_views(model) if coordination is None else coordination
    modes = {m.name: m for m in coordination.modes}
    transitions = {t.name: t for t in coordination.transitions}
    sources = {c.name: c for c in cycles}
    scenarios = {b.name: b for b in budgets}
    outputs = {j.name: j for j in declarations("joint")}
    drives, schedules, used = [], {}, set()
    for e in declarations("thermal_drive"):
        actuator = actuators[reference(e, "actuator", actuators)]
        cycle = sources[reference(e, "cycle", sources)]
        key = (cycle.name, actuator.name)
        if key in used:
            _fail(e, "actuator", "duplicate thermal drive for this cycle and actuator")
        used.add(key)
        output = outputs[reference(actuator, "joint", outputs)]
        if joints[output.name].kind not in {"revolute", "continuous"}:
            _fail(e, "actuator", "requires a rotary joint")
        train = transmission = None
        if "train" in e.properties:
            train = trains[reference(e, "train", trains)]
            if train.actuator != actuator.name:
                _fail(e, "train", "gear train belongs to another actuator")
            transmission = transmissions[train.transmission]
        elif ("transmission" in actuator.properties or "gear_ratio" in actuator.properties or
              any(text(t, "input" if "input" in t.properties else "actuator") == actuator.name
                  for t in transmissions.values())):
            _fail(e, "train", "geared actuator requires an explicit train")
        drive = _thermal(e, actuator, cycle, train, scenarios, modes, transitions, output, transmission)
        schedule = tuple((p.mode, p.transition) for p in drive.points)
        if schedules.setdefault(cycle.name, schedule) != schedule:
            _fail(e, "cycle", "inconsistent mode schedules for the same power cycle")
        drives.append(drive)
    return InteractionView(belts, attachments, tuple(trains.values()), tuple(drives))
