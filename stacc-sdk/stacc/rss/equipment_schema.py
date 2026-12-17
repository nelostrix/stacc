"""RSS 2.0 equipment contracts. No execution adapter is consulted.

The element tree remains the serialization authority. These rules validate its
typed values in place, without projecting or dropping any properties.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from stacc.rss.errors import RSSModelError
from stacc.rss.units import (
    ANGLE, ANGULAR_ACCELERATION, ANGULAR_SPEED, CHARGE, CURRENT, DIMENSIONLESS, ELECTRICAL_INDUCTANCE,
    ELECTRICAL_RESISTANCE, ENERGY, FORCE, FREQUENCY, LENGTH, LINEAR_SPEED,
    LINEAR_ACCELERATION, MASS_MOMENT_OF_INERTIA, POWER, PRESSURE, Quantity, ROTATIONAL_STIFFNESS, TEMPERATURE, TIME,
    TORQUE, TORQUE_CONSTANT, UNIT_DEFINITIONS, VOLTAGE,
)


@dataclass(frozen=True)
class Field:
    kind: str = "text"
    dimension: Optional[tuple] = None
    minimum: Optional[float] = None
    maximum: Optional[float] = None
    positive: bool = False
    choices: tuple = ()
    reference: Optional[str] = None


def number(dim, *, minimum=None, maximum=None, positive=False):
    return Field("quantity", dim, minimum, maximum, positive)


def ref(kind):
    return Field("reference", reference=kind)


def choice(*values):
    return Field("text", choices=values)


TEXT = Field()
SCALAR = number(DIMENSIONLESS)
FRACTION = number(DIMENSIONLESS, positive=True, maximum=1)
POSE = Field("pose")
MOUNT = ref("mount")
COMMON = {"type": TEXT, "model": TEXT, "description": TEXT}
SUPPLY_REQUIREMENTS = {
    "power_source": ref("power"), "required_power": number(POWER, positive=True),
    "min_voltage": number(VOLTAGE, positive=True), "max_voltage": number(VOLTAGE, positive=True),
}
SENSOR = {
    **COMMON, **SUPPLY_REQUIREMENTS, "frame": MOUNT, "mount": MOUNT, "origin": POSE,
    "sample_rate": number(FREQUENCY, positive=True), "update_rate": number(FREQUENCY, positive=True),
    "latency": number(TIME, minimum=0), "range": number(LENGTH, positive=True),
    "min_range": number(LENGTH, minimum=0), "max_range": number(LENGTH, positive=True),
    "fov": number(ANGLE, positive=True), "fov_h": number(ANGLE, positive=True),
    "fov_v": number(ANGLE, positive=True), "power_source": ref("power"),
    "power": number(POWER, positive=True), "voltage": number(VOLTAGE, positive=True),
    "interface": TEXT, "hardware": ref("hardware"), "calibration": TEXT, "noise": TEXT,
    "resolution": Field("vector_dimensionless"),
}
MOTOR = {
    "torque_constant": number(TORQUE_CONSTANT, positive=True),
    "rated_torque": number(TORQUE, positive=True), "peak_torque": number(TORQUE, positive=True),
    "rated_force": number(FORCE, positive=True), "peak_force": number(FORCE, positive=True),
    "rated_speed": number(ANGULAR_SPEED, positive=True), "max_speed": number(ANGULAR_SPEED, positive=True),
    "linear_speed_limit": number(LINEAR_SPEED, positive=True),
    "rotor_inertia": number(MASS_MOMENT_OF_INERTIA, minimum=0),
    "resistance": number(ELECTRICAL_RESISTANCE, positive=True),
    "inductance": number(ELECTRICAL_INDUCTANCE, positive=True),
    "current_limit": number(CURRENT, positive=True), "voltage": number(VOLTAGE, positive=True),
    "power": number(POWER, positive=True), "efficiency": FRACTION,
}
ACTUATOR = {
    **COMMON, **MOTOR, **SUPPLY_REQUIREMENTS, "joint": ref("joint"), "frame": MOUNT, "origin": POSE,
    "transmission": ref("transmission"), "power_source": ref("power"),
    "interface": TEXT, "hardware": ref("hardware"), "gear_ratio": number(DIMENSIONLESS, positive=True),
    "channel": TEXT, "sample_rate": number(FREQUENCY, positive=True), "latency": number(TIME, minimum=0),
}
TRANSMISSION = {
    **COMMON, "input": ref("actuator"), "output": ref("joint"),
    "actuator": ref("actuator"), "joint": ref("joint"),
    "ratio": number(DIMENSIONLESS), "gear_ratio": number(DIMENSIONLESS, positive=True),
    "efficiency": FRACTION, "backlash": number(ANGLE, minimum=0),
    "stiffness": number(ROTATIONAL_STIFFNESS, minimum=0), "max_torque": number(TORQUE, positive=True),
}
POWER = {
    **COMMON, "voltage": number(VOLTAGE, positive=True), "min_voltage": number(VOLTAGE, positive=True),
    "max_voltage": number(VOLTAGE, positive=True), "current_limit": number(CURRENT, positive=True),
    "power": number(POWER, positive=True), "capacity": number(CHARGE, positive=True),
    "energy_capacity": number(ENERGY, positive=True), "energy": number(ENERGY, positive=True),
    "state_of_charge": number(DIMENSIONLESS, minimum=0, maximum=1),
    "efficiency": FRACTION, "min_temperature": number(TEMPERATURE),
    "max_temperature": number(TEMPERATURE),
}
INTERFACE = {
    **COMMON, "joint": ref("joint"), "actuator": ref("actuator"), "sensor": ref("sensor"),
    "link": ref("link"), "frame": ref("frame"), "unit": TEXT,
    "channel": TEXT, "protocol": TEXT, "hardware": ref("hardware"),
    "min": Field("any_quantity"), "max": Field("any_quantity"),
    "sample_rate": number(FREQUENCY, positive=True), "latency": number(TIME, minimum=0),
}
CALIBRATION = {
    "scale": SCALAR, "offset": Field("any_quantity"), "reference": TEXT,
    "date": TEXT, "frame": MOUNT, "origin": POSE,
}
NOISE = {
    "distribution": choice("gaussian", "uniform", "none"), "unit": TEXT,
    "stddev": Field("nonnegative_quantity"), "bias": Field("any_quantity"),
    "resolution": Field("positive_quantity"),
}
SCHEMAS = {
    "sensor": SENSOR, "actuator": ACTUATOR, "motor": MOTOR,
    "transmission": TRANSMISSION, "power": POWER, "interface": INTERFACE,
    "command_interface": INTERFACE, "state_interface": INTERFACE, "hardware_interface": INTERFACE,
    "calibration": CALIBRATION, "noise": NOISE,
}


def unit_dimension(symbol):
    """The string '1' denotes a dimensionless interface or noise quantity."""
    if symbol == "1":
        return DIMENSIONLESS
    definition = UNIT_DEFINITIONS.get(symbol)
    return definition.dimension if definition else None


def validate_equipment(model):
    """Validate equipment fields and cross references for RSS 2.0 models."""
    if model.rss_version != "2.0":
        return
    from stacc.rss.model import Quantity as ModelQuantity, Symbol, _walk

    nodes = tuple(_walk(model.elements))
    references = {
        "link": {e.name for e in model.links if e.name},
        "joint": {e.name for e in nodes if e.kind == "joint" and e.name},
        "frame": {e.name for e in model.frames if e.name},
        "actuator": {e.name for e in model.actuators if e.name},
        "sensor": {e.name for e in model.sensors if e.name},
        "transmission": {e.name for e in model.transmissions if e.name},
        "power": {e.name for e in model.power_sources if e.name},
        "hardware": {e.name for e in model.interfaces if e.kind == "hardware_interface" and e.name},
    }
    references["mount"] = references["link"] | references["joint"] | references["frame"] | {"world"}
    groups = [(model.sensors, "sensor"), (model.actuators, "actuator"),
              (model.transmissions, "transmission"), (model.power_sources, "power"),
              (model.interfaces, "interface")]
    owners = {id(e): category for elements, category in groups for e in elements}
    channels = {}

    def fail(e, key, message, rule="RSS-EQUIPMENT"):
        raise RSSModelError(f"{e.kind} {e.name or '<unnamed>'!r}: {message}",
                            span=e.property_spans.get(key, e.span), code=rule)

    def text(v):
        return v.value if isinstance(v, Symbol) else v if isinstance(v, str) else None

    def check(e, schema):
        for key, value in e.properties.items():
            rule = schema.get(key)
            if rule is None:
                fail(e, key, f"unknown equipment field {key!r}")
            if rule.kind == "text":
                val = text(value)
                if not val or rule.choices and val not in rule.choices:
                    fail(e, key, f"{key} must be text" + (f" in {rule.choices}" if rule.choices else ""))
            elif rule.kind == "reference":
                val = text(value)
                if val not in references[rule.reference]:
                    fail(e, key, f"{key} references unknown {rule.reference} {val!r}", "RSS-REFERENCE")
            elif rule.kind == "pose":
                if not isinstance(value, tuple) or len(value) != 6 or any(
                    not isinstance(v, Quantity) or v.dimension != (LENGTH if i < 3 else ANGLE)
                    for i, v in enumerate(value)
                ):
                    fail(e, key, f"{key} requires three lengths and three angles")
            elif rule.kind == "vector_dimensionless":
                if not isinstance(value, tuple) or not value or any(
                    not isinstance(v, Quantity) or v.dimension != DIMENSIONLESS or
                    v.magnitude <= 0 or not v.magnitude.is_integer() for v in value
                ):
                    fail(e, key, f"{key} requires positive integer dimensions")
            else:
                if not isinstance(value, Quantity):
                    fail(e, key, f"{key} requires a numeric quantity")
                if rule.dimension is not None and value.dimension != rule.dimension:
                    fail(e, key, f"{key} has incompatible units", "RSS-UNIT")
                if rule.positive and value.magnitude <= 0 or rule.kind == "positive_quantity" and value.magnitude <= 0:
                    fail(e, key, f"{key} must be positive", "RSS-PHYSICS")
                if rule.kind == "nonnegative_quantity" and value.magnitude < 0:
                    fail(e, key, f"{key} cannot be negative", "RSS-PHYSICS")
                if rule.minimum is not None and value.magnitude < rule.minimum or rule.maximum is not None and value.magnitude > rule.maximum:
                    fail(e, key, f"{key} is outside its physical bounds")

    def ordered(e, low, high):
        a, b = e.properties.get(low), e.properties.get(high)
        if isinstance(a, Quantity) and isinstance(b, Quantity) and (a.dimension != b.dimension or a.magnitude > b.magnitude):
            fail(e, high, f"{high} must have the same dimension as and be at least {low}")

    for e in nodes:
        category = owners.get(id(e))
        if category is None:
            continue
        if not e.name:
            fail(e, "", "equipment must have a name")
        schema = SCHEMAS.get(e.kind, SCHEMAS[category]) if category == "interface" else SCHEMAS[category]
        check(e, schema)
        if category in ("sensor", "actuator"):
            ordered(e, "min_voltage", "max_voltage")
            source_name = text(e.properties.get("power_source"))
            if source_name:
                supply = next(p for p in model.power_sources if p.name == source_name)
                voltage = supply.properties.get("voltage")
                for key, lower in (("min_voltage", True), ("max_voltage", False)):
                    bound = e.properties.get(key)
                    if isinstance(voltage, Quantity) and isinstance(bound, Quantity):
                        if (lower and voltage.magnitude < bound.magnitude) or (not lower and voltage.magnitude > bound.magnitude):
                            fail(e, key, "supply voltage is outside the declared operating range")
                demand, rating = e.properties.get("required_power"), supply.properties.get("power")
                if isinstance(demand, Quantity) and isinstance(rating, Quantity) and demand.magnitude > rating.magnitude:
                    fail(e, "required_power", "required power exceeds the referenced supply rating")
        if category == "sensor":
            if sum(k in e.properties for k in ("frame", "mount")) != 1:
                fail(e, "frame", "specify exactly one frame or mount")
            if "sample_rate" in e.properties and "update_rate" in e.properties:
                fail(e, "update_rate", "sample_rate and update_rate are mutually exclusive")
            ordered(e, "min_range", "max_range")
        if category == "actuator":
            if sum(k in e.properties for k in ("joint", "frame")) != 1:
                fail(e, "joint", "specify exactly one joint or frame")
            ordered(e, "rated_torque", "peak_torque")
            ordered(e, "rated_force", "peak_force")
            ordered(e, "rated_speed", "max_speed")
            motors = [child for child in e.children if child.kind == "motor"]
            if len(motors) > 1:
                fail(e, "", "only one motor block is allowed")
            if motors:
                overlap = set(MOTOR) & set(e.properties) & set(motors[0].properties)
                if overlap:
                    fail(motors[0], sorted(overlap)[0], "motor property is also declared on the actuator")
            transmission = text(e.properties.get("transmission"))
            if transmission:
                target = next(t for t in model.transmissions if t.name == transmission)
                source = text(target.properties.get("input")) or text(target.properties.get("actuator"))
                if source and source != e.name:
                    fail(e, "transmission", "transmission input points to a different actuator")
        if category == "transmission":
            if sum(k in e.properties for k in ("ratio", "gear_ratio")) != 1:
                fail(e, "ratio", "specify exactly one ratio or gear_ratio")
            ratio = e.properties.get("ratio", e.properties.get("gear_ratio"))
            if ratio.magnitude == 0:
                fail(e, "ratio", "ratio cannot be zero")
            if sum(k in e.properties for k in ("input", "actuator")) != 1 or sum(k in e.properties for k in ("output", "joint")) != 1:
                fail(e, "input", "specify one actuator input and one joint output")
        if category == "power":
            ordered(e, "min_voltage", "max_voltage")
            ordered(e, "min_temperature", "max_temperature")
            for key, op in (("min_voltage", lambda a, b: a < b), ("max_voltage", lambda a, b: a > b)):
                v, bound = e.properties.get("voltage"), e.properties.get(key)
                if isinstance(v, Quantity) and isinstance(bound, Quantity) and op(v.magnitude, bound.magnitude):
                    fail(e, "voltage", "voltage must lie within its limits")
        if category == "interface":
            targets = [k for k in ("joint", "actuator", "sensor", "link", "frame") if k in e.properties]
            if e.kind in ("command_interface", "state_interface"):
                if len(targets) != 1:
                    fail(e, "joint", "specify exactly one interface target")
                if "type" not in e.properties or "unit" not in e.properties:
                    fail(e, "type", "type and unit are required")
                unit = text(e.properties["unit"])
                dim = unit_dimension(unit)
                if dim is None:
                    fail(e, "unit", f"unknown unit {unit!r}")
                dimensions = {"position": (ANGLE, LENGTH), "velocity": (ANGULAR_SPEED, LINEAR_SPEED),
                              "effort": (TORQUE, FORCE), "torque": (TORQUE,), "force": (FORCE,),
                              "current": (CURRENT,), "voltage": (VOLTAGE,), "temperature": (TEMPERATURE,),
                              "power": (POWER,), "pressure": (PRESSURE,), "scalar": (DIMENSIONLESS,),
                              "angle": (ANGLE,), "angular_velocity": (ANGULAR_SPEED,),
                              "acceleration": (LINEAR_ACCELERATION, ANGULAR_ACCELERATION),
                              "frequency": (FREQUENCY,), "time": (TIME,)}
                kind = text(e.properties["type"])
                if kind not in dimensions or dim not in dimensions[kind]:
                    fail(e, "unit", f"unit {unit!r} is incompatible with interface type {kind!r}")
                if targets[0] == "joint":
                    joint = next(j for j in model.joints if j.name == text(e.properties["joint"]))
                    if joint.joint_type in {"prismatic", "revolute", "continuous", "helical", "screw"}:
                        linear = joint.joint_type == "prismatic"
                        expected = {
                            "position": LENGTH if linear else ANGLE,
                            "velocity": LINEAR_SPEED if linear else ANGULAR_SPEED,
                            "effort": FORCE if linear else TORQUE,
                        }.get(kind)
                        if expected is not None and dim != expected:
                            fail(e, "unit", f"unit {unit!r} does not match the joint coordinate")
                    elif kind in {"position", "velocity", "effort"}:
                        fail(e, "joint", "scalar joint interface requires a scalar joint")
                target = (targets[0], text(e.properties[targets[0]]))
                channel = text(e.properties.get("channel")) or kind
                key = (*target, channel)
                previous = channels.get(key, {})
                if e.kind in previous or previous and previous["dimension"] != dim:
                    fail(e, "channel", f"conflicting interface for {target[1]!r} channel {channel!r}")
                if previous and previous["type"] != kind:
                    fail(e, "type", f"conflicting interface types for channel {channel!r}")
                previous[e.kind] = True
                previous["dimension"] = dim
                previous["type"] = kind
                channels[key] = previous
                ordered(e, "min", "max")
                for bound in ("min", "max"):
                    if bound in e.properties and e.properties[bound].dimension != dim:
                        fail(e, bound, f"{bound} must match interface unit")
        for child_kind in ("calibration", "noise"):
            if sum(c.kind == child_kind for c in e.children) > 1:
                fail(e, "", f"only one {child_kind} block is allowed")
        for child in e.children:
            if child.kind == "motor" and category == "actuator":
                check(child, MOTOR)
                from stacc.rss.motor_curves import motor_curves
                motor_curves(child)
                ordered(child, "rated_torque", "peak_torque")
                ordered(child, "rated_force", "peak_force")
                ordered(child, "rated_speed", "max_speed")
            elif child.kind in ("calibration", "noise") and category == "sensor":
                check(child, SCHEMAS[child.kind])
                if child.kind in e.properties:
                    fail(child, "", f"{child.kind} is also declared as a property")
                scale = child.properties.get("scale")
                if isinstance(scale, Quantity) and scale.magnitude == 0:
                    fail(child, "scale", "calibration scale cannot be zero")
                if child.kind == "noise" and any(k in child.properties for k in ("stddev", "bias", "resolution")) and "unit" not in child.properties:
                    fail(child, "unit", "noise quantities require an explicit unit")
                if child.kind == "noise" and "unit" in child.properties:
                    unit = text(child.properties["unit"])
                    dim = unit_dimension(unit)
                    if dim is None:
                        fail(child, "unit", f"unknown unit {unit!r}")
                    for key in ("stddev", "bias", "resolution"):
                        if key in child.properties and child.properties[key].dimension != dim:
                            fail(child, key, f"{key} must match noise unit")
                if child.kind == "noise" and text(child.properties.get("distribution")) == "none":
                    if any(isinstance(child.properties.get(k), Quantity) and child.properties[k].magnitude != 0
                           for k in ("stddev", "bias")):
                        fail(child, "distribution", "noise distribution none requires zero deviation and bias")
            else:
                fail(child, "", f"unsupported child of {e.kind}")
