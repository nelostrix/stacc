"""Planar rolling-contact contracts and analysis for RSS 2.0.

The declared contact loads are inputs. No terrain, suspension, or controller
model is inferred. All velocities use the drive base frame and SI magnitudes.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from stacc.rss.errors import RSSModelError
from stacc.rss.units import ANGULAR_SPEED, DIMENSIONLESS, FORCE, LENGTH, TORQUE, Quantity


@dataclass(frozen=True)
class RollingContact:
    name: str
    element: str
    position: tuple[Quantity, ...]
    direction: tuple[Quantity, ...]
    radius: Quantity
    friction: Quantity
    normal_load: Quantity
    slip_fraction: Quantity
    rolling_gain: Quantity
    tangential_force: tuple[Quantity, ...] | None


@dataclass(frozen=True)
class MobilityPhysics:
    name: str
    drive: str
    contacts: tuple[RollingContact, ...]


def _fail(element, key, message, code="RSS-PHYSICS"):
    raise RSSModelError(message, span=element.property_spans.get(key, element.span), code=code)


def _fields(element, allowed):
    for key in element.properties:
        if key not in allowed:
            _fail(element, key, f"unknown {element.kind} field {key!r}", "RSS-UNKNOWN-FIELD")


def _text(element, key):
    from stacc.rss.model import _symbol_or_text
    value = _symbol_or_text(element.properties.get(key))
    if not value:
        _fail(element, key, f"{element.kind} requires {key}", "RSS-TYPE")
    return value


def _number(element, key, dimension, *, minimum=None, maximum=None):
    value = element.properties.get(key)
    if not isinstance(value, Quantity) or value.dimension != dimension or not math.isfinite(value.magnitude):
        _fail(element, key, f"{element.kind} {key} requires a finite quantity with compatible units", "RSS-UNIT")
    if minimum is not None and value.magnitude < minimum or maximum is not None and value.magnitude > maximum:
        _fail(element, key, f"{element.kind} {key} is outside [{minimum}, {maximum}]", "RSS-BOUNDS")
    return value


def _vector(element, key, dimension, size):
    value = element.properties.get(key)
    if not isinstance(value, tuple) or len(value) != size or any(
        not isinstance(v, Quantity) or v.dimension != dimension or not math.isfinite(v.magnitude) for v in value
    ):
        _fail(element, key, f"{element.kind} {key} requires {size} compatible quantities", "RSS-UNIT")
    return value


def mobility_physics_views(model):
    """Validate explicit planar contact declarations and return immutable views."""
    if model.rss_version != "2.0":
        return ()
    from stacc.rss.mobility_model import mobility_views
    drives = {drive.name: drive for drive in mobility_views(model)}
    result = []
    seen = set()
    for element in model.elements:
        if element.kind != "mobility_physics":
            continue
        if not element.name or element.name in seen:
            _fail(element, "", "mobility_physics requires a unique name", "RSS-REFERENCE")
        seen.add(element.name)
        _fields(element, {"drive"})
        drive_name = _text(element, "drive")
        drive = drives.get(drive_name)
        if drive is None or drive.kind not in {
            "differential_drive", "ackermann_drive", "mecanum_drive", "omni_drive", "tracked_drive"
        }:
            _fail(element, "drive", f"unknown wheeled or tracked drive {drive_name!r}", "RSS-REFERENCE")
        if not drive.base_frame:
            _fail(element, "drive", "contact physics requires a drive base_frame", "RSS-REFERENCE")
        radii = {w.name: w.radius for w in drive.wheels}
        for track in drive.tracks:
            if track.name in radii:
                _fail(element, "drive", f"ambiguous rolling element {track.name!r}", "RSS-REFERENCE")
            radii[track.name] = track.sprocket_radius
        if not radii:
            _fail(element, "drive", "contact physics requires detailed wheel or track geometry", "RSS-REFERENCE")
        contacts = []
        used = set()
        names = set()
        for child in element.children:
            if child.kind != "rolling_contact" or not child.name or child.name in names or child.children:
                _fail(child, "", "expected a uniquely named rolling_contact leaf", "RSS-CHILD")
            names.add(child.name)
            _fields(child, {"element", "position", "direction", "friction", "normal_load",
                            "slip_fraction", "rolling_gain", "tangential_force"})
            rolling = _text(child, "element")
            if rolling not in radii or rolling in used:
                _fail(child, "element", f"unknown or duplicate rolling element {rolling!r}", "RSS-REFERENCE")
            used.add(rolling)
            position = _vector(child, "position", LENGTH, 3)
            direction = _vector(child, "direction", DIMENSIONLESS, 3)
            d = [v.magnitude for v in direction]
            if abs(d[2]) > 1e-9 or not math.isclose(math.hypot(*d[:2]), 1, rel_tol=1e-9):
                _fail(child, "direction", "rolling direction must be a unit vector in the base XY plane")
            friction = _number(child, "friction", DIMENSIONLESS, minimum=0)
            load = _number(child, "normal_load", FORCE, minimum=0)
            if not math.isfinite(friction.magnitude * load.magnitude):
                _fail(child, "normal_load", "friction capacity exceeds finite numeric range")
            slip = _number(child, "slip_fraction", DIMENSIONLESS, minimum=0, maximum=1)
            if "rolling_gain" in child.properties:
                gain = _number(child, "rolling_gain", DIMENSIONLESS, minimum=0, maximum=1)
                if gain.magnitude == 0:
                    _fail(child, "rolling_gain", "rolling_gain must be positive")
            elif drive.kind in {"omni_drive", "mecanum_drive"}:
                _fail(child, "rolling_gain", "omni and mecanum contacts require an explicit rolling_gain")
            else:
                gain = Quantity(1.0, DIMENSIONLESS)
            force = None
            if "tangential_force" in child.properties:
                force = _vector(child, "tangential_force", FORCE, 2)
                if math.hypot(*(v.magnitude for v in force)) > friction.magnitude * load.magnitude + 1e-9:
                    _fail(child, "tangential_force", "tangential force exceeds the Coulomb friction bound")
            contacts.append(RollingContact(child.name, rolling, position, direction, radii[rolling],
                                           friction, load, slip, gain, force))
        if used != set(radii):
            _fail(element, "drive", f"missing rolling contacts for {sorted(set(radii) - used)}", "RSS-REFERENCE")
        result.append(MobilityPhysics(element.name, drive_name, tuple(contacts)))
    return tuple(result)


def rolling_residuals(physics, *, vx, vy, yaw_rate, wheel_speeds):
    """Return longitudinal speed residuals and lateral contact velocities.

    Inputs are dimensioned Quantities. Wheel speeds are signed in the declared
    rolling direction and keyed by rolling element name. Lateral velocity is
    reported for analysis and is not constrained to zero for omni wheels.
    """
    from stacc.rss.units import LINEAR_SPEED
    def scalar(value, dim, label):
        if not isinstance(value, Quantity) or value.dimension != dim or not math.isfinite(value.magnitude):
            raise ValueError(f"{label} requires a finite compatible quantity")
        return value.magnitude
    x, y, yaw = scalar(vx, LINEAR_SPEED, "vx"), scalar(vy, LINEAR_SPEED, "vy"), scalar(yaw_rate, ANGULAR_SPEED, "yaw_rate")
    if set(wheel_speeds) != {c.element for c in physics.contacts}:
        raise ValueError("wheel_speeds must name every rolling element exactly once")
    result = {}
    for c in physics.contacts:
        px, py = (v.magnitude for v in c.position[:2])
        dx, dy = (v.magnitude for v in c.direction[:2])
        ux, uy = x - yaw * py, y + yaw * px
        rolling = (c.radius.magnitude * scalar(wheel_speeds[c.element], ANGULAR_SPEED, c.element)
                   * (1 - c.slip_fraction.magnitude) * c.rolling_gain.magnitude)
        result[c.element] = (Quantity(ux * dx + uy * dy - rolling, LINEAR_SPEED),
                             Quantity(-ux * dy + uy * dx, LINEAR_SPEED))
    return result


def friction_capacity(contact):
    """Coulomb tangential force magnitude bound for the declared normal load."""
    return Quantity(contact.friction.magnitude * contact.normal_load.magnitude, FORCE)


@dataclass(frozen=True)
class PlanarWrench:
    force_x: Quantity
    force_y: Quantity
    yaw_torque: Quantity


def contact_wrench(physics):
    """Sum declared tangential forces about the drive base origin.

    Each force is expressed in the contact's rolling and left-lateral basis.
    All contacts must declare a force. Normal forces do not contribute to
    this planar wrench.
    """
    fx = fy = moment = 0.0
    for contact in physics.contacts:
        if contact.tangential_force is None:
            raise ValueError(f"contact {contact.name!r} has no declared tangential_force")
        along, lateral = (v.magnitude for v in contact.tangential_force)
        dx, dy = (v.magnitude for v in contact.direction[:2])
        px, py = (v.magnitude for v in contact.position[:2])
        x, y = along * dx - lateral * dy, along * dy + lateral * dx
        fx += x
        fy += y
        moment += px * y - py * x
    if not all(math.isfinite(v) for v in (fx, fy, moment)):
        raise ValueError("contact wrench exceeds finite numeric range")
    return PlanarWrench(Quantity(fx, FORCE), Quantity(fy, FORCE), Quantity(moment, TORQUE))
