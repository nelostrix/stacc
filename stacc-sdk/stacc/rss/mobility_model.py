"""Backend-independent RSS 2.0 mobility descriptions.

Sparse legacy drive declarations remain valid. Detailed child blocks add
physical meaning without supplying inferred dimensions or dynamics.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING, Optional, Tuple

from stacc.rss.domain_fields import fail, fields, number, reference, text, vector
from stacc.rss.units import (
    ANGLE, ANGULAR_SPEED, DIMENSIONLESS, FORCE, LENGTH, LINEAR_DAMPING, LINEAR_STIFFNESS,
    LINEAR_ACCELERATION, LINEAR_SPEED, MASS_DENSITY, MASS_MOMENT_OF_INERTIA, POWER, TORQUE, VOLUME, Quantity,
)

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


@dataclass(frozen=True)
class WheelGeometry:
    name: str
    joint: str
    radius: Quantity
    width: Quantity
    roller_angle: Optional[Quantity]
    rotational_inertia: Optional[Quantity] = None
    rolling_resistance: Optional[Quantity] = None
    longitudinal_slip_stiffness: Optional[Quantity] = None


@dataclass(frozen=True)
class TrackGeometry:
    name: str
    joint: str
    sprocket_radius: Quantity
    width: Quantity
    contact_length: Quantity
    shoe_pitch: Optional[Quantity] = None
    shoe_count: Optional[int] = None
    tension: Optional[Quantity] = None
    belt_speed_limit: Optional[Quantity] = None
    shear_stiffness: Optional[Quantity] = None


@dataclass(frozen=True)
class SteeringGeometry:
    name: str
    joint: str
    limits: tuple


@dataclass(frozen=True)
class GroundContact:
    name: str
    frame: str
    friction: Quantity
    normal: tuple
    footprint: Optional[tuple] = None
    max_normal_force: Optional[Quantity] = None
    normal_stiffness: Optional[Quantity] = None
    normal_damping: Optional[Quantity] = None
    load_position: Optional[tuple] = None
    load_normal: Optional[tuple] = None
    load_force: Optional[tuple] = None


@dataclass(frozen=True)
class ThrustSample:
    angular_speed: Quantity
    thrust: Quantity


@dataclass(frozen=True)
class Propulsor:
    name: str
    kind: str
    frame: str
    joint: Optional[str]
    direction: tuple
    diameter: Optional[Quantity]
    max_thrust: Quantity
    max_reverse_thrust: Optional[Quantity]
    max_power: Optional[Quantity]
    max_angular_speed: Optional[Quantity] = None
    max_torque: Optional[Quantity] = None
    pitch: Optional[Quantity] = None
    thrust_samples: Tuple[ThrustSample, ...] = ()


@dataclass(frozen=True)
class LegChain:
    name: str
    joints: tuple
    foot_frame: str
    contact: str
    hip_frame: Optional[str]


@dataclass(frozen=True)
class MobilitySystem:
    name: str
    kind: str
    base_frame: Optional[str]
    medium: Optional[str]
    references: tuple
    dimensions: tuple
    wheels: Tuple[WheelGeometry, ...]
    tracks: Tuple[TrackGeometry, ...]
    steering: Tuple[SteeringGeometry, ...]
    contacts: Tuple[GroundContact, ...]
    propulsors: Tuple[Propulsor, ...]
    center_of_buoyancy: Optional[tuple]
    legs: Tuple[LegChain, ...] = ()
    locomotion_type: Optional[str] = None


@dataclass(frozen=True)
class SpatialWrench:
    """Force and moment about the supplied common-frame origin."""
    force: tuple
    moment: tuple


@dataclass(frozen=True)
class TrackResponse:
    belt_speed: Quantity
    sprocket_torque: Quantity
    mechanical_power: Quantity


def _vector3(values, dimension, label):
    if not isinstance(values, (tuple, list)) or len(values) != 3:
        raise ValueError(f"{label} requires a 3-vector")
    return tuple(_scalar(q, dimension, label) for q in values)


def _unit_vector(values, label):
    v = _vector3(values, DIMENSIONLESS, label)
    if not math.isclose(math.hypot(*v), 1, rel_tol=1e-9, abs_tol=1e-12):
        raise ValueError(f"{label} must be a unit vector")
    return v


def _wrench(forces, moments):
    f = tuple(sum(v[i] for v in forces) for i in range(3))
    m = tuple(sum(v[i] for v in moments) for i in range(3))
    if not all(math.isfinite(v) for v in f + m):
        raise ValueError("wrench exceeds finite numeric range")
    return SpatialWrench(tuple(Quantity(v, FORCE) for v in f), tuple(Quantity(v, TORQUE) for v in m))


def _moment(p, f):
    return (p[1]*f[2] - p[2]*f[1], p[2]*f[0] - p[0]*f[2], p[0]*f[1] - p[1]*f[0])


def track_response(track, angular_speed, tight_tension, slack_tension):
    """Ideal no-slip sprocket and massless belt. Tensions are supplied loads."""
    omega = _scalar(angular_speed, ANGULAR_SPEED, "angular_speed")
    tight = _scalar(tight_tension, FORCE, "tight_tension")
    slack = _scalar(slack_tension, FORCE, "slack_tension")
    radius = _scalar(track.sprocket_radius, LENGTH, "sprocket_radius")
    if radius <= 0 or not 0 <= slack <= tight:
        raise ValueError("positive radius and ordered nonnegative tensions required")
    speed, torque = radius * omega, radius * (tight - slack)
    if track.belt_speed_limit and abs(speed) > track.belt_speed_limit.magnitude:
        raise ValueError("belt speed exceeds declared limit")
    power = torque * omega
    if not all(math.isfinite(v) for v in (speed, torque, power)):
        raise ValueError("track response exceeds finite numeric range")
    return TrackResponse(Quantity(speed, LINEAR_SPEED), Quantity(torque, TORQUE), Quantity(power, POWER))


def multi_contact_wrench(system, *, positions, normals, forces):
    """Sum supplied point loads after unilateral Coulomb checks.

    Positions, outward normals and forces must already be in one common frame.
    This does not solve for contact loads or represent distributed pressure.
    """
    names = {c.name for c in system.contacts}
    if not names or any(set(m) != names for m in (positions, normals, forces)):
        raise ValueError("positions, normals and forces must name every contact exactly once")
    fs, ms = [], []
    for contact in system.contacts:
        p = _vector3(positions[contact.name], LENGTH, "position")
        n = _unit_vector(normals[contact.name], "normal")
        f = _vector3(forces[contact.name], FORCE, "force")
        fn = sum(a*b for a, b in zip(n, f))
        tangent = math.hypot(*(f[i] - fn*n[i] for i in range(3)))
        capacity = contact.friction.magnitude * max(0., fn)
        tol = 1e-9 * max(1., math.hypot(*f))
        if fn < -tol or tangent > capacity + tol:
            raise ValueError(f"contact {contact.name!r} violates unilateral Coulomb friction")
        if contact.max_normal_force and fn > contact.max_normal_force.magnitude + tol:
            raise ValueError(f"contact {contact.name!r} exceeds normal force limit")
        fs.append(f)
        ms.append(_moment(p, f))
    return _wrench(fs, ms)


def interpolated_thrust(propulsor, angular_speed):
    """Piecewise-linear forward thrust within the declared sample interval."""
    return propulsor_thrust(propulsor, angular_speed)


def propulsion_wrench(system, *, positions, directions, thrusts, reaction_torques):
    """Sum supplied axial thrust and signed reaction torque in a common frame.

    Direction vectors are the declared axes transformed into that frame by the
    caller. No fluid model or power-to-thrust conversion is inferred.
    """
    names = {p.name for p in system.propulsors}
    if not names or any(set(m) != names for m in (positions, directions, thrusts)):
        raise ValueError("positions, directions and thrusts must name every propulsor exactly once")
    if set(reaction_torques) != names:
        raise ValueError("reaction_torques must name every propulsor exactly once")
    fs, ms = [], []
    for prop in system.propulsors:
        p = _vector3(positions[prop.name], LENGTH, "position")
        d = _unit_vector(directions[prop.name], "direction")
        t = _scalar(thrusts[prop.name], FORCE, "thrust")
        reverse = prop.max_reverse_thrust.magnitude if prop.max_reverse_thrust else 0.
        if not -reverse <= t <= prop.max_thrust.magnitude:
            raise ValueError(f"propulsor {prop.name!r} exceeds thrust limits")
        torque = _scalar(reaction_torques[prop.name], TORQUE, "reaction_torque")
        if prop.max_torque and abs(torque) > prop.max_torque.magnitude:
            raise ValueError(f"propulsor {prop.name!r} exceeds torque limit")
        f = tuple(t*x for x in d)
        m = _moment(p, f)
        fs.append(f)
        ms.append(tuple(m[i] + torque*d[i] for i in range(3)))
    return _wrench(fs, ms)


_WHEELED = {"differential_drive", "ackermann_drive", "mecanum_drive", "omni_drive"}
_KINDS = _WHEELED | {"drive", "tracked_drive", "legged_drive", "aerial_propulsion", "marine_propulsion"}
_REFERENCE_LISTS = {
    "wheel_joints", "steering_joints", "track_joints", "leg_joints", "rotor_joints",
    "propeller_joints", "joints", "wheels", "track_links", "links", "contact_links",
    "rotors", "propellers", "actuators", "motors", "left_wheel", "right_wheel",
}
_LENGTH_FIELDS = {"wheel_radius", "track_width", "wheel_separation", "wheel_base", "radius"}
_SYSTEM_FIELDS = {
    "drive": {"joints", "actuators"},
    "differential_drive": {"left_wheel", "right_wheel", "wheel_joints", "joints", "actuators", "motors"} | _LENGTH_FIELDS,
    "ackermann_drive": {"wheel_joints", "steering_joints", "joints", "wheels", "links", "actuators", "wheel_radius", "wheel_base", "track_width"},
    "mecanum_drive": {"wheel_joints", "joints", "wheels", "actuators", "wheel_radius", "wheel_base", "track_width"},
    "omni_drive": {"wheel_joints", "joints", "wheels", "actuators", "wheel_radius", "wheel_base", "track_width"},
    "tracked_drive": {"track_joints", "joints", "track_links", "links", "actuators", "track_width"},
    "legged_drive": {"leg_joints", "joints", "contact_links", "links", "actuators", "locomotion_type",
                     "max_step_height", "max_step_length", "nominal_stance_width"},
    "aerial_propulsion": {"rotor_joints", "joints", "rotors", "actuators", "medium", "fluid_density"},
    "marine_propulsion": {"propeller_joints", "joints", "propellers", "actuators", "medium", "fluid_density", "displaced_volume", "center_of_buoyancy"},
}
_CHILDREN = {
    "drive": set(),
    **{kind: {"wheel", "steering", "ground_contact"} for kind in _WHEELED},
    "tracked_drive": {"track", "ground_contact"},
    "legged_drive": {"ground_contact", "leg"},
    "aerial_propulsion": {"propulsor"},
    "marine_propulsion": {"propulsor"},
}


def mobility_views(model: "RobotModel") -> Tuple[MobilitySystem, ...]:
    """Validate detailed mobility blocks and return immutable semantic views.

    Generic drives explicitly group joints and optional actuators.
    """
    from stacc.rss.model import _reference_values

    if model.rss_version != "2.0":
        return ()
    joints = {joint.name: joint for joint in model.joints}
    frames = {"world"} | {item.name for item in model.frames} | {item.name for item in model.links}
    frame_parents = {item.name: text(item, "parent") for item in model.frames}
    link_names = {item.name for item in model.links}

    def attached_link(frame):
        seen = set()
        while frame not in seen:
            seen.add(frame)
            if frame in frame_parents:
                frame = frame_parents[frame]
            elif frame in joints:
                frame = joints[frame].child
            else:
                break
        return frame if frame in link_names else None

    def rotary(element):
        joint = reference(element, "joint", joints)
        if joints[joint].joint_type not in {"revolute", "continuous"}:
            fail(element, f"{element.kind} requires a rotary joint", "joint")
        return joint

    result = []
    for system in model.mobility_systems:
        if system.kind not in _KINDS:
            continue
        fields(system, _SYSTEM_FIELDS[system.kind] | {"base_frame"})
        if system.kind == "drive" and not system.properties.get("joints"):
            fail(system, "drive requires at least one joint in joints", "joints")
        base = reference(system, "base_frame", frames) if "base_frame" in system.properties else None
        medium = None
        if "medium" in system.properties:
            choices = ("air",) if system.kind == "aerial_propulsion" else (
                ("surface_water", "underwater") if system.kind == "marine_propulsion" else ()
            )
            if not choices:
                fail(system, f"{system.kind} does not define medium", "medium")
            medium = text(system, "medium", choices)
        dims = [(key, number(system, key, LENGTH, positive=True))
                for key in sorted(_LENGTH_FIELDS) if key in system.properties]
        if system.kind == "differential_drive":
            if not {"track_width", "wheel_separation"} & set(system.properties):
                fail(system, "differential_drive requires track_width or wheel_separation")
            for aliases in ({"wheel_radius", "radius"}, {"track_width", "wheel_separation"}):
                if len(aliases & set(system.properties)) > 1:
                    fail(system, "differential_drive cannot specify multiple aliases for the same dimension")
        buoyancy = None
        if "center_of_buoyancy" in system.properties:
            if base is None:
                fail(system, "center_of_buoyancy requires base_frame", "center_of_buoyancy")
            buoyancy = vector(system, "center_of_buoyancy", LENGTH, 3)
        for key, dimension in (("fluid_density", MASS_DENSITY), ("displaced_volume", VOLUME)):
            if key in system.properties:
                if system.kind not in {"aerial_propulsion", "marine_propulsion"}:
                    fail(system, f"{system.kind} does not define {key}", key)
                if key == "displaced_volume" and system.kind != "marine_propulsion":
                    fail(system, "displaced_volume requires marine_propulsion", key)
                dims.append((key, number(system, key, dimension, positive=True)))
        refs = tuple((key, _reference_values(system.properties[key],
                       span=system.property_spans.get(key, system.span)))
                     for key in sorted(_REFERENCE_LISTS) if key in system.properties)
        if system.kind == "drive":
            for key, names in refs:
                if not isinstance(system.properties[key], tuple) or len(set(names)) != len(names):
                    fail(system, f"drive {key} must be an array of distinct names", key)
            for actuator in model.actuators:
                if actuator.name in dict(refs).get("actuators", ()):
                    if text(actuator, "joint") not in dict(refs)["joints"]:
                        fail(system, f"actuator {actuator.name!r} drives a joint outside this group", "actuators")
        locomotion_type = None
        if system.kind == "legged_drive":
            if "locomotion_type" in system.properties:
                locomotion_type = text(system, "locomotion_type", ("biped", "quadruped", "hexapod", "generic"))
            for key in ("max_step_height", "max_step_length", "nominal_stance_width"):
                if key in system.properties:
                    dims.append((key, number(system, key, LENGTH, positive=True)))
        wheels, tracks, steering, contacts, propulsors, legs = [], [], [], [], [], []
        used_names = set()
        used_joints = set()
        for child in system.children:
            if child.kind not in _CHILDREN[system.kind]:
                fail(child, f"unexpected {child.kind!r} in {system.kind}")
            if not child.name or child.name in used_names:
                fail(child, f"{child.kind} requires a unique name in {system.kind}")
            used_names.add(child.name)
            if child.children and child.kind != "propulsor":
                fail(child, f"{child.kind} cannot contain child blocks")
            if child.kind == "wheel":
                fields(child, {"joint", "radius", "width", "roller_angle", "rotational_inertia", "rolling_resistance",
                               "longitudinal_slip_stiffness"})
                joint = rotary(child)
                roller = number(child, "roller_angle", ANGLE) if "roller_angle" in child.properties else None
                if system.kind == "mecanum_drive" and roller is None:
                    fail(child, "mecanum wheel requires roller_angle", "roller_angle")
                if roller is not None and not 0 < abs(roller.magnitude) < 1.5707963267948966:
                    fail(child, "roller_angle must be between 0 and 90 degrees in magnitude", "roller_angle")
                wheels.append(WheelGeometry(child.name, joint, number(child, "radius", LENGTH, positive=True),
                                           number(child, "width", LENGTH, positive=True), roller,
                                           number(child, "rotational_inertia", MASS_MOMENT_OF_INERTIA, positive=True)
                                           if "rotational_inertia" in child.properties else None,
                                           number(child, "rolling_resistance", DIMENSIONLESS, nonnegative=True)
                                           if "rolling_resistance" in child.properties else None,
                                           number(child, "longitudinal_slip_stiffness", FORCE, positive=True)
                                           if "longitudinal_slip_stiffness" in child.properties else None))
            elif child.kind == "track":
                fields(child, {"joint", "sprocket_radius", "width", "contact_length", "shoe_pitch", "shoe_count",
                               "tension", "belt_speed_limit", "shear_stiffness"})
                joint = rotary(child)
                if ("shoe_pitch" in child.properties) != ("shoe_count" in child.properties):
                    fail(child, "track shoe_pitch and shoe_count must be declared together")
                shoe_count = None
                if "shoe_count" in child.properties:
                    count = number(child, "shoe_count", DIMENSIONLESS, positive=True).magnitude
                    if not count.is_integer() or count < 2:
                        fail(child, "track shoe_count must be an integer of at least two", "shoe_count")
                    shoe_count = int(count)
                tracks.append(TrackGeometry(child.name, joint, number(child, "sprocket_radius", LENGTH, positive=True),
                                            number(child, "width", LENGTH, positive=True),
                                            number(child, "contact_length", LENGTH, positive=True),
                                            number(child, "shoe_pitch", LENGTH, positive=True) if shoe_count is not None else None,
                                            shoe_count, number(child, "tension", FORCE, positive=True)
                                            if "tension" in child.properties else None,
                                            number(child, "belt_speed_limit", LINEAR_SPEED, positive=True)
                                            if "belt_speed_limit" in child.properties else None,
                                            number(child, "shear_stiffness", LINEAR_STIFFNESS, positive=True)
                                            if "shear_stiffness" in child.properties else None))
            elif child.kind == "steering":
                fields(child, {"joint", "limits"})
                joint = rotary(child)
                limits = vector(child, "limits", ANGLE, 2)
                if limits[0].magnitude >= limits[1].magnitude:
                    fail(child, "steering limits must be increasing", "limits")
                joint_limits = joints[joint].properties.get("limits")
                if joint_limits and (limits[0].magnitude < joint_limits[0].magnitude or
                                     limits[1].magnitude > joint_limits[1].magnitude):
                    fail(child, "steering limits exceed joint limits", "limits")
                steering.append(SteeringGeometry(child.name, joint, limits))
            elif child.kind == "ground_contact":
                fields(child, {"frame", "friction", "normal", "footprint", "max_normal_force",
                               "normal_stiffness", "normal_damping", "load_position", "load_normal", "load_force"})
                footprint = vector(child, "footprint", LENGTH, 2) if "footprint" in child.properties else None
                if footprint and any(v.magnitude <= 0 for v in footprint):
                    fail(child, "contact footprint dimensions must be positive", "footprint")
                load_keys = {"load_position", "load_normal", "load_force"}
                position = load_normal = force = None
                if load_keys & set(child.properties):
                    if not load_keys <= set(child.properties) or not base:
                        fail(child, "contact loads require base_frame and load_position, load_normal and load_force")
                    position = vector(child, "load_position", LENGTH, 3)
                    load_normal = vector(child, "load_normal", DIMENSIONLESS, 3, unit=True)
                    force = vector(child, "load_force", FORCE, 3)
                    _check_contact_load(child, load_normal, force)
                contacts.append(GroundContact(child.name, reference(child, "frame", frames),
                                               number(child, "friction", DIMENSIONLESS, nonnegative=True),
                                               vector(child, "normal", DIMENSIONLESS, 3, unit=True), footprint,
                                               number(child, "max_normal_force", FORCE, positive=True)
                                               if "max_normal_force" in child.properties else None,
                                               number(child, "normal_stiffness", LINEAR_STIFFNESS, positive=True)
                                               if "normal_stiffness" in child.properties else None,
                                               number(child, "normal_damping", LINEAR_DAMPING, nonnegative=True)
                                               if "normal_damping" in child.properties else None,
                                               position, load_normal, force))
                continue
            elif child.kind == "leg":
                fields(child, {"joints", "foot_frame", "contact", "hip_frame"})
                chain = _reference_values(child.properties.get("joints"),
                                          span=child.property_spans.get("joints", child.span))
                if len(chain) < 2 or len(set(chain)) != len(chain) or any(j not in joints for j in chain):
                    fail(child, "leg requires at least two distinct declared joints", "joints")
                if any(joints[j].joint_type not in {"revolute", "continuous", "prismatic", "spherical", "universal"}
                       for j in chain):
                    fail(child, "leg joints must be movable", "joints")
                if any(joints[a].child != joints[b].parent for a, b in zip(chain, chain[1:])):
                    fail(child, "leg joints must form an ordered connected chain", "joints")
                foot = reference(child, "foot_frame", frames)
                if attached_link(foot) != joints[chain[-1]].child:
                    fail(child, "foot_frame must be attached to the terminal leg link", "foot_frame")
                hip = reference(child, "hip_frame", frames) if "hip_frame" in child.properties else None
                if hip is not None and attached_link(hip) != joints[chain[0]].parent:
                    fail(child, "hip_frame must be attached to the first leg parent link", "hip_frame")
                contact = text(child, "contact")
                legs.append((child, LegChain(child.name, chain, foot, contact, hip)))
                if used_joints.intersection(chain):
                    fail(child, "leg chains cannot share joints", "joints")
                used_joints.update(chain)
                continue
            else:
                fields(child, {"kind", "frame", "joint", "direction", "diameter", "max_thrust",
                               "max_reverse_thrust", "max_power", "max_angular_speed", "max_torque", "pitch"})
                kind = text(child, "kind", ("rotor",) if system.kind == "aerial_propulsion" else ("propeller", "thruster"))
                if medium is None:
                    fail(system, f"{system.kind} with propulsors requires medium", "medium")
                joint = rotary(child) if "joint" in child.properties else None
                diameter = number(child, "diameter", LENGTH, positive=True) if "diameter" in child.properties else None
                if kind != "thruster" and diameter is None:
                    fail(child, f"{kind} requires diameter", "diameter")
                if kind == "thruster" and "pitch" in child.properties:
                    fail(child, "pitch requires a rotor or propeller", "pitch")
                speed = number(child, "max_angular_speed", ANGULAR_SPEED, positive=True) if "max_angular_speed" in child.properties else None
                torque = number(child, "max_torque", TORQUE, positive=True) if "max_torque" in child.properties else None
                pitch = number(child, "pitch", LENGTH, positive=True) if "pitch" in child.properties else None
                thrust = number(child, "max_thrust", FORCE, positive=True)
                samples = []
                sample_names = set()
                for sample in child.children:
                    if sample.kind != "thrust_sample" or not sample.name or sample.name in sample_names or sample.children:
                        fail(sample, "propulsor requires uniquely named thrust_sample leaves")
                    sample_names.add(sample.name)
                    fields(sample, {"angular_speed", "thrust"})
                    sample_speed = number(sample, "angular_speed", ANGULAR_SPEED, nonnegative=True)
                    sample_thrust = number(sample, "thrust", FORCE, nonnegative=True)
                    if samples and sample_speed.magnitude <= samples[-1].angular_speed.magnitude:
                        fail(sample, "thrust samples must have increasing angular_speed", "angular_speed")
                    if speed and sample_speed.magnitude > speed.magnitude or sample_thrust.magnitude > thrust.magnitude:
                        fail(sample, "thrust sample exceeds propulsor limits")
                    samples.append(ThrustSample(sample_speed, sample_thrust))
                if len(samples) == 1:
                    fail(child, "thrust curve requires at least two samples")
                propulsors.append(Propulsor(child.name, kind, reference(child, "frame", frames), joint,
                                            vector(child, "direction", DIMENSIONLESS, 3, unit=True), diameter,
                                            thrust,
                                            number(child, "max_reverse_thrust", FORCE, nonnegative=True)
                                            if "max_reverse_thrust" in child.properties else None,
                                            number(child, "max_power", POWER, positive=True)
                                            if "max_power" in child.properties else None, speed, torque, pitch, tuple(samples)))
            if joint is not None:
                if joint in used_joints:
                    fail(child, f"duplicate mobility joint {joint!r}", "joint")
                used_joints.add(joint)

        # Detailed geometry must agree with any declared joint lists.
        by_key = dict(refs)
        for key, entries in (("wheel_joints", wheels), ("track_joints", tracks),
                             ("steering_joints", steering), ("rotor_joints", propulsors),
                             ("propeller_joints", propulsors)):
            if entries and key in by_key:
                actual = {entry.joint for entry in entries}
                if actual != set(by_key[key]):
                    fail(system, f"{system.kind} {key} must match detailed geometry", key)
        if used_joints and "joints" in by_key and set(by_key["joints"]) != used_joints:
            fail(system, f"{system.kind} joints must match detailed geometry", "joints")
        if wheels and "wheels" in by_key:
            if {joints[wheel.joint].child for wheel in wheels} != set(by_key["wheels"]):
                fail(system, "wheels must match detailed wheel joint children", "wheels")
        if wheels and "left_wheel" in by_key and "right_wheel" in by_key:
            if {joints[wheel.joint].child for wheel in wheels} != set(by_key["left_wheel"] + by_key["right_wheel"]):
                fail(system, "wheel geometry must match left_wheel and right_wheel")
        if system.kind == "ackermann_drive" and wheels and not steering:
            fail(system, "detailed ackermann_drive requires steering blocks")
        if locomotion_type in {"biped", "quadruped", "hexapod"} and not legs:
            fail(system, f"{locomotion_type} requires detailed leg blocks", "locomotion_type")
        if legs:
            if "leg_joints" in dict(refs) and used_joints != set(dict(refs)["leg_joints"]):
                fail(system, "leg_joints must match detailed leg chains", "leg_joints")
            contact_frames = {contact.name: contact.frame for contact in contacts}
            for child, leg in legs:
                if leg.contact not in contact_frames:
                    fail(child, "leg references unknown ground_contact in this drive", "contact")
                if attached_link(contact_frames[leg.contact]) != joints[leg.joints[-1]].child:
                    fail(child, "leg contact must be attached to the terminal leg link", "contact")
            if len({leg.contact for _, leg in legs}) != len(legs):
                fail(system, "legs must use distinct ground contacts")
            expected = {"biped": 2, "quadruped": 4, "hexapod": 6}.get(locomotion_type)
            if expected is not None and len(legs) != expected:
                fail(system, f"{locomotion_type} requires {expected} legs", "locomotion_type")
        if wheels:
            common_radius = next((q for key, q in dims if key in {"wheel_radius", "radius"}), None)
            if common_radius and any(not math.isclose(w.radius.magnitude, common_radius.magnitude, rel_tol=1e-9)
                                     for w in wheels):
                fail(system, "wheel radii must match the declared common radius", "wheel_radius")
        result.append(MobilitySystem(system.name, system.kind, base, medium, refs, tuple(dims),
                                     tuple(wheels), tuple(tracks), tuple(steering), tuple(contacts), tuple(propulsors), buoyancy,
                                     tuple(leg for _, leg in legs), locomotion_type))
    return tuple(result)


def _check_contact_load(element, normal, force):
    n = tuple(q.magnitude for q in normal)
    norm = math.hypot(*n)
    n = tuple(v / norm for v in n)
    f = tuple(q.magnitude for q in force)
    fn = sum(a * b for a, b in zip(n, f))
    tangent = math.hypot(*(a - fn * b for a, b in zip(f, n)))
    friction = number(element, "friction", DIMENSIONLESS, nonnegative=True).magnitude
    tolerance = 1e-9 * max(1.0, math.hypot(*f))
    if fn < -tolerance or tangent > friction * max(0, fn) + tolerance:
        fail(element, "load_force violates the unilateral Coulomb friction cone", "load_force")
    if "max_normal_force" in element.properties:
        limit = number(element, "max_normal_force", FORCE, positive=True).magnitude
        if fn > limit + tolerance:
            fail(element, "load_force exceeds max_normal_force", "load_force")


def _scalar(value, dimension, label):
    if not isinstance(value, Quantity) or value.dimension != dimension or not math.isfinite(value.magnitude):
        raise ValueError(f"{label} requires a finite compatible quantity")
    return value.magnitude


def _components(values, dimension, label, size=3):
    if not isinstance(values, (tuple, list)) or len(values) != size:
        raise ValueError(f"{label} requires {size} quantities")
    return tuple(_scalar(v, dimension, label) for v in values)


def longitudinal_slip(radius, angular_speed, ground_speed, *, speed_floor):
    """Signed regularized rolling slip, positive when tread outruns the ground.

    Both velocities are signed in the same rolling direction. Opposite
    directions can produce magnitude two. The floor is an explicit speed.
    """
    r = _scalar(radius, LENGTH, "radius")
    w = _scalar(angular_speed, ANGULAR_SPEED, "angular_speed")
    v = _scalar(ground_speed, LINEAR_SPEED, "ground_speed")
    floor = _scalar(speed_floor, LINEAR_SPEED, "speed_floor")
    if r <= 0 or floor <= 0:
        raise ValueError("radius and speed_floor must be positive")
    tread = r * w
    if not math.isfinite(tread):
        raise ValueError("tread speed exceeds finite numeric range")
    scale = max(abs(tread), abs(v), floor)
    return Quantity(tread / scale - v / scale, DIMENSIONLESS)


def saturated_traction(slip, stiffness, normal_load, friction, *, lateral_force):
    """Bound a linear slip force by a circular Coulomb limit with given lateral load.

    Stiffness is force per unit dimensionless slip. The lateral force is
    prescribed in the same contact basis. This is a static approximation.
    """
    s = _scalar(slip, DIMENSIONLESS, "slip")
    k = _scalar(stiffness, FORCE, "stiffness")
    load = _scalar(normal_load, FORCE, "normal_load")
    mu = _scalar(friction, DIMENSIONLESS, "friction")
    lateral = _scalar(lateral_force, FORCE, "lateral_force")
    if k <= 0 or load < 0 or mu < 0:
        raise ValueError("stiffness must be positive and load and friction nonnegative")
    capacity = mu * load
    if not math.isfinite(capacity) or abs(lateral) > capacity:
        raise ValueError("lateral force exceeds friction capacity")
    remaining = capacity * math.sqrt(max(0.0, 1 - (lateral / capacity)**2)) if capacity else 0.0
    return Quantity(max(-remaining, min(remaining, k * s)), FORCE)


def wheel_traction(wheel, angular_speed, ground_speed, *, speed_floor, normal_load, friction, lateral_force):
    """Evaluate the declared wheel slip stiffness with the friction-circle cap."""
    if wheel.longitudinal_slip_stiffness is None:
        raise ValueError("wheel has no declared longitudinal_slip_stiffness")
    slip = longitudinal_slip(wheel.radius, angular_speed, ground_speed, speed_floor=speed_floor)
    return slip, saturated_traction(slip, wheel.longitudinal_slip_stiffness, normal_load, friction,
                                    lateral_force=lateral_force)


def track_belt_speed(track, angular_speed):
    """Ideal no-slip pitch-line speed at the sprocket."""
    w = _scalar(angular_speed, ANGULAR_SPEED, "angular_speed")
    speed = track.sprocket_radius.magnitude * w
    if not math.isfinite(speed):
        raise ValueError("belt speed exceeds finite numeric range")
    if track.belt_speed_limit and abs(speed) > track.belt_speed_limit.magnitude:
        raise ValueError("belt speed exceeds declared limit")
    return Quantity(speed, LINEAR_SPEED)


def track_pitch_length(track):
    """Nominal loop length from declared shoe pitch and count."""
    if track.shoe_pitch is None or track.shoe_count is None:
        raise ValueError("track requires shoe_pitch and shoe_count")
    length = track.shoe_pitch.magnitude * track.shoe_count
    if not math.isfinite(length):
        raise ValueError("track pitch length exceeds finite numeric range")
    return Quantity(length, LENGTH)


def track_shear_force(track, displacement, *, normal_load, friction):
    """Elastic shear displacement with a scalar Coulomb cap."""
    if track.shear_stiffness is None:
        raise ValueError("track has no declared shear_stiffness")
    x = _scalar(displacement, LENGTH, "displacement")
    load = _scalar(normal_load, FORCE, "normal_load")
    mu = _scalar(friction, DIMENSIONLESS, "friction")
    if load < 0 or mu < 0:
        raise ValueError("normal_load and friction must be nonnegative")
    force = track.shear_stiffness.magnitude * x
    limit = load * mu
    if not math.isfinite(force) or not math.isfinite(limit):
        raise ValueError("track shear force exceeds finite numeric range")
    return Quantity(max(-limit, min(limit, force)), FORCE)


def spatial_contact_wrench(system):
    """Sum point loads about the base-frame origin in a common base frame.

    Every contact must provide a load. Free moments and terrain compliance
    are outside this contract.
    """
    if not system.base_frame or not system.contacts:
        raise ValueError("a base frame and contacts are required")
    force = [0.0] * 3
    moment = [0.0] * 3
    for contact in system.contacts:
        if contact.load_position is None or contact.load_force is None:
            raise ValueError(f"contact {contact.name!r} has no declared load")
        x, y, z = (q.magnitude for q in contact.load_position)
        a, b, c = (q.magnitude for q in contact.load_force)
        for i, v in enumerate((a, b, c)):
            force[i] += v
        for i, v in enumerate((y*c - z*b, z*a - x*c, x*b - y*a)):
            moment[i] += v
    if not all(math.isfinite(v) for v in force + moment):
        raise ValueError("contact wrench exceeds finite numeric range")
    return tuple(Quantity(v, FORCE) for v in force), tuple(Quantity(v, TORQUE) for v in moment)


def propulsor_thrust(propulsor, angular_speed):
    """Piecewise-linear forward thrust within the declared sample interval."""
    w = _scalar(angular_speed, ANGULAR_SPEED, "angular_speed")
    samples = propulsor.thrust_samples
    if len(samples) < 2 or not samples[0].angular_speed.magnitude <= w <= samples[-1].angular_speed.magnitude:
        raise ValueError("angular_speed is outside the declared thrust curve")
    for left, right in zip(samples, samples[1:]):
        lo, hi = left.angular_speed.magnitude, right.angular_speed.magnitude
        if w <= hi:
            t = (w - lo) / (hi - lo)
            return Quantity((1-t)*left.thrust.magnitude + t*right.thrust.magnitude, FORCE)
    raise ValueError("invalid thrust curve")


def propulsor_shaft_power(propulsor, *, torque, angular_speed):
    """Signed mechanical shaft power, checked against declared magnitude limits."""
    tau = _scalar(torque, TORQUE, "torque")
    omega = _scalar(angular_speed, ANGULAR_SPEED, "angular_speed")
    power = tau * omega
    if not math.isfinite(power):
        raise ValueError("shaft power exceeds finite numeric range")
    for value, limit, label in ((tau, propulsor.max_torque, "torque"),
                                (omega, propulsor.max_angular_speed, "angular_speed"),
                                (power, propulsor.max_power, "power")):
        if limit is not None and abs(value) > limit.magnitude:
            raise ValueError(f"shaft {label} exceeds declared limit")
    return Quantity(power, POWER)


def buoyancy_force(system, gravity):
    """Archimedes force in the base frame for a declared displaced volume."""
    if system.kind != "marine_propulsion" or not system.base_frame:
        raise ValueError("marine propulsion with a base frame is required")
    dims = dict(system.dimensions)
    if not {"fluid_density", "displaced_volume"} <= dims.keys():
        raise ValueError("fluid_density and displaced_volume are required")
    g = _components(gravity, LINEAR_ACCELERATION, "gravity")
    mass = dims["fluid_density"].magnitude * dims["displaced_volume"].magnitude
    result = tuple(-mass * v for v in g)
    if not all(math.isfinite(v) for v in result):
        raise ValueError("buoyancy exceeds finite numeric range")
    return tuple(Quantity(v, FORCE) for v in result)
