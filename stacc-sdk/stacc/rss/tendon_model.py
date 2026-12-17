"""RSS 2.0 tendon routes through segmented soft bodies.

Segment waypoints use a fractional axial coordinate and a local XY offset.
Frame anchors use a local XYZ position. Routes describe rest geometry and
constitutive parameters only; they do not implement a force solver.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING, Tuple, Union

from stacc.rss.domain_fields import fail, fields, number, reference, vector
from stacc.rss.units import (
    ANGLE, DIMENSIONLESS, FORCE, LENGTH, LINEAR_DAMPING, LINEAR_STIFFNESS, Quantity,
    LINEAR_SPEED,
)

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


@dataclass(frozen=True)
class SegmentWaypoint:
    name: str
    segment: str
    axial: Quantity
    offset: tuple


@dataclass(frozen=True)
class FrameAnchor:
    name: str
    frame: str
    position: tuple


@dataclass(frozen=True)
class NodeAnchor:
    name: str
    node: str


@dataclass(frozen=True)
class PulleyGuide:
    name: str
    frame: str
    position: tuple
    axis: tuple
    radius: Quantity
    wrap_angle: Quantity
    friction: Quantity | None


@dataclass(frozen=True)
class TendonRoute:
    name: str
    body: str
    rest_length: Quantity
    stiffness: Quantity
    damping: Quantity
    max_tension: Quantity
    points: Tuple[Union[SegmentWaypoint, FrameAnchor, NodeAnchor, PulleyGuide], ...]


@dataclass(frozen=True)
class TendonResponse:
    length: Quantity
    tension: Quantity
    point_forces: tuple


def straight_tendon_response(route: TendonRoute, positions, length_rate) -> TendonResponse:
    """Evaluate a frictionless straight-segment cable in one common frame.

    The caller resolves every attachment into that frame and supplies the
    total length rate. Pulley guides need a separate wrap/contact solver.
    """
    if any(isinstance(p, PulleyGuide) for p in route.points):
        raise ValueError("pulley guides require a wrap solver")
    if len(route.points) < 2 or set(positions) != {p.name for p in route.points}:
        raise ValueError("positions must name every route point exactly once")

    def scalar(q, dim):
        if not isinstance(q, Quantity) or q.dimension != dim or not math.isfinite(q.magnitude):
            raise ValueError("finite compatible quantities required")
        return q.magnitude

    points = []
    for p in route.points:
        v = positions[p.name]
        if not isinstance(v, (tuple, list)) or len(v) != 3:
            raise ValueError("positions require 3-vectors")
        points.append(tuple(scalar(q, LENGTH) for q in v))
    directions, length = [], 0.
    for a, b in zip(points, points[1:]):
        d = tuple(y-x for x, y in zip(a, b))
        distance = math.hypot(*d)
        if not math.isfinite(distance) or distance <= 0:
            raise ValueError("consecutive tendon points must be distinct and finite")
        directions.append(tuple(x/distance for x in d))
        length += distance
    tension = tendon_tension(route, Quantity(length, LENGTH), length_rate).magnitude
    forces = []
    for i in range(len(points)):
        prev = directions[i-1] if i else (0., 0., 0.)
        nxt = directions[i] if i < len(directions) else (0., 0., 0.)
        forces.append((route.points[i].name, tuple(Quantity(tension*(b-a), FORCE) for a, b in zip(prev, nxt))))
    return TendonResponse(Quantity(length, LENGTH), Quantity(tension, FORCE), tuple(forces))


def tendon_route_views(model: "RobotModel") -> Tuple[TendonRoute, ...]:
    """Validate and expose tendon routes without selecting a backend."""
    if model.rss_version != "2.0":
        return ()

    def walk(elements):
        for element in elements:
            yield element
            yield from walk(element.children)

    bodies = {body.name: body for body in model.soft_bodies}
    frames = {"world"} | {f.name for f in model.frames} | {link.name for link in model.links}
    result = []
    names = set()
    for route in walk(model.elements):
        if route.kind != "tendon_route":
            continue
        if not route.name or route.name in names:
            fail(route, "tendon_route requires a unique name")
        names.add(route.name)
        fields(route, {"body", "rest_length", "stiffness", "damping", "max_tension"})
        body_name = reference(route, "body", bodies)
        segments = {}
        mesh_nodes = {}
        distance = 0.0
        for segment in bodies[body_name].children:
            if segment.kind == "deformable_node":
                mesh_nodes[segment.name] = tuple(q.magnitude for q in vector(segment, "position", LENGTH, 3))
            if segment.kind != "soft_segment":
                continue
            length = number(segment, "length", LENGTH, positive=True).magnitude
            radius = number(segment, "radius", LENGTH, positive=True).magnitude
            segments[segment.name] = (distance, length, radius)
            distance += length

        points = []
        point_names = set()
        previous_local = None
        has_waypoint = False
        for index, child in enumerate(route.children):
            if not child.name or child.name in point_names:
                fail(child, "tendon route points require unique names")
            point_names.add(child.name)
            if child.children:
                fail(child, f"{child.kind} cannot contain child blocks")
            local = None
            if child.kind == "tendon_waypoint":
                if not segments:
                    fail(child, "tendon_waypoint requires a segmented body")
                fields(child, {"segment", "axial", "offset"})
                segment = reference(child, "segment", segments)
                axial = number(child, "axial", DIMENSIONLESS)
                if not 0 <= axial.magnitude <= 1:
                    fail(child, "tendon_waypoint axial must be between 0 and 1", "axial")
                offset = vector(child, "offset", LENGTH, 2)
                start, length, radius = segments[segment]
                x, y = (v.magnitude for v in offset)
                if math.hypot(x, y) > radius + 1e-12:
                    fail(child, "tendon_waypoint offset exceeds segment radius", "offset")
                local = (x, y, start + axial.magnitude * length)
                points.append(SegmentWaypoint(child.name, segment, axial, offset))
                has_waypoint = True
            elif child.kind == "tendon_node_anchor":
                fields(child, {"node"})
                node = reference(child, "node", mesh_nodes)
                local = mesh_nodes[node]
                points.append(NodeAnchor(child.name, node))
                has_waypoint = True
            elif child.kind == "tendon_frame_anchor":
                fields(child, {"frame", "position"})
                points.append(FrameAnchor(child.name, reference(child, "frame", frames),
                                          vector(child, "position", LENGTH, 3)))
            elif child.kind == "tendon_pulley":
                fields(child, {"frame", "position", "axis", "radius", "wrap_angle", "friction"})
                if index == 0 or index == len(route.children) - 1:
                    fail(child, "tendon_pulley must be between route points")
                if route.children[index - 1].kind == "tendon_pulley" or route.children[index + 1].kind == "tendon_pulley":
                    fail(child, "adjacent pulleys require explicit intervening anchors")
                wrap = number(child, "wrap_angle", ANGLE)
                if not 0 < abs(wrap.magnitude) <= 2 * math.pi:
                    fail(child, "pulley wrap_angle must be nonzero and at most 360 degrees", "wrap_angle")
                points.append(PulleyGuide(child.name, reference(child, "frame", frames),
                                          vector(child, "position", LENGTH, 3), vector(child, "axis", DIMENSIONLESS, 3, unit=True),
                                          number(child, "radius", LENGTH, positive=True), wrap,
                                          number(child, "friction", DIMENSIONLESS, nonnegative=True)
                                          if "friction" in child.properties else None))
            else:
                fail(child, f"unexpected {child.kind!r} in tendon_route")
            if local is not None and previous_local is not None and math.dist(local, previous_local) <= 1e-12:
                fail(child, "consecutive tendon waypoints must be distinct")
            previous_local = local
        if len(points) < 2 or not has_waypoint:
            fail(route, "tendon_route requires at least two points including a segment waypoint or node anchor")
        result.append(TendonRoute(
            route.name, body_name, number(route, "rest_length", LENGTH, positive=True),
            number(route, "stiffness", LINEAR_STIFFNESS, positive=True),
            number(route, "damping", LINEAR_DAMPING, nonnegative=True),
            number(route, "max_tension", FORCE, positive=True), tuple(points),
        ))
    return tuple(result)


def _scalar(value, dimension, label):
    if not isinstance(value, Quantity) or value.dimension != dimension or not math.isfinite(value.magnitude):
        raise ValueError(f"{label} requires a finite compatible quantity")
    return value.magnitude


def pulley_path_length(*, start, entry, exit, end, center, axis, radius, wrap_angle):
    """Length of a planar, tangent path around one circular pulley.

    All points and the unit axis must already be in one coordinate frame.
    Entry and exit are explicit tangent points. Signed wrap is right-handed
    about the axis. No frame transforms or moving-pulley dynamics are inferred.
    """
    def components(values, dim, label):
        if not isinstance(values, (tuple, list)) or len(values) != 3:
            raise ValueError(f"{label} requires three quantities")
        return tuple(_scalar(v, dim, label) for v in values)
    start, entry, exit, end, center = (components(p, LENGTH, "point") for p in (start, entry, exit, end, center))
    axis = components(axis, DIMENSIONLESS, "axis")
    r = _scalar(radius, LENGTH, "radius")
    angle = _scalar(wrap_angle, ANGLE, "wrap_angle")
    if r <= 0 or not 0 < abs(angle) <= 2*math.pi or not math.isclose(math.hypot(*axis), 1, rel_tol=1e-6):
        raise ValueError("positive radius, unit axis and nonzero wrap of at most 2pi required")
    def sub(a, b):
        return tuple(x-y for x, y in zip(a, b))
    def dot(a, b):
        return sum(x*y for x, y in zip(a, b))
    def cross(a, b):
        return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
    a, b = sub(entry, center), sub(exit, center)
    tol = 1e-6 * r
    for p in (start, entry, exit, end):
        if abs(dot(sub(p, center), axis)) > tol:
            raise ValueError("pulley path must lie in the pulley plane")
    if abs(math.hypot(*a)-r) > tol or abs(math.hypot(*b)-r) > tol:
        raise ValueError("entry and exit must lie on the pulley rim")
    actual = math.atan2(dot(axis, cross(a, b)), dot(a, b))
    if abs(math.remainder(actual-angle, 2*math.pi)) > 1e-6:
        raise ValueError("wrap_angle does not connect the declared tangent points")
    sign = 1 if angle > 0 else -1
    segments = (sub(entry, start), sub(end, exit))
    for segment, radial in zip(segments, (a, b)):
        length = math.hypot(*segment)
        if length <= tol:
            raise ValueError("straight pulley segments must have positive length")
        tangent = cross(axis, radial)
        if abs(dot(segment, radial)) > 1e-6 * length * r or sign * dot(segment, tangent) <= 0:
            raise ValueError("straight segments must follow the signed pulley tangent")
    total = sum(math.hypot(*s) for s in segments) + r*abs(angle)
    if not math.isfinite(total):
        raise ValueError("pulley path exceeds finite numeric range")
    return Quantity(total, LENGTH)


def capstan_tension_bounds(low_tension, friction, wrap_angle):
    """Static capstan upper bound for a prescribed lower-side tension."""
    low = _scalar(low_tension, FORCE, "low_tension")
    mu = _scalar(friction, DIMENSIONLESS, "friction")
    angle = _scalar(wrap_angle, ANGLE, "wrap_angle")
    if low < 0 or mu < 0 or not 0 < abs(angle) <= 2*math.pi:
        raise ValueError("nonnegative tension and friction and a valid wrap angle required")
    try:
        high = low * math.exp(mu * abs(angle))
    except OverflowError as error:
        raise ValueError("capstan bound exceeds finite numeric range") from error
    if not math.isfinite(high):
        raise ValueError("capstan bound exceeds finite numeric range")
    return low_tension, Quantity(high, FORCE)


def tendon_tension(route, length, length_rate):
    """Tension-only Kelvin–Voigt approximation on a taut route."""
    current = _scalar(length, LENGTH, "length")
    rate = _scalar(length_rate, LINEAR_SPEED, "length_rate")
    if current < 0:
        raise ValueError("length must be nonnegative")
    extension = current - route.rest_length.magnitude
    tension = max(0, route.stiffness.magnitude * extension + route.damping.magnitude * rate) if extension > 0 else 0
    if not math.isfinite(tension) or tension > route.max_tension.magnitude:
        raise ValueError("tendon tension exceeds declared limit")
    return Quantity(tension, FORCE)
