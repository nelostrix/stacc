"""Typed kinematics views for RSS, independent of any runtime tree or solver."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Optional, Tuple, TYPE_CHECKING

from stacc.rss.ast_nodes import SourceSpan
from stacc.rss.units import ANGLE, LENGTH, Dimension, Quantity

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


# Coordinate names describe the independent coordinates of each joint.
# Rotations for spherical/floating joints are rotation vectors in radians.
JOINT_COORDINATES = {
    "fixed": (),
    "revolute": (("angle", ANGLE),),
    "continuous": (("angle", ANGLE),),
    "prismatic": (("displacement", LENGTH),),
    "helical": (("angle", ANGLE),),
    "screw": (("angle", ANGLE),),
    "universal": (("angle_1", ANGLE), ("angle_2", ANGLE)),
    "planar": (("x", LENGTH), ("y", LENGTH), ("angle", ANGLE)),
    "spherical": (("rx", ANGLE), ("ry", ANGLE), ("rz", ANGLE)),
    "floating": (("x", LENGTH), ("y", LENGTH), ("z", LENGTH),
                 ("rx", ANGLE), ("ry", ANGLE), ("rz", ANGLE)),
}


@dataclass(frozen=True)
class JointCoordinate:
    name: str
    dimension: Dimension


@dataclass(frozen=True)
class MimicRelation:
    joint: str
    multiplier: Optional[Quantity]
    offset: Optional[Quantity]


@dataclass(frozen=True)
class JointView:
    name: str
    parent: str
    child: str
    kind: str
    coordinates: Tuple[JointCoordinate, ...]
    axis: Any
    second_axis: Any
    origin: Optional[Tuple[Quantity, ...]]
    limits: Optional[Tuple[Quantity, Quantity]]
    mimic: Optional[MimicRelation]
    pitch: Optional[Quantity]
    span: Optional[SourceSpan]
    coordinate_limits: Optional[Tuple[Tuple[Quantity, Quantity], ...]] = None

    @property
    def bounds(self):
        """Intervals in coordinate order. An empty tuple means unspecified."""
        if self.limits is not None and len(self.coordinates) == 1:
            return (self.limits,)
        return self.coordinate_limits or ()

    def within_limits(self, coordinates):
        if len(coordinates) != len(self.coordinates) or any(
            not isinstance(q, Quantity) or q.dimension != spec.dimension or not math.isfinite(q.magnitude)
            for q, spec in zip(coordinates, self.coordinates)
        ):
            return False
        return all(
            lo.magnitude <= value.magnitude <= hi.magnitude
            for value, (lo, hi) in zip(coordinates, self.bounds))


@dataclass(frozen=True)
class FrameView:
    name: str
    parent: str
    origin: Optional[Tuple[Quantity, ...]]
    motion_joint: Optional[str]
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class ConstraintView:
    name: Optional[str]
    kind: str
    joints: Tuple[str, ...]
    links: Tuple[str, ...]
    anchors: Tuple[str, ...]
    coefficients: Tuple[Quantity, ...]
    ratio: Optional[Quantity]
    stiffness: Optional[Quantity]
    properties: Mapping[str, Any]
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class KinematicsView:
    joints: Tuple[JointView, ...]
    frames: Tuple[FrameView, ...]
    constraints: Tuple[ConstraintView, ...]
    roots: Tuple[str, ...]


def kinematics_view(model: "RobotModel") -> KinematicsView:
    """Expose validated declarations. No closure, pose or dynamics solver runs.

    Missing values remain None. Unknown extension joint kinds retain their
    kind and properties in the model and have no inferred coordinate layout.
    """
    from stacc.rss.model import _property_text, _symbol_or_text, _reference_values

    def refs(element, key):
        value = element.properties.get(key)
        return _reference_values(value, span=element.span) if value is not None else ()

    joint_elements = {e.name: e for e in _walk_elements(model.elements) if e.kind == "joint"}
    joints = []
    for edge in model.joints:
        element = joint_elements[edge.name]
        p = element.properties
        mimic_name = _property_text(element, "mimic") or _property_text(element, "mimic_joint")
        mimic = (MimicRelation(mimic_name, p.get("mimic_multiplier", p.get("multiplier")),
                               p.get("mimic_offset")) if mimic_name else None)
        limits = p.get("limits")
        if limits is None:
            for low, high in (("lower", "upper"), ("min_position", "max_position")):
                if low in p and high in p:
                    limits = (p[low], p[high])
                    break
        joints.append(JointView(
            edge.name, edge.parent, edge.child, edge.joint_type,
            tuple(JointCoordinate(name, dim) for name, dim in JOINT_COORDINATES.get(edge.joint_type, ())),
            p.get("axis"), p.get("second_axis"), p.get("origin"), limits, mimic,
            p.get("pitch", p.get("lead")), edge.span,
            p.get("coordinate_limits") if model.rss_version == "2.0" else None,
        ))
    frames = tuple(FrameView(e.name, _property_text(e, "parent") or "", e.properties.get("origin"),
                             _property_text(e, "joint") if e.kind == "moving_frame" else None, e.span)
                   for e in model.frames)
    constraints = []
    for e in model.constraints:
        p = e.properties
        constraints.append(ConstraintView(
            e.name, e.kind, refs(e, "joints") or refs(e, "joint"), refs(e, "links") or refs(e, "link"),
            refs(e, "anchors"), p.get("coefficients", ()), p.get("ratio", p.get("gear_ratio")),
            p.get("linear_stiffness", p.get("stiffness")), p, e.span,
        ))
    children = {edge.child for edge in model.joints}
    return KinematicsView(tuple(joints), frames, tuple(constraints),
                          tuple(link.name for link in model.links if link.name not in children))


def _walk_elements(elements):
    from stacc.rss.model import _walk
    yield from _walk(elements)


def validate_kinematics(model: "RobotModel") -> None:
    """Validate additional RSS 2.0 joint and moving-frame contracts."""
    if model.rss_version != "2.0":
        return
    from stacc.rss.errors import RSSModelError
    from stacc.rss.model import Symbol, _property_text
    from stacc.rss.units import DIMENSIONLESS, HELICAL_PITCH

    def fail(element, key, message):
        raise RSSModelError(message, span=element.property_spans.get(key, element.span))

    joints = {e.name: e for e in _walk_elements(model.elements) if e.kind == "joint"}
    for joint in joints.values():
        p = joint.properties
        kind = _property_text(joint, "type")
        pairs = (("lower", "upper"), ("min_position", "max_position"))
        declarations = int("limits" in p)
        for low, high in pairs:
            if (low in p) != (high in p):
                fail(joint, low if low in p else high, f"joint {joint.name!r} requires both {low} and {high}")
            declarations += int(low in p)
        if declarations > 1:
            fail(joint, "limits", f"joint {joint.name!r} declares conflicting limit fields")
        if declarations and kind not in {"revolute", "prismatic", "helical", "screw"}:
            fail(joint, "limits", f"joint {joint.name!r} cannot use scalar limits for {kind}")
        if "coordinate_limits" in p:
            specs = JOINT_COORDINATES.get(kind, ())
            bounds = p["coordinate_limits"]
            if len(specs) < 2:
                fail(joint, "coordinate_limits", "coordinate_limits requires a multi-coordinate joint")
            if not isinstance(bounds, tuple) or len(bounds) != len(specs):
                fail(joint, "coordinate_limits", f"{kind} requires {len(specs)} coordinate limit pairs")
            for pair, (name, dim) in zip(bounds, specs):
                if not isinstance(pair, tuple) or len(pair) != 2 or any(
                    not isinstance(q, Quantity) or q.dimension != dim for q in pair
                ):
                    fail(joint, "coordinate_limits", f"{name} requires two bounds with the coordinate's units")
                if pair[0].magnitude >= pair[1].magnitude:
                    fail(joint, "coordinate_limits", f"{name} requires strictly increasing bounds")
        if kind in {"helical", "screw"}:
            pitch = p.get("pitch", p.get("lead"))
            if not isinstance(pitch, Quantity) or pitch.dimension != HELICAL_PITCH or pitch.magnitude == 0:
                fail(joint, "pitch", f"joint {joint.name!r} requires a non-zero pitch in length per angle")
            if "pitch" in p and "lead" in p:
                fail(joint, "lead", f"joint {joint.name!r} must declare only one of pitch or lead")
        for key in ("max_velocity", "max_speed", "speed", "velocity", "max_acceleration",
                    "max_effort", "effort"):
            if key in p and (not isinstance(p[key], Quantity) or p[key].magnitude <= 0):
                fail(joint, key, f"joint {joint.name!r} {key} must be positive")
        if "second_axis" in p:
            if kind != "universal":
                fail(joint, "second_axis", "second_axis is only defined for universal joints")
            second = p["second_axis"]
            if not isinstance(second, tuple) or len(second) != 3 or any(
                not isinstance(v, Quantity) or v.dimension != DIMENSIONLESS for v in second
            ):
                fail(joint, "second_axis", "second_axis must be a dimensionless three-vector")
            b = tuple(v.magnitude for v in second)
            if not any(b):
                fail(joint, "second_axis", "second_axis cannot be zero")
            first = p.get("axis")
            if isinstance(first, Symbol) and first.value in {"x", "y", "z"}:
                first = tuple(float(first.value == k) for k in ("x", "y", "z"))
            elif isinstance(first, tuple):
                first = tuple(v.magnitude for v in first)
            if isinstance(first, tuple) and len(first) == 3:
                cross = (first[1]*b[2]-first[2]*b[1], first[2]*b[0]-first[0]*b[2],
                         first[0]*b[1]-first[1]*b[0])
                norm_product = sum(x*x for x in first) * sum(x*x for x in b)
                if sum(x*x for x in cross) <= 1e-24 * norm_product:
                    fail(joint, "second_axis", "universal joint axes must not be parallel")
        if "second_axis" in p and "axis" not in p:
            fail(joint, "second_axis", "second_axis requires a first axis")

    for frame in model.frames:
        if frame.kind != "moving_frame":
            continue
        target = _property_text(frame, "joint")
        if target not in joints:
            fail(frame, "joint", f"moving_frame {frame.name!r} references unknown joint {target!r}")
        kind = _property_text(joints[target], "type")
        if kind not in JOINT_COORDINATES or not JOINT_COORDINATES[kind]:
            fail(frame, "joint", f"moving_frame {frame.name!r} requires a joint with known motion")
        if "origin" not in frame.properties:
            fail(frame, "origin", f"moving_frame {frame.name!r} requires an explicit origin")

    from stacc.rss.kinematic_equations import analyze_kinematics
    analyze_kinematics(model)
