"""RSS geometric checks in SI units, independent of runtime backends.

A joint origin is the parent-to-child transform at zero coordinate. Joint axes
are expressed in the joint (child at zero) frame. Missing geometry is unknown.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Optional, Tuple, TYPE_CHECKING

from stacc.rss.errors import RSSModelError
from stacc.rss.units import ANGLE, LENGTH, Quantity

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel

Matrix = tuple
IDENTITY = ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))


@dataclass(frozen=True)
class GeometryTolerance:
    """Absolute SI tolerances plus a relative link-length tolerance."""
    position: float = 1e-8  # metres
    angle: float = 1e-8     # radians
    relative_length: float = 1e-9

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in (self.position, self.angle, self.relative_length)):
            raise ValueError("geometry tolerances must be finite and positive")


DEFAULT_TOLERANCE = GeometryTolerance()


@dataclass(frozen=True)
class ConstraintResidual:
    name: str
    kind: str
    status: str  # satisfied, violated, or indeterminate
    position_error: Optional[float] = None
    angle_error: Optional[float] = None
    reason: Optional[str] = None


def multiply(a, b):
    return tuple(tuple(sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)) for i in range(4))


def inverse(a):
    return tuple(tuple(a[j][i] for j in range(3)) + (-sum(a[j][i]*a[j][3] for j in range(3)),)
                 for i in range(3)) + ((0., 0., 0., 1.),)


def pose_transform(origin):
    """Convert an explicit XYZ/RPY pose to a homogeneous transform."""
    if origin is None or len(origin) != 6 or any(
        not isinstance(v, Quantity) or v.dimension != (LENGTH if i < 3 else ANGLE)
        or not math.isfinite(v.magnitude) for i, v in enumerate(origin)
    ):
        raise ValueError("pose requires three lengths and three angles")
    x, y, z, r, p, w = (v.magnitude for v in origin)
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    return ((cw*cp, cw*sp*sr-sw*cr, cw*sp*cr+sw*sr, x),
            (sw*cp, sw*sp*sr+cw*cr, sw*sp*cr-cw*sr, y),
            (-sp, cp*sr, cp*cr, z), (0., 0., 0., 1.))


def transform_error(a, b):
    """Translation distance in metres and shortest rotation angle in radians."""
    delta = multiply(inverse(a), b)
    distance = math.sqrt(sum(delta[i][3]**2 for i in range(3)))
    sine = math.sqrt(sum((delta[i][j]-delta[j][i])**2 for i, j in ((2, 1), (0, 2), (1, 0)))) / 2
    cosine = max(-1., min(1., (sum(delta[i][i] for i in range(3))-1)/2))
    return distance, math.atan2(sine, cosine)


def rotation_vector(transform):
    """Shortest signed rotation vector, including rotations near pi."""
    r = transform
    trace = sum(r[i][i] for i in range(3))
    if trace > 0:
        s = 2 * math.sqrt(max(0., 1 + trace))
        w, x, y, z = s/4, (r[2][1]-r[1][2])/s, (r[0][2]-r[2][0])/s, (r[1][0]-r[0][1])/s
    else:
        i = max(range(3), key=lambda k: r[k][k])
        j, k = (i+1) % 3, (i+2) % 3
        s = 2 * math.sqrt(max(0., 1 + r[i][i] - r[j][j] - r[k][k]))
        v = [0., 0., 0.]
        v[i], v[j], v[k] = s/4, (r[j][i]+r[i][j])/s, (r[k][i]+r[i][k])/s
        w, (x, y, z) = (r[k][j]-r[j][k])/s, v
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    norm = math.hypot(x, y, z)
    factor = 2 * math.atan2(norm, w) / norm if norm > 1e-15 else 2.
    return tuple(factor * a for a in (x, y, z))


def _axis(raw):
    from stacc.rss.model import Symbol
    if isinstance(raw, Symbol) and raw.value in ("x", "y", "z"):
        return tuple(float(raw.value == v) for v in ("x", "y", "z"))
    if isinstance(raw, tuple) and len(raw) == 3:
        values = tuple(v.magnitude for v in raw)
        norm = math.hypot(*values)
        if norm and math.isfinite(norm):
            return tuple(v/norm for v in values)
    raise ValueError("explicit nonzero axis required")


def _pivot_axis(joint, link):
    transform = pose_transform(joint.origin)
    axis = _axis(joint.axis)
    if link == joint.child:
        return (0., 0., 0.), axis
    return tuple(transform[i][3] for i in range(3)), tuple(
        sum(transform[i][j]*axis[j] for j in range(3)) for i in range(3))


def validate_four_bar_geometry(bar, joints, tolerance=DEFAULT_TOLERANCE):
    """Check each rigid link's pivot spacing and hinge axes in its own frame.

    Returns False when any required origin or axis is unspecified. Raises a
    source-located model error for contradictory explicit geometry.
    """
    if any(joints[name].origin is None or joints[name].axis is None for name in bar.joints):
        return False
    for i, length in enumerate(bar.lengths):
        first, second = joints[bar.joints[i]], joints[bar.joints[(i+1) % 4]]
        shared = {first.parent, first.child} & {second.parent, second.child}
        if len(shared) != 1:
            raise RSSModelError("four_bar adjacent joints must share one link", span=bar.span, code="RSS-CLOSURE")
        link = next(iter(shared))
        try:
            p, u = _pivot_axis(first, link)
            q, v = _pivot_axis(second, link)
        except ValueError as error:
            raise RSSModelError(str(error), span=bar.span, code="RSS-CLOSURE") from error
        displacement = tuple(b-a for a, b in zip(p, q))
        distance = math.hypot(*displacement)
        limit = tolerance.position + tolerance.relative_length * length.magnitude
        cross = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
        parallel_error = math.atan2(math.hypot(*cross), abs(sum(a*b for a, b in zip(u, v))))
        if parallel_error > tolerance.angle:
            raise RSSModelError(f"four_bar link {link!r} has nonparallel hinge axes",
                                span=bar.span, code="RSS-CLOSURE")
        if abs(sum(a*b for a, b in zip(displacement, u))) > limit:
            raise RSSModelError(f"four_bar link {link!r} pivots are outside the planar mechanism",
                                span=bar.span, code="RSS-CLOSURE")
        if abs(distance - length.magnitude) > limit:
            raise RSSModelError(f"four_bar link {link!r} pivot spacing disagrees with declared length",
                                span=bar.span, code="RSS-CLOSURE")
    return True


def frame_constraints(model):
    """Validate and return named frame-coincidence constraints."""
    from stacc.rss.model import _property_text, _reference_values
    result = []
    frames = {f.name for f in model.frames}
    for element in model.constraints:
        if element.kind != "constraint" or _property_text(element, "type") != "frame":
            continue
        if set(element.properties) - {"type", "frames", "description", "note"}:
            key = sorted(set(element.properties) - {"type", "frames", "description", "note"})[0]
            raise RSSModelError("frame constraint only supports coincidence of two frames",
                                span=element.property_spans.get(key, element.span), code="RSS-CONSTRAINT")
        refs = _reference_values(element.properties.get("frames"), span=element.property_spans.get("frames", element.span))
        if len(refs) != 2 or refs[0] == refs[1] or any(ref not in frames for ref in refs):
            raise RSSModelError("frame constraint requires two distinct named frames",
                                span=element.property_spans.get("frames", element.span), code="RSS-CONSTRAINT")
        result.append((element, refs))
    return tuple(result)


def evaluate_geometric_constraints(model: "RobotModel", coordinates: Mapping[str, tuple],
                                   tolerance=DEFAULT_TOLERANCE, *, world_poses=None, _include_equations=True,
                                   _vectors=None, _analysis=None) -> Tuple[ConstraintResidual, ...]:
    """Evaluate loop and frame residuals at explicitly supplied joint coordinates.

    Missing coordinates, origins or axes are never replaced by zero. Fixed
    joints need no coordinates. Disconnected coordinate systems cannot be
    compared. A satisfied result is local to this configuration.
    """
    from stacc.rss.kinematic_equations import joint_motion
    from stacc.rss.model import _property_text, _reference_values

    if model.rss_version != "2.0":
        return ()
    view = model.kinematics
    joints = {j.name: j for j in view.joints}
    if set(coordinates) - set(joints):
        raise ValueError("coordinates reference unknown joints")
    for name, values in coordinates.items():
        joint = joints[name]
        if not isinstance(values, (tuple, list)) or len(values) != len(joint.coordinates) or any(
            not isinstance(v, Quantity) or v.dimension != spec.dimension or not math.isfinite(v.magnitude)
            for v, spec in zip(values, joint.coordinates)
        ):
            raise ValueError(f"joint {name!r}: coordinates must match declared dimensions and count")
        if not joint.within_limits(values):
            raise ValueError(f"joint {name!r}: coordinate outside limits")
    adjacency = {link.name: [] for link in model.links}
    world_poses = dict(world_poses or {})
    if set(world_poses) - set(adjacency):
        raise ValueError("world poses reference unknown links")
    anchors = {name: pose_transform(origin) for name, origin in world_poses.items()}
    transforms, reasons = {}, {}
    for name, joint in joints.items():
        if joint.origin is None:
            reasons[name] = "joint origin unspecified"
            continue
        if name not in coordinates and joint.coordinates:
            reasons[name] = "joint coordinates unspecified"
            continue
        try:
            motion = joint_motion(joint, coordinates.get(name, ()))
            transform = multiply(pose_transform(joint.origin), motion)
        except ValueError as error:
            reasons[name] = str(error)
            continue
        transforms[name] = transform
        adjacency[joint.parent].append((joint.child, name, transform))
        adjacency[joint.child].append((joint.parent, name, inverse(transform)))

    poses, components, tree_edges = {}, {}, set()
    for root in list(anchors) + list(adjacency):
        if root in poses:
            continue
        poses[root], components[root] = anchors.get(root, IDENTITY), "world" if root in anchors else root
        pending = [root]
        while pending:
            current = pending.pop()
            for other, edge, transform in adjacency[current]:
                if other in poses:
                    continue
                poses[other] = multiply(poses[current], transform)
                components[other] = components[root]
                tree_edges.add(edge)
                pending.append(other)

    def residual(name, kind, first, second):
        distance, angle = transform_error(first, second)
        if _vectors is not None:
            delta = multiply(inverse(first), second)
            _vectors.append((tuple(delta[i][3] for i in range(3)), rotation_vector(delta)))
        status = "satisfied" if distance <= tolerance.position and angle <= tolerance.angle else "violated"
        return ConstraintResidual(name, kind, status, distance, angle)

    def scalar_residual(name, kind, value, angular):
        if _vectors is not None:
            _vectors.append((() if angular else (value,), (value,) if angular else ()))
        limit = tolerance.angle if angular else tolerance.position
        return ConstraintResidual(name, kind, "satisfied" if abs(value) <= limit else "violated",
                                  None if angular else abs(value), abs(value) if angular else None)

    results = []
    for name, expected in anchors.items():
        results.append(residual(name, "world_anchor", expected, poses[name]))
    for name, joint in joints.items():
        if name in transforms and name not in tree_edges:
            results.append(residual(name, "joint_loop", multiply(poses[joint.parent], transforms[name]), poses[joint.child]))
        elif name in reasons:
            results.append(ConstraintResidual(name, "joint_transform", "indeterminate", reason=reasons[name]))

    frame_map = {f.name: f for f in view.frames}
    def frame_pose(name, seen=frozenset()):
        if name in seen:
            return None
        if name in poses:
            return components[name], poses[name]
        if name == "world":
            return "world", IDENTITY
        if name in joints:
            joint = joints[name]
            if name not in transforms:
                return None
            return components[joint.parent], multiply(poses[joint.parent], transforms[name])
        frame = frame_map.get(name)
        if frame is None or frame.origin is None:
            return None
        parent = frame_pose(frame.parent, seen | {name})
        if parent is None:
            return None
        transform = pose_transform(frame.origin)
        if frame.motion_joint:
            joint = joints[frame.motion_joint]
            if frame.motion_joint not in coordinates:
                return None
            try:
                transform = multiply(transform, joint_motion(joint, coordinates[frame.motion_joint]))
            except ValueError:
                return None
        return parent[0], multiply(parent[1], transform)

    for element, refs in frame_constraints(model):
        first, second = (frame_pose(ref) for ref in refs)
        name = element.name or "frame"
        if first is None or second is None or first[0] != second[0]:
            results.append(ConstraintResidual(name, "frame", "indeterminate",
                                              reason="frame poses unavailable or in disconnected components"))
        else:
            results.append(residual(name, "frame", first[1], second[1]))

    for element in model.constraints:
        name = element.name or element.kind
        if element.kind == "loop_constraint":
            refs = _reference_values(element.properties.get("joints"), span=element.span)
            if any(ref not in transforms for ref in refs):
                results.append(ConstraintResidual(name, "loop", "indeterminate",
                                                  reason="joint transforms unavailable"))
                continue
            # Walk this declared cycle independently of the spanning tree.
            first = joints[refs[0]]
            start, current = first.parent, first.child
            closure = transforms[first.name]
            remaining = set(refs[1:])
            while remaining:
                edge_name = next((ref for ref in sorted(remaining)
                                  if current in (joints[ref].parent, joints[ref].child)), None)
                if edge_name is None:
                    break
                edge = joints[edge_name]
                forward = current == edge.parent
                closure = multiply(closure, transforms[edge_name] if forward else inverse(transforms[edge_name]))
                current = edge.child if forward else edge.parent
                remaining.remove(edge_name)
            if remaining or current != start:
                results.append(ConstraintResidual(name, "loop", "indeterminate", reason="cycle traversal unavailable"))
            else:
                results.append(residual(name, "loop", IDENTITY, closure))
        elif element.kind in {"gear_constraint", "coupling_constraint"} or (
            element.kind == "constraint" and _property_text(element, "type") == "frame"
        ):
            continue
        else:
            results.append(ConstraintResidual(name, element.kind, "indeterminate",
                                              reason="constraint geometry is not implemented"))
    # Avoid recursion during the coordinate-free static validation pass.
    if _include_equations:
        from stacc.rss.kinematic_equations import analyze_kinematics
        analysis = _analysis if _analysis is not None else analyze_kinematics(model)
        for equation in analysis.equations:
            if any(term.joint not in coordinates for term in equation.terms):
                results.append(ConstraintResidual(equation.name, equation.kind, "indeterminate",
                                                  reason="joint coordinates unspecified"))
                continue
            error = sum(term.coefficient * coordinates[term.joint][0].magnitude
                        for term in equation.terms) - equation.offset
            angular = equation.dimension == ANGLE
            results.append(scalar_residual(equation.name, equation.kind, error, angular))
        for bar in analysis.four_bars:
            if any(name not in transforms for name in bar.joints) or len(
                {components[joints[name].parent] for name in bar.joints}
            ) != 1:
                results.append(ConstraintResidual(bar.name, "four_bar_geometry", "indeterminate",
                                                  reason="four-bar world poses unavailable"))
                continue
            pivots = [multiply(poses[joints[name].parent], pose_transform(joints[name].origin))
                      for name in bar.joints]
            points = [tuple(p[i][3] for i in range(3)) for p in pivots]
            axis = _axis(joints[bar.joints[0]].axis)
            axis = tuple(sum(pivots[0][i][j]*axis[j] for j in range(3)) for i in range(3))
            def sub(a, b):
                return tuple(x-y for x, y in zip(a, b))
            def signed_cross(a, b):
                return sum(axis[i] * (a[(i+1) % 3]*b[(i+2) % 3] - a[(i+2) % 3]*b[(i+1) % 3])
                           for i in range(3))
            def dot(a, b):
                return sum(x*y for x, y in zip(a, b))
            a, b, c, d = points
            ground, crank = sub(d, a), sub(b, a)
            if bar.input_angle is not None:
                if min(math.hypot(*ground), math.hypot(*crank)) <= tolerance.position:
                    if _vectors is not None:
                        _vectors.append(((), (0.,)))
                    results.append(ConstraintResidual(bar.name, "four_bar_input", "indeterminate",
                                                      reason="input angle has a degenerate baseline"))
                else:
                    measured = math.atan2(signed_cross(ground, crank), dot(ground, crank))
                    difference = measured - bar.input_angle.magnitude
                    results.append(scalar_residual(bar.name, "four_bar_input",
                        math.atan2(math.sin(difference), math.cos(difference)), True))
            diagonal = sub(d, b)
            length = math.hypot(*diagonal)
            if length <= tolerance.position:
                if _vectors is not None:
                    _vectors.append(((0.,), ()))
                results.append(ConstraintResidual(bar.name, "four_bar_branch", "indeterminate",
                                                  reason="coincident circle centers"))
            else:
                side = signed_cross(diagonal, sub(c, b)) / length
                violation = min(0., side) if bar.branch == "positive" else max(0., side)
                results.append(scalar_residual(bar.name, "four_bar_branch", violation, False))
    return tuple(results)


def validate_static_geometry(model):
    """Reject only contradictions provable without choosing joint coordinates."""
    results = evaluate_geometric_constraints(model, {}, _include_equations=False)
    for result in results:
        if result.status != "violated":
            continue
        if result.kind == "frame":
            element = next(e for e, _ in frame_constraints(model) if (e.name or "frame") == result.name)
        elif result.kind == "loop":
            element = next(e for e in model.constraints if e.kind == "loop_constraint"
                           and (e.name or e.kind) == result.name)
        else:
            from stacc.rss.model import _walk
            element = next(e for e in _walk(model.elements) if e.kind == "joint" and e.name == result.name)
        raise RSSModelError(f"{result.kind} {result.name!r} has inconsistent geometric closure "
                            f"({result.position_error:g} m, {result.angle_error:g} rad)",
                            span=element.span, code="RSS-CLOSURE")
    return results
