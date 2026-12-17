"""Backend-independent graph analysis and supported RSS kinematic equations.

Four-bar geometry describes an ideal planar mechanism in its own coordinates.
No world-pose, collision, dynamics or general nonlinear closure solver is used.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple, TYPE_CHECKING

from stacc.rss.ast_nodes import SourceSpan
from stacc.rss.errors import RSSModelError
from stacc.rss.units import ANGLE, DIMENSIONLESS, LENGTH, Dimension, Quantity

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel

NUMERICAL_EPS = 1e-12
LINEAR_RESIDUAL_EPS = 1e-10


@dataclass(frozen=True)
class GraphComponent:
    links: Tuple[str, ...]
    joints: Tuple[str, ...]
    cycle_rank: int
    directed_roots: Tuple[str, ...]


@dataclass(frozen=True)
class EquationTerm:
    joint: str
    coefficient: float


@dataclass(frozen=True)
class CoordinateEquation:
    """Sum(coefficient * joint coordinate) = offset, in SI units."""
    name: str
    kind: str
    terms: Tuple[EquationTerm, ...]
    dimension: Dimension
    offset: float
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class FreeCoordinate:
    joint: str
    dimension: Dimension


@dataclass(frozen=True)
class CoordinateDependency:
    """q_joint = offset + sum(term.coefficient * q_term), in SI units."""
    joint: str
    dimension: Dimension
    offset: float
    terms: Tuple[EquationTerm, ...]


@dataclass(frozen=True)
class CoordinateDependencies:
    free: Tuple[FreeCoordinate, ...]
    dependent: Tuple[CoordinateDependency, ...]


@dataclass(frozen=True)
class FourBar:
    name: str
    joints: Tuple[str, str, str, str]
    lengths: Tuple[Quantity, Quantity, Quantity, Quantity]
    input_angle: Optional[Quantity]
    branch: str
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class FourBarPose:
    # A, B, C, D in metres; angles in radians.
    pivots: Tuple[Tuple[float, float], ...]
    input_angle: float
    coupler_angle: float
    output_angle: float
    residual: float
    singular: bool


@dataclass(frozen=True)
class KinematicAnalysis:
    components: Tuple[GraphComponent, ...]
    equations: Tuple[CoordinateEquation, ...]
    four_bars: Tuple[FourBar, ...]
    unverified_constraints: Tuple[str, ...]


def _fail(element, field, message, code="RSS-KINEMATICS"):
    raise RSSModelError(message, span=element.property_spans.get(field, element.span), code=code)


def graph_components(model: "RobotModel") -> Tuple[GraphComponent, ...]:
    """Undirected connected components and independent cycle counts."""
    parent = {link.name: link.name for link in model.links}

    def root(name):
        while parent[name] != name:
            parent[name] = parent[parent[name]]
            name = parent[name]
        return name

    for joint in model.joints:
        a, b = root(joint.parent), root(joint.child)
        if a != b:
            parent[b] = a
    groups = {}
    for link in model.links:
        groups.setdefault(root(link.name), []).append(link.name)
    result = []
    for links in groups.values():
        members = set(links)
        joints = tuple(j.name for j in model.joints if j.parent in members)
        children = {j.child for j in model.joints if j.child in members}
        result.append(GraphComponent(tuple(links), joints, len(joints) - len(links) + 1,
                                     tuple(name for name in links if name not in children)))
    return tuple(result)


def solve_four_bar(bar: FourBar, input_angle: Optional[float] = None) -> FourBarPose:
    """Solve ideal planar circle intersection at an angle in radians.

    A=(0,0), D=(ground,0). Lengths are AB, BC, CD, DA.
    The branch selects the signed side of the directed line B→D.
    Raises ValueError for an unreachable angle or coincident circle centres.
    """
    if input_angle is None:
        if bar.input_angle is None:
            raise ValueError("an input angle is required")
        if bar.input_angle.dimension != ANGLE:
            raise ValueError("input angle must have angle units")
        input_angle = bar.input_angle.magnitude
    if not math.isfinite(input_angle):
        raise ValueError("input angle must be finite")
    if len(bar.lengths) != 4 or any(v.dimension != LENGTH for v in bar.lengths):
        raise ValueError("four lengths with length units are required")
    a, b, c, g = (v.magnitude for v in bar.lengths)
    if any(not math.isfinite(v) or v <= 0 for v in (a, b, c, g)):
        raise ValueError("lengths must be finite and positive")
    if bar.branch not in {"positive", "negative"}:
        raise ValueError("branch must be positive or negative")
    scale = max(a, b, c, g)
    a, b, c, g = (v / scale for v in (a, b, c, g))
    bx, by = a * math.cos(input_angle), a * math.sin(input_angle)
    dx, dy = g - bx, -by
    distance = math.hypot(dx, dy)
    tolerance = NUMERICAL_EPS
    if distance <= tolerance:
        raise ValueError("coincident circle centres have no unique closure")
    if distance > b + c + tolerance or distance < abs(b - c) - tolerance:
        raise ValueError("four-bar cannot close at the requested input angle")
    along = (b*b - c*c + distance*distance) / (2 * distance)
    height_squared = b*b - along*along
    if height_squared < -tolerance:
        raise ValueError("four-bar cannot close at the requested input angle")
    height = math.sqrt(max(0.0, height_squared))
    if bar.branch == "negative":
        height = -height
    ux, uy = dx / distance, dy / distance
    cx, cy = bx + along*ux - height*uy, by + along*uy + height*ux
    phi, psi = math.atan2(cy-by, cx-bx), math.atan2(cy, cx-g)
    residual = max(abs(math.hypot(cx-bx, cy-by)-b), abs(math.hypot(cx-g, cy)-c)) * scale
    return FourBarPose(((0.0, 0.0), (bx*scale, by*scale), (cx*scale, cy*scale), (g*scale, 0.0)),
                       input_angle, phi, psi, residual, abs(height) <= tolerance)


def _check_linear_system(equations, limits, elements):
    """Detect inconsistent affine equalities and interval contradictions.

    General bounded feasibility is not proven by these checks.
    """
    groups = {}
    for equation in equations:
        groups.setdefault(equation.dimension, []).append(equation)
    for group in groups.values():
        names = sorted({term.joint for eq in group for term in eq.terms})
        rows = []
        for eq in group:
            coefficients = {name: 0.0 for name in names}
            for term in eq.terms:
                coefficients[term.joint] += term.coefficient
            row = [coefficients[name] for name in names] + [eq.offset]
            scale = max((abs(x) for x in row[:-1]), default=0)
            if scale == 0:
                if abs(row[-1]) > NUMERICAL_EPS:
                    raise RSSModelError(f"constraint {eq.name!r} is inconsistent", span=eq.span, code="RSS-CONSTRAINT")
                continue
            rows.append(([x / scale for x in row], eq))
        pivot = 0
        for column in range(len(names)):
            selected = max(range(pivot, len(rows)), key=lambda i: abs(rows[i][0][column]), default=None)
            if selected is None or abs(rows[selected][0][column]) <= NUMERICAL_EPS:
                continue
            rows[pivot], rows[selected] = rows[selected], rows[pivot]
            row, origin = rows[pivot]
            factor = row[column]
            row = [v / factor for v in row]
            rows[pivot] = (row, origin)
            for i, (other, source) in enumerate(rows):
                if i == pivot:
                    continue
                factor = other[column]
                if abs(factor) > NUMERICAL_EPS:
                    rows[i] = ([x - factor*y for x, y in zip(other, row)], source)
            pivot += 1
        for row, source in rows:
            active = [(name, coefficient) for name, coefficient in zip(names, row[:-1]) if abs(coefficient) > NUMERICAL_EPS]
            if not active:
                if abs(row[-1]) > LINEAR_RESIDUAL_EPS:
                    raise RSSModelError(f"constraint {source.name!r} conflicts with other equations",
                                        span=source.span, code="RSS-CONSTRAINT")
                continue
            lower = upper = 0.0
            for name, coefficient in active:
                lo, hi = limits.get(name, (-math.inf, math.inf))
                x, y = coefficient * lo, coefficient * hi
                lower += min(x, y)
                upper += max(x, y)
            tolerance = LINEAR_RESIDUAL_EPS * max(1.0, abs(row[-1]))
            if row[-1] < lower - tolerance or row[-1] > upper + tolerance:
                raise RSSModelError(f"constraint {source.name!r} conflicts with joint limits",
                                    span=source.span, code="RSS-CONSTRAINT")


def analyze_kinematics(model: "RobotModel") -> KinematicAnalysis:
    """Extract supported equations and validate their declared feasibility.

    Mimic: q_slave = multiplier*q_master + offset.
    Gear: q_second = ratio*q_first + offset (default zero).
    Coupling: sum(coefficients[i]*q[i]) = offset (default zero).
    Remaining constraints are explicitly listed as unverified.
    """
    from stacc.rss.model import _property_text, _reference_values, _walk

    components = graph_components(model)
    if model.rss_version != "2.0":
        return KinematicAnalysis(components, (), (), ())
    elements = {e.name: e for e in _walk(model.elements) if e.kind == "joint"}
    dimensions = {j.name: LENGTH if j.joint_type == "prismatic" else ANGLE for j in model.joints
                  if j.joint_type in {"revolute", "continuous", "prismatic", "helical", "screw"}}
    limits = {}
    equations = []
    bars = []
    unverified = []
    for name, e in elements.items():
        p = e.properties
        bounds = p.get("limits")
        if bounds is None:
            for lo, hi in (("lower", "upper"), ("min_position", "max_position")):
                if lo in p and hi in p:
                    bounds = (p[lo], p[hi])
                    break
        if bounds is not None and name in dimensions:
            limits[name] = tuple(v.magnitude for v in bounds)
        master = _property_text(e, "mimic") or _property_text(e, "mimic_joint")
        if not master:
            for key in ("mimic_multiplier", "multiplier", "mimic_offset"):
                if key in p:
                    _fail(e, key, f"{key} requires a mimic joint", "RSS-CONSTRAINT")
        if master:
            if "mimic_multiplier" in p and "multiplier" in p:
                _fail(e, "multiplier", "mimic declares two multipliers", "RSS-CONSTRAINT")
            multiplier = p.get("mimic_multiplier", p.get("multiplier"))
            offset = p.get("mimic_offset")
            if multiplier is not None and (not isinstance(multiplier, Quantity) or multiplier.dimension != DIMENSIONLESS):
                _fail(e, "mimic_multiplier", "mimic multiplier must be dimensionless", "RSS-UNIT")
            if offset is not None and (not isinstance(offset, Quantity) or offset.dimension != dimensions[name]):
                _fail(e, "mimic_offset", "mimic offset must match the joint coordinate", "RSS-UNIT")
            equations.append(CoordinateEquation(name, "mimic",
                (EquationTerm(name, 1.0), EquationTerm(master, -(multiplier.magnitude if multiplier else 1.0))),
                dimensions[name], offset.magnitude if offset else 0.0, e.span))
    joints = {j.name: j for j in model.joints}
    for e in model.constraints:
        p = e.properties
        name = e.name or e.kind
        if e.kind in {"gear_constraint", "coupling_constraint"}:
            refs = _reference_values(p["joints"], span=e.span)
            dimension = dimensions[refs[0]]
            if e.kind == "gear_constraint":
                ratio = p.get("ratio", p.get("gear_ratio")).magnitude
                terms = (EquationTerm(refs[1], 1.0), EquationTerm(refs[0], -ratio))
            else:
                terms = tuple(EquationTerm(ref, value.magnitude) for ref, value in zip(refs, p["coefficients"]))
            offset = p.get("offset")
            if offset is not None and (not isinstance(offset, Quantity) or offset.dimension != dimension):
                _fail(e, "offset", "constraint offset must match the joint coordinate", "RSS-UNIT")
            equations.append(CoordinateEquation(name, e.kind, terms, dimension, offset.magnitude if offset else 0.0, e.span))
        elif e.kind == "loop_constraint" and _property_text(e, "mechanism") == "four_bar":
            refs = _reference_values(p["joints"], span=e.span)
            if len(refs) != 4 or len(set(refs)) != 4:
                _fail(e, "joints", "four_bar requires four distinct ordered joints", "RSS-CLOSURE")
            if any(joints[ref].joint_type not in {"revolute", "continuous"} for ref in refs):
                _fail(e, "joints", "four_bar requires rotary joints", "RSS-CLOSURE")
            endpoints = [{joints[ref].parent, joints[ref].child} for ref in refs]
            if any(len(endpoints[i] & endpoints[(i+1) % 4]) != 1 for i in range(4)) or len(set.union(*endpoints)) != 4:
                _fail(e, "joints", "four_bar joints must follow four distinct links in order", "RSS-CLOSURE")
            lengths = p.get("lengths")
            if not isinstance(lengths, tuple) or len(lengths) != 4:
                _fail(e, "lengths", "four_bar requires four lengths", "RSS-CLOSURE")
            if any(not isinstance(v, Quantity) or v.dimension != LENGTH for v in lengths):
                _fail(e, "lengths", "four_bar requires four positive lengths", "RSS-UNIT")
            if any(not math.isfinite(v.magnitude) or v.magnitude <= 0 for v in lengths):
                _fail(e, "lengths", "four_bar lengths must be finite and positive", "RSS-CLOSURE")
            sizes = [v.magnitude for v in lengths]
            if max(sizes) > sum(v for v in sizes) - max(sizes) + NUMERICAL_EPS * max(sizes):
                _fail(e, "lengths", "four_bar lengths cannot form a closed quadrilateral", "RSS-CLOSURE")
            angle = p.get("input_angle")
            if angle is not None and (not isinstance(angle, Quantity) or angle.dimension != ANGLE):
                _fail(e, "input_angle", "four_bar input_angle must have angle units", "RSS-UNIT")
            branch = _property_text(e, "branch") if "branch" in p else "positive"
            if branch not in {"positive", "negative"}:
                _fail(e, "branch", "four_bar branch must be positive or negative", "RSS-CLOSURE")
            bar = FourBar(name, refs, lengths, angle, branch, e.span)
            if angle is not None:
                try:
                    solve_four_bar(bar)
                except ValueError as error:
                    _fail(e, "input_angle", str(error), "RSS-CLOSURE")
            bars.append(bar)
            from stacc.rss.geometric_constraints import validate_four_bar_geometry
            from stacc.rss.kinematics_model import kinematics_view
            joint_views = {j.name: j for j in kinematics_view(model).joints}
            if not validate_four_bar_geometry(bar, joint_views):
                unverified.append(name + ": world-pose and joint-axis consistency")
        elif e.kind == "constraint" and _property_text(e, "type") == "frame":
            # Shape and reference validation occurs in validate_static_geometry.
            pass
        else:
            if e.kind == "loop_constraint" and "mechanism" in p:
                _fail(e, "mechanism", "unsupported loop mechanism; expected four_bar", "RSS-CLOSURE")
            if e.kind == "loop_constraint":
                for key in ("lengths", "input_angle", "branch"):
                    if key in p:
                        _fail(e, key, f"{key} requires a four_bar mechanism", "RSS-CLOSURE")
            unverified.append(name + ": geometric or dynamic feasibility")
    _check_linear_system(equations, limits, elements)
    feasible = _bounded_linear_feasibility(equations, limits)
    if feasible is False:
        raise RSSModelError("coordinate equations and joint limits are jointly inconsistent",
                            span=equations[-1].span, code="RSS-CONSTRAINT")
    if feasible is None:
        unverified.append("linear equations: bounded feasibility exceeds elimination budget")
    from stacc.rss.geometric_constraints import validate_static_geometry
    static_results = validate_static_geometry(model)
    for result in static_results:
        if result.kind == "frame" and result.status == "indeterminate":
            unverified.append(result.name + ": configuration-dependent frame coincidence")
    return KinematicAnalysis(components, tuple(equations), tuple(bars), tuple(unverified))


def coordinate_dependencies(model: "RobotModel") -> CoordinateDependencies:
    """Express scalar coordinates in terms of a deterministic free basis.

    This describes the affine equalities only. Joint bounds still apply to the
    free coordinates and their dependent expressions. Nonlinear constraints
    remain in ``analyze_kinematics(model).unverified_constraints``.
    """
    analysis = analyze_kinematics(model)
    dimensions = {j.name: LENGTH if j.joint_type == "prismatic" else ANGLE for j in model.joints
                  if j.joint_type in {"revolute", "continuous", "prismatic", "helical", "screw"}}
    free, dependent = [], []
    for dimension in sorted(set(dimensions.values())):
        names = sorted(name for name, dim in dimensions.items() if dim == dimension)
        rows = []
        for equation in analysis.equations:
            if equation.dimension != dimension:
                continue
            coefficients = {name: 0.0 for name in names}
            for term in equation.terms:
                coefficients[term.joint] += term.coefficient
            row = [coefficients[name] for name in names] + [equation.offset]
            scale = max((abs(value) for value in row[:-1]), default=0.0)
            if scale:
                rows.append([value / scale for value in row])
        pivots = []
        for column in range(len(names)):
            index = len(pivots)
            selected = max(range(index, len(rows)), key=lambda i: abs(rows[i][column]), default=None)
            if selected is None or abs(rows[selected][column]) <= NUMERICAL_EPS:
                continue
            rows[index], rows[selected] = rows[selected], rows[index]
            factor = rows[index][column]
            rows[index] = [value / factor for value in rows[index]]
            for i, row in enumerate(rows):
                if i != index and abs(row[column]) > NUMERICAL_EPS:
                    factor = row[column]
                    rows[i] = [a - factor*b for a, b in zip(row, rows[index])]
            pivots.append(column)
        free_columns = [i for i in range(len(names)) if i not in pivots]
        free.extend(FreeCoordinate(names[i], dimension) for i in free_columns)
        for row, column in zip(rows, pivots):
            terms = tuple(EquationTerm(names[i], -row[i]) for i in free_columns if abs(row[i]) > NUMERICAL_EPS)
            dependent.append(CoordinateDependency(names[column], dimension, row[-1], terms))
    return CoordinateDependencies(tuple(free), tuple(dependent))



def _bounded_linear_feasibility(equations, limits, budget=2048):
    """Fourier–Motzkin elimination for small affine systems.

    Returns None when the deterministic row budget is exceeded. Numerical
    comparisons use normalized coefficients and a LINEAR_RESIDUAL_EPS SI residual tolerance.
    """
    groups = {}
    for equation in equations:
        groups.setdefault(equation.dimension, []).append(equation)
    eps = NUMERICAL_EPS

    def normalize(coefficients, rhs):
        scale = max((abs(v) for v in coefficients), default=0.0)
        if scale <= eps:
            return None, rhs
        return tuple(v / scale for v in coefficients), rhs / scale

    for group in groups.values():
        names = sorted({term.joint for eq in group for term in eq.terms})
        if len(names) > 32:
            return None
        rows = []
        for eq in group:
            coefficients = {name: 0.0 for name in names}
            for term in eq.terms:
                coefficients[term.joint] += term.coefficient
            row = tuple(coefficients[name] for name in names)
            rows.extend(((row, eq.offset), (tuple(-v for v in row), -eq.offset)))
        for i, name in enumerate(names):
            lo, hi = limits.get(name, (-math.inf, math.inf))
            basis = tuple(float(j == i) for j in range(len(names)))
            if math.isfinite(hi):
                rows.append((basis, hi))
            if math.isfinite(lo):
                rows.append((tuple(-v for v in basis), -lo))
        while names:
            normalized = []
            for row, rhs in rows:
                row, rhs = normalize(row, rhs)
                if row is None:
                    if rhs < -LINEAR_RESIDUAL_EPS:
                        return False
                else:
                    normalized.append((row, rhs))
            rows = normalized
            if not rows:
                break
            counts = [(sum(r[i] > eps for r, _ in rows), sum(r[i] < -eps for r, _ in rows))
                      for i in range(len(names))]
            index = min(range(len(names)), key=lambda i: (counts[i][0]*counts[i][1], i))
            positive = [(r, b) for r, b in rows if r[index] > eps]
            negative = [(r, b) for r, b in rows if r[index] < -eps]
            zero = [(r[:index] + r[index+1:], b) for r, b in rows if abs(r[index]) <= eps]
            if len(zero) + len(positive)*len(negative) > budget:
                return None
            combined = []
            for p, bp in positive:
                for n, bn in negative:
                    a, b = p[index], -n[index]
                    row = tuple(b*x + a*y for j, (x, y) in enumerate(zip(p, n)) if j != index)
                    combined.append((row, b*bp + a*bn))
            rows = zero + combined
            names.pop(index)
        for row, rhs in rows:
            if not row and rhs < -LINEAR_RESIDUAL_EPS:
                return False
    return True

def joint_motion(joint, coordinates):
    """Return a local 4×4 motion transform, excluding the joint's origin.

    Coordinates are dimensioned Quantities in the order of JointView.coordinates.
    Rotations are right-handed. Spherical/floating rotation coordinates are
    rotation vectors. Planar coordinates use the joint normal and its
    deterministic tangent basis. Missing rotary/prismatic axes are errors.
    """
    from stacc.rss.model import Symbol

    values = tuple(coordinates)
    if len(values) != len(joint.coordinates) or any(
        not isinstance(v, Quantity) or v.dimension != spec.dimension or not math.isfinite(v.magnitude)
        for v, spec in zip(values, joint.coordinates)
    ):
        raise ValueError("joint coordinates must match the declared dimensions and count")
    q = [v.magnitude for v in values]
    if not joint.within_limits(values):
        raise ValueError("joint coordinate is outside its limits")

    def axis_vector(raw, default=None):
        if raw is None:
            if default is not None:
                return default
            raise ValueError("joint motion requires an explicit axis")
        if isinstance(raw, Symbol) and raw.value in ("x", "y", "z"):
            v = tuple(float(raw.value == k) for k in ("x", "y", "z"))
        elif isinstance(raw, tuple) and len(raw) == 3 and all(
            isinstance(x, Quantity) and x.dimension == DIMENSIONLESS for x in raw
        ):
            v = tuple(x.magnitude for x in raw)
        else:
            raise ValueError("joint axis must be a dimensionless three-vector")
        norm = math.sqrt(sum(x*x for x in v))
        if not math.isfinite(norm) or norm == 0:
            raise ValueError("joint axis must be finite and nonzero")
        return tuple(x/norm for x in v)

    def rotation(axis, angle):
        x, y, z = axis
        c, s, t = math.cos(angle), math.sin(angle), 1-math.cos(angle)
        return ((t*x*x+c, t*x*y-s*z, t*x*z+s*y),
                (t*x*y+s*z, t*y*y+c, t*y*z-s*x),
                (t*x*z-s*y, t*y*z+s*x, t*z*z+c))

    identity = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
    rot = identity
    pos = (0., 0., 0.)
    kind = joint.kind
    if kind in ("revolute", "continuous", "helical", "screw", "prismatic"):
        axis = axis_vector(joint.axis)
        if kind == "prismatic":
            pos = tuple(q[0]*x for x in axis)
        else:
            rot = rotation(axis, q[0])
            if kind in ("helical", "screw"):
                if joint.pitch is None:
                    raise ValueError("helical motion requires pitch")
                pos = tuple(q[0]*joint.pitch.magnitude*x for x in axis)
    elif kind in ("spherical", "floating"):
        vector = q[-3:]
        angle = math.sqrt(sum(x*x for x in vector))
        if angle:
            rot = rotation(tuple(x/angle for x in vector), angle)
        if kind == "floating":
            pos = tuple(q[:3])
    elif kind == "planar":
        normal = axis_vector(joint.axis, (0., 0., 1.))
        reference = (1., 0., 0.) if abs(normal[0]) < 0.9 else (0., 1., 0.)
        dot = sum(x*y for x, y in zip(reference, normal))
        tangent = tuple(x-dot*y for x, y in zip(reference, normal))
        norm = math.sqrt(sum(x*x for x in tangent))
        u = tuple(x/norm for x in tangent)
        v = (normal[1]*u[2]-normal[2]*u[1], normal[2]*u[0]-normal[0]*u[2],
             normal[0]*u[1]-normal[1]*u[0])
        pos = tuple(q[0]*a + q[1]*b for a, b in zip(u, v))
        rot = rotation(normal, q[2])
    elif kind == "universal":
        first = rotation(axis_vector(joint.axis), q[0])
        second = rotation(axis_vector(joint.second_axis), q[1])
        rot = tuple(tuple(sum(first[i][k]*second[k][j] for k in range(3)) for j in range(3))
                    for i in range(3))
    elif kind != "fixed":
        raise ValueError(f"unsupported joint motion {kind!r}")
    return tuple(tuple(rot[i]) + (pos[i],) for i in range(3)) + ((0., 0., 0., 1.),)
