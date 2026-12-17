"""Strict, backend-independent RSS fixed-arm exchange adapters.

The legacy Robot exporters remain available for legacy callers. This API starts
with a validated RobotModel and refuses fields outside its declared profile.
No runtime, controller or hardware is selected by validation.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import re
import xml.etree.ElementTree as ET

from stacc.rss.model import RobotModel, Symbol
from stacc.rss.units import DIMENSIONLESS, Quantity

FORMATS = ("urdf", "sdf", "mjcf", "usd", "ros2")
# 'conditional' means the restrictions in assess_model apply.
CAPABILITIES = {
    "fixed_tree":        ("conditional", "conditional", "conditional", "unsupported", "conditional"),
    "scalar_joints":     ("conditional", "conditional", "conditional", "unsupported", "conditional"),
    "joint_limits":      ("supported", "supported", "conditional", "unsupported", "supported"),
    "velocity_limits":   ("supported", "supported", "metadata_only", "unsupported", "supported"),
    "effort_limits":     ("supported", "supported", "conditional", "unsupported", "supported"),
    "joint_dynamics":    ("supported", "supported", "supported", "unsupported", "supported"),
    "mass_inertia":      ("supported", "supported", "conditional", "unsupported", "supported"),
    "primitive_geometry":("supported", "supported", "supported", "unsupported", "supported"),
    "separate_geometry": ("supported", "supported", "supported", "unsupported", "supported"),
    "visual_color":      ("supported", "supported", "supported", "unsupported", "supported"),
    "effort_motor":      ("transmission", "unsupported", "supported", "unsupported", "metadata_only"),
    "frames":            ("unsupported", "unsupported", "unsupported", "unsupported", "unsupported"),
    "constraints":       ("unsupported", "unsupported", "unsupported", "unsupported", "unsupported"),
    "sensors":           ("unsupported", "unsupported", "unsupported", "unsupported", "unsupported"),
    "soft_bodies":       ("unsupported", "unsupported", "unsupported", "unsupported", "unsupported"),
    "mobility":          ("unsupported", "unsupported", "unsupported", "unsupported", "unsupported"),
    "assemblies":        ("unsupported", "unsupported", "unsupported", "unsupported", "unsupported"),
    "extensions":        ("unsupported", "unsupported", "unsupported", "unsupported", "unsupported"),
    "hardware":          ("unverified", "unverified", "unverified", "unverified", "unverified"),
}


def capability_map(format: str) -> dict[str, str]:
    """Return the declared capabilities of this adapter, not a simulator claim."""
    if format not in FORMATS:
        raise ValueError(f"unknown RSS exchange format {format!r}")
    result = {feature: values[FORMATS.index(format)] for feature, values in CAPABILITIES.items()}
    if format == "usd":
        result.update(fixed_tree="conditional", scalar_joints="conditional", joint_limits="supported",
                      velocity_limits="metadata_only", effort_limits="metadata_only",
                      joint_dynamics="conditional", mass_inertia="supported",
                      primitive_geometry="supported", separate_geometry="supported",
                      visual_color="supported", effort_motor="metadata_only", frames="conditional")
    if format in {"urdf", "sdf", "ros2"}:
        result["mesh_geometry"] = "conditional"
    if format in {"mjcf", "usd"}:
        result.update(mesh_geometry="conditional", named_materials="conditional")
        if format == "mjcf":
            result["frames"] = "conditional"
    return result


@dataclass(frozen=True)
class ConversionDiagnostic:
    code: str
    severity: str
    path: str
    message: str
    file: str | None = None
    line: int | None = None
    col: int | None = None


@dataclass(frozen=True)
class ConversionReport:
    format: str
    diagnostics: tuple[ConversionDiagnostic, ...]

    def allowed(self, *, allow_lossy: bool = False) -> bool:
        return not any(d.severity == "error" or (d.severity == "warning" and allow_lossy is not True)
                       for d in self.diagnostics)


class ConversionError(ValueError):
    def __init__(self, report: ConversionReport):
        self.report = report
        super().__init__("; ".join(f"{d.path}: {d.message}" for d in report.diagnostics))


@dataclass(frozen=True)
class FeatureAssessment:
    feature: str
    capability: str
    diagnostics: tuple[ConversionDiagnostic, ...]

    @property
    def status(self):
        if self.capability in {"unsupported", "unverified"} or any(d.severity == "error" for d in self.diagnostics):
            return "blocked"
        if any(d.severity == "warning" for d in self.diagnostics):
            return "loss_reported"
        return self.capability


def assess_features(model: RobotModel, format: str, *, workspace=None):
    """Return requested feature capabilities alongside the complete loss report."""
    report = assess_model(model, format, workspace=workspace)
    capabilities = capability_map(format)
    requested = {"fixed_tree", "mass_inertia"}
    if model.joints:
        requested.add("scalar_joints")
    if any(j.joint_type != "fixed" for j in model.joints):
        requested.update(("joint_limits", "velocity_limits", "effort_limits", "joint_dynamics"))
    for link in model.links:
        for child in link.children:
            if child.kind in {"visual", "collision"}:
                requested.add("separate_geometry")
                shape = _text(child.properties.get("shape"))
                requested.add("mesh_geometry" if shape in {"mesh", "convex_mesh"} else "primitive_geometry")
                if "color" in child.properties: requested.add("visual_color")
                if "material" in child.properties: requested.add("named_materials")
    for name, collection in (("frames", model.frames), ("effort_motor", model.actuators),
                             ("constraints", model.constraints), ("sensors", model.sensors),
                             ("soft_bodies", model.soft_bodies), ("mobility", model.mobility_systems),
                             ("assemblies", model.assemblies), ("named_materials", model.materials),
                             ("mesh_geometry", model.assets), ("extensions", model.extension_manifest)):
        if collection: requested.add(name)

    def feature_for(d):
        key = d.path.rsplit(".", 1)[-1]
        if d.code in {"RSS-ADAPTER-BASE", "RSS-ADAPTER-TREE"}: return "fixed_tree"
        if key == "max_velocity" or d.code == "RSS-ADAPTER-VELOCITY": return "velocity_limits"
        if key == "max_effort": return "effort_limits"
        if key in {"friction", "damping"}: return "joint_dynamics"
        if d.code == "RSS-ADAPTER-USD-MOTOR" or d.path.startswith("actuator."): return "effort_motor"
        if d.path.startswith("frame."): return "frames"
        if d.code == "RSS-ADAPTER-MATERIAL" or d.path.startswith("material."): return "named_materials"
        for prefix, feature in (("constraint.", "constraints"), ("sensor.", "sensors"),
                                ("soft_body.", "soft_bodies"), ("assembly.", "assemblies")):
            if d.path.startswith(prefix): return feature
        if d.code in {"RSS-ADAPTER-ASSET", "RSS-ADAPTER-MESH-COLLISION"}: return "mesh_geometry"
        if d.code == "RSS-ADAPTER-INERTIA" or d.path.startswith("inertia."): return "mass_inertia"
        if d.code == "RSS-ADAPTER-JOINT": return "scalar_joints"
        if d.path.startswith(("visual.", "collision.")): return "separate_geometry"
        return "unmapped"

    grouped = {}
    for diagnostic in report.diagnostics:
        feature = feature_for(diagnostic)
        grouped.setdefault(feature, []).append(diagnostic)
    requested.update(grouped)
    features = tuple(FeatureAssessment(name, capabilities.get(name, "unsupported"), tuple(grouped.get(name, ())))
                     for name in sorted(requested))
    return features, report


Pose = tuple[float, float, float, float, float, float]
ZERO: Pose = (0., 0., 0., 0., 0., 0.)


@dataclass(frozen=True)
class Geometry:
    shape: str
    size: tuple[float, ...]  # box full dimensions, sphere radius, cylinder radius/length
    origin: Pose
    color: tuple[float, ...] | None = None
    uri: str | None = None


@dataclass(frozen=True)
class Link:
    name: str
    mass: float
    origin: Pose
    inertia: tuple[float, ...]  # xx yy zz xy xz yz in the inertial frame
    visual: Geometry | None
    collision: Geometry | None


@dataclass(frozen=True)
class Joint:
    name: str
    parent: str
    child: str
    type: str
    origin: Pose
    axis: tuple[float, ...]
    limits: tuple[float, ...] | None
    velocity: float | None
    effort: float | None
    damping: float
    friction: float


@dataclass(frozen=True)
class Motor:
    name: str
    joint: str


@dataclass(frozen=True)
class ExchangeModel:
    name: str
    links: tuple[Link, ...]
    joints: tuple[Joint, ...]
    motors: tuple[Motor, ...]


def _text(v):
    return v.value if isinstance(v, Symbol) else v if isinstance(v, str) else None


def _number(v):
    if not isinstance(v, Quantity) or not math.isfinite(v.magnitude):
        raise ValueError("expected a finite quantity")
    return float(v.magnitude)


def _vector(v, n):
    if not isinstance(v, tuple) or len(v) != n:
        raise ValueError(f"expected {n} numeric values")
    return tuple(_number(x) for x in v)


def _physical_inertia(values):
    """Check the principal moments against the rigid-body triangle inequality."""
    import numpy as np
    a, b, c, x, y, z = values
    moments = np.linalg.eigvalsh(((a, x, y), (x, b, z), (y, z, c)))
    return moments[-1] <= moments[0] + moments[1] + 1e-12 * max(abs(moments[-1]), 1e-30)


def _assess_fixed_model(model: RobotModel, format: str, *, scene_quaternions=False) -> ConversionReport:
    """Assess the complete declared model against the strict fixed-tree profile."""
    capability_map(format)
    issues = []

    def issue(element, code, message, severity="error", key=None):
        span = (element.property_spans.get(key, element.span) if element and key
                else element.span if element else None)
        path = (f"{element.kind}.{element.name or '<unnamed>'}" if element else "robot")
        if key:
            path += "." + key
        issues.append(ConversionDiagnostic(code, severity, path, message,
                                           span.source_name if span else model.source_name,
                                           span.start_line if span else None,
                                           span.start_col if span else None))

    def fields(e, allowed):
        for key in sorted(e.properties.keys() - allowed):
            issue(e, "RSS-ADAPTER-FIELD", f"Field {key!r} has no mapping in this profile", key=key)
        if e.selector or e.parameters:
            issue(e, "RSS-ADAPTER-PROVENANCE", "Selectors or scoped parameters need a separate mapping")
        if format == "mjcf" and not scene_quaternions and "origin" in e.properties:
            pose = _vector(e.properties["origin"], 6)
            q = _quat(pose[3:])
            restored = _quat(_rpy(q))
            if (any(not math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-14)
                    for a, b in zip(q, restored))
                or any(not math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)
                       for a, b in zip(pose[3:], _rpy(q)))):
                issue(e, "RSS-ADAPTER-POSE", "This rotation cannot round-trip through the MJCF quaternion profile", key="origin")

    if model.rss_version != "2.0":
        issue(None, "RSS-ADAPTER-VERSION", "This profile requires explicit RSS 2.0 units")
    if model.parameters or model.extension_manifest or model.dependency_records:
        issue(None, "RSS-ADAPTER-PROVENANCE", "Parameters, extension manifests and dependency records require a separate mapping")
    if format == "usd":
        issue(None, "RSS-ADAPTER-UNAVAILABLE", "USD articulation export is not implemented; the legacy USD spec is a preview only")
    for key in sorted(model.properties.keys() - {"base"}):
        issue(None, "RSS-ADAPTER-FIELD", f"Robot property {key!r} has no mapping")
    if _text(model.properties.get("base", "fixed")) != "fixed":
        issue(None, "RSS-ADAPTER-BASE", "Only fixed-base robots are supported")
    if not model.links:
        issue(None, "RSS-ADAPTER-TREE", "At least one link is required")
    reserved = {"__rss_world", "__rss_root"}
    for e in model.elements:
        if not e.name or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", e.name):
            issue(e, "RSS-ADAPTER-NAME", "This profile requires identifier names")
        if e.name in reserved:
            issue(e, "RSS-ADAPTER-NAME", "Name is reserved for the fixed-base anchor")
        if e.kind == "link":
            fields(e, {"mass", "origin"})
            if "mass" not in e.properties:
                issue(e, "RSS-ADAPTER-INERTIA", "Explicit mass is required")
            elif isinstance(e.properties["mass"], Quantity) and _number(e.properties["mass"]) <= 0:
                issue(e, "RSS-ADAPTER-INERTIA", "Mass must be positive", key="mass")
            inertia = [c for c in e.children if c.kind == "inertia"]
            if len(inertia) != 1:
                issue(e, "RSS-ADAPTER-INERTIA", "Exactly one explicit inertia block is required; no inertia is inferred")
            seen = set()
            for c in e.children:
                if c.name:
                    issue(c, "RSS-ADAPTER-NAME", "Named link child blocks have no mapping in this profile")
                if c.kind in seen:
                    issue(c, "RSS-ADAPTER-GEOMETRY", "Repeated link child is not supported")
                seen.add(c.kind)
                if c.kind == "inertia":
                    fields(c, {"ixx", "iyy", "izz", "ixy", "ixz", "iyz"})
                    if c.children or not {"ixx", "iyy", "izz"} <= c.properties.keys():
                        issue(c, "RSS-ADAPTER-INERTIA", "Inertia requires diagonal terms and no child blocks")
                    elif all(isinstance(c.properties[k], Quantity) for k in ("ixx", "iyy", "izz")):
                        a, b, d = (_number(c.properties[k]) for k in ("ixx", "iyy", "izz"))
                        x, y, z = (_number(c.properties[k]) if k in c.properties else 0. for k in ("ixy", "ixz", "iyz"))
                        det = a*b*d + 2*x*y*z - a*z*z - b*y*y - d*x*x
                        if a <= 0 or a*b-x*x <= 0 or det <= 0:
                            issue(c, "RSS-ADAPTER-INERTIA", "Positive definite inertia is required")
                        else:
                            from stacc.converters.rss_inertia import valid_rigid_inertia
                            if not valid_rigid_inertia((a, b, d, x, y, z)):
                                issue(c, "RSS-ADAPTER-INERTIA", "Principal moments violate the rigid-body triangle inequality")
                elif c.kind in {"visual", "collision"}:
                    allowed = {"shape", "dimensions", "radius", "length", "origin"}
                    if format in {"urdf", "sdf", "ros2"}:
                        allowed |= {"uri", "path", "file", "mesh_path", "mesh_scale"}
                    if c.kind == "visual":
                        allowed.add("color")
                    fields(c, allowed)
                    shape = _text(c.properties.get("shape"))
                    required = {"box": {"dimensions"}, "sphere": {"radius"}, "cylinder": {"radius", "length"}}
                    if format in {"urdf", "sdf", "ros2"}:
                        required["mesh"] = set()
                    if shape not in required or not required.get(shape, set()) <= c.properties.keys():
                        issue(c, "RSS-ADAPTER-GEOMETRY", "Only boxes, spheres and cylinders with explicit dimensions are supported")
                    elif shape == "mesh":
                        sources = [k for k in ("uri", "path", "file", "mesh_path") if k in c.properties]
                        if len(sources) != 1 or not _text(c.properties[sources[0]]):
                            issue(c, "RSS-ADAPTER-GEOMETRY", "Mesh requires exactly one inline URI or path")
                        if set(c.properties) - ({"shape", "origin", "color", "mesh_scale"} | set(sources)):
                            issue(c, "RSS-ADAPTER-GEOMETRY", "Mesh contains fields for a different shape")
                    elif set(c.properties) - (required[shape] | {"shape", "origin", "color"}):
                        issue(c, "RSS-ADAPTER-GEOMETRY", "Geometry contains fields for a different shape")
                    if c.children:
                        issue(c, "RSS-ADAPTER-GEOMETRY", "Nested geometry is unsupported")
                    if "color" in c.properties:
                        try:
                            if any(v.dimension != DIMENSIONLESS for v in c.properties["color"]):
                                raise ValueError()
                            color = _vector(c.properties["color"], 4)
                            if any(x < 0 or x > 1 for x in color):
                                raise ValueError()
                        except (ValueError, TypeError, AttributeError):
                            issue(c, "RSS-ADAPTER-COLOR", "Color must be four RGBA values in [0,1]", key="color")
                else:
                    issue(c, "RSS-ADAPTER-FEATURE", f"Link child {c.kind!r} is unsupported")
            if format == "mjcf" and any(_vector(e.properties.get("origin", tuple(Quantity(0, ()) for _ in range(6))), 6)[3:]):
                issue(e, "RSS-ADAPTER-INERTIA", "Rotated inertial frames are unsupported in this MJCF profile")
        elif e.kind == "joint":
            fields(e, {"parent", "child", "type", "axis", "origin", "limits", "max_velocity", "max_effort", "damping", "friction"})
            kind = _text(e.properties.get("type"))
            if kind not in {"fixed", "revolute", "continuous", "prismatic"}:
                issue(e, "RSS-ADAPTER-JOINT", f"Joint type {kind!r} is unsupported")
            if format == "sdf" and kind == "continuous":
                issue(e, "RSS-ADAPTER-JOINT", "Continuous joints have no exact mapping in this SDF profile")
            if e.children:
                issue(e, "RSS-ADAPTER-JOINT", "Joint child blocks are unsupported")
            if kind != "fixed":
                for key in ("axis", "max_velocity", "max_effort"):
                    if key not in e.properties:
                        issue(e, "RSS-ADAPTER-JOINT", f"Explicit {key} is required", key=key)
                if "axis" in e.properties:
                    try:
                        axis = _vector(e.properties["axis"], 3)
                        if not math.isclose(sum(x*x for x in axis), 1., rel_tol=1e-8):
                            raise ValueError()
                    except ValueError:
                        issue(e, "RSS-ADAPTER-JOINT", "Axis must be an explicit unit vector", key="axis")
                if kind in {"revolute", "prismatic"} and "limits" not in e.properties:
                    issue(e, "RSS-ADAPTER-JOINT", "Bounded joint requires explicit limits")
                for key in ("max_velocity", "max_effort"):
                    if key in e.properties and _number(e.properties[key]) <= 0:
                        issue(e, "RSS-ADAPTER-JOINT", f"{key} must be positive", key=key)
                if format == "mjcf" and "max_velocity" in e.properties:
                    issue(e, "RSS-ADAPTER-VELOCITY", "Velocity is stored as custom metadata and is not enforced by MuJoCo", "warning", "max_velocity")
            elif set(e.properties) & {"axis", "limits", "max_velocity", "max_effort", "damping", "friction"}:
                issue(e, "RSS-ADAPTER-JOINT", "Fixed joint has motion properties")
            if kind == "continuous" and "limits" in e.properties:
                issue(e, "RSS-ADAPTER-JOINT", "Continuous joint cannot have position limits")
            for key in ("damping", "friction"):
                if key in e.properties and _number(e.properties[key]) < 0:
                    issue(e, "RSS-ADAPTER-JOINT", f"{key} cannot be negative", key=key)
        elif e.kind == "actuator":
            fields(e, {"joint", "type", "interface", "gear_ratio"})
            if format == "sdf" or format == "usd":
                issue(e, "RSS-ADAPTER-ACTUATOR", "This format has no mapped native motor contract")
            elif (_text(e.properties.get("type")) != "motor" or _text(e.properties.get("interface")) != "effort"
                  or ("gear_ratio" in e.properties and _number(e.properties["gear_ratio"]) != 1)):
                issue(e, "RSS-ADAPTER-ACTUATOR", "Only explicit type motor, interface effort, unit gear ratio is supported")
            elif format == "ros2":
                issue(e, "RSS-ADAPTER-ROS2-CONTROL", "Transmission metadata has no ROS 2 controller or hardware mapping", "warning")
            if e.children:
                issue(e, "RSS-ADAPTER-ACTUATOR", "Nested actuator blocks are unsupported")
        else:
            issue(e, "RSS-ADAPTER-FEATURE", f"{e.kind!r} is not supported by the fixed-arm profile")

    children = [j.child for j in model.joints]
    roots = {l.name for l in model.links} - set(children)
    if len(roots) != 1 or len(children) != len(set(children)) or len(model.joints) != len(model.links) - 1:
        issue(None, "RSS-ADAPTER-TREE", "A single rooted tree with one parent per child is required")
    else:
        visited = set(roots)
        for _ in model.links:
            visited.update(j.child for j in model.joints if j.parent in visited)
        if len(visited) != len(model.links):
            issue(None, "RSS-ADAPTER-TREE", "Disconnected or cyclic joint graph")
    used_joints = set()
    for actuator in model.actuators:
        target = _text(actuator.properties.get("joint"))
        joint = next((j for j in model.joints if j.name == target), None)
        if not joint or joint.joint_type == "fixed" or target in used_joints:
            issue(actuator, "RSS-ADAPTER-ACTUATOR", "Motor needs a unique non-fixed joint")
        used_joints.add(target)
    return ConversionReport(format, tuple(issues))


def assess_model(model: RobotModel, format: str, *, workspace=None) -> ConversionReport:
    """Assess a model without changing RSS validity or selecting a runtime."""
    from stacc.converters.rss_scene import needs_scene, prepare_scene
    if needs_scene(model, format):
        _, report = prepare_scene(model, format, workspace=workspace)
        return report
    return _assess_fixed_model(model, format)


def _project(model: RobotModel) -> ExchangeModel:
    links, joints, motors = [], [], []
    for e in model.elements:
        p = e.properties
        if e.kind == "link":
            inertia = next(c for c in e.children if c.kind == "inertia").properties
            def geom(kind):
                c = next((c for c in e.children if c.kind == kind), None)
                if not c:
                    return None
                q = c.properties
                shape = _text(q["shape"])
                size = ((_vector(q["mesh_scale"], 3) if "mesh_scale" in q else (1., 1., 1.)) if shape == "mesh" else
                        _vector(q["dimensions"], 3) if shape == "box" else
                        (_number(q["radius"]), _number(q["length"])) if shape == "cylinder" else
                        (_number(q["radius"]),))
                return Geometry(shape, size, _vector(q["origin"], 6) if "origin" in q else ZERO,
                                _vector(q["color"], 4) if "color" in q else None,
                                next((_text(q[k]) for k in ("uri", "path", "file", "mesh_path") if k in q), None))
            links.append(Link(e.name, _number(p["mass"]), _vector(p["origin"], 6) if "origin" in p else ZERO,
                              tuple(_number(inertia[k]) if k in inertia else 0. for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")),
                              geom("visual"), geom("collision")))
        elif e.kind == "joint":
            kind = _text(p["type"])
            joints.append(Joint(e.name, _text(p["parent"]), _text(p["child"]), kind,
                                _vector(p["origin"], 6) if "origin" in p else ZERO,
                                _vector(p["axis"], 3) if "axis" in p else (0., 0., 1.),
                                _vector(p["limits"], 2) if "limits" in p else None,
                                _number(p["max_velocity"]) if "max_velocity" in p else None,
                                _number(p["max_effort"]) if "max_effort" in p else None,
                                _number(p["damping"]) if "damping" in p else 0.,
                                _number(p["friction"]) if "friction" in p else 0.))
        elif e.kind == "actuator":
            motors.append(Motor(e.name, _text(p["joint"])))
    return ExchangeModel(model.name, tuple(sorted(links, key=lambda x: x.name)),
                         tuple(sorted(joints, key=lambda x: x.name)), tuple(sorted(motors, key=lambda x: x.name)))


def project_model(model: RobotModel, format: str, *, allow_lossy: bool = False, workspace=None):
    from stacc.converters.rss_scene import needs_scene, prepare_scene
    if needs_scene(model, format):
        scene, report = prepare_scene(model, format, workspace=workspace)
        if not report.allowed(allow_lossy=allow_lossy):
            raise ConversionError(report)
        return scene, report
    report = _assess_fixed_model(model, format)
    if not report.allowed(allow_lossy=allow_lossy):
        raise ConversionError(report)
    return _project(model), report


def _fmt(values):
    if isinstance(values, (int, float)):
        values = (values,)
    return " ".join(repr(float(x) if float(x) != 0 else 0.) for x in values)


def _sub(parent, tag, text=None, **attrs):
    el = ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})
    if text is not None:
        el.text = str(text)
    return el


def _origin(parent, pose):
    _sub(parent, "origin", xyz=_fmt(pose[:3]), rpy=_fmt(pose[3:]))


def _quat(rpy):
    r, p, y = (v / 2 for v in rpy)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)


def _rpy(q):
    w, x, y, z = q
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1., min(1., 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def _urdf(model):
    root = ET.Element("robot", name=model.name)
    children = {j.child for j in model.joints}
    base = next(l.name for l in model.links if l.name not in children)
    _sub(root, "link", name="__rss_world")
    anchor = _sub(root, "joint", name="__rss_root", type="fixed")
    _sub(anchor, "parent", link="__rss_world"); _sub(anchor, "child", link=base)
    for l in model.links:
        el = _sub(root, "link", name=l.name)
        inertial = _sub(el, "inertial")
        _origin(inertial, l.origin)
        _sub(inertial, "mass", value=_fmt(l.mass))
        _sub(inertial, "inertia", **dict(zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), map(_fmt, l.inertia))))
        for role, g in (("visual", l.visual), ("collision", l.collision)):
            if not g:
                continue
            part = _sub(el, role); _origin(part, g.origin)
            geo = _sub(part, "geometry")
            if g.shape == "box": _sub(geo, "box", size=_fmt(g.size))
            elif g.shape == "sphere": _sub(geo, "sphere", radius=_fmt(g.size[0]))
            elif g.shape == "mesh": _sub(geo, "mesh", filename=g.uri, scale=_fmt(g.size))
            else: _sub(geo, "cylinder", radius=_fmt(g.size[0]), length=_fmt(g.size[1]))
            if g.color:
                _sub(_sub(part, "material", name=l.name + "_color"), "color", rgba=_fmt(g.color))
    for j in model.joints:
        el = _sub(root, "joint", name=j.name, type=j.type)
        _sub(el, "parent", link=j.parent); _sub(el, "child", link=j.child); _origin(el, j.origin)
        if j.type != "fixed":
            _sub(el, "axis", xyz=_fmt(j.axis))
            attrs = {"effort": _fmt(j.effort), "velocity": _fmt(j.velocity)}
            if j.limits: attrs.update(lower=_fmt(j.limits[0]), upper=_fmt(j.limits[1]))
            _sub(el, "limit", **attrs)
            _sub(el, "dynamics", damping=_fmt(j.damping), friction=_fmt(j.friction))
    for m in model.motors:
        el = _sub(root, "transmission", name=m.name)
        _sub(el, "type", "transmission_interface/SimpleTransmission")
        _sub(_sub(el, "joint", name=m.joint), "hardwareInterface", "hardware_interface/EffortJointInterface")
        act = _sub(el, "actuator", name=m.name)
        _sub(act, "hardwareInterface", "hardware_interface/EffortJointInterface")
        _sub(act, "mechanicalReduction", "1")
    return root


def _sdf(model):
    root = ET.Element("sdf", version="1.8")
    el = _sub(root, "model", name=model.name)
    incoming = {j.child: j for j in model.joints}
    base = next(l.name for l in model.links if l.name not in incoming)
    anchor = _sub(el, "joint", name="__rss_root", type="fixed")
    _sub(anchor, "parent", "world"); _sub(anchor, "child", base)
    for l in model.links:
        link = _sub(el, "link", name=l.name)
        j = incoming.get(l.name)
        _sub(link, "pose", _fmt(j.origin if j else ZERO), **({"relative_to": j.parent} if j else {}))
        inertial = _sub(link, "inertial")
        _sub(inertial, "pose", _fmt(l.origin)); _sub(inertial, "mass", _fmt(l.mass))
        tensor = _sub(inertial, "inertia")
        for key, val in zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), l.inertia):
            _sub(tensor, key, _fmt(val))
        for role, g in (("visual", l.visual), ("collision", l.collision)):
            if not g: continue
            part = _sub(link, role, name=l.name + "_" + role)
            _sub(part, "pose", _fmt(g.origin))
            geo = _sub(part, "geometry")
            shape = _sub(geo, g.shape)
            if g.shape == "box": _sub(shape, "size", _fmt(g.size))
            elif g.shape == "mesh":
                _sub(shape, "uri", g.uri); _sub(shape, "scale", _fmt(g.size))
            else:
                _sub(shape, "radius", _fmt(g.size[0]))
                if g.shape == "cylinder": _sub(shape, "length", _fmt(g.size[1]))
            if g.color: _sub(_sub(part, "material"), "diffuse", _fmt(g.color))
    for j in model.joints:
        joint = _sub(el, "joint", name=j.name, type="revolute" if j.type == "continuous" else j.type)
        _sub(joint, "parent", j.parent); _sub(joint, "child", j.child)
        _sub(joint, "pose", _fmt(ZERO), relative_to=j.child)
        if j.type != "fixed":
            axis = _sub(joint, "axis"); _sub(axis, "xyz", _fmt(j.axis))
            limit = _sub(axis, "limit")
            if j.limits:
                _sub(limit, "lower", _fmt(j.limits[0])); _sub(limit, "upper", _fmt(j.limits[1]))
            else:
                _sub(limit, "lower", "-1e16"); _sub(limit, "upper", "1e16")
            _sub(limit, "effort", _fmt(j.effort)); _sub(limit, "velocity", _fmt(j.velocity))
            dyn = _sub(axis, "dynamics")
            _sub(dyn, "damping", _fmt(j.damping)); _sub(dyn, "friction", _fmt(j.friction))
    return root


def _mjcf(model):
    root = ET.Element("mujoco", model=model.name)
    _sub(root, "compiler", angle="radian", inertiafromgeom="false")
    custom = _sub(root, "custom")
    for j in model.joints:
        if j.type == "fixed":
            _sub(custom, "text", name="rss_fixed_" + j.child, data=j.name)
        if j.velocity is not None:
            _sub(custom, "numeric", name="rss_velocity_" + j.name, data=_fmt(j.velocity))
        if j.type == "continuous":
            _sub(custom, "text", name="rss_continuous_" + j.name, data="true")
    world = _sub(root, "worldbody")
    incoming = {j.child: j for j in model.joints}
    children = {}
    for j in model.joints: children.setdefault(j.parent, []).append(j)
    links = {l.name: l for l in model.links}
    base = next(l.name for l in model.links if l.name not in incoming)

    def body(parent, name, pose, joint=None):
        l = links[name]
        el = _sub(parent, "body", name=name, pos=_fmt(pose[:3]), quat=_fmt(_quat(pose[3:])))
        if joint and joint.type != "fixed":
            attrs = dict(name=joint.name, type="slide" if joint.type == "prismatic" else "hinge",
                         pos="0 0 0", axis=_fmt(joint.axis), damping=_fmt(joint.damping),
                         frictionloss=_fmt(joint.friction), actuatorfrclimited="true",
                         actuatorfrcrange=_fmt((-joint.effort, joint.effort)))
            attrs.update(limited="true", range=_fmt(joint.limits)) if joint.limits else attrs.update(limited="false")
            _sub(el, "joint", **attrs)
        _sub(el, "inertial", pos=_fmt(l.origin[:3]), mass=_fmt(l.mass), fullinertia=_fmt(l.inertia))
        for role, g in (("visual", l.visual), ("collision", l.collision)):
            if not g: continue
            size = (tuple(x / 2 for x in g.size) if g.shape == "box" else
                    (g.size[0], g.size[1] / 2) if g.shape == "cylinder" else g.size)
            attrs = dict(name=name + "__" + role, type=g.shape, size=_fmt(size),
                         pos=_fmt(g.origin[:3]), quat=_fmt(_quat(g.origin[3:])), mass="0",
                         group="1" if role == "visual" else "3")
            if role == "visual": attrs.update(contype="0", conaffinity="0")
            else: attrs.update(rgba="0 0 0 0")
            if g.color: attrs["rgba"] = _fmt(g.color)
            _sub(el, "geom", **attrs)
        for child in children.get(name, []):
            body(el, child.child, child.origin, child)
    body(world, base, ZERO)
    actuators = _sub(root, "actuator")
    joints = {j.name: j for j in model.joints}
    for m in model.motors:
        effort = joints[m.joint].effort
        _sub(actuators, "motor", name=m.name, joint=m.joint, gear="1", ctrllimited="true",
             ctrlrange=_fmt((-effort, effort)), forcelimited="true", forcerange=_fmt((-effort, effort)))
    return root


def export_model(model: RobotModel, format: str, *, allow_lossy: bool = False, workspace=None) -> tuple[str, ConversionReport]:
    """Export the supported profile. Warnings require explicit opt-in."""
    projected, report = project_model(model, format, allow_lossy=allow_lossy, workspace=workspace)
    from stacc.converters.rss_scene import SceneModel, write_scene
    if isinstance(projected, SceneModel):
        return write_scene(projected, format), report
    root = _urdf(projected) if format in {"urdf", "ros2"} else _sdf(projected) if format == "sdf" else _mjcf(projected)
    return ET.tostring(root, encoding="unicode"), report


def ros2_description(model: RobotModel, *, package_name: str, maintainer: str,
                     email: str, license_id: str, allow_lossy: bool = False) -> tuple[dict[str, str], ConversionReport]:
    """Generate a ROS 2 description package without hardware or controller plugins."""
    if not re.fullmatch(r"[a-z][a-z0-9_]*", package_name):
        raise ValueError("package_name must be a lowercase ROS package identifier")
    if not all(isinstance(v, str) and v.strip() for v in (maintainer, email, license_id)) or "@" not in email:
        raise ValueError("maintainer, email and license_id are required")
    xml, report = export_model(model, "ros2", allow_lossy=allow_lossy)
    package = ET.Element("package", format="3")
    _sub(package, "name", package_name); _sub(package, "version", "0.1.0")
    _sub(package, "description", "RSS robot description")
    _sub(package, "maintainer", maintainer, email=email); _sub(package, "license", license_id)
    _sub(package, "buildtool_depend", "ament_cmake")
    for dependency in ("robot_state_publisher", "launch", "launch_ros", "ament_index_python"):
        _sub(package, "exec_depend", dependency)
    _sub(_sub(package, "export"), "build_type", "ament_cmake")
    cmake = (f"cmake_minimum_required(VERSION 3.8)\nproject({package_name})\n"
             "find_package(ament_cmake REQUIRED)\n"
             "install(DIRECTORY urdf launch DESTINATION share/${PROJECT_NAME})\nament_package()\n")
    launch = f'''from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    path = Path(get_package_share_directory("{package_name}")) / "urdf" / "robot.urdf"
    return LaunchDescription([Node(package="robot_state_publisher", executable="robot_state_publisher",
                                   parameters=[{{"robot_description": path.read_text()}}])])
'''
    return {"package.xml": ET.tostring(package, encoding="unicode"), "CMakeLists.txt": cmake,
            "urdf/robot.urdf": xml, "launch/display.launch.py": launch}, report


def _numbers(text, count):
    values = tuple(float(v) for v in (text or "").split())
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError(f"expected {count} finite values")
    return values


def _read_origin(el):
    origin = el.find("origin")
    if origin is None:
        return ZERO
    return _numbers(origin.get("xyz"), 3) + _numbers(origin.get("rpy"), 3)


def _read_urdf(root):
    links, joints, motors = [], [], []
    keys = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
    for el in root.findall("link"):
        if el.get("name") == "__rss_world": continue
        inertial = el.find("inertial")
        def geom(role):
            part = el.find(role)
            if part is None: return None
            shape = list(part.find("geometry"))[0]
            if shape.tag == "box": size = _numbers(shape.get("size"), 3)
            elif shape.tag == "sphere": size = _numbers(shape.get("radius"), 1)
            elif shape.tag == "cylinder": size = _numbers(shape.get("radius"), 1) + _numbers(shape.get("length"), 1)
            elif shape.tag == "mesh": size = _numbers(shape.get("scale"), 3)
            else: raise ValueError("unsupported geometry")
            color = part.find("material/color")
            return Geometry(shape.tag, size, _read_origin(part), _numbers(color.get("rgba"), 4) if color is not None else None,
                            shape.get("filename") if shape.tag == "mesh" else None)
        links.append(Link(el.attrib["name"], _numbers(inertial.find("mass").get("value"), 1)[0],
                          _read_origin(inertial), tuple(_numbers(inertial.find("inertia").get(k), 1)[0] for k in keys),
                          geom("visual"), geom("collision")))
    for el in root.findall("joint"):
        if el.get("name") == "__rss_root": continue
        kind = el.attrib["type"]
        axis, limits, velocity, effort, damping, friction = (0., 0., 1.), None, None, None, 0., 0.
        if kind != "fixed":
            axis = _numbers(el.find("axis").get("xyz"), 3)
            lim = el.find("limit")
            velocity, effort = _numbers(lim.get("velocity"), 1)[0], _numbers(lim.get("effort"), 1)[0]
            if kind != "continuous": limits = _numbers(lim.get("lower"), 1) + _numbers(lim.get("upper"), 1)
            dyn = el.find("dynamics")
            damping, friction = _numbers(dyn.get("damping"), 1)[0], _numbers(dyn.get("friction"), 1)[0]
        joints.append(Joint(el.attrib["name"], el.find("parent").attrib["link"], el.find("child").attrib["link"],
                            kind, _read_origin(el), axis, limits, velocity, effort, damping, friction))
    for el in root.findall("transmission"):
        motors.append(Motor(el.attrib["name"], el.find("joint").attrib["name"]))
    return ExchangeModel(root.attrib["name"], tuple(sorted(links, key=lambda x:x.name)),
                         tuple(sorted(joints, key=lambda x:x.name)), tuple(sorted(motors, key=lambda x:x.name)))


def _read_sdf(root):
    model = root.find("model")
    links, joints = [], []
    origins = {}
    keys = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
    for el in model.findall("link"):
        origins[el.attrib["name"]] = _numbers(el.findtext("pose"), 6)
        inertial = el.find("inertial")
        def geom(role):
            part = el.find(role)
            if part is None: return None
            shape = list(part.find("geometry"))[0]
            if shape.tag == "box": size = _numbers(shape.findtext("size"), 3)
            elif shape.tag == "sphere": size = _numbers(shape.findtext("radius"), 1)
            elif shape.tag == "cylinder": size = _numbers(shape.findtext("radius"), 1) + _numbers(shape.findtext("length"), 1)
            elif shape.tag == "mesh": size = _numbers(shape.findtext("scale"), 3)
            else: raise ValueError("unsupported geometry")
            color = part.findtext("material/diffuse")
            return Geometry(shape.tag, size, _numbers(part.findtext("pose"), 6), _numbers(color, 4) if color else None,
                            shape.findtext("uri") if shape.tag == "mesh" else None)
        links.append(Link(el.attrib["name"], _numbers(inertial.findtext("mass"), 1)[0],
                          _numbers(inertial.findtext("pose"), 6),
                          tuple(_numbers(inertial.findtext("inertia/" + k), 1)[0] for k in keys),
                          geom("visual"), geom("collision")))
    for el in model.findall("joint"):
        if el.get("name") == "__rss_root": continue
        child, kind = el.findtext("child"), el.attrib["type"]
        axis, limits, velocity, effort, damping, friction = (0., 0., 1.), None, None, None, 0., 0.
        if kind != "fixed":
            axis = _numbers(el.findtext("axis/xyz"), 3)
            limits = _numbers(el.findtext("axis/limit/lower"), 1) + _numbers(el.findtext("axis/limit/upper"), 1)
            velocity = _numbers(el.findtext("axis/limit/velocity"), 1)[0]
            effort = _numbers(el.findtext("axis/limit/effort"), 1)[0]
            damping = _numbers(el.findtext("axis/dynamics/damping"), 1)[0]
            friction = _numbers(el.findtext("axis/dynamics/friction"), 1)[0]
        joints.append(Joint(el.attrib["name"], el.findtext("parent"), child, kind, origins[child], axis,
                            limits, velocity, effort, damping, friction))
    return ExchangeModel(model.attrib["name"], tuple(sorted(links, key=lambda x:x.name)),
                         tuple(sorted(joints, key=lambda x:x.name)), ())


def _read_mjcf(root):
    links, joints, motors = [], [], []
    custom = root.find("custom")
    numeric = {el.attrib["name"]: el.attrib["data"] for el in custom.findall("numeric")}
    texts = {el.attrib["name"]: el.attrib["data"] for el in custom.findall("text")}
    def pose(el):
        return _numbers(el.get("pos"), 3) + _rpy(_numbers(el.get("quat"), 4))
    def body(el, parent=None):
        name = el.attrib["name"]
        inertial = el.find("inertial")
        def geom(role):
            part = next((g for g in el.findall("geom") if g.get("name") == name + "__" + role), None)
            if part is None: return None
            shape = part.attrib["type"]
            n = {"box":3, "sphere":1, "cylinder":2}[shape]
            size = _numbers(part.get("size"), n)
            if shape == "box": size = tuple(x*2 for x in size)
            if shape == "cylinder": size = (size[0], size[1]*2)
            color = _numbers(part.get("rgba"), 4) if role == "visual" and part.get("rgba") else None
            return Geometry(shape, size, pose(part), color)
        links.append(Link(name, _numbers(inertial.get("mass"), 1)[0],
                          _numbers(inertial.get("pos"), 3) + (0.,0.,0.),
                          _numbers(inertial.get("fullinertia"), 6), geom("visual"), geom("collision")))
        if parent is not None:
            j = el.find("joint")
            if j is None:
                joints.append(Joint(texts["rss_fixed_" + name], parent, name, "fixed", pose(el),
                                    (0.,0.,1.), None, None, None, 0., 0.))
            else:
                jname = j.attrib["name"]
                kind = "prismatic" if j.get("type") == "slide" else "continuous" if "rss_continuous_" + jname in texts else "revolute"
                limits = _numbers(j.get("range"), 2) if j.get("limited") == "true" else None
                effort = _numbers(j.get("actuatorfrcrange"), 2)[1]
                joints.append(Joint(jname, parent, name, kind, pose(el), _numbers(j.get("axis"), 3), limits,
                                    _numbers(numeric["rss_velocity_" + jname], 1)[0], effort,
                                    _numbers(j.get("damping"), 1)[0], _numbers(j.get("frictionloss"), 1)[0]))
        for child in el.findall("body"): body(child, name)
    body(root.find("worldbody/body"))
    for el in root.findall("actuator/motor"):
        motors.append(Motor(el.attrib["name"], el.attrib["joint"]))
    return ExchangeModel(root.attrib["model"], tuple(sorted(links, key=lambda x:x.name)),
                         tuple(sorted(joints, key=lambda x:x.name)), tuple(sorted(motors, key=lambda x:x.name)))


def _same_xml(a, b):
    """Compare our emitted dialect, tolerating floating-point pose conversion."""
    def same_value(x, y):
        if x == y: return True
        try:
            xx, yy = [float(v) for v in x.split()], [float(v) for v in y.split()]
            return bool(xx) and len(xx) == len(yy) and all(
                math.isclose(i, j, rel_tol=1e-12, abs_tol=1e-14) for i, j in zip(xx, yy))
        except (ValueError, AttributeError):
            return False
    return (a.tag == b.tag and a.attrib.keys() == b.attrib.keys()
            and all(same_value(a.attrib[k], b.attrib[k]) for k in a.attrib)
            and same_value((a.text or "").strip(), (b.text or "").strip())
            and len(a) == len(b) and all(_same_xml(x, y) for x, y in zip(a, b)))


def read_exported(xml: str, format: str, *, workspace=None):
    """Read only this adapter's emitted dialect, rejecting unrecognized content.

    This is not a general URDF/SDF/MJCF importer. Re-emission checks every
    element and attribute so external additions cannot disappear silently.
    """
    capability_map(format)
    from stacc.converters.rss_scene import read_scene
    has_scene_record = False
    if format == "mjcf":
        try:
            has_scene_record = ET.fromstring(xml).find("./custom/text[@name='rss_scene_v1']") is not None
        except ET.ParseError:
            pass
    if format == "usd" or has_scene_record:
        return read_scene(xml, format, workspace=workspace)
    try:
        root = ET.fromstring(xml)
        if format in {"urdf", "ros2"}:
            model = _read_urdf(root); emitted = _urdf(model)
        elif format == "sdf":
            model = _read_sdf(root); emitted = _sdf(model)
        else:
            model = _read_mjcf(root); emitted = _mjcf(model)
        if not _same_xml(root, emitted):
            raise ValueError("document contains unsupported or noncanonical fields")
        return model
    except (ET.ParseError, KeyError, TypeError, AttributeError, IndexError, StopIteration, ValueError, RecursionError) as exc:
        raise ValueError(f"Unsupported {format} document for the fixed-arm exchange profile: {exc}") from exc


def exchange_field_capabilities(format: str):
    """Return the strict URDF/SDF field profile and its restrictions."""
    from stacc.converters.rss_urdf_sdf import field_capabilities
    return field_capabilities(format)


def assess_exchange(model: RobotModel, format: str) -> ConversionReport:
    """Assess portable URDF/SDF exchange without selecting a runtime."""
    from stacc.converters.rss_urdf_sdf import assess_exchange as assess
    return assess(model, format)


def export_exchange(model: RobotModel, format: str) -> tuple[str, ConversionReport]:
    """Export a validated RSS model through the strict URDF/SDF profile."""
    from stacc.converters.rss_urdf_sdf import export_exchange as export
    return export(model, format)


def import_exchange(xml: str, format: str, *, source_name: str | None = None, workspace=None) -> RobotModel:
    """Import a strict portable profile or a checked adapter-emitted scene."""
    if format == "mjcf":
        from stacc.converters.rss_external_mjcf import import_mjcf
        # Keep the canonical reader responsible for all RSS-authored records.
        # An edited record must never fall back to the external profile.
        if not isinstance(xml, str) or re.search(r"<!\s*(DOCTYPE|ENTITY)", xml, re.I):
            return import_mjcf(xml, source_name=source_name)
        try:
            root = ET.fromstring(xml)
        except ET.ParseError:
            return import_mjcf(xml, source_name=source_name)
        custom = root.find("custom")
        if custom is not None and (not list(custom) or any(
                (child.get("name") or "").startswith("rss_") for child in custom)):
            from stacc.converters.rss_scene import import_scene
            return import_scene(xml, format, source_name=source_name, workspace=workspace)
        return import_mjcf(xml, source_name=source_name)
    if format == "usd":
        from stacc.converters.rss_external_usd import import_usda
        try:
            from pxr import Sdf
            layer = Sdf.Layer.CreateAnonymous(".usda")
            if isinstance(xml, str) and layer.ImportFromString(xml) and layer.GetAttributeAtPath("/Robot.rss:scene"):
                from stacc.converters.rss_scene import import_scene
                return import_scene(xml, format, source_name=source_name, workspace=workspace)
        except ImportError:
            pass
        except RuntimeError:
            pass
        return import_usda(xml, source_name=source_name)
    from stacc.converters.rss_urdf_sdf import import_xml
    return import_xml(xml, format, source_name=source_name)
