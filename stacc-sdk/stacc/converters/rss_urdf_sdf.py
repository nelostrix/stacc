"""Strict URDF / SDFormat exchange for the portable RSS 2.0 profile.

The XML reader consumes every attribute and element. Unsupported data is an
error. This module does not load assets or select a simulator.
"""
from __future__ import annotations

from dataclasses import replace
import json
import math
import re
import xml.etree.ElementTree as ET

from stacc.converters import rss_compat as core
from stacc.rss import build_model, parse
from stacc.rss.model import RobotModel


def _error(path, message, code="RSS-IMPORT-FIELD"):
    raise core.ConversionError(core.ConversionReport("xml", (
        core.ConversionDiagnostic(code, "error", path, message),
    )))


class Node:
    """Destructive cursor over a private XML tree with fail-closed checking."""
    def __init__(self, element, path=None):
        self.el = element
        self.path = path or element.tag
        self.attrs = dict(element.attrib)
        self.children = list(element)
        self.text_used = False

    def attr(self, key, default=None, required=False):
        if required and key not in self.attrs:
            _error(self.path, f"Missing attribute {key}")
        return self.attrs.pop(key, default)

    def many(self, tag):
        found = [c for c in self.children if c.tag == tag]
        self.children = [c for c in self.children if c.tag != tag]
        return [Node(c, self.path + "/" + tag) for c in found]

    def one(self, tag, required=False):
        found = self.many(tag)
        if len(found) > 1 or required and not found:
            _error(self.path, f"Expected {'one' if required else 'at most one'} {tag}")
        return found[0] if found else None

    def text(self, required=True):
        self.text_used = True
        value = (self.el.text or "").strip()
        if required and not value:
            _error(self.path, "Expected text")
        return value

    def finish(self):
        if self.attrs or self.children or (not self.text_used and (self.el.text or "").strip()):
            _error(self.path, f"Unsupported attributes {sorted(self.attrs)} or elements {[c.tag for c in self.children]}")
        if any((c.tail or "").strip() for c in self.el):
            _error(self.path, "Unexpected mixed XML content")


def _text(node):
    if node is None:
        return None
    value = node.text()
    node.finish()
    return value


def _nums(text, count, path):
    try:
        result = tuple(float(x) for x in text.split())
        if len(result) != count or not all(math.isfinite(x) for x in result):
            raise ValueError()
        return result
    except (ValueError, AttributeError):
        _error(path, f"Expected {count} finite numbers")


def _name(value, path):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", value):
        _error(path, "Names must be RSS identifiers")
    return value


def _origin(node):
    if node is None:
        return core.ZERO
    xyz = _nums(node.attr("xyz", "0 0 0"), 3, node.path)
    rpy = _nums(node.attr("rpy", "0 0 0"), 3, node.path)
    node.finish()
    return xyz + rpy


def _pose(node, default=core.ZERO, relative=None):
    if node is None:
        return default, relative
    ref = node.attr("relative_to", relative)
    pose = _nums(node.text(), 6, node.path)
    node.finish()
    return pose, ref


def _qmul(a, b):
    w,x,y,z = a
    v,i,j,k = b
    return (w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
            w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v)


def _rotate(q, p):
    return _qmul(_qmul(q, (0., *p)), (q[0], -q[1], -q[2], -q[3]))[1:]


def _rpy_safe(q):
    w, x, y, z = q
    sin_pitch = 2 * (w*y - z*x)
    if abs(sin_pitch) >= 1 - 1e-15:
        result = (0., math.copysign(math.pi / 2, sin_pitch),
                  math.atan2(2*(w*z-x*y), 1-2*(x*x+z*z)))
    else:
        result = core._rpy(q)
    restored = core._quat(result)
    if min(max(abs(a-b) for a,b in zip(q, restored)),
           max(abs(a+b) for a,b in zip(q, restored))) > 1e-10:
        _error("pose", "Rotation cannot be represented faithfully as RPY")
    return result


def _compose(a, b):
    qa, qb = core._quat(a[3:]), core._quat(b[3:])
    xyz = tuple(x+y for x,y in zip(a[:3], _rotate(qa, b[:3])))
    return xyz + _rpy_safe(_qmul(qa, qb))


def _inverse(a):
    q = core._quat(a[3:])
    inv = (q[0], -q[1], -q[2], -q[3])
    return _rotate(inv, tuple(-v for v in a[:3])) + _rpy_safe(inv)


def _zero(p):
    return all(abs(x) < 1e-12 for x in p)


def _local_pose(node, frame):
    pose, ref = _pose(node, relative=frame)
    if ref != frame:
        _error(node.path if node else frame, f"Pose must be relative to {frame}")
    return pose


def _geometry(part, fmt, link_name):
    origin = _origin(part.one("origin")) if fmt == "urdf" else _local_pose(part.one("pose"), link_name)
    name = part.attr("name", required=fmt == "sdf")
    geo = part.one("geometry", True)
    shapes = [c.tag for c in geo.children]
    if len(shapes) != 1 or shapes[0] not in {"box", "sphere", "cylinder", "mesh"}:
        _error(geo.path, "Expected one box, sphere, cylinder or mesh")
    shape = shapes[0]
    item = geo.one(shape, True)
    uri = None
    if fmt == "urdf":
        if shape == "box":
            size = _nums(item.attr("size", required=True), 3, item.path)
        elif shape == "sphere":
            size = _nums(item.attr("radius", required=True), 1, item.path)
        elif shape == "cylinder":
            size = _nums(item.attr("radius", required=True), 1, item.path) + _nums(item.attr("length", required=True), 1, item.path)
        else:
            uri = item.attr("filename", required=True)
            size = _nums(item.attr("scale", "1 1 1"), 3, item.path)
    else:
        if shape == "box":
            size = _nums(_text(item.one("size", True)), 3, item.path)
        elif shape == "sphere":
            size = _nums(_text(item.one("radius", True)), 1, item.path)
        elif shape == "cylinder":
            size = _nums(_text(item.one("radius", True)), 1, item.path) + _nums(_text(item.one("length", True)), 1, item.path)
        else:
            uri = _text(item.one("uri", True))
            size = _nums(_text(item.one("scale")) or "1 1 1", 3, item.path)
    if any(v <= 0 for v in size) or shape == "mesh" and not uri:
        _error(item.path, "Geometry dimensions and mesh scale must be positive")
    item.finish(); geo.finish()
    material = part.one("material")
    if material and part.el.tag == "collision":
        _error(material.path, "Collision material properties have no RSS mapping")
    color = None
    if material:
        if fmt == "urdf":
            if material.attr("name", required=True) != link_name + "_color":
                _error(material.path, "Named or shared material identity has no portable inline mapping")
            c = material.one("color", True)
            color = _nums(c.attr("rgba", required=True), 4, c.path)
            c.finish()
        else:
            color = _nums(_text(material.one("diffuse", True)), 4, material.path)
        if any(v < 0 or v > 1 for v in color):
            _error(material.path, "RGBA values must be between zero and one")
        material.finish()
    part.finish()
    return core.Geometry(shape, size, origin, color, uri), name


def _inertia(node, fmt, link_name):
    origin = _origin(node.one("origin")) if fmt == "urdf" else _local_pose(node.one("pose"), link_name)
    keys = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
    if fmt == "urdf":
        mass = node.one("mass", True)
        value = _nums(mass.attr("value", required=True), 1, mass.path)[0]
        mass.finish()
        tensor = node.one("inertia", True)
        values = tuple(_nums(tensor.attr(k, required=True), 1, tensor.path)[0] for k in keys)
        tensor.finish()
    else:
        value = _nums(_text(node.one("mass", True)), 1, node.path)[0]
        tensor = node.one("inertia", True)
        values = tuple(_nums(_text(tensor.one(k, True)), 1, tensor.path)[0] for k in keys)
        tensor.finish()
    node.finish()
    return value, origin, values


def _joint_urdf(node):
    name, kind = _name(node.attr("name", required=True), node.path), node.attr("type", required=True)
    if kind not in {"fixed", "revolute", "continuous", "prismatic"}:
        _error(node.path, f"Unsupported joint type {kind!r}")
    parent, child = node.one("parent", True), node.one("child", True)
    p, c = parent.attr("link", required=True), child.attr("link", required=True)
    parent.finish(); child.finish()
    origin = _origin(node.one("origin"))
    axis, limits, velocity, effort, damping, friction = (0.,0.,1.), None, None, None, 0., 0.
    if kind != "fixed":
        ax = node.one("axis", True)
        axis = _nums(ax.attr("xyz", required=True), 3, ax.path); ax.finish()
        lim = node.one("limit", True)
        velocity = _nums(lim.attr("velocity", required=True), 1, lim.path)[0]
        effort = _nums(lim.attr("effort", required=True), 1, lim.path)[0]
        if kind != "continuous":
            limits = (_nums(lim.attr("lower", required=True), 1, lim.path)[0],
                      _nums(lim.attr("upper", required=True), 1, lim.path)[0])
        lim.finish()
        dyn = node.one("dynamics")
        if dyn:
            damping = _nums(dyn.attr("damping", "0"), 1, dyn.path)[0]
            friction = _nums(dyn.attr("friction", "0"), 1, dyn.path)[0]
            dyn.finish()
    node.finish()
    return core.Joint(name, p, c, kind, origin, axis, limits, velocity, effort, damping, friction)


def _joint_sdf(node):
    name, kind = _name(node.attr("name", required=True), node.path), node.attr("type", required=True)
    if kind not in {"fixed", "revolute", "prismatic"}:
        _error(node.path, f"Unsupported SDF joint type {kind!r}")
    parent, child = _text(node.one("parent", True)), _text(node.one("child", True))
    pose, relative = _pose(node.one("pose"), relative=child)
    if relative != child or not _zero(pose):
        _error(node.path, "Joint pose must coincide with the child link frame")
    axis, limits, velocity, effort, damping, friction = (0.,0.,1.), None, None, None, 0., 0.
    if kind != "fixed":
        ax = node.one("axis", True)
        xyz = ax.one("xyz", True)
        if xyz.attr("expressed_in", child) != child:
            _error(xyz.path, "Axis must be expressed in the joint frame")
        axis = _nums(xyz.text(), 3, xyz.path); xyz.finish()
        lim = ax.one("limit", True)
        limits = (_nums(_text(lim.one("lower", True)), 1, lim.path)[0],
                  _nums(_text(lim.one("upper", True)), 1, lim.path)[0])
        velocity = _nums(_text(lim.one("velocity", True)), 1, lim.path)[0]
        effort = _nums(_text(lim.one("effort", True)), 1, lim.path)[0]
        lim.finish()
        dyn = ax.one("dynamics")
        if dyn:
            damping = _nums(_text(dyn.one("damping")) or "0", 1, dyn.path)[0]
            friction = _nums(_text(dyn.one("friction")) or "0", 1, dyn.path)[0]
            dyn.finish()
        ax.finish()
    node.finish()
    return core.Joint(name, parent, child, kind, core.ZERO, axis, limits, velocity, effort, damping, friction)


def _sensor_sdf(node, link):
    name = _name(node.attr("name", required=True), node.path)
    kind = node.attr("type", required=True)
    if kind not in {"camera", "imu"}:
        _error(node.path, f"Unsupported sensor type {kind!r}")
    pose, mount = _pose(node.one("pose"), relative=link)
    rate = node.one("update_rate")
    props = {"frame": mount, "origin": pose}
    if rate:
        props["sample_rate"] = _nums(_text(rate), 1, rate.path)[0]
    if kind == "camera":
        cam = node.one("camera", True)
        props["fov_h"] = _nums(_text(cam.one("horizontal_fov", True)), 1, cam.path)[0]
        image = cam.one("image", True)
        props["resolution"] = tuple(_nums(_text(image.one(k, True)), 1, image.path)[0] for k in ("width", "height"))
        pixel_format = _text(image.one("format"))
        if pixel_format not in (None, "R8G8B8"):
            _error(image.path, "Only RGB camera images are supported")
        image.finish()
        clip = cam.one("clip", True)
        props["min_range"] = _nums(_text(clip.one("near", True)), 1, clip.path)[0]
        props["max_range"] = _nums(_text(clip.one("far", True)), 1, clip.path)[0]
        clip.finish(); cam.finish()
    else:
        imu = node.one("imu")
        if imu: imu.finish()
    node.finish()
    return kind, name, props, link


def _read_xml(xml, fmt):
    if fmt not in {"urdf", "sdf"}:
        raise ValueError("format must be urdf or sdf")
    if not isinstance(xml, str) or re.search(r"<!\s*(DOCTYPE|ENTITY)", xml, re.I):
        _error("xml", "DTD and entity declarations are unsupported")
    try:
        root = Node(ET.fromstring(xml))
    except ET.ParseError as exc:
        _error("xml", str(exc), "RSS-IMPORT-XML")
    if fmt == "urdf":
        if root.el.tag != "robot": _error(root.path, "Expected a robot")
        model = root
    else:
        if root.el.tag != "sdf" or root.attr("version", required=True) != "1.8":
            _error(root.path, "Only SDFormat 1.8 is supported")
        model = root.one("model", True)
    name = _name(model.attr("name", required=True), model.path)
    links, joints, frames, sensors, motors, geometry_names = {}, [], [], [], [], {}
    link_poses = {}
    world_anchor = False
    anchor_child = None
    frame_joints = []
    for node in model.many("link"):
        lname = _name(node.attr("name", required=True), node.path)
        if lname in links: _error(node.path, f"Duplicate link {lname}")
        inertial = node.one("inertial")
        if lname == "__rss_world" and fmt == "urdf":
            if inertial or node.children: _error(node.path, "Reserved world link must be empty")
            node.finish()
            links[lname] = None
            continue
        if inertial is None:
            if fmt == "urdf":
                node.finish()
                links[lname] = None
                continue
            _error(node.path, "Physical links require explicit inertial data")
        mass, origin, tensor = _inertia(inertial, fmt, lname)
        if fmt == "sdf":
            link_poses[lname] = _pose(node.one("pose"), relative="__model__")
        geometry = {}
        for role in ("visual", "collision"):
            parts = node.many(role)
            if len(parts) > 1: _error(node.path, f"Multiple {role} geometries are unsupported")
            if parts:
                geometry[role], gname = _geometry(parts[0], fmt, lname)
                if gname:
                    _name(gname, parts[0].path)
                    if fmt != "sdf" or gname != lname + "_" + role:
                        geometry_names[lname, role] = gname
        if fmt == "sdf":
            sensors.extend(_sensor_sdf(s, lname) for s in node.many("sensor"))
        node.finish()
        links[lname] = core.Link(lname, mass, origin, tensor, geometry.get("visual"), geometry.get("collision"))

    for node in model.many("joint"):
        if fmt == "urdf":
            j = _joint_urdf(node)
        else:
            j = _joint_sdf(node)
        if j.name == "__rss_root":
            if j.type != "fixed" or j.parent != ("__rss_world" if fmt == "urdf" else "world") or not _zero(j.origin):
                _error("joint.__rss_root", "Invalid reserved world anchor")
            if world_anchor: _error("joint.__rss_root", "Duplicate world anchor")
            world_anchor = True
            anchor_child = j.child
        elif fmt == "urdf" and j.name.startswith("__rss_frame__"):
            if j.type != "fixed" or j.name != "__rss_frame__" + j.child:
                _error(j.name, "Invalid reserved frame joint")
            frame_joints.append(j)
        else:
            joints.append(j)
    if fmt == "urdf":
        for j in frame_joints:
            if j.child not in links or links[j.child] is not None:
                _error(j.name, "Frame must use an empty link")
            frames.append((j.child, "world" if j.parent == "__rss_world" else j.parent, j.origin))
            del links[j.child]
        if world_anchor and "__rss_world" not in links:
            _error("joint.__rss_root", "World anchor requires the reserved world link")
        if "__rss_world" in links:
            if links.pop("__rss_world") is not None or not world_anchor:
                _error("link.__rss_world", "Reserved world link requires a fixed anchor")
        if any(l is None for l in links.values()):
            _error("link", "Empty links need explicit RSS frame markers")
        for node in model.many("transmission"):
            mname = _name(node.attr("name", required=True), node.path)
            if _text(node.one("type", True)) != "transmission_interface/SimpleTransmission":
                _error(node.path, "Only simple effort transmissions are supported")
            joint = node.one("joint", True)
            target = _name(joint.attr("name", required=True), joint.path)
            if _text(joint.one("hardwareInterface", True)) != "hardware_interface/EffortJointInterface":
                _error(joint.path, "Only effort interfaces are supported")
            joint.finish()
            actuator = node.one("actuator", True)
            if actuator.attr("name", required=True) != mname:
                _error(actuator.path, "Actuator and transmission names must match")
            if _text(actuator.one("hardwareInterface", True)) != "hardware_interface/EffortJointInterface":
                _error(actuator.path, "Only effort interfaces are supported")
            if _nums(_text(actuator.one("mechanicalReduction", True)), 1, actuator.path)[0] != 1:
                _error(actuator.path, "Only unit mechanical reduction is supported")
            actuator.finish(); node.finish()
            motors.append((mname, target))
    else:
        for node in model.many("frame"):
            fname = _name(node.attr("name", required=True), node.path)
            parent = node.attr("attached_to", "__model__")
            pose, ref = _pose(node.one("pose"), relative=parent)
            if ref != parent or parent == "__model__":
                _error(node.path, "Frames must be attached to a link or another frame with a local pose")
            node.finish()
            frames.append((fname, parent, pose))
        # Convert SDF link poses into parent-relative joint origins.
        absolute = {}
        visiting = set()
        def resolve(name):
            if name == "__model__": return core.ZERO
            if name in absolute: return absolute[name]
            if name not in link_poses or name in visiting:
                _error("link/pose", f"Unknown or cyclic pose reference {name!r}")
            visiting.add(name)
            pose, ref = link_poses[name]
            absolute[name] = _compose(resolve(ref), pose)
            visiting.remove(name)
            return absolute[name]
        for lname in links: resolve(lname)
        joints = [replace(j, origin=_compose(_inverse(resolve(j.parent)), resolve(j.child))) for j in joints]
        children = {j.child for j in joints}
        roots = set(links) - children
        if any(not _zero(resolve(r)) for r in roots):
            _error("link/pose", "Nonidentity model-relative root poses are unsupported")
    model.finish()
    if fmt == "sdf": root.finish()
    if not links: _error("link", "At least one physical link is required")
    roots = set(links) - {j.child for j in joints}
    if world_anchor and (len(roots) != 1 or anchor_child not in roots):
        _error("joint.__rss_root", "World anchor must attach to the unique root link")
    for j in joints:
        if j.parent not in links or j.child not in links:
            _error("joint." + j.name, "Joint references an unknown physical link")
    return name, tuple(links.values()), tuple(joints), motors, frames, sensors, geometry_names, world_anchor


def _q(s):
    return json.dumps(s, ensure_ascii=False)


def _numbers(values, unit=""):
    return "[" + ", ".join(repr(float(v)) + unit for v in values) + "]"


def _pose_text(p):
    return "[" + ", ".join(repr(float(v)) + ("m" if i < 3 else "rad") for i, v in enumerate(p)) + "]"


def _scalar(v, unit):
    return repr(float(v)) + unit


def import_xml(xml: str, format: str, *, source_name: str | None = None) -> RobotModel:
    """Import the declared portable subset into a fully validated RSS model."""
    name, links, joints, motors, frames, sensors, names, fixed = _read_xml(xml, format)
    lines = ['rss_version: "2.0";', f"robot {name} {{", f"base: {'fixed' if fixed else 'free'};"]
    for l in links:
        lines += [f"link {l.name} {{", f"mass: {_scalar(l.mass, 'kg')};", f"origin: {_pose_text(l.origin)};"]
        lines.append("inertia { " + " ".join(f"{k}: {_scalar(v, 'kgm2')};" for k,v in zip(
            ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), l.inertia)) + " }")
        for role, g in (("visual", l.visual), ("collision", l.collision)):
            if not g: continue
            label = names.get((l.name, role), "")
            lines.append(f"{role} {label} {{ shape: {g.shape}; origin: {_pose_text(g.origin)};")
            if g.shape == "box":
                lines.append(f"dimensions: {_numbers(g.size, 'm')};")
            elif g.shape == "mesh":
                lines.append(f"uri: {_q(g.uri)}; mesh_scale: {_numbers(g.size)};")
            else:
                lines.append(f"radius: {_scalar(g.size[0], 'm')};")
                if g.shape == "cylinder": lines.append(f"length: {_scalar(g.size[1], 'm')};")
            if g.color: lines.append(f"color: {_numbers(g.color)};")
            lines.append("}")
        lines.append("}")
    for j in joints:
        lines.append(f"joint {j.name} {{ parent: {j.parent}; child: {j.child}; type: {j.type}; origin: {_pose_text(j.origin)};")
        if j.type != "fixed":
            linear = j.type == "prismatic"
            lines.append(f"axis: {_numbers(j.axis)};")
            if j.limits: lines.append(f"limits: {_numbers(j.limits, 'm' if linear else 'rad')};")
            lines.extend([f"max_velocity: {_scalar(j.velocity, 'm/s' if linear else 'rad/s')};",
                          f"max_effort: {_scalar(j.effort, 'N' if linear else 'Nm')};",
                          f"damping: {_scalar(j.damping, 'Ns/m' if linear else 'Nms/rad')};",
                          f"friction: {_scalar(j.friction, 'N' if linear else 'Nm')};"])
        lines.append("}")
    for fname, parent, pose in frames:
        _name(parent, "frame." + fname + ".attached_to")
        lines.append(f"frame {fname} {{ parent: {parent}; origin: {_pose_text(pose)}; }}")
    for name, joint in motors:
        lines.append(f"actuator {name} {{ joint: {joint}; type: motor; interface: effort; gear_ratio: 1; }}")
    frame_parents = {name: parent for name, parent, _ in frames}
    link_names = {link.name for link in links}
    for kind, name, props, enclosing_link in sensors:
        mount = _name(props["frame"], "sensor." + name + ".pose")
        seen = set()
        while mount not in link_names and mount in frame_parents and mount not in seen:
            seen.add(mount)
            mount = frame_parents[mount]
        if mount != enclosing_link:
            _error("sensor." + name, "Sensor pose must reference its enclosing link or a frame attached to it")
        lines.append(f"{kind} {name} {{ frame: {props['frame']}; origin: {_pose_text(props['origin'])};")
        for key, unit in (("sample_rate", "Hz"), ("fov_h", "rad"), ("min_range", "m"), ("max_range", "m")):
            if key in props: lines.append(f"{key}: {_scalar(props[key], unit)};")
        if "resolution" in props: lines.append(f"resolution: {_numbers(props['resolution'])};")
        lines.append("}")
    lines.append("}")
    from stacc.rss.errors import RSSError
    try:
        model = build_model(parse("\n".join(lines), source_name=(source_name + ".generated.rss") if source_name else None))
        report = assess_exchange(model, format)
        if not report.allowed():
            raise core.ConversionError(report)
        return model
    except RSSError as exc:
        _error(source_name or "xml", str(exc), "RSS-IMPORT-MODEL")


def field_capabilities(format):
    """Field-level profile, including direction and semantic restrictions."""
    if format not in {"urdf", "sdf"}:
        raise ValueError("format must be urdf or sdf")
    common = {
        "link.mass": ("supported", "Explicit positive mass"),
        "link.inertia": ("supported", "Full positive-definite symmetric tensor"),
        "link.origin": ("supported", "Inertial pose relative to link"),
        "visual": ("conditional", "At most one visual per link"),
        "collision": ("conditional", "At most one collision per link"),
        "geometry.shape": ("conditional", "Box, sphere, cylinder or mesh"),
        "geometry.origin": ("supported", "Pose relative to link"),
        "geometry.mesh": ("conditional", "Inline URI and positive XYZ scale; assets are not fetched"),
        "visual.color": ("conditional", "Inline RGBA; URDF material name must match the adapter convention"),
        "joint.type": ("conditional", "Fixed, revolute, prismatic" + (", continuous" if format == "urdf" else "")),
        "joint.origin": ("conditional", "Child zero pose relative to parent; SDF joint pose must coincide with child"),
        "joint.axis": ("conditional", "Explicit unit vector in joint frame"),
        "joint.limits.position": ("conditional", "Explicit bounds for revolute and prismatic joints"),
        "joint.limits.velocity": ("conditional", "Explicit positive velocity"),
        "joint.limits.effort": ("conditional", "Explicit positive effort"),
        "joint.damping": ("supported", "Nonnegative scalar"),
        "joint.friction": ("supported", "Nonnegative scalar"),
        "base": ("conditional", "Fixed world anchor or unanchored free root"),
        "frame": ("conditional", "Fixed link/frame pose; URDF uses reserved empty-link markers"),
        "sensor": ("unsupported", "URDF has no portable native sensor representation") if format == "urdf"
                  else ("conditional", "Camera and IMU on a link or its fixed frame"),
        "sensor.pose": ("unsupported", "No portable sensor mapping") if format == "urdf"
                       else ("supported", "Local pose relative to mounted link or fixed frame"),
        "sensor.sample_rate": ("unsupported", "No portable sensor mapping") if format == "urdf"
                              else ("conditional", "Optional SDF update_rate"),
        "camera.fov_h": ("unsupported", "No portable sensor mapping") if format == "urdf"
                        else ("conditional", "Explicit horizontal FOV"),
        "camera.resolution": ("unsupported", "No portable sensor mapping") if format == "urdf"
                             else ("conditional", "Positive integer width and height, RGB"),
        "camera.clip": ("unsupported", "No portable sensor mapping") if format == "urdf"
                       else ("conditional", "Explicit min_range and max_range"),
        "actuator": ("conditional", "Unit effort SimpleTransmission") if format == "urdf"
                    else ("unsupported", "No portable native effort transmission"),
        "mobility": ("conditional", "Mechanical free-root wheel/joint tree only; drive contracts unsupported"),
        "constraints": ("unsupported", "General constraints have no mapping"),
        "extensions": ("unsupported", "Namespaced schemas have no mapping"),
        "soft_body": ("unsupported", "Deformable bodies have no mapping"),
    }
    return {key: {"status": status, "import": detail, "export": detail}
            for key, (status, detail) in common.items()}


def _prepare(model, format):
    field_capabilities(format)
    issues = []
    def issue(e, code, message, key=None):
        span = (e.property_spans.get(key, e.span) if key else e.span) if e else None
        path = f"{e.kind}.{e.name or '<unnamed>'}" if e else "robot"
        if key: path += "." + key
        issues.append(core.ConversionDiagnostic(code, "error", path, message,
                      span.source_name if span else model.source_name,
                      span.start_line if span else None, span.start_col if span else None))

    base = core._text(model.properties.get("base", "fixed"))
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", model.name):
        issue(None, "RSS-ADAPTER-NAME", "Robot name must be an RSS identifier")
    if base not in {"fixed", "free"}:
        issue(None, "RSS-ADAPTER-BASE", "Base must be fixed or free")
    sensors = {id(e): e for e in model.sensors}
    frames = {id(e): e for e in model.frames}
    links = {e.name for e in model.links}
    frame_by_name = {e.name: e for e in model.frames}
    frame_links = {}
    def attached_link(name, seen=None):
        if name in links: return name
        seen = set() if seen is None else seen
        if name in seen or name not in frame_by_name: return None
        seen.add(name)
        return attached_link(core._text(frame_by_name[name].properties.get("parent")), seen)
    for e in model.frames:
        if e.kind != "frame" or e.children or e.parameters or e.selector or set(e.properties) - {"parent", "origin"}:
            issue(e, "RSS-ADAPTER-FRAME", "Only fixed frames with parent and origin are supported")
        parent = core._text(e.properties.get("parent"))
        if not attached_link(parent):
            issue(e, "RSS-ADAPTER-FRAME", "Frame must be attached to a link or fixed frame", "parent")
        if not e.name or e.name.startswith("__rss_"):
            issue(e, "RSS-ADAPTER-NAME", "Reserved or missing frame name")
    for e in model.sensors:
        if format == "urdf":
            issue(e, "RSS-ADAPTER-SENSOR", "URDF has no portable native sensor representation")
            continue
        allowed = {"frame", "origin", "sample_rate"}
        if e.kind == "camera":
            allowed |= {"fov_h", "resolution", "min_range", "max_range"}
            if not {"fov_h", "resolution", "min_range", "max_range"} <= e.properties.keys():
                issue(e, "RSS-ADAPTER-SENSOR", "Camera requires explicit fov_h, resolution and clipping range")
            resolution = e.properties.get("resolution")
            if not isinstance(resolution, tuple) or len(resolution) != 2:
                issue(e, "RSS-ADAPTER-SENSOR", "Camera resolution must have width and height", "resolution")
            fov = e.properties.get("fov_h")
            near = e.properties.get("min_range")
            far = e.properties.get("max_range")
            if isinstance(fov, core.Quantity) and not 0 < fov.magnitude < math.pi:
                issue(e, "RSS-ADAPTER-SENSOR", "Pinhole camera FOV must be between 0 and pi radians", "fov_h")
            if isinstance(near, core.Quantity) and isinstance(far, core.Quantity) and not 0 < near.magnitude < far.magnitude:
                issue(e, "RSS-ADAPTER-SENSOR", "Camera clipping requires 0 < near < far", "min_range")
        elif e.kind != "imu":
            issue(e, "RSS-ADAPTER-SENSOR", f"Sensor kind {e.kind!r} is unsupported")
        if e.children or set(e.properties) - allowed or e.parameters or e.selector:
            issue(e, "RSS-ADAPTER-SENSOR", "Sensor contains unmapped fields or children")
        mount = core._text(e.properties.get("frame"))
        link = attached_link(mount)
        if not link:
            issue(e, "RSS-ADAPTER-SENSOR", "Sensor requires a link or fixed-frame mount", "frame")
        else:
            frame_links[e.name] = link
    elements = []
    geometry_names = {}
    for e in model.elements:
        if id(e) in frames or id(e) in sensors:
            continue
        if e.kind == "sensors":
            if e.properties or e.parameters or e.selector or any(id(c) not in sensors for c in e.children):
                issue(e, "RSS-ADAPTER-SENSOR", "Sensor container contains unmapped information")
            continue
        if e.kind == "link":
            children = []
            for c in e.children:
                if c.kind in {"visual", "collision"} and c.name:
                    if (not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", c.name)
                        or c.name.startswith("__rss_") or (format == "sdf" and c.name == e.name + "_" + c.kind)):
                        issue(c, "RSS-ADAPTER-NAME", "Geometry name conflicts with a reserved exchange name")
                    geometry_names[e.name, c.kind] = c.name
                    c = replace(c, name=None)
                children.append(c)
            e = replace(e, children=tuple(children))
        if e.name and e.name.startswith("__rss_"):
            issue(e, "RSS-ADAPTER-NAME", "Names beginning __rss_ are reserved")
        elements.append(e)
    stripped = replace(model, elements=tuple(elements), frames=(), sensors=(),
                       properties={**model.properties, "base": "fixed"})
    report = core.assess_model(stripped, format)
    issues.extend(report.diagnostics)
    return stripped, frame_links, geometry_names, base, core.ConversionReport(format, tuple(issues))


def assess_exchange(model, format):
    """Assess a validated RSS model without changing its language validity."""
    return _prepare(model, format)[-1]


def _put_sensor(link, sensor):
    p = sensor.properties
    kind = sensor.kind
    node = core._sub(link, "sensor", name=sensor.name, type=kind)
    mount = core._text(p["frame"])
    pose = core._vector(p["origin"], 6) if "origin" in p else core.ZERO
    core._sub(node, "pose", core._fmt(pose), relative_to=mount)
    if "sample_rate" in p:
        core._sub(node, "update_rate", core._fmt(core._number(p["sample_rate"])))
    if kind == "camera":
        camera = core._sub(node, "camera")
        core._sub(camera, "horizontal_fov", core._fmt(core._number(p["fov_h"])))
        image = core._sub(camera, "image")
        width, height = core._vector(p["resolution"], 2)
        core._sub(image, "width", int(width)); core._sub(image, "height", int(height))
        core._sub(image, "format", "R8G8B8")
        clip = core._sub(camera, "clip")
        core._sub(clip, "near", core._fmt(core._number(p["min_range"])))
        core._sub(clip, "far", core._fmt(core._number(p["max_range"])))
    else:
        core._sub(node, "imu")


def export_exchange(model, format):
    """Export only when every declared field has a mapping."""
    stripped, mounts, names, base, report = _prepare(model, format)
    if not report.allowed():
        raise core.ConversionError(report)
    projected = core._project(stripped)
    root = core._urdf(projected) if format == "urdf" else core._sdf(projected)
    container = root if format == "urdf" else root.find("model")
    if base == "free":
        anchor = next(j for j in container.findall("joint") if j.get("name") == "__rss_root")
        container.remove(anchor)
        if format == "urdf":
            container.remove(next(l for l in container.findall("link") if l.get("name") == "__rss_world"))
    for (link_name, role), name in names.items():
        link = next(l for l in container.findall("link") if l.get("name") == link_name)
        link.find(role).set("name", name)
    for frame in model.frames:
        p = frame.properties
        parent = core._text(p["parent"])
        pose = core._vector(p["origin"], 6) if "origin" in p else core.ZERO
        if format == "urdf":
            core._sub(container, "link", name=frame.name)
            joint = core._sub(container, "joint", name="__rss_frame__" + frame.name, type="fixed")
            core._sub(joint, "parent", link=parent); core._sub(joint, "child", link=frame.name)
            core._origin(joint, pose)
        else:
            el = core._sub(container, "frame", name=frame.name, attached_to=parent)
            core._sub(el, "pose", core._fmt(pose), relative_to=parent)
    if format == "sdf":
        for sensor in model.sensors:
            link = next(l for l in container.findall("link") if l.get("name") == mounts[sensor.name])
            _put_sensor(link, sensor)
    return ET.tostring(root, encoding="unicode"), report
