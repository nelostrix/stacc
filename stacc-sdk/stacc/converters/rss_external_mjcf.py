"""Import a bounded, explicit MJCF rigid-tree subset without a simulator."""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET

from stacc.converters import rss_compat as core
from stacc.converters.rss_inertia import valid_rigid_inertia
from stacc.converters.rss_urdf_sdf import _numbers, _pose_text, _rpy_safe, _scalar
from stacc.rss import build_model, parse
from stacc.rss.errors import RSSError


def _fail(path, message, source, code="RSS-IMPORT-FIELD"):
    raise core.ConversionError(core.ConversionReport("mjcf", (
        core.ConversionDiagnostic(code, "error", path, message, source),)))


class _Node:
    def __init__(self, el, path, source):
        self.el, self.path, self.source = el, path, source
        self.attrs, self.children = dict(el.attrib), list(el)

    def fail(self, message):
        _fail(self.path, message, self.source)

    def attr(self, key, default=None, required=False):
        if required and key not in self.attrs:
            self.fail(f"Specify {key}")
        return self.attrs.pop(key, default)

    def many(self, key):
        found = [c for c in self.children if c.tag == key]
        self.children = [c for c in self.children if c.tag != key]
        return [_Node(c, self.path + "/" + key, self.source) for c in found]

    def one(self, key, required=False):
        found = self.many(key)
        if len(found) > 1 or required and not found:
            self.fail(f"Expected {'one' if required else 'at most one'} {key}")
        return found[0] if found else None

    def nums(self, key, count, default=None, required=False):
        raw = self.attr(key, default, required)
        try:
            result = tuple(float(v) for v in raw.split())
            if len(result) != count or not all(math.isfinite(v) for v in result):
                raise ValueError()
            return result
        except (AttributeError, ValueError):
            self.fail(f"{key} requires {count} finite numbers")

    def scalar(self, key, default=None, required=False):
        return self.nums(key, 1, default, required)[0]

    def name(self):
        value = self.attr("name", required=True)
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", value):
            self.fail("Names must be RSS identifiers")
        return value

    def finish(self):
        if self.attrs or self.children or (self.el.text or "").strip() or any((c.tail or "").strip() for c in self.el):
            self.fail(f"Unsupported attributes {sorted(self.attrs)} or elements {[c.tag for c in self.children]}; map them explicitly before import")


def _pose(node):
    pos = node.nums("pos", 3, "0 0 0")
    q = node.nums("quat", 4, "1 0 0 0")
    norm = math.sqrt(sum(v*v for v in q))
    if not math.isfinite(norm) or norm == 0:
        node.fail("Quaternion must have a finite nonzero norm")
    return pos + _rpy_safe(tuple(v/norm for v in q))


def import_mjcf(text, *, source_name=None):
    """Import explicit primitive rigid trees. Unmapped MJCF semantics are errors.

    No compiler defaults, assets, includes, controllers, tendons or constraints
    are evaluated. Missing velocity limits remain absent in RSS.
    """
    if not isinstance(text, str) or re.search(r"<!\s*(DOCTYPE|ENTITY)", text, re.I):
        _fail("mujoco", "DTD and entity declarations are unsupported", source_name, "RSS-IMPORT-XML")
    try:
        el = ET.fromstring(text)
    except ET.ParseError as exc:
        _fail("mujoco", str(exc), source_name, "RSS-IMPORT-XML")
    root = _Node(el, "mujoco", source_name)
    if el.tag != "mujoco":
        root.fail("Expected a mujoco root")
    name = root.attr("model", required=True)
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name or ""):
        root.fail("Model name must be an RSS identifier")
    compiler = root.one("compiler")
    angle = "degree"
    if compiler:
        angle = compiler.attr("angle", "degree")
        if angle not in {"degree", "radian"}:
            compiler.fail("Only degree and radian angles are supported")
        if compiler.attr("inertiafromgeom", "auto") not in {"auto", "false"}:
            compiler.fail("Inertia must be explicitly authored, without geometry inference")
        if compiler.attr("autolimits", "true") != "true":
            compiler.fail("Only autolimits=true is supported")
        compiler.finish()
    world = root.one("worldbody", True)
    body = world.one("body", True)
    world.finish()
    actuator = root.one("actuator")
    motors = []
    if actuator:
        for motor in actuator.many("motor"):
            mname = motor.name()
            joint = motor.attr("joint", required=True)
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", joint):
                motor.fail("Joint reference must be an RSS identifier")
            if motor.scalar("gear", "1") != 1:
                motor.fail("Only unit-gear effort motors are supported")
            motor.finish()
            motors.append((mname, joint))
        actuator.finish()
    root.finish()

    lines = ['rss_version: "2.0";', f"robot {name} {{", "base: fixed;"]
    def body_read(node, parent=None):
        lname = node.name()
        pose = _pose(node)
        if parent is None and any(abs(v) > 1e-12 for v in pose):
            node.fail("The root body must be at the world origin")
        joints = node.many("joint")
        if len(joints) > 1 or parent is None and joints:
            node.fail("Only one scalar joint per non-root body is supported")
        joint = joints[0] if joints else None
        inertia = node.one("inertial", True)
        ipose = _pose(inertia)
        mass = inertia.scalar("mass", required=True)
        if "fullinertia" in inertia.attrs:
            if any(abs(v) > 1e-12 for v in ipose[3:]):
                inertia.fail("fullinertia cannot be combined with a rotated inertia frame")
            tensor = inertia.nums("fullinertia", 6, required=True)
        else:
            tensor = inertia.nums("diaginertia", 3, required=True) + (0., 0., 0.)
        if mass <= 0 or not valid_rigid_inertia(tensor):
            inertia.fail("Mass must be positive and inertia must be positive definite with physical principal moments")
        inertia.finish()
        lines.extend([f"link {lname} {{", f"mass: {_scalar(mass, 'kg')};",
                      f"origin: {_pose_text(ipose)};",
                      "inertia { " + " ".join(f"{k}: {_scalar(v, 'kgm2')};" for k,v in zip(
                          ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), tensor)) + " }"])
        roles = set()
        for geom in node.many("geom"):
            gname = geom.name() if "name" in geom.attrs else None
            shape = geom.attr("type", required=True)
            counts = {"box": 3, "sphere": 1, "cylinder": 2}
            if shape not in counts:
                geom.fail("Only box, sphere and cylinder geoms are supported")
            size = geom.nums("size", counts[shape], required=True)
            if any(v <= 0 for v in size):
                geom.fail("Geom sizes must be positive")
            if shape == "box": size = tuple(2*v for v in size)
            if shape == "cylinder": size = (size[0], 2*size[1])
            gpose = _pose(geom)
            rgba = geom.nums("rgba", 4, "0.5 0.5 0.5 1")
            if any(v < 0 or v > 1 for v in rgba):
                geom.fail("RGBA must be in [0, 1]")
            contact = geom.attr("contype", "1"), geom.attr("conaffinity", "1")
            if contact not in {("1", "1"), ("0", "0")}:
                geom.fail("Custom collision masks have no RSS mapping")
            if geom.scalar("mass", "0") != 0:
                geom.fail("Geom mass must be zero or omitted with explicit body inertia")
            geom.finish()
            # Invisible contact geoms have no visual role. A visible contact
            # geom contributes to both roles, as in native MuJoCo.
            kinds = (["visual"] if rgba[3] > 0 else []) + (["collision"] if contact == ("1", "1") else [])
            if not kinds:
                geom.fail("A geom with no visual or contact role cannot be represented")
            for kind in kinds:
                if kind in roles:
                    geom.fail(f"Multiple {kind} geoms per link are unsupported")
                roles.add(kind)
                label = " " + gname if gname else ""
                lines.append(f"{kind}{label} {{ shape: {shape}; origin: {_pose_text(gpose)};")
                if shape == "box":
                    lines.append(f"dimensions: {_numbers(size, 'm')};")
                else:
                    lines.append(f"radius: {_scalar(size[0], 'm')};")
                    if shape == "cylinder": lines.append(f"length: {_scalar(size[1], 'm')};")
                if kind == "visual" or not kinds[0] == "visual" and "rgba" in geom.el.attrib:
                    lines.append(f"color: {_numbers(rgba)};")
                lines.append("}")
        lines.append("}")
        if parent is not None:
            if joint is None:
                lines.append(f"joint {lname}_fixed {{ parent: {parent}; child: {lname}; type: fixed; origin: {_pose_text(pose)}; }}")
            else:
                jname = joint.name()
                kind = joint.attr("type", "hinge")
                if kind not in {"hinge", "slide"}:
                    joint.fail("Only hinge and slide joints are supported")
                if any(abs(v) > 1e-12 for v in joint.nums("pos", 3, "0 0 0")):
                    joint.fail("Joint anchor must coincide with the child body origin")
                if joint.scalar("ref", "0") != 0:
                    joint.fail("Nonzero joint reference coordinates are unsupported")
                axis = joint.nums("axis", 3, "0 0 1")
                norm = math.sqrt(sum(v*v for v in axis))
                if norm == 0 or not math.isfinite(norm):
                    joint.fail("Joint axis must have a finite nonzero norm")
                axis = tuple(v/norm for v in axis)
                limited = joint.attr("limited", "auto")
                has_range = "range" in joint.attrs
                if limited not in {"auto", "true", "false"} or limited == "true" and not has_range or limited == "false" and has_range:
                    joint.fail("Joint limited flag and range must agree")
                limits = joint.nums("range", 2) if has_range else None
                linear = kind == "slide"
                if limits and not linear and angle == "degree":
                    limits = tuple(math.radians(v) for v in limits)
                damping = joint.scalar("damping", "0")
                friction = joint.scalar("frictionloss", "0")
                effort = None
                if "actuatorfrcrange" in joint.attrs:
                    lo, hi = joint.nums("actuatorfrcrange", 2)
                    if hi <= 0 or not math.isclose(lo, -hi, rel_tol=1e-12) or joint.attr("actuatorfrclimited", "auto") not in {"true", "auto"}:
                        joint.fail("Only symmetric enabled actuator force ranges are supported")
                    effort = hi
                elif joint.attr("actuatorfrclimited", "false") != "false":
                    joint.fail("An enabled actuator force limit requires a range")
                joint.finish()
                jtype = "prismatic" if linear else "revolute" if limits else "continuous"
                lines.append(f"joint {jname} {{ parent: {parent}; child: {lname}; type: {jtype}; origin: {_pose_text(pose)};")
                lines.append(f"axis: {_numbers(axis)};")
                if limits: lines.append(f"limits: {_numbers(limits, 'm' if linear else 'rad')};")
                lines.append(f"damping: {_scalar(damping, 'Ns/m' if linear else 'Nms/rad')};")
                lines.append(f"friction: {_scalar(friction, 'N' if linear else 'Nm')};")
                if effort is not None: lines.append(f"max_effort: {_scalar(effort, 'N' if linear else 'Nm')};")
                lines.append("}")
        children = node.many("body")
        node.finish()
        for child in children: body_read(child, lname)
    body_read(body)
    for motor, joint in motors:
        lines.append(f"actuator {motor} {{ joint: {joint}; type: motor; interface: effort; gear_ratio: 1; }}")
    lines.append("}")
    try:
        generated = (source_name + ".generated.rss") if source_name else None
        return build_model(parse("\n".join(lines), source_name=generated))
    except RSSError as exc:
        _fail("mujoco", f"Imported model is invalid: {exc}", source_name, "RSS-IMPORT-MODEL")
