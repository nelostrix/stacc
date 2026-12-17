"""Strict import of flat, SI/Z-up USD rigid trees with explicit mass properties."""
from __future__ import annotations

import math
import re

from stacc.converters import rss_compat as core
from stacc.converters.rss_inertia import valid_rigid_inertia
from stacc.converters.rss_urdf_sdf import _compose, _inverse, _numbers, _pose_text, _rpy_safe, _rotate, _scalar
from stacc.rss import build_model, parse
from stacc.rss.errors import RSSError


def import_usda(text, *, source_name=None):
    def fail(path, message, code="RSS-IMPORT-FIELD"):
        raise core.ConversionError(core.ConversionReport("usd", (
            core.ConversionDiagnostic(code, "error", str(path), message, source_name),)))

    try:
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics
    except ImportError:
        fail("usd", "Install usd-core to import USDA", "RSS-IMPORT-DEPENDENCY")
    if not isinstance(text, str) or not text.lstrip().startswith("#usda"):
        fail("usd", "Only USDA text is supported", "RSS-IMPORT-XML")
    try:
        layer = Sdf.Layer.CreateAnonymous(".usda")
        if not layer.ImportFromString(text):
            fail("usd", "Invalid USDA", "RSS-IMPORT-XML")
    except Exception as exc:
        if isinstance(exc, core.ConversionError): raise
        fail("usd", str(exc), "RSS-IMPORT-XML")
    if layer.subLayerPaths:
        fail("usd", "Sublayers are unsupported; flatten and review the stage before import")
    allowed_layer = {"defaultPrim", "metersPerUnit", "upAxis"}
    if set(layer.pseudoRoot.ListInfoKeys()) - allowed_layer:
        fail("usd", "Layer metadata outside the static rigid-tree profile is unsupported")
    specs = []
    layer.Traverse(Sdf.Path.absoluteRootPath, lambda path: specs.append(layer.GetObjectAtPath(path)))
    for spec in specs:
        if isinstance(spec, Sdf.PrimSpec) and spec.path != Sdf.Path.absoluteRootPath:
            if spec.specifier != Sdf.SpecifierDef:
                fail(spec.path, "Only defined prims are supported")
            extra = set(spec.ListInfoKeys()) - {"specifier", "typeName", "apiSchemas", "propertyOrder"}
            if extra or spec.variantSets:
                fail(spec.path, "Composition arcs, variants and other prim metadata are unsupported")
    try:
        stage = Usd.Stage.Open(layer)
    except Exception as exc:
        fail("usd", str(exc), "RSS-IMPORT-XML")
    if not stage or UsdGeom.GetStageMetersPerUnit(stage) != 1 or UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        fail("usd", "Stage must declare metersPerUnit = 1 and upAxis = Z")
    roots = list(stage.GetPseudoRoot().GetChildren())
    if len(roots) != 1 or roots[0].GetTypeName() != "Xform":
        fail("usd", "Expected a single Xform root")
    root = roots[0]
    if layer.defaultPrim and layer.defaultPrim != root.GetName():
        fail("usd", "defaultPrim must identify the root Xform")
    def identifier(prim):
        name = prim.GetName()
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
            fail(prim.GetPath(), "Names must be RSS identifiers")
        return name
    robot_name = identifier(root)
    xform_attrs = {"xformOp:translate", "xformOp:orient", "xformOp:scale", "xformOpOrder"}
    def properties(prim, allowed, apis=()):
        metadata = set(prim.GetAllAuthoredMetadata()) - {"specifier", "typeName", "apiSchemas", "propertyOrder"}
        extra_apis = set(prim.GetAppliedSchemas()) - set(apis)
        if metadata or extra_apis:
            fail(prim.GetPath(), f"Unsupported metadata or APIs {sorted(metadata | extra_apis)}")
        for prop in prim.GetAuthoredProperties():
            if prop.GetName() not in allowed:
                fail(prop.GetPath(), "No RSS mapping for this property; remove it only after reviewing its semantics")
            if set(prop.GetAllAuthoredMetadata()) - {"custom", "typeName", "variability"}:
                fail(prop.GetPath(), "Property metadata is unsupported")
            attr = prim.GetAttribute(prop.GetName())
            if attr and (attr.GetNumTimeSamples() or attr.GetConnections()):
                fail(prop.GetPath(), "Animated or connected properties are unsupported")
    def quat(q, path):
        if q is None: fail(path, "Expected an explicit quaternion")
        values = (float(q.GetReal()), *map(float, q.GetImaginary()))
        norm = math.sqrt(sum(v*v for v in values))
        if not math.isfinite(norm) or norm == 0:
            fail(path, "Quaternion must have finite nonzero norm")
        if not math.isclose(norm, 1., rel_tol=1e-6, abs_tol=1e-6):
            fail(path, "USD orientations must be unit quaternions")
        return tuple(v/norm for v in values)
    def numbers(value, count, path):
        if value is None: fail(path, "Explicit value is required")
        try: result = tuple(map(float, value))
        except (TypeError, ValueError): fail(path, "Expected numeric vector")
        if len(result) != count or not all(math.isfinite(v) for v in result):
            fail(path, f"Expected {count} finite numbers")
        return result
    def authored(prim, name):
        attr = prim.GetAttribute(name)
        if not attr or not attr.HasAuthoredValueOpinion():
            fail(prim.GetPath(), f"Explicit {name} is required")
        value = attr.Get()
        if value is None:
            fail(prim.GetPath(), f"Explicit {name} is required")
        return value
    def dimension(prim, name):
        value = authored(prim, name)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            fail(prim.GetPath(), f"{name} must be finite and positive")
        return float(value)
    def transform(prim, allow_scale=False):
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()
        names = [op.GetOpName() for op in ops]
        expected = [n for n in ("xformOp:translate", "xformOp:orient", "xformOp:scale") if n in names]
        order = xf.GetXformOpOrderAttr().Get()
        if order is not None and list(map(str, order)) != names:
            fail(prim.GetPath(), "xformOpOrder contains unsupported or missing operations")
        if xf.GetResetXformStack() or names != expected or not allow_scale and "xformOp:scale" in names:
            fail(prim.GetPath(), "Use translate, orient and optional geometry scale in that order")
        authored = {p.GetName() for p in prim.GetAuthoredProperties() if p.GetName().startswith("xformOp:")}
        if authored != set(names):
            fail(prim.GetPath(), "Every authored transform operation must appear in xformOpOrder")
        values = {op.GetOpName(): op.Get() for op in ops}
        pos = numbers(values.get("xformOp:translate", (0,0,0)), 3, prim.GetPath())
        q = quat(values["xformOp:orient"], prim.GetPath()) if "xformOp:orient" in values else (1.,0.,0.,0.)
        scale = numbers(values.get("xformOp:scale", (1,1,1)), 3, prim.GetPath())
        if any(v <= 0 for v in scale): fail(prim.GetPath(), "Scale must be positive")
        return pos + _rpy_safe(q), scale
    properties(root, xform_attrs, ("PhysicsArticulationRootAPI",))
    root_pose, _ = transform(root)
    if any(abs(v) > 1e-12 for v in root_pose) :
        fail(root.GetPath(), "Root transform must be identity")
    bodies, joint_prims = {}, []
    joint_types = {"PhysicsFixedJoint", "PhysicsRevoluteJoint", "PhysicsPrismaticJoint"}
    for prim in root.GetChildren():
        typ = prim.GetTypeName()
        if typ in joint_types:
            joint_prims.append(prim)
        elif typ == "Xform" and "PhysicsRigidBodyAPI" in prim.GetAppliedSchemas():
            bodies[str(prim.GetPath())] = prim
        else:
            fail(prim.GetPath(), "Expected a rigid Xform or fixed/revolute/prismatic joint")
    if not bodies: fail(root.GetPath(), "At least one rigid body is required")
    poses, lines = {}, ['rss_version: "2.0";', f"robot {robot_name} {{"]
    for path, prim in bodies.items():
        properties(prim, xform_attrs | {"physics:mass", "physics:centerOfMass", "physics:diagonalInertia",
            "physics:principalAxes", "physics:rigidBodyEnabled"}, ("PhysicsRigidBodyAPI", "PhysicsMassAPI"))
        if "PhysicsMassAPI" not in prim.GetAppliedSchemas():
            fail(path, "Explicit PhysicsMassAPI is required")
        enabled = prim.GetAttribute("physics:rigidBodyEnabled")
        if enabled and enabled.Get() is False: fail(path, "Disabled rigid bodies are unsupported")
        poses[path], _ = transform(prim)
        mass = authored(prim, "physics:mass")
        if not isinstance(mass, (int,float)) or not math.isfinite(mass) or mass <= 0:
            fail(path, "Explicit positive mass is required")
        com = numbers(authored(prim, "physics:centerOfMass"), 3, path)
        inertia = numbers(authored(prim, "physics:diagonalInertia"), 3, path)
        if not valid_rigid_inertia(inertia + (0., 0., 0.)):
            fail(path, "Inertia must be positive definite with physical principal moments")
        q = quat(authored(prim, "physics:principalAxes"), path)
        lines.extend([f"link {identifier(prim)} {{", f"mass: {_scalar(mass,'kg')};",
                      f"origin: {_pose_text(com + _rpy_safe(q))};",
                      "inertia { " + " ".join(f"{k}: {_scalar(v,'kgm2')};" for k,v in zip(
                          ("ixx","iyy","izz"), inertia)) + " }"])
        roles = set()
        for geom in prim.GetChildren():
            typ = geom.GetTypeName()
            attrs = {"Cube": {"size"}, "Sphere": {"radius"}, "Cylinder": {"radius","height","axis"}}
            if typ not in attrs or list(geom.GetChildren()):
                fail(geom.GetPath(), "Only leaf Cube, Sphere and Z-axis Cylinder geometry is supported")
            properties(geom, xform_attrs | attrs[typ] | {"visibility", "physics:collisionEnabled",
                "primvars:displayColor", "primvars:displayOpacity"}, ("PhysicsCollisionAPI",))
            gpose, scale = transform(geom, True)
            collision = "PhysicsCollisionAPI" in geom.GetAppliedSchemas()
            enabled = geom.GetAttribute("physics:collisionEnabled")
            if enabled and enabled.HasAuthoredValueOpinion() and not collision:
                fail(geom.GetPath(), "collisionEnabled requires PhysicsCollisionAPI")
            if collision and enabled.Get() is False:
                fail(geom.GetPath(), "Disabled collision API is unsupported")
            visibility = geom.GetAttribute("visibility").Get()
            if visibility not in {"inherited", "invisible"}:
                fail(geom.GetPath(), "Unsupported visibility")
            visual = visibility != "invisible"
            if not visual and not collision: fail(geom.GetPath(), "Invisible non-collision geometry has no RSS role")
            if typ == "Cube":
                size = dimension(geom, "size")
                dimensions = tuple(float(size)*v for v in scale)
                shape = "box"
            else:
                radius = dimension(geom, "radius")
                if typ == "Sphere":
                    if not all(math.isclose(v, scale[0]) for v in scale):
                        fail(geom.GetPath(), "Sphere requires uniform scale")
                    shape, dimensions = "sphere", (radius*scale[0],)
                else:
                    if geom.GetAttribute("axis").Get() != "Z" or not math.isclose(scale[0], scale[1]):
                        fail(geom.GetPath(), "Cylinder requires Z axis and equal radial scales")
                    shape, dimensions = "cylinder", (radius*scale[0], dimension(geom, "height")*scale[2])
            color = None
            ca = geom.GetAttribute("primvars:displayColor")
            oa = geom.GetAttribute("primvars:displayOpacity")
            if ca and ca.HasAuthoredValueOpinion():
                values = ca.Get()
                if len(values) != 1: fail(geom.GetPath(), "Only constant displayColor is supported")
                rgb = numbers(values[0], 3, geom.GetPath())
                alpha = 1.
                if oa and oa.HasAuthoredValueOpinion():
                    opacity = oa.Get()
                    if len(opacity) != 1: fail(geom.GetPath(), "Only constant displayOpacity is supported")
                    alpha = float(opacity[0])
                color = rgb + (alpha,)
                if any(not 0 <= v <= 1 for v in color): fail(geom.GetPath(), "Display color must be in [0,1]")
            elif oa and oa.HasAuthoredValueOpinion():
                fail(geom.GetPath(), "Display opacity requires an explicit display color")
            for role in (["visual"] if visual else []) + (["collision"] if collision else []):
                if role in roles: fail(geom.GetPath(), f"Multiple {role} geometries per link are unsupported")
                roles.add(role)
                lines.append(f"{role} {identifier(geom)} {{ shape: {shape}; origin: {_pose_text(gpose)};")
                if shape == "box": lines.append(f"dimensions: {_numbers(dimensions, 'm')};")
                else:
                    lines.append(f"radius: {_scalar(dimensions[0], 'm')};")
                    if shape == "cylinder": lines.append(f"length: {_scalar(dimensions[1], 'm')};")
                if color and (role == "visual" or not visual): lines.append(f"color: {_numbers(color)};")
                lines.append("}")
        lines.append("}")
    incoming, anchors = {}, []
    joint_lines = []
    joint_attrs = {"physics:body0", "physics:body1", "physics:localPos0", "physics:localPos1",
                   "physics:localRot0", "physics:localRot1"}
    def target(prim, key, required):
        rel = prim.GetRelationship(key)
        targets = rel.GetTargets() if rel else []
        if not targets and not required: return None
        if len(targets) != 1 or str(targets[0]) not in bodies:
            fail(prim.GetPath(), f"{key} must target exactly one local rigid body")
        return str(targets[0])
    def local(prim, suffix):
        pos = numbers(prim.GetAttribute("physics:localPos"+suffix).Get(), 3, prim.GetPath())
        q = quat(prim.GetAttribute("physics:localRot"+suffix).Get(), prim.GetPath())
        return pos + _rpy_safe(q)
    def same_pose(a, b):
        from stacc.converters.rss_compat import _quat
        qa, qb = _quat(a[3:]), _quat(b[3:])
        return max(abs(x-y) for x,y in zip(a[:3], b[:3])) < 1e-6 and min(
            max(abs(x-y) for x,y in zip(qa,qb)), max(abs(x+y) for x,y in zip(qa,qb))) < 1e-6
    for prim in joint_prims:
        typ = prim.GetTypeName()
        extra = {"physics:axis", "physics:lowerLimit", "physics:upperLimit"} if typ != "PhysicsFixedJoint" else set()
        properties(prim, joint_attrs | extra)
        if list(prim.GetChildren()): fail(prim.GetPath(), "Joint children are unsupported")
        p, c = target(prim, "physics:body0", False), target(prim, "physics:body1", True)
        if c in incoming: fail(prim.GetPath(), "Closed chains and multiple parents are unsupported")
        incoming[c] = p
        a, b = local(prim, "0"), local(prim, "1")
        if typ == "PhysicsRevoluteJoint" and any(abs(v) > 1e-12 for v in b[:3]):
            fail(prim.GetPath(), "Revolute anchor must coincide with the child body origin")
        origin = _compose(a, _inverse(b))
        if not same_pose(_compose(poses[p] if p else core.ZERO, origin), poses[c]):
            fail(prim.GetPath(), "Body transforms must agree with joint frames at zero coordinates")
        if p is None:
            if typ != "PhysicsFixedJoint" or not same_pose(origin, core.ZERO):
                fail(prim.GetPath(), "World anchor must be fixed at the origin")
            if prim.GetName() != "__rss_root":
                fail(prim.GetPath(), "A world anchor must use the reserved __rss_root name; RSS base:fixed cannot retain another joint name")
            anchors.append(c)
            continue
        if typ == "PhysicsFixedJoint":
            jtype = "fixed"
        else:
            axis_token = prim.GetAttribute("physics:axis").Get()
            if axis_token not in ("X", "Y", "Z"): fail(prim.GetPath(), "Joint axis must be X, Y or Z")
            axis = _rotate(core._quat(b[3:]), tuple(float(k == axis_token) for k in ("X","Y","Z")))
            lo = prim.GetAttribute("physics:lowerLimit").Get()
            hi = prim.GetAttribute("physics:upperLimit").Get()
            if lo is None or hi is None: fail(prim.GetPath(), "Invalid joint limits")
            bounded = math.isfinite(lo) and math.isfinite(hi)
            if not bounded and not (lo == -math.inf and hi == math.inf):
                fail(prim.GetPath(), "One-sided limits are unsupported")
            jtype = "prismatic" if typ == "PhysicsPrismaticJoint" else "revolute" if bounded else "continuous"
        block = [f"joint {identifier(prim)} {{ parent: {identifier(bodies[p])}; child: {identifier(bodies[c])};",
                 f"type: {jtype}; origin: {_pose_text(origin)};"]
        if typ != "PhysicsFixedJoint":
            block.append(f"axis: {_numbers(axis)};")
            if bounded:
                values = (lo, hi) if jtype == "prismatic" else (math.radians(lo), math.radians(hi))
                block.append(f"limits: {_numbers(values, 'm' if jtype == 'prismatic' else 'rad')};")
        block.append("}")
        joint_lines.extend(block)
    roots = set(bodies) - {c for c,p in incoming.items() if p is not None}
    if len(roots) != 1 or len(anchors) > 1 or anchors and anchors[0] not in roots:
        fail(root.GetPath(), "A single rooted tree with at most one world anchor is required")
    visited = set(roots)
    for _ in bodies:
        visited.update(c for c, p in incoming.items() if p in visited)
    if len(visited) != len(bodies):
        fail(root.GetPath(), "Disconnected or cyclic joint graph")
    if not same_pose(poses[next(iter(roots))], core.ZERO):
        fail(root.GetPath(), "Root body must be at the world origin")
    lines.insert(2, "base: fixed;" if anchors else "base: free;")
    lines.extend(joint_lines)
    lines.append("}")
    try:
        generated = source_name + ".generated.rss" if source_name else None
        return build_model(parse("\n".join(lines), source_name=generated))
    except RSSError as exc:
        fail(root.GetPath(), f"Imported model is invalid: {exc}", "RSS-IMPORT-MODEL")
