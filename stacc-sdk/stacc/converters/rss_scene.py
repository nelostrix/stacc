"""Strict MJCF and OpenUSD scene profile for validated RSS rigid trees.

The emitted dialect contains a scene record for checked readback. Native scene
properties carry the physical mapping. Readback re-emits and compares the
whole document, so additions cannot silently disappear.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
import hashlib
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from stacc.rss.model import Symbol
from stacc.rss.units import DIMENSIONLESS, LENGTH, Quantity


@dataclass(frozen=True)
class SceneFrame:
    name: str
    parent: str
    origin: tuple


@dataclass(frozen=True)
class SceneMaterial:
    name: str
    color: tuple
    metallic: float | None
    roughness: float | None


@dataclass(frozen=True)
class MeshBinding:
    link: str
    role: str
    asset: str
    path: str
    sha256: str
    scale: tuple
    shape: str
    asset_kind: str


@dataclass(frozen=True)
class MaterialBinding:
    link: str
    role: str
    material: str


@dataclass(frozen=True)
class SceneModel:
    robot: object
    frames: tuple
    materials: tuple
    meshes: tuple
    bindings: tuple


def _text(v):
    return v.value if isinstance(v, Symbol) else v if isinstance(v, str) else None


def needs_scene(model, format):
    if format == "usd":
        return True
    if format != "mjcf":
        return False
    from stacc.converters.rss_compat import _quat, _rpy
    def noncanonical(element):
        origin = element.properties.get("origin")
        if isinstance(origin, tuple) and len(origin) == 6 and all(isinstance(v, Quantity) for v in origin):
            angles = tuple(v.magnitude for v in origin[3:])
            if any(not math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)
                   for a, b in zip(angles, _rpy(_quat(angles)))):
                return True
        return any(noncanonical(c) for c in element.children)
    if any(noncanonical(e) for e in model.elements):
        return True
    return bool(model.frames or model.materials or model.assets or any(
        e.kind == "link" and "origin" in e.properties
        and isinstance(e.properties["origin"], tuple)
        and any(isinstance(v, Quantity) and v.magnitude != 0 for v in e.properties["origin"][3:])
        for e in model.links
    ))


def _numbers(values, count):
    if not isinstance(values, tuple) or len(values) != count or any(not isinstance(v, Quantity) for v in values):
        raise ValueError(f"expected {count} quantities")
    return tuple(v.magnitude for v in values)


def _color(values):
    if not isinstance(values, tuple) or len(values) != 4 or any(
        not isinstance(v, Quantity) or v.dimension != DIMENSIONLESS or not 0 <= v.magnitude <= 1
        for v in values
    ):
        raise ValueError("color must contain four dimensionless values in [0,1]")
    return _numbers(values, 4)


def prepare_scene(model, format, *, workspace=None):
    from stacc.converters.rss_compat import (
        ConversionDiagnostic, ConversionReport, _assess_fixed_model, _project,
    )
    from stacc.rss.assets import resolve_model_assets
    from stacc.rss.errors import RSSModelError

    issues = []
    def issue(e, code, message, key=None, severity="error"):
        span = e.property_spans.get(key, e.span) if e and key else e.span if e else None
        path = f"{e.kind}.{e.name or '<unnamed>'}" if e else "robot"
        if key: path += "." + key
        issues.append(ConversionDiagnostic(code, severity, path, message,
            span.source_name if span else model.source_name,
            span.start_line if span else None, span.start_col if span else None))

    if format not in ("mjcf", "usd"):
        raise ValueError(f"unsupported scene format {format}")
    if format == "usd":
        try:
            from pxr import Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: F401
        except ImportError:
            issue(None, "RSS-ADAPTER-DEPENDENCY", "OpenUSD Python bindings (usd-core) are required")
    materials, frames, meshes, bindings = [], [], [], []
    material_by_name = {}
    for e in model.materials:
        if e.kind != "material":
            issue(e, "RSS-ADAPTER-MATERIAL", "Physical material semantics have no scene mapping")
            continue
        if not e.name or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", e.name):
            issue(e, "RSS-ADAPTER-NAME", "Material requires an identifier")
        extra = set(e.properties) - {"color", "metallic", "roughness"}
        if extra or e.children or e.parameters or e.selector:
            issue(e, "RSS-ADAPTER-MATERIAL", "Only color, metallic and roughness are mapped")
        try:
            color = _color(e.properties.get("color"))
            def scalar(key):
                if key not in e.properties: return None
                v = e.properties[key]
                if not isinstance(v, Quantity) or v.dimension != DIMENSIONLESS or not 0 <= v.magnitude <= 1:
                    raise ValueError(f"{key} must be dimensionless and in [0,1]")
                return v.magnitude
            mat = SceneMaterial(e.name, color, scalar("metallic"), scalar("roughness"))
            materials.append(mat)
            material_by_name[e.name] = (mat, e.properties["color"])
        except ValueError as exc:
            issue(e, "RSS-ADAPTER-MATERIAL", str(exc))
    for e in model.frames:
        if (e.kind != "frame" or not e.name or e.name == "world" or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", e.name)
                or set(e.properties) - {"parent", "origin"} or e.children or e.parameters or e.selector):
            issue(e, "RSS-ADAPTER-FRAME", "Fixed frames require an identifier, parent and optional origin")
            continue
        try:
            origin = _numbers(e.properties["origin"], 6) if "origin" in e.properties else (0.,)*6
            parent = _text(e.properties.get("parent"))
            if not parent: raise ValueError("frame requires a parent")
            frames.append(SceneFrame(e.name, parent, origin))
        except ValueError as exc:
            issue(e, "RSS-ADAPTER-FRAME", str(exc))
    resolved_assets = {}
    asset_kinds = {e.name: e.kind for e in model.assets}
    if model.assets:
        if workspace is None:
            issue(None, "RSS-ADAPTER-ASSET", "A workspace is required to verify mesh assets")
        else:
            try:
                resolved_assets = {a.name: a for a in resolve_model_assets(model, workspace)}
            except (RSSModelError, OSError, ValueError) as exc:
                issue(None, "RSS-ADAPTER-ASSET", str(exc))
    for e in model.assets:
        if (e.kind not in {"asset", "mesh_asset", "collision_asset"}
                or set(e.properties) - {"path", "file", "uri", "source", "sha256", "checksum", "size_bytes"}
                or e.children or e.parameters or e.selector):
            issue(e, "RSS-ADAPTER-ASSET", "Asset metadata has no scene mapping")

    used_materials, used_assets = set(), set()
    def link(e):
        props = dict(e.properties)
        if "origin" in props:
            origin = props["origin"]
            if isinstance(origin, tuple) and len(origin) == 6:
                props["origin"] = origin[:3] + tuple(Quantity(0., v.dimension) for v in origin[3:])
        children = []
        for child in e.children:
            if child.kind not in {"visual", "collision"}:
                children.append(child)
                continue
            cp = dict(child.properties)
            material = _text(cp.get("material"))
            if "material" in cp:
                if child.kind != "visual" or material not in material_by_name or "color" in cp:
                    issue(child, "RSS-ADAPTER-MATERIAL", "Use one named visual material or an inline color")
                else:
                    bindings.append(MaterialBinding(e.name, child.kind, material))
                    used_materials.add(material)
                    cp["color"] = material_by_name[material][1]
                cp.pop("material", None)
            shape = _text(cp.get("shape"))
            if shape in {"mesh", "convex_mesh"}:
                asset = _text(cp.get("asset"))
                allowed = {"shape", "asset", "mesh_scale", "origin", "color"}
                if set(cp) - allowed or asset not in resolved_assets:
                    issue(child, "RSS-ADAPTER-ASSET", "Mesh requires one verified named asset and optional mesh_scale")
                elif asset_kinds[asset] == "collision_asset" and child.kind != "collision":
                    issue(child, "RSS-ADAPTER-ASSET", "A collision asset cannot be used as visual geometry")
                else:
                    a = resolved_assets[asset]
                    try:
                        scale = _numbers(cp["mesh_scale"], 3) if "mesh_scale" in cp else (1., 1., 1.)
                        if any(s <= 0 for s in scale): raise ValueError("mesh scale must be positive")
                        _read_obj(str(a.path), a.sha256)
                        meshes.append(MeshBinding(e.name, child.kind, asset, str(a.path), a.sha256, scale, shape, asset_kinds[asset]))
                        used_assets.add(asset)
                        if format == "mjcf" and child.kind == "collision" and shape == "mesh":
                            issue(child, "RSS-ADAPTER-MESH-COLLISION",
                                  "MuJoCo uses a convex hull for mesh collision", severity="warning")
                    except (ValueError, OSError) as exc:
                        issue(child, "RSS-ADAPTER-ASSET", str(exc))
                cp.pop("asset", None); cp.pop("mesh_scale", None)
                cp["shape"] = Symbol("box")
                cp["dimensions"] = tuple(Quantity(1., LENGTH) for _ in range(3))
            children.append(replace(child, properties=cp))
        return replace(e, properties=props, children=tuple(children))

    elements = []
    for e in model.elements:
        if e.kind in {"frame", "material", "physics_material", "constitutive_law", "constitutive_law",
                      "asset", "mesh_asset", "texture", "collision_asset"}:
            continue
        elements.append(link(e) if e.kind == "link" else e)
    for e in model.materials:
        if e.name not in used_materials:
            issue(e, "RSS-ADAPTER-MATERIAL", "Unbound material has no scene mapping")
    for e in model.assets:
        if e.name not in used_assets:
            issue(e, "RSS-ADAPTER-ASSET", "Unbound asset has no scene mapping")
    sanitized = replace(model, elements=tuple(elements))
    base = _assess_fixed_model(sanitized, "mjcf" if format == "mjcf" else "urdf", scene_quaternions=True)
    issues.extend(base.diagnostics)
    if format == "usd":
        for joint in model.joints:
            if joint.joint_type == "fixed": continue
            e = next(x for x in model.elements if x.kind == "joint" and x.name == joint.name)
            for key in ("max_velocity", "max_effort", "friction"):
                if key in e.properties:
                    issue(e, "RSS-ADAPTER-USD-LIMIT",
                          f"{key} is retained as metadata; core USD Physics does not enforce this joint limit",
                          key, "warning")
        for e in model.actuators:
            issue(e, "RSS-ADAPTER-USD-MOTOR",
                  "Effort motor is retained as metadata; core USD has no direct effort command interface",
                  severity="warning")
    if any(d.severity == "error" for d in issues):
        return None, ConversionReport(format, tuple(issues))
    robot = _project(sanitized)
    original_links = {e.name: e for e in model.links}
    links = tuple(replace(l, origin=_numbers(original_links[l.name].properties["origin"], 6)
                          if "origin" in original_links[l.name].properties else l.origin) for l in robot.links)
    mesh_by_role = {(m.link, m.role): m for m in meshes}
    def restore_mesh(link, role):
        from stacc.converters.rss_compat import Geometry
        geom = getattr(link, role)
        mesh = mesh_by_role.get((link.name, role))
        return Geometry(mesh.shape, mesh.scale, geom.origin, geom.color, mesh.asset) if mesh else geom
    links = tuple(replace(l, visual=restore_mesh(l, "visual"), collision=restore_mesh(l, "collision")) for l in links)
    robot = replace(robot, links=links)
    scene = SceneModel(robot, tuple(frames), tuple(sorted(materials, key=lambda x:x.name)),
                       tuple(sorted(meshes, key=lambda x:(x.link,x.role))),
                       tuple(sorted(bindings, key=lambda x:(x.link,x.role))))
    try:
        _frame_locations(scene)
    except ValueError as exc:
        issue(None, "RSS-ADAPTER-FRAME", str(exc))
    return scene, ConversionReport(format, tuple(issues))


def _read_obj(path, digest):
    """Read the deliberately small, lossless polygonal OBJ profile."""
    p = Path(path)
    if p.suffix.lower() != ".obj":
        raise ValueError("Only polygonal OBJ mesh assets are supported")
    data = p.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"Mesh asset {p.name!r} changed after verification")
    vertices, faces = [], []
    for line in data.decode("utf-8").splitlines():
        parts = line.split("#", 1)[0].split()
        if not parts: continue
        tag, args = parts[0], parts[1:]
        if tag == "v" and len(args) == 3:
            v = tuple(float(x) for x in args)
            if not all(math.isfinite(x) for x in v): raise ValueError("Nonfinite OBJ vertex")
            vertices.append(v)
        elif tag == "f" and len(args) >= 3 and all(re.fullmatch(r"[1-9][0-9]*", x) for x in args):
            face = tuple(int(x)-1 for x in args)
            if any(i >= len(vertices) for i in face) or len(set(face)) != len(face):
                raise ValueError("Invalid OBJ face indices")
            faces.append(face)
        else:
            raise ValueError(f"OBJ statement {tag!r} has no lossless mapping in this profile")
    if not vertices or not faces:
        raise ValueError("OBJ requires vertices and faces")
    return vertices, faces


def _mul(a, b):
    w,x,y,z = a; v,i,j,k = b
    return (w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
            w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v)


def _rotate(q, v):
    return _mul(_mul(q, (0., *v)), (q[0], -q[1], -q[2], -q[3]))[1:]


def _compose(a, b):
    from stacc.converters.rss_compat import _quat
    pos = _rotate(_quat(a[3:]), b[:3])
    q = _mul(_quat(a[3:]), _quat(b[3:]))
    m = _rotation(q)
    pitch = math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0]))
    if math.hypot(m[0][0], m[1][0]) < 1e-10:
        angles = (0., pitch, math.atan2(-m[0][1], m[1][1]))
    else:
        angles = (math.atan2(m[2][1], m[2][2]), pitch, math.atan2(m[1][0], m[0][0]))
    return tuple(a[i]+pos[i] for i in range(3)) + angles


def _frame_locations(scene):
    frames = {f.name:f for f in scene.frames}
    links = {l.name for l in scene.robot.links}
    joints = {j.name:j.child for j in scene.robot.joints}
    result = {}
    def locate(name, seen):
        if name == "world": return "world", (0.,)*6
        if name in links: return name, (0.,)*6
        if name in joints: return joints[name], (0.,)*6
        if name in result: return result[name]
        if name in seen or name not in frames: raise ValueError(f"Unresolved or cyclic frame {name!r}")
        frame = frames[name]
        body, parent_pose = locate(frame.parent, seen | {name})
        result[name] = body, _compose(parent_pose, frame.origin)
        return result[name]
    for frame in scene.frames: locate(frame.name, set())
    return result


def _payload(scene):
    return json.dumps(asdict(scene), sort_keys=True, separators=(",", ":"), allow_nan=False)


def _from_payload(text):
    from stacc.converters.rss_compat import ExchangeModel, Geometry, Joint, Link, Motor
    d = json.loads(text)
    r = d["robot"]
    def geom(g):
        return Geometry(g["shape"], tuple(g["size"]), tuple(g["origin"]),
                        tuple(g["color"]) if g["color"] is not None else None, g.get("uri")) if g else None
    links = tuple(Link(l["name"], l["mass"], tuple(l["origin"]), tuple(l["inertia"]),
                       geom(l["visual"]), geom(l["collision"])) for l in r["links"])
    joints = tuple(Joint(j["name"], j["parent"], j["child"], j["type"], tuple(j["origin"]),
                         tuple(j["axis"]), tuple(j["limits"]) if j["limits"] is not None else None,
                         j["velocity"], j["effort"], j["damping"], j["friction"]) for j in r["joints"])
    robot = ExchangeModel(r["name"], links, joints, tuple(Motor(**m) for m in r["motors"]))
    return SceneModel(robot, tuple(SceneFrame(f["name"], f["parent"], tuple(f["origin"])) for f in d["frames"]),
        tuple(SceneMaterial(m["name"], tuple(m["color"]), m["metallic"], m["roughness"]) for m in d["materials"]),
        tuple(MeshBinding(m["link"], m["role"], m["asset"], m["path"], m["sha256"], tuple(m["scale"]), m["shape"], m["asset_kind"]) for m in d["meshes"]),
        tuple(MaterialBinding(**m) for m in d["bindings"]))


def _rotation(q):
    w,x,y,z = q
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def _rotated_inertia(values, rpy):
    from stacc.converters.rss_compat import _quat
    import numpy as np
    a,b,c,x,y,z = values
    tensor = np.array(((a,x,y),(x,b,z),(y,z,c)))
    rot = np.array(_rotation(_quat(rpy)))
    out = rot @ tensor @ rot.T
    return tuple(float(out[i,j]) for i,j in ((0,0),(1,1),(2,2),(0,1),(0,2),(1,2)))


def _mjcf_scene(scene):
    from stacc.converters.rss_compat import _mjcf, _sub, _fmt, _quat
    links = tuple(replace(l, origin=l.origin[:3]+(0.,)*3,
                          inertia=_rotated_inertia(l.inertia, l.origin[3:])) for l in scene.robot.links)
    root = _mjcf(replace(scene.robot, links=links))
    custom = root.find("custom")
    _sub(custom, "text", name="rss_scene_v1", data=_payload(scene))
    assets = ET.Element("asset")
    root.insert(1, assets)
    for mat in scene.materials:
        attrs = {"name":"rss_mat_"+mat.name, "rgba":_fmt(mat.color)}
        if mat.metallic is not None: attrs["metallic"] = _fmt(mat.metallic)
        if mat.roughness is not None: attrs["roughness"] = _fmt(mat.roughness)
        _sub(assets, "material", **attrs)
    for mesh in scene.meshes:
        _read_obj(mesh.path, mesh.sha256)
        name = "rss_mesh_"+mesh.link+"_"+mesh.role
        _sub(assets, "mesh", name=name, file=mesh.path, scale=_fmt(mesh.scale))
        body = root.find(f".//body[@name='{mesh.link}']")
        geom = body.find(f"geom[@name='{mesh.link}__{mesh.role}']")
        geom.attrib.pop("size", None)
        geom.set("type", "mesh"); geom.set("mesh", name)
    for binding in scene.bindings:
        body = root.find(f".//body[@name='{binding.link}']")
        geom = body.find(f"geom[@name='{binding.link}__{binding.role}']")
        geom.attrib.pop("rgba", None)
        geom.set("material", "rss_mat_"+binding.material)
    for name, (body, pose) in _frame_locations(scene).items():
        parent = root.find("worldbody") if body == "world" else root.find(f".//body[@name='{body}']")
        _sub(parent, "site", name="rss_frame_"+name, pos=_fmt(pose[:3]), quat=_fmt(_quat(pose[3:])),
             size="0.001", group="5", rgba="0 0 0 0")
    return ET.tostring(root, encoding="unicode")


def _matrix_quat(m):
    """Convert a proper rotation matrix to a scalar-first quaternion."""
    trace = sum(m[i][i] for i in range(3))
    if trace > 0:
        s = math.sqrt(trace + 1.) * 2
        return (s/4, (m[2][1]-m[1][2])/s, (m[0][2]-m[2][0])/s, (m[1][0]-m[0][1])/s)
    i = max(range(3), key=lambda k: m[k][k])
    j, k = (i+1)%3, (i+2)%3
    s = math.sqrt(1 + m[i][i] - m[j][j] - m[k][k]) * 2
    q = [0., 0., 0., 0.]
    q[0] = (m[k][j]-m[j][k])/s
    q[i+1] = s/4
    q[j+1] = (m[j][i]+m[i][j])/s
    q[k+1] = (m[k][i]+m[i][k])/s
    return tuple(q)


def _axis_quat(axis):
    length = math.sqrt(sum(x*x for x in axis))
    x, y, z = (v/length for v in axis)
    if x < -1 + 1e-12:
        return (0., 0., 1., 0.)
    q = (1+x, 0., -z, y)
    norm = math.sqrt(sum(v*v for v in q))
    return tuple(v/norm for v in q)


def _usd_scene(scene):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
    import numpy as np
    from stacc.converters.rss_compat import _quat

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/Robot")
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().CreateAttribute("rss:scene", Sdf.ValueTypeNames.String, custom=True).Set(_payload(scene))
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    for name in ("Bodies", "Joints", "Materials", "Frames", "Motors"):
        UsdGeom.Scope.Define(stage, "/Robot/" + name)

    def quatd(q):
        return Gf.Quatd(q[0], Gf.Vec3d(*q[1:]))
    def quatf(q):
        return Gf.Quatf(q[0], Gf.Vec3f(*q[1:]))
    def transform(prim, pose):
        xf = UsdGeom.Xformable(prim)
        xf.AddTranslateOp().Set(Gf.Vec3d(*pose[:3]))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quatd(_quat(pose[3:])))
    def custom(prim, name, typ, value):
        prim.CreateAttribute(name, typ, custom=True).Set(value)
    def body_path(name):
        return "/Robot/Bodies/" + name
    def joint_path(name):
        return "/Robot/Joints/" + name

    mats = {}
    def material(path, color, metallic=None, roughness=None):
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + "/PreviewSurface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color[:3]))
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(color[3])
        if metallic is not None: shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        if roughness is not None: shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return mat
    for m in scene.materials:
        mats[m.name] = material("/Robot/Materials/named_" + m.name, m.color, m.metallic, m.roughness)
    bindings = {(b.link, b.role): b.material for b in scene.bindings}
    meshes = {(m.link, m.role): m for m in scene.meshes}
    incoming = {j.child:j for j in scene.robot.joints}
    poses = {}
    def body_pose(name):
        if name not in poses:
            joint = incoming.get(name)
            poses[name] = _compose(body_pose(joint.parent), joint.origin) if joint else (0.,)*6
        return poses[name]

    for link in scene.robot.links:
        path = body_path(link.name)
        body = UsdGeom.Xform.Define(stage, path)
        prim = body.GetPrim()
        transform(prim, body_pose(link.name))
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(link.mass)
        mass.CreateCenterOfMassAttr(Gf.Vec3f(*link.origin[:3]))
        a,b,c,x,y,z = link.inertia
        tensor = np.array(((a,x,y),(x,b,z),(y,z,c)))
        rot = np.array(_rotation(_quat(link.origin[3:])))
        eigenvalues, axes = np.linalg.eigh(tensor)
        axes = rot @ axes
        if np.linalg.det(axes) < 0: axes[:, 0] *= -1
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*(float(v) for v in eigenvalues)))
        mass.CreatePrincipalAxesAttr(quatf(_matrix_quat(axes)))
        for role, geom in (("visual", link.visual), ("collision", link.collision)):
            if not geom: continue
            gp = path + "/" + link.name + "__" + role
            mesh = meshes.get((link.name, role))
            if mesh:
                vertices, faces = _read_obj(mesh.path, mesh.sha256)
                shape = UsdGeom.Mesh.Define(stage, gp)
                shape.CreatePointsAttr([Gf.Vec3f(*v) for v in vertices])
                shape.CreateFaceVertexCountsAttr([len(f) for f in faces])
                shape.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
                shape.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
                custom(shape.GetPrim(), "rss:source", Sdf.ValueTypeNames.Asset, Sdf.AssetPath(mesh.path))
                custom(shape.GetPrim(), "rss:sha256", Sdf.ValueTypeNames.String, mesh.sha256)
            elif geom.shape == "box":
                shape = UsdGeom.Cube.Define(stage, gp)
                shape.CreateSizeAttr(1.)
            elif geom.shape == "sphere":
                shape = UsdGeom.Sphere.Define(stage, gp)
                shape.CreateRadiusAttr(geom.size[0])
            else:
                shape = UsdGeom.Cylinder.Define(stage, gp)
                shape.CreateAxisAttr(UsdGeom.Tokens.z)
                shape.CreateRadiusAttr(geom.size[0])
                shape.CreateHeightAttr(geom.size[1])
            transform(shape.GetPrim(), geom.origin)
            if mesh or geom.shape == "box":
                UsdGeom.Xformable(shape.GetPrim()).AddScaleOp().Set(Gf.Vec3f(*(mesh.scale if mesh else geom.size)))
            if role == "collision":
                UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
                if mesh:
                    api = UsdPhysics.MeshCollisionAPI.Apply(shape.GetPrim())
                    api.CreateApproximationAttr("convexHull" if mesh.shape == "convex_mesh" else "none")
                UsdGeom.Imageable(shape.GetPrim()).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
            else:
                mat = mats.get(bindings.get((link.name, role)))
                if mat is None and geom.color:
                    mat = material("/Robot/Materials/inline_" + link.name + "_" + role, geom.color)
                if mat:
                    UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(mat)

    root_link = next(l.name for l in scene.robot.links if l.name not in incoming)
    anchor = UsdPhysics.FixedJoint.Define(stage, joint_path("__rss_root"))
    anchor.CreateBody1Rel().SetTargets([Sdf.Path(body_path(root_link))])
    for j in scene.robot.joints:
        cls = (UsdPhysics.FixedJoint if j.type == "fixed" else
               UsdPhysics.PrismaticJoint if j.type == "prismatic" else UsdPhysics.RevoluteJoint)
        joint = cls.Define(stage, joint_path(j.name))
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body_path(j.parent))])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(body_path(j.child))])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*j.origin[:3]))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0))
        align = _axis_quat(j.axis) if j.type != "fixed" else (1.,0.,0.,0.)
        joint.CreateLocalRot0Attr(quatf(_mul(_quat(j.origin[3:]), align)))
        joint.CreateLocalRot1Attr(quatf(align))
        if j.type != "fixed":
            joint.CreateAxisAttr(UsdGeom.Tokens.x)
            if j.limits:
                lo, hi = j.limits
                if j.type != "prismatic": lo, hi = math.degrees(lo), math.degrees(hi)
                joint.CreateLowerLimitAttr(lo)
                joint.CreateUpperLimitAttr(hi)
            for name, value in (("maxVelocity", j.velocity), ("maxEffort", j.effort), ("friction", j.friction)):
                if value is not None:
                    custom(joint.GetPrim(), "rss:" + name, Sdf.ValueTypeNames.Float, value)
            if j.damping:
                angular = j.type != "prismatic"
                drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular" if angular else "linear")
                drive.CreateTypeAttr("force")
                drive.CreateDampingAttr(j.damping * math.pi / 180 if angular else j.damping)
    for motor in scene.robot.motors:
        prim = UsdGeom.Scope.Define(stage, "/Robot/Motors/" + motor.name).GetPrim()
        prim.CreateRelationship("rss:joint", custom=True).SetTargets([Sdf.Path(joint_path(motor.joint))])
        custom(prim, "rss:interface", Sdf.ValueTypeNames.String, "effort")
    for name, (body, pose) in _frame_locations(scene).items():
        path = ("/Robot/Frames/" if body == "world" else body_path(body) + "/") + "rssFrame_" + name
        frame = UsdGeom.Xform.Define(stage, path)
        transform(frame.GetPrim(), pose)
        original = next(f for f in scene.frames if f.name == name)
        custom(frame.GetPrim(), "rss:parent", Sdf.ValueTypeNames.String, original.parent)
    return stage.GetRootLayer().ExportToString()


def write_scene(scene, format):
    if format == "mjcf": return _mjcf_scene(scene)
    if format == "usd": return _usd_scene(scene)
    raise ValueError(f"unsupported scene format {format!r}")


def _check_read_workspace(scene, workspace):
    if not scene.meshes:
        return
    if workspace is None:
        raise ValueError("a workspace is required to verify mesh assets")
    root = Path(workspace).resolve(strict=True)
    if not root.is_dir():
        raise ValueError("workspace must be a directory")
    for mesh in scene.meshes:
        path = Path(mesh.path).resolve(strict=False)
        if not path.is_relative_to(root):
            raise ValueError("mesh asset escapes the workspace")
        _read_obj(path.resolve(strict=True), mesh.sha256)


def read_scene(text, format, *, workspace=None):
    from stacc.converters.rss_compat import _same_xml
    try:
        if format == "mjcf":
            root = ET.fromstring(text)
            record = root.find("./custom/text[@name='rss_scene_v1']")
            if record is None: raise ValueError("missing scene record")
            scene = _from_payload(record.attrib["data"])
            _check_read_workspace(scene, workspace)
            if not _same_xml(root, ET.fromstring(write_scene(scene, format))):
                raise ValueError("document contains unsupported or noncanonical fields")
        elif format == "usd":
            from pxr import Sdf
            layer = Sdf.Layer.CreateAnonymous(".usda")
            if not layer.ImportFromString(text): raise ValueError("invalid USD layer")
            record = layer.GetAttributeAtPath("/Robot.rss:scene")
            if not record: raise ValueError("missing scene record")
            scene = _from_payload(record.default)
            _check_read_workspace(scene, workspace)
            canonical = Sdf.Layer.CreateAnonymous(".usda")
            if not canonical.ImportFromString(write_scene(scene, format)):
                raise ValueError("invalid generated USD layer")
            if layer.ExportToString() != canonical.ExportToString():
                raise ValueError("document contains unsupported or noncanonical fields")
        else:
            raise ValueError("unsupported scene format")
        return scene
    except (ET.ParseError, KeyError, TypeError, AttributeError, IndexError, StopIteration,
            ValueError, OSError, RuntimeError, ImportError) as exc:
        raise ValueError(f"Unsupported {format} document for the RSS scene profile: {exc}") from exc


def import_scene(text, format, *, source_name=None, workspace=None):
    """Rebuild validated RSS from this adapter's checked MJCF or USDA dialect."""
    from stacc.converters.rss_compat import ExchangeModel, read_exported
    from stacc.converters.rss_urdf_sdf import _numbers as numbers, _pose_text, _q, _scalar
    from stacc.rss import build_model, parse

    decoded = read_exported(text, format, workspace=workspace)
    scene = SceneModel(decoded, (), (), (), ()) if isinstance(decoded, ExchangeModel) else decoded
    robot = scene.robot
    meshes = {(m.link, m.role): m for m in scene.meshes}
    bindings = {(b.link, b.role): b.material for b in scene.bindings}
    lines = ['rss_version: "2.0";', f"robot {robot.name} {{", "base: fixed;"]
    for link in robot.links:
        lines.extend([f"link {link.name} {{", f"mass: {_scalar(link.mass, 'kg')};",
                      f"origin: {_pose_text(link.origin)};",
                      "inertia { " + " ".join(f"{key}: {_scalar(value, 'kgm2')};"
                          for key, value in zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), link.inertia)) + " }"])
        for role, geom in (("visual", link.visual), ("collision", link.collision)):
            if geom is None: continue
            lines.append(f"{role} {{ origin: {_pose_text(geom.origin)};")
            mesh = meshes.get((link.name, role))
            if mesh:
                lines.append(f"shape: {mesh.shape}; asset: {mesh.asset}; mesh_scale: {numbers(mesh.scale)};")
            elif geom.shape == "box":
                lines.append(f"shape: box; dimensions: {numbers(geom.size, 'm')};")
            else:
                lines.append(f"shape: {geom.shape}; radius: {_scalar(geom.size[0], 'm')};")
                if geom.shape == "cylinder": lines.append(f"length: {_scalar(geom.size[1], 'm')};")
            material = bindings.get((link.name, role))
            if material: lines.append(f"material: {material};")
            elif geom.color: lines.append(f"color: {numbers(geom.color)};")
            lines.append("}")
        lines.append("}")
    for joint in robot.joints:
        lines.append(f"joint {joint.name} {{ parent: {joint.parent}; child: {joint.child}; "
                     f"type: {joint.type}; origin: {_pose_text(joint.origin)};")
        if joint.type != "fixed":
            linear = joint.type == "prismatic"
            lines.append(f"axis: {numbers(joint.axis)};")
            if joint.limits: lines.append(f"limits: {numbers(joint.limits, 'm' if linear else 'rad')};")
            lines.extend([f"max_velocity: {_scalar(joint.velocity, 'm/s' if linear else 'rad/s')};",
                          f"max_effort: {_scalar(joint.effort, 'N' if linear else 'Nm')};",
                          f"damping: {_scalar(joint.damping, 'Ns/m' if linear else 'Nms/rad')};",
                          f"friction: {_scalar(joint.friction, 'N' if linear else 'Nm')};"])
        lines.append("}")
    assets = {}
    for mesh in scene.meshes:
        record = (mesh.asset_kind, mesh.path, mesh.sha256)
        if mesh.asset in assets and assets[mesh.asset] != record:
            raise ValueError("conflicting mesh asset records")
        assets[mesh.asset] = record
    for name, (kind, path, digest) in sorted(assets.items()):
        lines.append(f"{kind} {name} {{ path: {_q(path)}; sha256: {_q(digest)}; }}")
    for mat in scene.materials:
        lines.append(f"material {mat.name} {{ color: {numbers(mat.color)};")
        for key in ("metallic", "roughness"):
            if getattr(mat, key) is not None: lines.append(f"{key}: {getattr(mat, key)!r};")
        lines.append("}")
    for frame in scene.frames:
        lines.append(f"frame {frame.name} {{ parent: {frame.parent}; origin: {_pose_text(frame.origin)}; }}")
    for motor in robot.motors:
        lines.append(f"actuator {motor.name} {{ joint: {motor.joint}; type: motor; interface: effort; gear_ratio: 1; }}")
    lines.append("}")
    return build_model(parse("\n".join(lines), source_name=source_name))
