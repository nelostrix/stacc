"""Check native OpenUSD scene fields against the projected RSS scene."""
from __future__ import annotations

import math

from stacc.converters.rss_compat import _quat
from stacc.converters.rss_scene import _compose, _frame_locations, _read_obj, _rotate, _rotated_inertia, _rotation


def validate_usd_stage(stage, scene):
    """Validate authored bodies, primitive geometry and joint frames in SI."""
    from pxr import UsdGeom, UsdPhysics, UsdShade
    import numpy as np

    def close(actual, expected, label):
        if not np.allclose(actual, expected, rtol=2e-6, atol=1e-7):
            raise ValueError("OpenUSD physical mismatch: " + label)

    def quaternion(q):
        return (float(q.GetReal()), *map(float, q.GetImaginary()))

    def prim(path):
        result = stage.GetPrimAtPath(path)
        if not result:
            raise ValueError("OpenUSD physical mismatch: missing " + path)
        return result

    if UsdGeom.GetStageMetersPerUnit(stage) != 1 or UsdGeom.GetStageUpAxis(stage) != "Z":
        raise ValueError("OpenUSD physical mismatch: stage units or up axis")
    incoming = {j.child: j for j in scene.robot.joints}
    meshes = {(m.link, m.role): m for m in scene.meshes}
    bindings = {(b.link, b.role): b.material for b in scene.bindings}
    materials = {m.name: m for m in scene.materials}
    poses = {}

    def world_pose(name):
        if name not in poses:
            joint = incoming.get(name)
            poses[name] = _compose(world_pose(joint.parent), joint.origin) if joint else (0.,) * 6
        return poses[name]

    cache = UsdGeom.XformCache()
    for link in scene.robot.links:
        path = "/Robot/Bodies/" + link.name
        body = prim(path)
        if not body.HasAPI(UsdPhysics.RigidBodyAPI) or not body.HasAPI(UsdPhysics.MassAPI):
            raise ValueError("OpenUSD physical mismatch: body APIs " + link.name)
        transform = cache.GetLocalToWorldTransform(body)
        pose = world_pose(link.name)
        close(tuple(transform.ExtractTranslation()), pose[:3], link.name + " position")
        close(_rotation(quaternion(transform.ExtractRotationQuat())), _rotation(_quat(pose[3:])),
              link.name + " orientation")
        mass = UsdPhysics.MassAPI(body)
        close(mass.GetMassAttr().Get(), link.mass, link.name + " mass")
        close(tuple(mass.GetCenterOfMassAttr().Get()), link.origin[:3], link.name + " center of mass")
        axes = np.asarray(_rotation(quaternion(mass.GetPrincipalAxesAttr().Get())))
        tensor = axes @ np.diag(tuple(mass.GetDiagonalInertiaAttr().Get())) @ axes.T
        a, b, c, x, y, z = _rotated_inertia(link.inertia, link.origin[3:])
        close(tensor, ((a, x, y), (x, b, z), (y, z, c)), link.name + " inertia")
        for role, geom in (("visual", link.visual), ("collision", link.collision)):
            if not geom:
                continue
            shape = prim(path + "/" + link.name + "__" + role)
            if shape.HasAPI(UsdPhysics.CollisionAPI) != (role == "collision"):
                raise ValueError("OpenUSD physical mismatch: " + link.name + " collision role")
            if role == "visual":
                name = bindings.get((link.name, role))
                material, _ = UsdShade.MaterialBindingAPI(shape).ComputeBoundMaterial()
                if name or geom.color:
                    expected_path = "/Robot/Materials/" + ("named_" + name if name else "inline_" + link.name + "_" + role)
                    if not material or str(material.GetPath()) != expected_path:
                        raise ValueError("OpenUSD physical mismatch: " + link.name + " material binding")
                    shader = UsdShade.Shader(prim(expected_path + "/PreviewSurface"))
                    spec = materials[name] if name else None
                    color = spec.color if spec else geom.color
                    close(tuple(shader.GetInput("diffuseColor").Get()), color[:3], link.name + " color")
                    close(shader.GetInput("opacity").Get(), color[3], link.name + " opacity")
                    if spec:
                        for key in ("metallic", "roughness"):
                            value = getattr(spec, key)
                            if value is not None:
                                close(shader.GetInput(key).Get(), value, link.name + " " + key)
                elif material:
                    raise ValueError("OpenUSD physical mismatch: unexpected material")
            mesh = meshes.get((link.name, role))
            if mesh:
                if not shape.IsA(UsdGeom.Mesh):
                    raise ValueError("OpenUSD physical mismatch: mesh type")
                vertices, faces = _read_obj(mesh.path, mesh.sha256)
                native_mesh = UsdGeom.Mesh(shape)
                close(np.asarray(native_mesh.GetPointsAttr().Get()), vertices, link.name + " mesh vertices")
                if (list(native_mesh.GetFaceVertexCountsAttr().Get()) != [len(f) for f in faces] or
                    list(native_mesh.GetFaceVertexIndicesAttr().Get()) != [i for f in faces for i in f]):
                    raise ValueError("OpenUSD physical mismatch: " + link.name + " mesh topology")
                scale = mesh.scale
            elif geom.shape == "box":
                close(UsdGeom.Cube(shape).GetSizeAttr().Get(), 1., link.name + " cube size")
                scale = geom.size
            elif geom.shape == "sphere":
                close(UsdGeom.Sphere(shape).GetRadiusAttr().Get(), geom.size[0], link.name + " radius")
                scale = (1.,) * 3
            else:
                cylinder = UsdGeom.Cylinder(shape)
                close(cylinder.GetRadiusAttr().Get(), geom.size[0], link.name + " radius")
                close(cylinder.GetHeightAttr().Get(), geom.size[1], link.name + " height")
                if cylinder.GetAxisAttr().Get() != "Z":
                    raise ValueError("OpenUSD physical mismatch: cylinder axis")
                scale = (1.,) * 3
            local = UsdGeom.Xformable(shape).GetLocalTransformation()
            close(tuple(local.ExtractTranslation()), geom.origin[:3], link.name + " geometry position")
            for i in range(3):
                basis = tuple(scale[i] if k == i else 0. for k in range(3))
                rotated = _rotate(_quat(geom.origin[3:]), basis)
                expected = tuple(geom.origin[k] + rotated[k] for k in range(3))
                close(tuple(local.Transform(tuple(1. if k == i else 0. for k in range(3)))),
                      expected, link.name + " geometry transform")
    for joint in scene.robot.joints:
        p = prim("/Robot/Joints/" + joint.name)
        j = UsdPhysics.Joint(p)
        if ([str(v) for v in j.GetBody0Rel().GetTargets()] != ["/Robot/Bodies/" + joint.parent] or
            [str(v) for v in j.GetBody1Rel().GetTargets()] != ["/Robot/Bodies/" + joint.child]):
            raise ValueError("OpenUSD physical mismatch: " + joint.name + " joint bodies")
        a = np.asarray(_rotation(quaternion(j.GetLocalRot0Attr().Get())))
        b = np.asarray(_rotation(quaternion(j.GetLocalRot1Attr().Get())))
        relative = a @ b.T
        position = np.asarray(j.GetLocalPos0Attr().Get()) - relative @ np.asarray(j.GetLocalPos1Attr().Get())
        close(position, joint.origin[:3], joint.name + " joint position")
        close(relative, _rotation(_quat(joint.origin[3:])), joint.name + " joint orientation")
        if joint.type != "fixed":
            typed = UsdPhysics.PrismaticJoint(p) if joint.type == "prismatic" else UsdPhysics.RevoluteJoint(p)
            axis = str(typed.GetAxisAttr().Get())
            vector = tuple(float(axis == k) for k in ("X", "Y", "Z"))
            close(b @ vector, joint.axis, joint.name + " axis")
            if joint.limits:
                limits = (typed.GetLowerLimitAttr().Get(), typed.GetUpperLimitAttr().Get())
                if joint.type != "prismatic":
                    limits = tuple(map(math.radians, limits))
                close(limits, joint.limits, joint.name + " limits")
            for key, value in (("maxVelocity", joint.velocity), ("maxEffort", joint.effort), ("friction", joint.friction)):
                attr = p.GetAttribute("rss:" + key)
                if value is not None:
                    if not attr:
                        raise ValueError("OpenUSD physical mismatch: missing " + joint.name + " " + key)
                    close(attr.Get(), value, joint.name + " " + key)
            if joint.damping:
                drive = UsdPhysics.DriveAPI(p, "linear" if joint.type == "prismatic" else "angular")
                expected = joint.damping if joint.type == "prismatic" else joint.damping * math.pi / 180
                close(drive.GetDampingAttr().Get(), expected, joint.name + " damping")
    for motor in scene.robot.motors:
        p = prim("/Robot/Motors/" + motor.name)
        if ([str(v) for v in p.GetRelationship("rss:joint").GetTargets()] != ["/Robot/Joints/" + motor.joint]
                or p.GetAttribute("rss:interface").Get() != "effort"):
            raise ValueError("OpenUSD physical mismatch: " + motor.name + " motor metadata")
    for name, (body, pose) in _frame_locations(scene).items():
        path = ("/Robot/Frames/" if body == "world" else "/Robot/Bodies/" + body + "/") + "rssFrame_" + name
        p = prim(path)
        local = UsdGeom.Xformable(p).GetLocalTransformation()
        close(tuple(local.ExtractTranslation()), pose[:3], name + " frame position")
        close(_rotation(quaternion(local.ExtractRotationQuat())), _rotation(_quat(pose[3:])), name + " frame orientation")
        original = next(f for f in scene.frames if f.name == name)
        if p.GetAttribute("rss:parent").Get() != original.parent:
            raise ValueError("OpenUSD physical mismatch: " + name + " frame parent")
    return True
