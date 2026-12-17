"""Compare a compiled MuJoCo model with the adapter's projected rigid tree."""
from __future__ import annotations

from stacc.converters.rss_compat import _quat
from stacc.converters.rss_scene import _rotated_inertia


def validate_mujoco_model(native, projected):
    """Raise on mismatches in the supported native physical fields.

    Mesh compilation recenters and rotates mesh vertices. Mesh identity is
    checked here, while source bytes and scale are checked by scene export.
    """
    import mujoco
    import numpy as np

    robot = getattr(projected, "robot", projected)
    links = {link.name: link for link in robot.links}
    incoming = {joint.child: joint for joint in robot.joints}

    def require(condition, message):
        if not condition:
            raise ValueError("MuJoCo physical mismatch: " + message)

    def close(actual, expected, label):
        require(np.allclose(actual, expected, rtol=1e-7, atol=1e-10), label)

    def rotation(quaternion):
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, np.asarray(quaternion, dtype=float))
        return matrix.reshape(3, 3)

    def index(kind, name):
        value = mujoco.mj_name2id(native, kind, name)
        require(value >= 0, f"missing {name}")
        return value

    obj = mujoco.mjtObj
    require(native.nbody == len(links) + 1, "body count")
    require(native.njnt == sum(j.type != "fixed" for j in robot.joints), "joint count")
    require(native.nu == len(robot.motors), "actuator count")
    expected_geoms = sum(bool(g) for link in robot.links for g in (link.visual, link.collision))
    require(native.ngeom == expected_geoms, "geometry count")
    for name, link in links.items():
        body = index(obj.mjOBJ_BODY, name)
        joint = incoming.get(name)
        parent = index(obj.mjOBJ_BODY, joint.parent) if joint else 0
        require(native.body_parentid[body] == parent, name + " parent")
        pose = joint.origin if joint else (0.,) * 6
        close(native.body_pos[body], pose[:3], name + " position")
        close(rotation(native.body_quat[body]), rotation(_quat(pose[3:])), name + " orientation")
        close(native.body_mass[body], link.mass, name + " mass")
        close(native.body_ipos[body], link.origin[:3], name + " center of mass")
        a, b, c, x, y, z = _rotated_inertia(link.inertia, link.origin[3:])
        expected = ((a, x, y), (x, b, z), (y, z, c))
        rot = rotation(native.body_iquat[body])
        close(rot @ np.diag(native.body_inertia[body]) @ rot.T, expected, name + " inertia")
        for role, geom in (("visual", link.visual), ("collision", link.collision)):
            if not geom:
                continue
            g = index(obj.mjOBJ_GEOM, name + "__" + role)
            require(native.geom_bodyid[g] == body, name + " geometry parent")
            require(bool(native.geom_contype[g]) == (role == "collision") and
                    bool(native.geom_conaffinity[g]) == (role == "collision"), name + " collision masks")
            shapes = {"box": mujoco.mjtGeom.mjGEOM_BOX, "sphere": mujoco.mjtGeom.mjGEOM_SPHERE,
                      "cylinder": mujoco.mjtGeom.mjGEOM_CYLINDER,
                      "mesh": mujoco.mjtGeom.mjGEOM_MESH, "convex_mesh": mujoco.mjtGeom.mjGEOM_MESH}
            require(geom.shape in shapes and native.geom_type[g] == shapes[geom.shape], name + " geometry type")
            if geom.shape == "box":
                close(native.geom_size[g, :3], np.asarray(geom.size) / 2, name + " box size")
            elif geom.shape == "sphere":
                close(native.geom_size[g, 0], geom.size[0], name + " sphere radius")
            elif geom.shape == "cylinder":
                close(native.geom_size[g, :2], (geom.size[0], geom.size[1] / 2), name + " cylinder size")
            if geom.shape not in {"mesh", "convex_mesh"}:
                close(native.geom_pos[g], geom.origin[:3], name + " geometry position")
                close(rotation(native.geom_quat[g]), rotation(_quat(geom.origin[3:])), name + " geometry orientation")
            else:
                require(native.geom_dataid[g] >= 0, name + " mesh asset")
    for joint in robot.joints:
        if joint.type == "fixed":
            continue
        j = index(obj.mjOBJ_JOINT, joint.name)
        kind = mujoco.mjtJoint.mjJNT_SLIDE if joint.type == "prismatic" else mujoco.mjtJoint.mjJNT_HINGE
        require(native.jnt_type[j] == kind and native.jnt_bodyid[j] == index(obj.mjOBJ_BODY, joint.child),
                joint.name + " type or body")
        close(native.jnt_pos[j], (0, 0, 0), joint.name + " anchor")
        close(native.jnt_axis[j], joint.axis, joint.name + " axis")
        require(bool(native.jnt_limited[j]) == bool(joint.limits), joint.name + " limited")
        if joint.limits:
            close(native.jnt_range[j], joint.limits, joint.name + " limits")
        dof = native.jnt_dofadr[j]
        close(native.dof_damping[dof], joint.damping, joint.name + " damping")
        close(native.dof_frictionloss[dof], joint.friction, joint.name + " friction")
        if joint.effort is not None:
            require(bool(native.jnt_actfrclimited[j]), joint.name + " effort limited")
            close(native.jnt_actfrcrange[j], (-joint.effort, joint.effort), joint.name + " effort limits")
    for motor in robot.motors:
        a = index(obj.mjOBJ_ACTUATOR, motor.name)
        j = index(obj.mjOBJ_JOINT, motor.joint)
        require(native.actuator_trnid[a, 0] == j, motor.name + " joint")
        close(native.actuator_gear[a], (1, 0, 0, 0, 0, 0), motor.name + " gear")
        effort = next(joint.effort for joint in robot.joints if joint.name == motor.joint)
        if effort is not None:
            require(bool(native.actuator_ctrllimited[a]) and bool(native.actuator_forcelimited[a]),
                    motor.name + " limits")
            close(native.actuator_ctrlrange[a], (-effort, effort), motor.name + " control limits")
            close(native.actuator_forcerange[a], (-effort, effort), motor.name + " force limits")
    return True
