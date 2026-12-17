"""RSS 2.0 assembly placement contracts, independent of runtime adapters.

Members name local frames or links. Mounts describe a placement tree between
members, with each origin expressed in the parent member's coordinates.
Physical closed loops belong in the robot's constraint graph.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Tuple

from stacc.rss.errors import RSSModelError

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


@dataclass(frozen=True)
class MountedPart:
    name: str
    kind: str
    frame: str
    origin: tuple


def mounted_part_views(model: "RobotModel") -> Tuple[MountedPart, ...]:
    """Fixed placements with an explicit local pose, independent of runtime."""
    from stacc.rss.domain_fields import fail, fields, reference
    if model.rss_version != "2.0":
        return ()
    frames = {"world"} | {item.name for item in (*model.links, *model.frames)}
    parts = []
    for e in model.assemblies:
        if e.kind not in {"fixture", "attachment", "end_effector"}:
            continue
        fields(e, {"frame", "origin"})
        if e.children or not e.name or "origin" not in e.properties:
            fail(e, f"{e.kind} requires a name, frame, explicit origin and no children")
        # The common origin validator checks the length/angle tuple on load and reload.
        parts.append(MountedPart(e.name, e.kind, reference(e, "frame", frames), e.properties["origin"]))
    return tuple(parts)


@dataclass(frozen=True)
class AssemblyMember:
    name: str
    frame: str


@dataclass(frozen=True)
class AssemblyMount:
    name: str
    parent: str
    child: str
    origin: tuple


@dataclass(frozen=True)
class RobotAssembly:
    name: str
    root: str
    members: Tuple[AssemblyMember, ...]
    mounts: Tuple[AssemblyMount, ...]


@dataclass(frozen=True)
class InstancePlacement:
    name: str
    root_link: str | None
    world_from_root: tuple | None
    reason: str | None = None


def project_placements(project, *, root_links=None, coordinates=None):
    """Compose project attachment transforms at a declared configuration.

    Each result locates the selected local root link in world coordinates.
    Missing geometry or ambiguous roots produce an unavailable placement.
    Coordinates are keyed by instance, then joint, with dimensioned values.
    """
    from stacc.rss.geometric_constraints import (
        DEFAULT_TOLERANCE, IDENTITY, inverse, multiply, pose_transform, transform_error,
    )
    from stacc.rss.kinematic_equations import joint_motion
    from stacc.rss.units import ANGLE, LENGTH, Quantity

    roots, coordinates = dict(root_links or {}), dict(coordinates or {})
    instances = {i.name: i for i in project.instances}
    if (set(roots) | set(coordinates)) - set(instances):
        raise ValueError("placement inputs reference unknown instances")
    attachments = {a.name: a for a in project.attachments}
    shared = {f.name: f for f in project.frames}
    incoming = {attachments[c.child].instance: c for c in project.connections}
    results, local_cache = {}, {}

    def numeric_pose(values):
        return pose_transform(tuple(Quantity(v, LENGTH if i < 3 else ANGLE) for i, v in enumerate(values)))

    def local_frame(instance, root, target):
        key = (instance, root)
        if key not in local_cache:
            model = instances[instance].model
            joints = {j.name: j for j in model.kinematics.joints}
            q = coordinates.get(instance, {})
            if set(q) - set(joints):
                raise ValueError(f"unknown joints in instance {instance!r}")
            adjacency = {l.name: [] for l in model.links}
            edges, joint_poses = [], {}
            for j in joints.values():
                if j.origin is None or (j.coordinates and j.name not in q):
                    continue
                try:
                    t = multiply(pose_transform(j.origin), joint_motion(j, q.get(j.name, ())))
                except ValueError:
                    continue
                adjacency[j.parent].append((j.child, t))
                adjacency[j.child].append((j.parent, inverse(t)))
                edges.append((j.parent, j.child, t))
                joint_poses[j.name] = (j.parent, t)
            poses, pending = {root: IDENTITY}, [root]
            while pending:
                current = pending.pop()
                for other, transform in adjacency[current]:
                    if other not in poses:
                        poses[other] = multiply(poses[current], transform)
                        pending.append(other)
            for parent, child, transform in edges:
                if parent in poses and child in poses:
                    d, a = transform_error(multiply(poses[parent], transform), poses[child])
                    if d > DEFAULT_TOLERANCE.position or a > DEFAULT_TOLERANCE.angle:
                        raise ValueError(f"instance {instance!r} has inconsistent joint closure")
            frames = {f.name: f for f in model.kinematics.frames}

            def resolve(name, seen=frozenset()):
                if name in poses:
                    return poses[name]
                if name in joint_poses:
                    parent, transform = joint_poses[name]
                    return multiply(poses[parent], transform) if parent in poses else None
                if name in seen or name not in frames:
                    return None
                frame = frames[name]
                if frame.origin is None:
                    return None
                parent = resolve(frame.parent, seen | {name})
                if parent is None:
                    return None
                t = pose_transform(frame.origin)
                if frame.motion_joint:
                    if frame.motion_joint not in q:
                        return None
                    t = multiply(t, joint_motion(joints[frame.motion_joint], q[frame.motion_joint]))
                return multiply(parent, t)
            local_cache[key] = resolve
        return local_cache[key](target)

    def shared_pose(name):
        if name == "world":
            return IDENTITY
        frame = shared[name]
        return multiply(shared_pose(frame.parent), numeric_pose(frame.origin))

    def place(name):
        if name in results:
            return results[name]
        model = instances[name].model
        candidates = model.kinematics.roots
        root = roots.get(name, candidates[0] if len(candidates) == 1 else None)
        if root is not None and root not in {l.name for l in model.links}:
            raise ValueError(f"unknown root link {root!r} for instance {name!r}")
        try:
            if root is None:
                raise ValueError("local root is ambiguous")
            connection = incoming[name]
            child = local_frame(name, root, attachments[connection.child].frame)
            if child is None:
                raise ValueError("child attachment pose unavailable")
            parent_name = connection.parent
            if parent_name in attachments:
                point = attachments[parent_name]
                parent = place(point.instance)
                if parent.world_from_root is None:
                    raise ValueError("parent instance placement unavailable")
                attachment = local_frame(point.instance, parent.root_link, point.frame)
                if attachment is None:
                    raise ValueError("parent attachment pose unavailable")
                parent_pose = multiply(parent.world_from_root, attachment)
            else:
                parent_pose = shared_pose(parent_name)
            world = multiply(multiply(parent_pose, numeric_pose(connection.origin)), inverse(child))
            result = InstancePlacement(name, root, world)
        except ValueError as exc:
            result = InstancePlacement(name, root, None, str(exc))
        results[name] = result
        return result

    return tuple(place(i.name) for i in project.instances)


def assembly_views(model: "RobotModel") -> Tuple[RobotAssembly, ...]:
    """Validate explicit robot_assembly blocks and return their placement views.

    Legacy assembly data remains available in the original semantic tree.
    """
    from stacc.rss.model import _property_text

    if model.rss_version != "2.0":
        return ()
    frames = {item.name for item in model.frames} | {item.name for item in model.links} | {"world"}

    def fail(element, message, key=None):
        raise RSSModelError(message, span=element.property_spans.get(key, element.span))

    def fields(element, allowed):
        for key in element.properties:
            if key not in allowed:
                fail(element, f"unknown {element.kind} property {key!r}", key)

    def name_field(element, key):
        value = _property_text(element, key)
        if not value:
            fail(element, f"{element.kind} requires a name for {key}", key)
        return value

    result = []
    mounted_part_views(model)
    for assembly in model.assemblies:
        if assembly.kind not in {"assembly", "robot_assembly"}:
            continue
        if not assembly.name:
            fail(assembly, "robot_assembly requires a name")
        fields(assembly, {"root"})
        root = name_field(assembly, "root")
        members = {}
        mounts = []
        mount_names = set()
        for child in assembly.children:
            if child.kind == "assembly_member":
                fields(child, {"frame"})
                if not child.name or child.name in members:
                    fail(child, "assembly_member requires a unique name")
                frame = name_field(child, "frame")
                if frame not in frames:
                    fail(child, f"assembly_member references unknown frame or link {frame!r}", "frame")
                members[child.name] = AssemblyMember(child.name, frame)
            elif child.kind == "assembly_mount":
                fields(child, {"parent", "child", "origin"})
                if not child.name or child.name in mount_names:
                    fail(child, "assembly_mount requires a unique name")
                mount_names.add(child.name)
                parent = name_field(child, "parent")
                target = name_field(child, "child")
                origin = child.properties.get("origin")
                if not isinstance(origin, tuple) or len(origin) != 6:
                    fail(child, "assembly_mount requires an explicit six-value origin", "origin")
                mounts.append((child, AssemblyMount(child.name, parent, target, origin)))
            else:
                fail(child, f"unexpected {child.kind!r} in robot_assembly")
            if child.children:
                fail(child, f"{child.kind} cannot contain child blocks")
        if root not in members:
            fail(assembly, f"robot_assembly references unknown root member {root!r}", "root")
        parents = {}
        for element, mount in mounts:
            for key, name in (("parent", mount.parent), ("child", mount.child)):
                if name not in members:
                    fail(element, f"assembly_mount references unknown member {name!r}", key)
            if mount.child == root or mount.child in parents:
                fail(element, "assembly root cannot have a parent and each other member can have only one", "child")
            parents[mount.child] = mount.parent
        for member in members:
            seen = set()
            current = member
            while current != root:
                if current in seen:
                    fail(assembly, f"assembly placement cycle at {current!r}")
                seen.add(current)
                if current not in parents:
                    fail(assembly, f"assembly member {current!r} is disconnected from root")
                current = parents[current]
        result.append(RobotAssembly(assembly.name, root, tuple(members.values()), tuple(m for _, m in mounts)))
    return tuple(result)
