"""Workspace-scoped, backend-independent composition of RSS robots and tools.

A project declares robot instances, shared frames, attachment points and
connections. Connections place the child attachment relative to the parent.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from copy import deepcopy
import math
from pathlib import Path
from typing import Any, Mapping, Optional, Tuple

from stacc.rss.assets import asset_dependency_record, verify_asset_dependency_record
from stacc.rss.ast_nodes import NumberValue
from stacc.rss.dependencies import (
    DependencyResolver, validate_dependency_record, verify_dependency_record, workspace_path,
)
from stacc.rss.errors import RSSModelError
from stacc.rss.model import RobotModel, build_robot_model
from stacc.rss.identity_model import RobotIdentity, identity_fields, validate_document_ids
from stacc.rss.project_coordination import (
    CommunicationLink, CoordinationGroup, parse_coordination_block, validate_coordination,
)
from stacc.rss.coordination_contracts import (
    CoordinationPhase, CoordinationTransition, parse_coordination_phase, validate_coordination_phases,
)
from stacc.rss.units import ANGLE, LENGTH, UnitError, require_dimension
from stacc.rss.versions import require_matching_version


@dataclass(frozen=True)
class ProjectInstance:
    name: str
    source: str
    robot: str
    model: RobotModel
    assets: Mapping[str, Any]


@dataclass(frozen=True)
class SharedFrame:
    name: str
    parent: str
    origin: Tuple[float, ...]


@dataclass(frozen=True)
class AttachmentPoint:
    name: str
    instance: str
    frame: str


@dataclass(frozen=True)
class AssemblyConnection:
    name: str
    parent: str
    child: str
    origin: Tuple[float, ...]


@dataclass(frozen=True)
class ProjectAssembly:
    name: str
    instances: Tuple[ProjectInstance, ...]
    frames: Tuple[SharedFrame, ...]
    attachments: Tuple[AttachmentPoint, ...]
    connections: Tuple[AssemblyConnection, ...]
    dependencies: Mapping[str, Any]
    communication_links: Tuple[CommunicationLink, ...] = ()
    coordination_groups: Tuple[CoordinationGroup, ...] = ()
    coordination_phases: Tuple[CoordinationPhase, ...] = ()
    coordination_transitions: Tuple[CoordinationTransition, ...] = ()
    identity: Optional[RobotIdentity] = None
    # Original source selection is needed for creating a lock. Historical
    # assembly records 1–3 store only the assembly name, without its wrapper.
    project_robot: Optional[str] = None

    def verify(self, workspace, *, package_roots=None) -> None:
        """Verify the recorded source libraries and assets against the workspace."""
        verify_dependency_record(workspace, self.dependencies)
        for instance in self.instances:
            verify_asset_dependency_record(instance.model, workspace, instance.assets,
                                           package_roots=package_roots)

    def to_dict(self) -> dict:
        result = {
            "schema": "rss-project-assembly/1", "name": self.name,
            "instances": [{"name": i.name, "source": i.source, "robot": i.robot,
                           "model": i.model.to_dict(), "assets": dict(i.assets)} for i in self.instances],
            "frames": [{"name": f.name, "parent": f.parent, "origin": list(f.origin)} for f in self.frames],
            "attachments": [vars(a).copy() for a in self.attachments],
            "connections": [{"name": c.name, "parent": c.parent, "child": c.child,
                             "origin": list(c.origin)} for c in self.connections],
            "dependencies": dict(self.dependencies),
        }
        if self.communication_links or self.coordination_groups:
            result["schema"] = "rss-project-assembly/2"
            result["communication_links"] = [vars(link).copy() for link in self.communication_links]
            result["coordination_groups"] = [
                {"name": group.name, "mode": group.mode, "members": list(group.members),
                 "links": list(group.links), "leader": group.leader}
                for group in self.coordination_groups
            ]
        if self.coordination_phases or self.coordination_transitions:
            result["schema"] = "rss-project-assembly/3"
            result["coordination_phases"] = [vars(p).copy() for p in self.coordination_phases]
            result["coordination_transitions"] = [vars(t).copy() for t in self.coordination_transitions]
        if self.project_robot is not None:
            result["project_robot"] = self.project_robot
        if self.identity is not None:
            result["schema"] = "rss-project-assembly/4"
            result["identity"] = {k: list(v) if isinstance(v, tuple) else v
                                  for k, v in vars(self.identity).items() if v is not None}
        return result

    @classmethod
    def from_dict(cls, data: Mapping, *, extension_schemas=()) -> "ProjectAssembly":
        """Restore and validate the assembly graph without accessing the filesystem."""
        try:
            base_keys = {"schema", "name", "instances", "frames", "attachments", "connections", "dependencies"}
            if not isinstance(data, Mapping) or data.get("schema") not in {
                "rss-project-assembly/1", "rss-project-assembly/2", "rss-project-assembly/3", "rss-project-assembly/4"
            }:
                raise ValueError("invalid project assembly record")
            coordinated = data["schema"] in {"rss-project-assembly/2", "rss-project-assembly/3"}
            phased = data["schema"] == "rss-project-assembly/3"
            identity = project_robot = None
            if "project_robot" in data or data["schema"] == "rss-project-assembly/4":
                base_keys.add("project_robot")
                project_robot = data["project_robot"]
                if not isinstance(project_robot, str) or not project_robot.strip():
                    raise ValueError("invalid project robot name")
            if data["schema"] == "rss-project-assembly/4":
                base_keys.add("identity")
                raw = data["identity"]
                if (not isinstance(raw, Mapping) or set(raw) - set(RobotIdentity.__annotations__)
                        or not {"description_links", "targets"} <= set(raw)
                        or any(not isinstance(v, list if k in {"description_links", "targets"} else str)
                               for k, v in raw.items())):
                    raise ValueError("invalid project identity fields")
                identity = identity_fields({k: tuple(v) if isinstance(v, list) else v for k, v in raw.items()}, {}, None)
                coordinated = "communication_links" in data
                phased = "coordination_phases" in data
            if set(data) != base_keys | ({"communication_links", "coordination_groups"} if coordinated else set()) | (
                {"coordination_phases", "coordination_transitions"} if phased else set()
            ):
                raise ValueError("invalid project assembly fields")
            for key in ("instances", "frames", "attachments", "connections"):
                if not isinstance(data[key], list):
                    raise ValueError(f"{key} must be a list")
            validate_dependency_record(data["dependencies"])
            instances = []
            for item in data["instances"]:
                if not isinstance(item, Mapping) or set(item) != {"name", "source", "robot", "model", "assets"}:
                    raise ValueError("invalid project instance")
                _validate_asset_record(item["assets"])
                instances.append(ProjectInstance(item["name"], item["source"], item["robot"],
                    RobotModel.from_dict(item["model"], extension_schemas=extension_schemas), item["assets"]))
            def records(key, typ, fields):
                result = []
                for item in data[key]:
                    if not isinstance(item, Mapping) or set(item) != set(fields):
                        raise ValueError(f"invalid {key} record")
                    values = dict(item)
                    if "origin" in values:
                        values["origin"] = _record_pose(values["origin"])
                    result.append(typ(**values))
                return tuple(result)
            links, groups = [], []
            if coordinated:
                if not isinstance(data["communication_links"], list) or not isinstance(data["coordination_groups"], list):
                    raise ValueError("coordination declarations must be lists")
                if not data["communication_links"] and not data["coordination_groups"]:
                    raise ValueError("schema 2 requires coordination declarations")
                for item in data["communication_links"]:
                    if not isinstance(item, Mapping) or set(item) != {"name", "source", "target", "latency", "reliability"}:
                        raise ValueError("invalid communication link record")
                    links.append(CommunicationLink(**item))
                for item in data["coordination_groups"]:
                    if (not isinstance(item, Mapping) or set(item) != {"name", "mode", "members", "links", "leader"}
                            or not isinstance(item["members"], list) or not isinstance(item["links"], list)):
                        raise ValueError("invalid coordination group record")
                    groups.append(CoordinationGroup(item["name"], item["mode"], tuple(item["members"]),
                                                    tuple(item["links"]), item["leader"]))
            phases, transitions = [], []
            if phased:
                for key, typ, fields, out in (
                    ("coordination_phases", CoordinationPhase, {"name", "group", "initial"}, phases),
                    ("coordination_transitions", CoordinationTransition,
                     {"name", "source", "target", "event", "min_dwell"}, transitions),
                ):
                    if not isinstance(data[key], list):
                        raise ValueError(f"{key} must be a list")
                    for item in data[key]:
                        if not isinstance(item, Mapping) or set(item) != fields:
                            raise ValueError(f"invalid {key} record")
                        out.append(typ(**item))
                if not phases:
                    raise ValueError("schema 3 requires coordination phases")
            project = cls(data["name"], tuple(instances),
                records("frames", SharedFrame, ("name", "parent", "origin")),
                records("attachments", AttachmentPoint, ("name", "instance", "frame")),
                records("connections", AssemblyConnection, ("name", "parent", "child", "origin")),
                data["dependencies"], tuple(links), tuple(groups), tuple(phases), tuple(transitions),
                identity, project_robot)
            _validate(project)
            return project
        except (KeyError, TypeError, ValueError) as exc:
            raise RSSModelError(f"invalid project assembly record: {exc}") from exc


def _validate_asset_record(record):
    if not isinstance(record, Mapping) or set(record) != {"schema", "assets"} or record["schema"] != "rss-asset-dependencies/1" or not isinstance(record["assets"], list):
        raise ValueError("invalid asset dependency record")
    names = set()
    for asset in record["assets"]:
        if not isinstance(asset, Mapping) or set(asset) != {"name", "path", "sha256", "size_bytes"}:
            raise ValueError("invalid asset entry")
        name, path, digest, size = (asset[k] for k in ("name", "path", "sha256", "size_bytes"))
        if not isinstance(name, str) or not name or name in names or not isinstance(path, str) or not path or Path(path).is_absolute() or ".." in Path(path).parts:
            raise ValueError("invalid asset name or path")
        if not isinstance(digest, str) or len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest) or type(size) is not int or size < 0:
            raise ValueError("invalid asset digest or size")
        names.add(name)


def _record_pose(value):
    if not isinstance(value, (tuple, list)) or len(value) != 6 or any(
        type(v) not in (int, float) or not math.isfinite(v) for v in value
    ):
        raise ValueError("origin must contain six finite SI values")
    return tuple(float(v) for v in value)


def _validate(project, coordination_spans=None):
    spans = coordination_spans or {}

    def fail(category, name, message):
        raise RSSModelError(message, code="RSS-REFERENCE",
                            span=spans.get((category, name), spans.get(("project_assembly", project.name))))

    def named(items, category):
        result = {}
        for item in items:
            if not isinstance(item.name, str) or not item.name or item.name in result:
                fail(category, item.name if isinstance(item.name, str) else None,
                     f"{category} requires unique non-empty names")
            result[item.name] = item
        return result

    if not isinstance(project.name, str) or not project.name:
        raise RSSModelError("project requires a name")
    instances = named(project.instances, "robot_instance")
    validate_coordination(project, coordination_spans)
    validate_coordination_phases(project, coordination_spans)
    frames = named(project.frames, "shared_frame")
    attachments = named(project.attachments, "attachment_point")
    named(project.connections, "assembly_connection")
    if not instances:
        fail("project_assembly", project.name, "project requires at least one robot_instance")
    if set(frames) & set(attachments) or "world" in frames or "world" in attachments:
        bad = sorted((set(frames) & set(attachments)) | ({"world"} & (set(frames) | set(attachments))))[0]
        fail("attachment_point" if bad in attachments else "shared_frame", bad,
             "shared frames and attachment points must have distinct names; world is reserved")
    source_files = {entry["path"] for entry in project.dependencies["files"]}
    for instance in instances.values():
        if (not isinstance(instance.source, str) or instance.source not in source_files
                or not isinstance(instance.robot, str) or instance.robot != instance.model.name
                or instance.model.rss_version != "2.0"):
            fail("robot_instance", instance.name, f"instance {instance.name!r} has an invalid robot source")
    for point in attachments.values():
        if not isinstance(point.instance, str) or point.instance not in instances:
            fail("attachment_point", point.name, f"attachment {point.name!r} references an unknown instance")
        model = instances[point.instance].model
        if not isinstance(point.frame, str) or point.frame not in {e.name for e in (*model.links, *model.frames)}:
            fail("attachment_point", point.name, f"attachment {point.name!r} references an unknown local frame or link")
    for frame in frames.values():
        _record_pose(frame.origin)
        if not isinstance(frame.parent, str) or frame.parent not in {*frames, "world"}:
            fail("shared_frame", frame.name, f"shared frame {frame.name!r} has an unknown parent")
    for name in frames:
        seen = set()
        current = name
        while current != "world":
            if current in seen:
                fail("shared_frame", current, f"shared frame cycle at {current!r}")
            seen.add(current)
            current = frames[current].parent
    parents = {}
    for conn in project.connections:
        _record_pose(conn.origin)
        if not isinstance(conn.child, str) or conn.child not in attachments:
            fail("assembly_connection", conn.name, f"connection {conn.name!r} requires a child attachment point")
        if not isinstance(conn.parent, str) or conn.parent not in {*attachments, *frames, "world"}:
            fail("assembly_connection", conn.name, f"connection {conn.name!r} has an unknown parent")
        child = attachments[conn.child].instance
        parent = attachments[conn.parent].instance if conn.parent in attachments else None
        if child in parents:
            fail("assembly_connection", conn.name, f"instance {child!r} has multiple incoming connections")
        parents[child] = parent
    for name in instances:
        seen = set()
        current = name
        while current is not None:
            if current in seen:
                fail("robot_instance", current, f"assembly connection cycle at {current!r}")
            seen.add(current)
            if current not in parents:
                fail("robot_instance", current, f"instance {current!r} is disconnected")
            current = parents[current]


def load_project(path, workspace, *, project_name: Optional[str] = None, extension_schemas=(),
                 package_roots=None) -> ProjectAssembly:
    """Load a project from a workspace-confined RSS file and verify all its assets."""
    resolver = DependencyResolver(workspace)
    source_path = workspace_path(path, resolver.workspace)
    doc = resolver.load_document(source_path)
    require_matching_version(doc.format_version, "2.0", span=doc.version_span, context="project")
    validate_document_ids(doc)
    candidates = [r for r in doc.robots if project_name is None or r.name == project_name]
    candidates = [r for r in candidates if any(b.name == "project_assembly" for b in r.block.children)]
    if len(candidates) != 1:
        raise RSSModelError("select exactly one robot containing a project_assembly", span=doc.span)
    robot = candidates[0]
    if robot.block.uses or robot.block.var_decls or len(robot.block.children) != 1:
        raise RSSModelError("project robot must contain only one project_assembly", span=robot.span)
    identity = None
    if robot.block.properties:
        for key in robot.block.properties:
            if key not in RobotIdentity.__annotations__:
                raise RSSModelError(f"unknown project identity field {key!r}", code="RSS-UNKNOWN-FIELD",
                                    span=robot.block.property_spans[key])
        identity = identity_fields({k: tuple(v) if isinstance(v, list) else v
                                    for k, v in robot.block.properties.items()}, robot.block.property_spans, robot.span)
    assembly = robot.block.children[0]
    if not assembly.label or assembly.selector or assembly.properties or assembly.uses or assembly.var_decls:
        raise RSSModelError("project_assembly requires a name and child declarations only", span=assembly.span)

    def fail(block, message):
        raise RSSModelError(message, span=block.span)

    def fields(block, required, *, allow_parameters=False):
        if (set(block.properties) != set(required) or block.children or block.uses or block.selector
                or (block.var_decls and not allow_parameters)):
            fail(block, f"{block.name} requires exactly {', '.join(required)} and no child blocks")
        if not block.label:
            fail(block, f"{block.name} requires a name")

    def string(block, key):
        value = block.properties[key]
        if not isinstance(value, str) or not value:
            fail(block, f"{block.name} {key} must be a name or string")
        return str(value)

    def pose(block):
        raw = block.properties["origin"]
        if not isinstance(raw, list) or len(raw) != 6 or any(not isinstance(v, NumberValue) for v in raw):
            fail(block, "origin must contain six unit-bearing literals")
        try:
            return tuple(require_dimension(v.value, v.unit, LENGTH if n < 3 else ANGLE,
                field="origin").magnitude for n, v in enumerate(raw))
        except UnitError as exc:
            fail(block, str(exc))

    instances, frames, attachments, connections = [], [], [], []
    communication_links, coordination_groups, coordination_spans = [], [], {}
    coordination_spans[("project_assembly", assembly.label)] = assembly.span
    phases, transitions = [], []
    for block in assembly.children:
        coordination_spans[(block.name, block.label)] = block.span
        if block.name == "robot_instance":
            fields(block, ("robot",), allow_parameters=True)
            ref = string(block, "robot")
            if ":" in ref:
                file, name = ref.rsplit(":", 1)
                target = workspace_path(source_path.parent / file, resolver.workspace)
                library = resolver.load_document(target)
                require_matching_version(library.format_version, "2.0", span=library.version_span, context=str(target))
                validate_document_ids(library)
                origin = target.relative_to(resolver.workspace).as_posix()
            else:
                name, library = ref, doc
                origin = source_path.relative_to(resolver.workspace).as_posix()
            selected = next((r for r in library.robots if r.name == name), None)
            if selected is None:
                fail(block, f"unknown robot {name!r} in {origin!r}")
            if any(b.name == "project_assembly" for b in selected.block.children):
                fail(block, "nested projects must be composed as explicit robot instances")
            unknown = set(block.var_decls) - set(selected.block.var_decls)
            if unknown:
                fail(block, f"unknown robot parameters: {', '.join(sorted(unknown))}")
            selected = replace(selected, block=replace(selected.block,
                var_decls={**selected.block.var_decls, **block.var_decls},
                var_spans={**selected.block.var_spans, **block.var_spans}))
            local = DependencyResolver(resolver.workspace)
            model = build_robot_model(selected, library.components, source_name=str(
                resolver.workspace / origin), rss_version="2.0", search_paths=[(resolver.workspace / origin).parent],
                extension_schemas=extension_schemas, dependency_resolver=local)
            resolver.merge(local)
            assets = asset_dependency_record(model, resolver.workspace, package_roots=package_roots)
            instances.append(ProjectInstance(block.label, origin, name, model, assets))
        elif block.name == "shared_frame":
            fields(block, ("parent", "origin"))
            frames.append(SharedFrame(block.label, string(block, "parent"), pose(block)))
        elif block.name == "attachment_point":
            fields(block, ("instance", "frame"))
            attachments.append(AttachmentPoint(block.label, string(block, "instance"), string(block, "frame")))
        elif block.name == "assembly_connection":
            fields(block, ("parent", "child", "origin"))
            connections.append(AssemblyConnection(block.label, string(block, "parent"), string(block, "child"), pose(block)))
        elif block.name in {"communication_link", "coordination_group"}:
            declaration = parse_coordination_block(block)
            (communication_links if block.name == "communication_link" else coordination_groups).append(declaration)
        elif block.name in {"coordination_phase", "coordination_transition"}:
            declaration = parse_coordination_phase(block)
            (phases if block.name == "coordination_phase" else transitions).append(declaration)
        else:
            fail(block, f"unknown project_assembly declaration {block.name!r}")
    project = ProjectAssembly(assembly.label, tuple(instances), tuple(frames), tuple(attachments),
                              tuple(connections), resolver.to_dict(), tuple(communication_links),
                              tuple(coordination_groups), tuple(phases), tuple(transitions),
                              identity, robot.name)
    _validate(project, coordination_spans)
    return project


def project_lock(project: ProjectAssembly, path, workspace) -> dict:
    """Bind source bytes, including instance parameters, by workspace-relative path."""
    root = Path(workspace).resolve(strict=True)
    source = workspace_path(path, root).relative_to(root).as_posix()
    if not project.project_robot:
        raise RSSModelError("create a project lock from a loaded source with a named project robot",
                            code="RSS-DEPENDENCY-LOCK")
    if source not in {item["path"] for item in project.dependencies["files"]}:
        raise RSSModelError("project source missing from dependency record", code="RSS-DEPENDENCY-LOCK")
    return {
        "schema": "rss-project-lock/1", "source": source, "assembly": project.name,
        "project": project.project_robot, "dependencies": deepcopy(dict(project.dependencies)),
        "instances": [
            {"name": i.name, "source": i.source, "robot": i.robot, "assets": deepcopy(dict(i.assets)),
             "extensions": deepcopy([dict(entry) for entry in i.model.extension_manifest])}
            for i in project.instances
        ],
    }


def load_locked_project(path, workspace, lock, *, project_name=None, extension_schemas=(), package_roots=None):
    """Rebuild the inventory from the requested project. Never follow paths from a lock."""
    from stacc.rss.extension_packages import canonical_json
    if not isinstance(lock, dict) or lock.get("schema") != "rss-project-lock/1":
        raise RSSModelError("invalid project lock schema", code="RSS-DEPENDENCY-LOCK")
    project = load_project(path, workspace, project_name=project_name,
                           extension_schemas=extension_schemas, package_roots=package_roots)
    try:
        same = canonical_json(project_lock(project, path, workspace)) == canonical_json(lock)
    except (ValueError, TypeError, RecursionError) as exc:
        raise RSSModelError("invalid project lock data", code="RSS-DEPENDENCY-LOCK") from exc
    if not same:
        raise RSSModelError("project lock differs from the selected assembly, sources, assets or extensions",
                            code="RSS-DEPENDENCY-LOCK")
    return project
