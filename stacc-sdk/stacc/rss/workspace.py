"""Load a standalone RSS design with workspace-confined, verified dependencies."""

from dataclasses import dataclass
from copy import deepcopy
from pathlib import Path
import re
from typing import Any, Mapping

from stacc.rss.assets import asset_dependency_record, verify_asset_dependency_record
from stacc.rss.dependencies import (DependencyResolver, is_workspace_record_path, validate_dependency_record,
                                    verify_dependency_record, workspace_path)
from stacc.rss.model import RobotModel, build_model
from stacc.rss.errors import RSSError, RSSModelError


@dataclass(frozen=True)
class WorkspaceModel:
    model: RobotModel
    assets: Mapping[str, Any]

    def verify(self, workspace, *, package_roots=None) -> None:
        """Check that the source libraries and assets still match this snapshot."""
        verify_dependency_record(workspace, self.model.dependency_records)
        verify_asset_dependency_record(self.model, workspace, self.assets, package_roots=package_roots)


def load_workspace_model(path, workspace, *, robot_name=None, extension_schemas=(), package_roots=None):
    """Load a robot and inventory its source libraries and local assets.

    All paths, including package roots and symlink targets, must stay inside
    the workspace. The root source file is included in the dependency record.
    """
    resolver = DependencyResolver(workspace)
    source = workspace_path(path, resolver.workspace)
    document = resolver.load_document(source)
    model = build_model(document, robot_name=robot_name, search_paths=[source.parent],
                        extension_schemas=extension_schemas, dependency_resolver=resolver)
    assets = asset_dependency_record(model, resolver.workspace, package_roots=package_roots)
    return WorkspaceModel(model, assets)


def workspace_lock(snapshot: WorkspaceModel, path, workspace) -> dict:
    """Create a portable lock for the exact source, libraries, assets and schemas."""
    root = Path(workspace).resolve(strict=True)
    source = workspace_path(path, root).relative_to(root).as_posix()
    dependencies = snapshot.model.dependency_records
    if not dependencies or source not in {item["path"] for item in dependencies["files"]}:
        raise RSSModelError("workspace snapshot does not include the root source", code="RSS-DEPENDENCY-LOCK")
    return {"schema": "rss-workspace-lock/1", "source": source, "robot": snapshot.model.name,
            "dependencies": deepcopy(dependencies), "assets": deepcopy(dict(snapshot.assets)),
            "extensions": deepcopy([dict(item) for item in snapshot.model.extension_manifest])}


def validate_workspace_lock(lock) -> None:
    """Validate the lock's shape before accessing any paths named by it."""
    from stacc.rss.extension_provenance import validate_package_provenance

    def invalid(message):
        raise RSSModelError(f"invalid workspace lock: {message}", code="RSS-DEPENDENCY-LOCK")

    required = {"schema", "source", "robot", "dependencies", "assets", "extensions"}
    if not isinstance(lock, Mapping) or set(lock) != required or lock["schema"] != "rss-workspace-lock/1":
        invalid("unexpected schema or fields")
    if not is_workspace_record_path(lock["source"]) or not isinstance(lock["robot"], str) or not lock["robot"]:
        invalid("invalid source or robot")
    try:
        validate_dependency_record(lock["dependencies"])
    except (ValueError, TypeError) as exc:
        invalid(f"dependency records: {exc}")
    if lock["source"] not in {item["path"] for item in lock["dependencies"]["files"]}:
        invalid("root source is missing from dependencies")
    assets = lock["assets"]
    if (not isinstance(assets, Mapping) or set(assets) != {"schema", "assets"}
            or assets["schema"] != "rss-asset-dependencies/1" or not isinstance(assets["assets"], list)):
        invalid("invalid asset inventory")
    names = set()
    for asset in assets["assets"]:
        if (not isinstance(asset, Mapping) or set(asset) != {"name", "path", "sha256", "size_bytes"}
                or not isinstance(asset["name"], str) or not asset["name"] or asset["name"] in names
                or not is_workspace_record_path(asset["path"]) or not isinstance(asset["sha256"], str)
                or not re.fullmatch(r"[0-9a-f]{64}", asset["sha256"])
                or type(asset["size_bytes"]) is not int or asset["size_bytes"] < 0):
            invalid("invalid or duplicate asset record")
        names.add(asset["name"])
    if not isinstance(lock["extensions"], list):
        invalid("invalid extension inventory")
    keys = set()
    for entry in lock["extensions"]:
        fields = {"schema_id", "version", "block_kind", "provenance", "sha256"}
        if not isinstance(entry, Mapping) or set(entry) not in (fields, fields | {"package_provenance"}):
            invalid("invalid extension record")
        if (any(not isinstance(entry[k], str) or not entry[k] for k in ("schema_id", "version", "block_kind", "sha256"))
                or not re.fullmatch(r"[0-9a-f]{64}", entry["sha256"])
                or (entry["provenance"] is not None and not isinstance(entry["provenance"], str))):
            invalid("invalid extension identity or fingerprint")
        key = (entry["schema_id"], entry["version"])
        if key in keys:
            invalid("duplicate extension identity")
        keys.add(key)
        if "package_provenance" in entry:
            validate_package_provenance(entry["package_provenance"])


def load_locked_workspace_model(path, workspace, lock, *, robot_name=None, extension_schemas=(), package_roots=None):
    """Verify a supplied lock before parsing and compare the resolved inventory."""
    from stacc.rss.extension_packages import canonical_json

    validate_workspace_lock(lock)
    root = Path(workspace).resolve(strict=True)
    source = workspace_path(path, root).relative_to(root).as_posix()
    if lock["source"] != source or not isinstance(lock["robot"], str) or (
        robot_name is not None and robot_name != lock["robot"]
    ):
        raise RSSModelError("workspace lock names a different source or robot", code="RSS-DEPENDENCY-LOCK")
    try:
        verify_dependency_record(root, lock["dependencies"])
    except (RSSError, ValueError, TypeError, OSError) as exc:
        raise RSSModelError(f"invalid workspace dependency lock: {exc}", code="RSS-DEPENDENCY-LOCK") from exc
    result = load_workspace_model(source, root, robot_name=lock["robot"],
                                  extension_schemas=extension_schemas, package_roots=package_roots)
    if canonical_json(workspace_lock(result, source, root)) != canonical_json(lock):
        raise RSSModelError("workspace lock does not match resolved sources, assets or extensions",
                            code="RSS-DEPENDENCY-LOCK")
    return result
