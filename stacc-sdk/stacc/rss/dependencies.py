"""Workspace-confined RSS component resolution and reproducible dependency records."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass, replace
import hashlib
import os
from pathlib import Path, PurePosixPath
import re
import stat
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple, Union

from stacc.rss.ast_nodes import ComponentDef, Document, SourceSpan
from stacc.rss.errors import RSSCompileError, RSSSyntaxError
from stacc.rss.parser import parse
from stacc.rss.versions import require_matching_version

PathLike = Union[str, Path]


def split_component_reference(ref: str) -> tuple[str, str]:
    """Split a file reference without treating namespace separators as paths."""
    separators = list(re.finditer(r"(?<!:):(?!:)", ref))
    if not separators:
        raise ValueError("external component reference requires a file and name")
    index = separators[-1].start()
    path, name = ref[:index], ref[index + 1:]
    if not path or not name:
        raise ValueError("external component reference requires a file and name")
    if ("\\" in path or "\0" in path or ":" in path or path.startswith("/")
            or any(ord(char) < 32 for char in path)):
        raise ValueError("external component paths must be relative local paths")
    return path, name


def workspace_path(path: PathLike, workspace: PathLike, *, strict: bool = True) -> Path:
    """Resolve a path and reject traversal and symlink escapes from the workspace."""
    try:
        root = Path(workspace).resolve(strict=True)
        candidate = Path(path)
        if not candidate.is_absolute():
            candidate = root / candidate
        # Check before strict resolution so missing escaping paths are rejected too.
        resolved = candidate.resolve(strict=False)
        resolved.relative_to(root)
        return resolved.resolve(strict=strict)
    except (OSError, RuntimeError, ValueError) as exc:
        raise RSSCompileError(f"path {str(path)!r} cannot be resolved inside the RSS workspace") from exc


@contextmanager
def open_workspace_file(path: PathLike, workspace: PathLike, *, allowed_roots: Optional[Sequence[Path]] = None):
    """Open a regular workspace file without following substituted symlinks.

    Existing in-workspace symlinks are resolved first. Every resolved path
    component is then opened relative to a directory descriptor with no-follow
    flags. The workspace root and its parent directories must be trusted.
    """
    root = Path(workspace).resolve(strict=True)
    resolved = workspace_path(path, root)
    if allowed_roots is not None and not any(resolved.is_relative_to(base) for base in allowed_roots):
        raise RSSCompileError(f"path {str(path)!r} is outside the allowed RSS dependency roots")
    parts = resolved.relative_to(root).parts
    if not parts:
        raise RSSCompileError("RSS workspace path must name a regular file")
    if (not all(hasattr(os, flag) for flag in ("O_DIRECTORY", "O_NOFOLLOW", "O_NONBLOCK"))
            or os.open not in os.supports_dir_fd):
        raise RSSCompileError("safe workspace file loading is unavailable on this platform")
    directory_flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
    fd = None
    try:
        fd = os.open(root, directory_flags)
        for part in parts[:-1]:
            child = os.open(part, directory_flags, dir_fd=fd)
            os.close(fd)
            fd = child
        file_fd = os.open(parts[-1], os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)
        with os.fdopen(file_fd, "rb") as stream:
            info = os.fstat(stream.fileno())
            if not stat.S_ISREG(info.st_mode):
                raise RSSCompileError(f"RSS workspace path {str(path)!r} is not a regular file")
            yield stream
    except OSError as exc:
        raise RSSCompileError(f"cannot safely read RSS workspace file {str(path)!r}") from exc
    finally:
        if fd is not None:
            os.close(fd)


def read_workspace_bytes(path: PathLike, workspace: PathLike, *, max_bytes: Optional[int] = None,
                         allowed_roots: Optional[Sequence[Path]] = None) -> bytes:
    """Read a confined regular file, optionally enforcing a byte limit."""
    with open_workspace_file(path, workspace, allowed_roots=allowed_roots) as stream:
        if max_bytes is not None and os.fstat(stream.fileno()).st_size > max_bytes:
            raise RSSCompileError(f"RSS workspace file {str(path)!r} exceeds the size limit")
        data = stream.read() if max_bytes is None else stream.read(max_bytes + 1)
        if max_bytes is not None and len(data) > max_bytes:
            raise RSSCompileError(f"RSS workspace file {str(path)!r} exceeds the size limit")
        return data


def is_workspace_record_path(path: Any) -> bool:
    """Whether a lock path has a canonical, portable workspace-relative spelling."""
    return (isinstance(path, str) and bool(path) and path not in {".", "<memory>"} and "\\" not in path and ":" not in path
            and not any(ord(char) < 32 for char in path)
            and not PurePosixPath(path).is_absolute() and ".." not in PurePosixPath(path).parts
            and PurePosixPath(path).as_posix() == path)


@dataclass(frozen=True)
class DependencyFile:
    path: str
    sha256: str
    size_bytes: int
    rss_version: str


@dataclass(frozen=True, order=True)
class ComponentUse:
    source: str
    line: int
    column: int
    target: str
    component: str
    requirement: str
    version: str


def _version(value: str) -> Tuple[int, int, int]:
    if not isinstance(value, str) or not re.fullmatch(r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)", value):
        raise ValueError("component versions must use major.minor.patch")
    return tuple(int(part) for part in value.split("."))


def _require_component_version(version: str, requirement: str) -> None:
    if not requirement:
        return
    if not version:
        raise ValueError("a version constraint requires a declared component_version")
    operator = requirement[0] if requirement[0] in "^~" else ""
    actual, lower = _version(version), _version(requirement[len(operator):])
    if operator == "^":
        major, minor, patch = lower
        upper = (major + 1, 0, 0) if major else ((0, minor + 1, 0) if minor else (0, 0, patch + 1))
        matches = lower <= actual < upper
    elif operator == "~":
        matches = lower <= actual < (lower[0], lower[1] + 1, 0)
    else:
        matches = actual == lower
    if not matches:
        raise ValueError(f"component version {version!r} does not satisfy {requirement!r}")


class DependencyResolver:
    """Resolve imports within one workspace. Use a fresh instance per model build.

    Records describe the exact bytes parsed, with workspace-relative POSIX paths.
    Local component uses are recorded alongside external uses. An unnamed input
    is identified as <memory>.
    """

    def __init__(self, workspace: PathLike, *, allowed_roots: Optional[Sequence[PathLike]] = None,
                 source_base: Optional[PathLike] = None, preserve_legacy_metadata: bool = False):
        self.workspace = Path(workspace).resolve(strict=True)
        if not self.workspace.is_dir():
            raise RSSCompileError("RSS workspace must be a directory")
        self._allowed_roots = tuple(workspace_path(root, self.workspace, strict=False) for root in allowed_roots) if allowed_roots is not None else (self.workspace,)
        self._source_base = Path(source_base).resolve() if source_base is not None else self.workspace
        self._preserve_legacy_metadata = preserve_legacy_metadata
        self._documents: Dict[str, Document] = {}
        self._files: Dict[str, DependencyFile] = {}
        self._uses: set[ComponentUse] = set()

    def _name(self, source: Optional[str]) -> str:
        if not source:
            return "<memory>"
        path = Path(source).expanduser()
        if not path.is_absolute():
            path = self._source_base / path
        return self._allowed_path(path, strict=False).relative_to(self.workspace).as_posix()

    def _allowed_path(self, path: PathLike, *, strict: bool = True) -> Path:
        resolved = workspace_path(path, self.workspace, strict=strict)
        if not any(resolved.is_relative_to(root) for root in self._allowed_roots):
            raise RSSCompileError(f"path {str(path)!r} is outside the allowed RSS dependency roots")
        return resolved

    def load_document(self, path: PathLike) -> Document:
        """Read and record a workspace library once, using the exact parsed bytes."""
        found = self._allowed_path(path)
        key = found.relative_to(self.workspace).as_posix()
        if key not in self._documents:
            try:
                content = read_workspace_bytes(found, self.workspace, allowed_roots=self._allowed_roots)
                doc = parse(content.decode("utf-8"), source_name=str(found))
            except (OSError, UnicodeError) as exc:
                raise RSSCompileError(f"cannot read RSS library {key!r}: {exc}") from exc
            self._documents[key] = doc
            self._files[key] = DependencyFile(
                key, hashlib.sha256(content).hexdigest(), len(content), doc.format_version or "1.0"
            )
        return self._documents[key]

    def resolve(
        self, ref: str, components: Mapping[str, ComponentDef], search_paths: Sequence[PathLike],
        *, source: Optional[str], span: Optional[SourceSpan], expected_version: str,
    ) -> Tuple[ComponentDef, Mapping[str, ComponentDef], Sequence[Path], str]:
        """Resolve one use and return its definition, scope, paths and cycle identity."""
        source_key = self._name(source)
        requirement = ""
        if "@" in ref:
            ref, requirement = ref.rsplit("@", 1)
            if not ref or not requirement:
                raise RSSCompileError("invalid component version constraint", span=span)
        if ref in components:
            target_key, name = source_key, ref
            definition, scope, paths = components[ref], components, list(search_paths)
        else:
            try:
                file_part, name = split_component_reference(ref)
            except ValueError as exc:
                raise RSSCompileError(f"unknown component {ref!r} (referenced via 'use')", span=span) from exc
            # The declaring directory wins. Equally ranked search paths must
            # agree on one file, so changing their order cannot change a model.
            groups = ([[self.workspace / Path(source_key).parent]] if source else []) + [list(search_paths)]
            found = None
            for bases in groups:
                candidates = set()
                for base in bases:
                    try:
                        base_path = self._allowed_path(base, strict=False)
                        candidate = self._allowed_path(base_path / file_part, strict=False)
                    except RSSCompileError as exc:
                        raise RSSCompileError(exc.message, span=span) from exc
                    if candidate.is_file():
                        candidates.add(candidate)
                if len(candidates) > 1:
                    raise RSSCompileError(f"ambiguous component library {file_part!r} in RSS search paths", span=span)
                if candidates:
                    found = candidates.pop()
                    break
            if found is None:
                raise RSSCompileError(f"component library {file_part!r} was not found in the RSS workspace", span=span)
            target_key = found.relative_to(self.workspace).as_posix()
            doc = self.load_document(found)
            require_matching_version(doc.format_version, expected_version, span=doc.version_span or doc.span,
                                     context=target_key)
            if name not in doc.components:
                raise RSSCompileError(f"component {name!r} not found in {target_key!r}", span=span)
            definition, scope = doc.components[name], doc.components
            paths = [found.parent, *search_paths]
        legacy_metadata = self._preserve_legacy_metadata and expected_version == "1.0" and not requirement
        version = "" if legacy_metadata else definition.block.properties.get("component_version", "")
        try:
            if "component_version" in definition.block.properties and not legacy_metadata:
                if not isinstance(version, str):
                    raise ValueError("component_version must be text")
                _version(version)
            _require_component_version(version, requirement)
        except ValueError as exc:
            raise RSSCompileError(f"component {name!r}: {exc}", span=span) from exc
        if "component_version" in definition.block.properties and not legacy_metadata:
            props = dict(definition.block.properties)
            props.pop("component_version")
            definition = replace(definition, block=replace(definition.block, properties=props,
                property_spans={k: v for k, v in definition.block.property_spans.items() if k != "component_version"}))
        self._uses.add(ComponentUse(source_key, span.start_line if span else 0,
                                    span.start_col if span else 0, target_key, name, requirement, version))
        return definition, scope, paths, f"{target_key}::{name}"

    def to_dict(self) -> Dict[str, Any]:
        """Return a deterministic, portable snapshot of the resolved imports."""
        return {
            "schema": "rss-dependencies/2",
            "files": [vars(self._files[key]).copy() for key in sorted(self._files)],
            "uses": [vars(use).copy() for use in sorted(self._uses)],
        }

    def merge(self, other: "DependencyResolver") -> None:
        """Combine records from builds in the same workspace."""
        if other.workspace != self.workspace:
            raise RSSCompileError("cannot merge different RSS workspaces")
        for key, record in other._files.items():
            if key in self._files and self._files[key] != record:
                raise RSSCompileError(f"RSS dependency {key!r} changed during resolution")
            self._files[key] = record
        self._uses.update(other._uses)


def validate_dependency_record(record: Any) -> None:
    """Validate the serialized record shape without accessing the filesystem."""
    if (not isinstance(record, Mapping) or set(record) != {"schema", "files", "uses"}
            or not isinstance(record["schema"], str) or record["schema"] not in {"rss-dependencies/1", "rss-dependencies/2"}):
        raise ValueError("invalid RSS dependency record")
    if not isinstance(record["files"], list) or not isinstance(record["uses"], list):
        raise ValueError("dependency files and uses must be lists")
    def valid_path(path, *, memory=False):
        return (memory and path == "<memory>") or is_workspace_record_path(path)

    paths = set()
    for item in record["files"]:
        if not isinstance(item, Mapping) or set(item) != {"path", "sha256", "size_bytes", "rss_version"}:
            raise ValueError("invalid dependency file record")
        path, digest = item["path"], item["sha256"]
        if not valid_path(path) or path in paths:
            raise ValueError("invalid or duplicate dependency path")
        if not isinstance(digest, str) or len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
            raise ValueError("invalid dependency digest")
        if (type(item["size_bytes"]) is not int or item["size_bytes"] < 0 or
                not isinstance(item["rss_version"], str) or item["rss_version"] not in {"1.0", "2.0"}):
            raise ValueError("invalid dependency size or RSS version")
        paths.add(path)
    seen_uses = set()
    versions = {}
    for item in record["uses"]:
        keys = {"source", "line", "column", "target", "component"}
        if record["schema"] == "rss-dependencies/2":
            keys.update({"requirement", "version"})
        if not isinstance(item, Mapping) or set(item) != keys:
            raise ValueError("invalid component use record")
        if any(not isinstance(item[key], str) or not item[key] for key in ("source", "target", "component")):
            raise ValueError("invalid component use reference")
        if not valid_path(item["source"], memory=True) or not valid_path(item["target"], memory=True):
            raise ValueError("invalid component use path")
        if item["target"] not in paths and item["target"] != item["source"]:
            raise ValueError("component use target is missing from dependency files")
        if any(type(item[key]) is not int or item[key] < 0 for key in ("line", "column")):
            raise ValueError("invalid component use location")
        identity = tuple(item[key] for key in ("source", "line", "column", "target", "component"))
        if identity in seen_uses:
            raise ValueError("duplicate component use")
        seen_uses.add(identity)
        if record["schema"] == "rss-dependencies/2":
            if any(not isinstance(item[key], str) for key in ("requirement", "version")):
                raise ValueError("invalid component version record")
            if item["version"]:
                _version(item["version"])
            _require_component_version(item["version"], item["requirement"])
            component = (item["target"], item["component"])
            if component in versions and versions[component] != item["version"]:
                raise ValueError("conflicting recorded component versions")
            versions[component] = item["version"]


def verify_dependency_record(workspace: PathLike, record: Mapping) -> None:
    """Verify file bytes and the recorded graph against the actual documents."""
    validate_dependency_record(record)
    files = {item["path"]: item for item in record["files"]}
    for use in record["uses"]:
        if use["source"] not in files or use["target"] not in files:
            raise RSSCompileError("dependency lock contains an unrecorded source or target")
        if files[use["source"]]["rss_version"] != files[use["target"]]["rss_version"]:
            raise RSSCompileError("dependency lock contains incompatible RSS versions")
    documents = {}
    for item in record["files"]:
        path = workspace_path(item["path"], workspace)
        if not path.is_file():
            raise RSSCompileError(f"RSS dependency {item['path']!r} is not a file")
        content = read_workspace_bytes(path, workspace)
        if len(content) != item["size_bytes"] or hashlib.sha256(content).hexdigest() != item["sha256"]:
            raise RSSCompileError(f"RSS dependency {item['path']!r} has changed")
        try:
            document = parse(content.decode("utf-8"), source_name=str(path))
        except (UnicodeError, RSSSyntaxError) as exc:
            raise RSSCompileError(f"RSS dependency {item['path']!r} is not a valid source file") from exc
        if (document.format_version or "1.0") != item["rss_version"]:
            raise RSSCompileError(f"RSS dependency {item['path']!r} has a different RSS version")
        documents[item["path"]] = document
    for use in record["uses"]:
        component = documents[use["target"]].components.get(use["component"])
        if component is None:
            raise RSSCompileError(f"RSS dependency component {use['component']!r} is missing")
        if record["schema"] == "rss-dependencies/2":
            version = component.block.properties.get("component_version", "")
            if not isinstance(version, str) or version != use["version"]:
                raise RSSCompileError(f"RSS dependency component {use['component']!r} has a different version")
