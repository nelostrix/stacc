"""Safe local resolution and integrity checks for RSS model assets."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
from pathlib import Path
from typing import Mapping, Optional, Union
from urllib.parse import unquote, urlsplit

from stacc.rss.ast_nodes import SourceSpan
from stacc.rss.errors import RSSCompileError, RSSModelError
from stacc.rss.model import ModelElement, RobotModel, Symbol
from stacc.rss.units import Quantity, DIMENSIONLESS


@dataclass(frozen=True)
class ResolvedAsset:
    """A model asset resolved to a verified local file."""

    name: str
    reference: str
    path: Path
    sha256: str
    size_bytes: int
    source_name: Optional[str] = None


def _asset_error(message, *, span=None, code="RSS-ASSET"):
    return RSSModelError(message, span=span, code=code)


def _text(value: object) -> Optional[str]:
    if isinstance(value, Symbol):
        return value.value
    if isinstance(value, str):
        return value
    return None


def _inside(path: Path, root: Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _parse_reference(reference: str, span: Optional[SourceSpan]):
    """Reject malformed or ambiguous paths before filesystem operations."""
    if not reference or "\0" in reference or "\0" in unquote(reference):
        raise _asset_error("RSS asset path must be non-empty and contain no NUL characters",
                            span=span, code="RSS-ASSET-PATH")
    try:
        return urlsplit(reference)
    except ValueError as exc:
        raise _asset_error(f"invalid RSS asset URI {reference!r}", span=span,
                            code="RSS-ASSET-PATH") from exc


def _asset_source(element: ModelElement) -> tuple[str, str]:
    sources = [(key, _text(element.properties[key])) for key in ("uri", "path", "file", "source")
               if key in element.properties]
    if len(sources) > 1:
        raise _asset_error(
            f"asset {element.name or '<unnamed>'!r} declares multiple source fields",
            span=element.span,
        )
    if sources and sources[0][1]:
        return sources[0]
    raise _asset_error(
        f"asset {element.name or '<unnamed>'!r} has no resolvable source",
        span=element.span,
    )


def _base_for_source(
    source_name: Optional[str],
    workspace: Path,
    span: Optional[SourceSpan],
) -> Path:
    origin = (span.source_name if span and span.source_name else None) or source_name
    if origin:
        source_file = Path(origin)
        if not source_file.is_absolute():
            source_file = workspace / source_file
        try:
            source_file = source_file.resolve(strict=False)
            source_file.parent.resolve(strict=True)
        except (OSError, RuntimeError) as exc:
            raise _asset_error(f"RSS source file {origin!r} cannot be resolved", span=span) from exc
        if not _inside(source_file, workspace):
            raise _asset_error(
                f"RSS source file {origin!r} is outside the asset workspace",
                span=span,
            )
        return source_file.parent
    return workspace


def _resolve_reference(
    reference: str,
    *,
    workspace: Path,
    base: Path,
    package_roots: Mapping[str, Union[str, Path]],
    span: Optional[SourceSpan],
) -> Path:
    parsed = _parse_reference(reference, span)
    if parsed.query or parsed.fragment:
        raise _asset_error(f"RSS asset reference {reference!r} cannot contain a query or fragment", span=span)
    if parsed.scheme == "package":
        package = parsed.netloc
        relative = unquote(parsed.path.lstrip("/"))
        if not package or not relative:
            raise _asset_error(f"RSS package asset reference {reference!r} needs a package and path", span=span)
        package_root_value = package_roots.get(package, workspace / package)
        package_root = Path(package_root_value).resolve()
        if not _inside(package_root, workspace):
            raise _asset_error(f"RSS package root for {package!r} escapes the asset workspace", span=span)
        if not package_root.is_dir():
            raise _asset_error(f"RSS package root for {package!r} is not a directory", span=span)
        try:
            path = (package_root / relative).resolve(strict=True)
        except (OSError, RuntimeError) as exc:
            raise _asset_error(f"RSS package asset {reference!r} cannot be resolved", span=span) from exc
        if not _inside(path, package_root):
            raise _asset_error(f"RSS package asset {reference!r} escapes its package root", span=span)
    elif parsed.scheme == "file":
        if parsed.netloc not in {"", "localhost"}:
            raise _asset_error(f"RSS file asset URI {reference!r} is not a local file URI", span=span)
        candidate = Path(unquote(parsed.path))
        if not candidate.is_absolute():
            candidate = base / candidate
        try:
            path = candidate.resolve(strict=True)
        except (OSError, RuntimeError) as exc:
            raise _asset_error(f"RSS asset {reference!r} cannot be resolved", span=span) from exc
        if not _inside(path, workspace):
            raise _asset_error(f"RSS asset {reference!r} is outside the asset workspace", span=span)
    elif parsed.scheme:
        raise _asset_error(
            f"RSS asset URI scheme {parsed.scheme!r} is not locally verifiable; use package:// or a local path",
            span=span,
        )
    else:
        candidate = Path(unquote(parsed.path))
        if candidate.is_absolute():
            try:
                path = candidate.resolve(strict=True)
            except (OSError, RuntimeError) as exc:
                raise _asset_error(f"RSS asset {reference!r} cannot be resolved", span=span) from exc
        else:
            try:
                path = (base / candidate).resolve(strict=True)
            except (OSError, RuntimeError) as exc:
                raise _asset_error(f"RSS asset {reference!r} cannot be resolved", span=span) from exc
        allowed_root = workspace
        if _inside(base, workspace) and not candidate.is_absolute():
            allowed_root = workspace
        if not _inside(path, allowed_root):
            raise _asset_error(f"RSS asset {reference!r} is outside the asset workspace", span=span)

    if not path.is_file():
        raise _asset_error(f"RSS asset {reference!r} does not name a file", span=span)
    return path


def _verify_one(
    name: str,
    reference: str,
    *,
    element: ModelElement,
    model: RobotModel,
    workspace: Path,
    package_roots: Mapping[str, Union[str, Path]],
) -> ResolvedAsset:
    source_key = next((k for k in ("uri", "path", "file", "source", "mesh_path", "asset")
                       if k in element.properties), None)
    span = element.property_spans.get(source_key, element.span)
    base = (
        workspace
        if _parse_reference(reference, span).scheme == "package"
        else _base_for_source(model.source_name, workspace, span)
    )
    path = _resolve_reference(
        reference,
        workspace=workspace,
        base=base,
        package_roots=package_roots,
        span=span,
    )
    digest = hashlib.sha256()
    size = 0
    try:
        from stacc.rss.dependencies import open_workspace_file
        with open_workspace_file(path, workspace) as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
                size += len(chunk)
    except (OSError, RSSCompileError) as exc:
        raise _asset_error(f"RSS asset {reference!r} cannot be read: {exc}", span=span) from exc

    expected_hashes = []
    for digest_key in ("sha256", "checksum"):
        raw_hash = element.properties.get(digest_key)
        if raw_hash is None:
            continue
        expected_hash = _text(raw_hash)
        if expected_hash and expected_hash.startswith("sha256:"):
            expected_hash = expected_hash[7:]
        if expected_hash is None or len(expected_hash) != 64 or any(
            char not in "0123456789abcdefABCDEF" for char in expected_hash
        ):
            raise _asset_error(
                f"RSS asset {name!r} SHA-256 digest must contain 64 hexadecimal characters",
                span=element.property_spans.get(digest_key, span),
            )
        expected_hashes.append((digest_key, expected_hash))
    if len({digest.lower() for _, digest in expected_hashes}) > 1:
        raise _asset_error(
            f"RSS asset {name!r} has conflicting SHA-256 declarations",
            span=element.property_spans.get("checksum", span),
        )
    actual_hash = digest.hexdigest()
    if expected_hashes and actual_hash.lower() != expected_hashes[0][1].lower():
        raise _asset_error(
            f"RSS asset {name!r} SHA-256 mismatch: expected {expected_hashes[0][1]}, got {actual_hash}",
            span=element.property_spans.get(expected_hashes[0][0], span),
                code="RSS-ASSET-INTEGRITY",
        )

    expected_size = element.properties.get("size_bytes")
    if expected_size is not None:
        if (not isinstance(expected_size, Quantity) or expected_size.dimension != DIMENSIONLESS
                or not expected_size.magnitude.is_integer() or int(expected_size.magnitude) != size):
            raise _asset_error(
                f"RSS asset {name!r} size mismatch: expected {expected_size!r}, got {size} bytes",
                span=element.property_spans.get("size_bytes", span),
                code="RSS-ASSET-INTEGRITY",
            )
    return ResolvedAsset(
        name=name,
        reference=reference,
        path=path,
        sha256=actual_hash,
        size_bytes=size,
        source_name=span.source_name if span else model.source_name,
    )


def resolve_model_assets(
    model: RobotModel,
    workspace: Union[str, Path],
    *,
    package_roots: Optional[Mapping[str, Union[str, Path]]] = None,
) -> tuple[ResolvedAsset, ...]:
    """Resolve local asset files and verify optional digest/size declarations.

    Relative paths are interpreted beside the RSS file that declared the
    asset. They must remain inside ``workspace`` after symlink resolution.
    ``package://name/path`` references use ``package_roots[name]`` or
    ``workspace/name``. Network URI schemes are deliberately rejected so
    checking a robot description cannot silently download content.
    """
    try:
        root = Path(workspace).resolve(strict=True)
    except (OSError, RuntimeError) as exc:
        raise _asset_error(f"RSS asset workspace {str(workspace)!r} cannot be resolved") from exc
    if not root.is_dir():
        raise _asset_error(f"RSS asset workspace {str(workspace)!r} is not a directory")
    roots = dict(package_roots or {})
    for package, package_root in roots.items():
        if not isinstance(package, str) or not package.strip() or not isinstance(package_root, (str, Path)):
            raise _asset_error("RSS package roots must map non-empty package names to filesystem paths")
        candidate = Path(package_root)
        if not candidate.is_absolute():
            candidate = root / candidate
        try:
            candidate = candidate.resolve(strict=True)
        except (OSError, RuntimeError) as exc:
            raise _asset_error(f"RSS package root for {package!r} cannot be resolved") from exc
        if not _inside(candidate, root) or not candidate.is_dir():
            raise _asset_error(f"RSS package root for {package!r} must be inside the asset workspace")
        roots[package] = candidate
    assets = []
    for element in model.assets:
        if not element.name:
            raise _asset_error("RSS assets need stable names", span=element.span)
        _, reference = _asset_source(element)
        assets.append(_verify_one(
            element.name,
            reference,
            element=element,
            model=model,
            workspace=root,
            package_roots=roots,
        ))
    declared = {asset.name for asset in model.assets if asset.name}
    for index, element in enumerate(model.geometries):
        if _text(element.properties.get("shape")) not in {"mesh", "convex_mesh"}:
            continue
        sources = [key for key in ("asset", "uri", "path", "file", "mesh_path")
                   if key in element.properties]
        if len(sources) > 1:
            raise _asset_error(
                f"mesh geometry {element.name or '<unnamed>'!r} declares multiple asset sources: "
                + ", ".join(sources),
                span=element.span,
            )
        if "asset" in element.properties:
            asset_name = _text(element.properties["asset"])
            if asset_name in declared:
                continue
        source_key = next((key for key in ("uri", "path", "file", "mesh_path") if key in element.properties), None)
        if source_key is None:
            continue
        reference = _text(element.properties[source_key])
        if not reference:
            continue
        name = element.name or f"mesh-{index + 1}"
        assets.append(_verify_one(
            name,
            reference,
            element=element,
            model=model,
            workspace=root,
            package_roots=roots,
        ))
    return tuple(assets)


def asset_dependency_record(
    model: RobotModel, workspace: Union[str, Path], *,
    package_roots: Optional[Mapping[str, Union[str, Path]]] = None,
) -> dict:
    """Resolve assets and return a portable, deterministic integrity record.

    Paths are relative to the workspace. Material references remain in the
    semantic model; their texture assets are included in the same inventory.
    """
    root = Path(workspace).resolve(strict=True)
    assets = resolve_model_assets(model, root, package_roots=package_roots)
    entries = [
        {"name": asset.name, "path": asset.path.relative_to(root).as_posix(),
         "sha256": asset.sha256, "size_bytes": asset.size_bytes}
        for asset in assets
    ]
    names = [entry["name"] for entry in entries]
    if len(names) != len(set(names)):
        raise _asset_error("asset dependency names must be unique")
    return {"schema": "rss-asset-dependencies/1", "assets": sorted(entries, key=lambda entry: entry["name"])}


def verify_asset_dependency_record(
    model: RobotModel, workspace: Union[str, Path], record: Mapping,
    *, package_roots: Optional[Mapping[str, Union[str, Path]]] = None,
) -> None:
    """Recompute the inventory and reject missing, changed or added assets."""
    import json
    expected = asset_dependency_record(model, workspace, package_roots=package_roots)
    try:
        matches = json.dumps(record, sort_keys=True, allow_nan=False) == json.dumps(
            expected, sort_keys=True, allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise _asset_error("RSS asset dependency record must be JSON data",
                            code="RSS-ASSET-INTEGRITY") from exc
    if not matches:
        raise _asset_error("RSS asset dependency record does not match the workspace",
                            code="RSS-ASSET-INTEGRITY")
