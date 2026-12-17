"""Authenticated data-only extension packages using operator-managed HMAC keys.

The trust store is external to the package. HMAC authenticates possession of a
shared key, and does not provide public-key publisher nonrepudiation.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import hashlib
import hmac
import json
import math
from pathlib import Path
import re
from typing import Mapping

from stacc.rss.dependencies import read_workspace_bytes, workspace_path
from stacc.rss.errors import RSSCompileError, RSSModelError
from stacc.rss.extension_schema_io import parse_extension_schemas


@dataclass(frozen=True)
class PublisherTrust:
    key: bytes
    namespaces: tuple[str, ...]


MAX_PACKAGE_JSON_BYTES = 4 * 1024 * 1024
MAX_PACKAGE_SCHEMAS = 256
MAX_PACKAGE_BYTES = 16 * 1024 * 1024
_IDENTIFIER = r"[A-Za-z_][A-Za-z0-9_-]*"


def _fail(message):
    raise RSSModelError(message, code="RSS-EXTENSION-TRUST")


def canonical_json(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False,
                      allow_nan=False).encode("utf-8")


def read_strict_json(data):
    def unique(pairs):
        obj = {}
        for key, value in pairs:
            if key in obj:
                _fail(f"duplicate JSON key {key!r}")
            obj[key] = value
        return obj

    def invalid(value):
        _fail(f"invalid JSON number {value}")

    def finite(value):
        number = float(value)
        if not math.isfinite(number):
            invalid(value)
        return number

    try:
        if isinstance(data, bytes):
            data = data.decode("utf-8")
        result = json.loads(data, object_pairs_hook=unique, parse_constant=invalid, parse_float=finite)
        pending = [(result, 0)]
        while pending:
            value, depth = pending.pop()
            if depth > 64:
                _fail("extension JSON exceeds the maximum nesting depth")
            if isinstance(value, dict):
                for key in value:
                    key.encode("utf-8")
                pending.extend((item, depth + 1) for item in value.values())
            elif isinstance(value, list):
                pending.extend((item, depth + 1) for item in value)
            elif isinstance(value, str):
                value.encode("utf-8")
        return result
    except (UnicodeError, ValueError, RecursionError) as exc:
        _fail(f"invalid extension JSON: {exc}")


def _read_package_file(path, root):
    try:
        return read_workspace_bytes(path, root, max_bytes=MAX_PACKAGE_JSON_BYTES)
    except RSSCompileError as exc:
        _fail(f"cannot safely load extension file inside workspace: {exc.message}")


def _resolve_operator_file(path):
    try:
        return Path(path).resolve(strict=True)
    except (OSError, RuntimeError, ValueError) as exc:
        _fail(f"cannot resolve extension configuration file: {exc}")


def load_trust_store(path):
    path = _resolve_operator_file(path)
    raw = read_strict_json(_read_package_file(path, path.parent))
    if not isinstance(raw, dict) or set(raw) != {"schema", "publishers"} or raw["schema"] != "rss-extension-trust/1":
        _fail("invalid extension trust store")
    if not isinstance(raw["publishers"], dict):
        _fail("trust store publishers must be an object")
    result = {}
    for name, entry in raw["publishers"].items():
        if not re.fullmatch(_IDENTIFIER, name) or not isinstance(entry, dict) or set(entry) != {"key_hex", "namespaces"}:
            _fail("invalid publisher trust entry")
        key, namespaces = entry["key_hex"], entry["namespaces"]
        if not isinstance(key, str) or not re.fullmatch(r"(?:[0-9a-fA-F]{2}){32,}", key):
            _fail("publisher key must contain at least 32 hex-encoded bytes")
        if not isinstance(namespaces, list) or not namespaces or any(
            not isinstance(n, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]*", n) for n in namespaces
        ) or len(set(namespaces)) != len(namespaces):
            _fail("publisher namespaces must be distinct identifiers")
        result[name] = PublisherTrust(bytes.fromhex(key), tuple(namespaces))
    return result


def load_extension_package(manifest_path, trust_store):
    """Verify a signed manifest and exact schema bytes before registering them."""
    path = _resolve_operator_file(manifest_path)
    manifest = read_strict_json(_read_package_file(path, path.parent))
    required = {"schema", "package_id", "version", "publisher", "schemas", "signature"}
    if not isinstance(manifest, dict) or set(manifest) != required or manifest["schema"] != "rss-extension-package/1":
        _fail("invalid extension package manifest")
    for key in ("package_id", "version", "publisher"):
        if not isinstance(manifest[key], str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", manifest[key]):
            _fail(f"invalid extension package {key}")
    if not isinstance(trust_store, Mapping):
        _fail("extension trust store must be a publisher mapping")
    trust = trust_store.get(manifest["publisher"])
    if (not isinstance(trust, PublisherTrust) or not isinstance(trust.key, bytes) or len(trust.key) < 32
            or not isinstance(trust.namespaces, tuple) or not trust.namespaces
            or any(not isinstance(n, str) or not re.fullmatch(_IDENTIFIER, n) for n in trust.namespaces)
            or len(set(trust.namespaces)) != len(trust.namespaces)):
        _fail(f"untrusted extension publisher {manifest['publisher']!r}")
    signature = manifest["signature"]
    unsigned = {key: value for key, value in manifest.items() if key != "signature"}
    expected = hmac.new(trust.key, canonical_json(unsigned), hashlib.sha256).hexdigest()
    if not isinstance(signature, str) or not re.fullmatch(r"[0-9a-f]{64}", signature) or not hmac.compare_digest(signature, expected):
        _fail("extension package signature does not match")
    entries = manifest["schemas"]
    if not isinstance(entries, list) or not entries or len(entries) > MAX_PACKAGE_SCHEMAS:
        _fail("extension package requires schema files")
    schemas, paths, targets = [], set(), set()
    total_bytes = 0
    provenance = {key: manifest[key] for key in ("publisher", "package_id", "version")}
    provenance["manifest_sha256"] = hashlib.sha256(canonical_json(unsigned)).hexdigest()
    for entry in entries:
        if not isinstance(entry, dict) or set(entry) != {"path", "sha256"}:
            _fail("invalid extension schema file record")
        name, digest = entry["path"], entry["sha256"]
        if (not isinstance(name, str) or not name or Path(name).is_absolute() or "\\" in name
                or ":" in name or any(ord(c) < 32 for c in name) or ".." in Path(name).parts
                or Path(name).as_posix() != name or name == "."):
            _fail("extension schema paths must be package-relative")
        if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest) or name in paths:
            _fail("invalid or duplicate extension schema digest")
        paths.add(name)
        try:
            target = workspace_path(name, path.parent)
        except RSSCompileError as exc:
            _fail(f"cannot safely load extension file inside workspace: {exc.message}")
        if target in targets:
            _fail("duplicate extension schema file target")
        targets.add(target)
        content = _read_package_file(target, path.parent)
        total_bytes += len(content)
        if total_bytes > MAX_PACKAGE_BYTES:
            _fail("extension package exceeds the total size limit")
        if not hmac.compare_digest(hashlib.sha256(content).hexdigest(), digest):
            _fail(f"extension schema {name!r} digest does not match")
        try:
            declarations = parse_extension_schemas(read_strict_json(content))
        except (ValueError, RSSModelError) as exc:
            _fail(f"invalid extension schema {name!r}: {exc}")
        if not declarations:
            _fail(f"extension schema file {name!r} declares no schemas")
        if len(schemas) + len(declarations) > MAX_PACKAGE_SCHEMAS:
            _fail("extension package exceeds the schema count limit")
        for schema in declarations:
            namespace = schema.block_kind.split("::", 1)[0]
            if namespace not in trust.namespaces:
                _fail(f"publisher is not trusted for namespace {namespace!r}")
            schemas.append(replace(schema, package_provenance=provenance.copy()))
    from stacc.rss.model import _extension_registry
    try:
        _extension_registry(schemas)
    except RSSModelError as exc:
        _fail(f"invalid extension package schemas: {exc}")
    return tuple(schemas)
