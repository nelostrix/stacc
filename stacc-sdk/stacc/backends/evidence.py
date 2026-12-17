"""Verify backend declarations and recorded evidence against actual files."""
from __future__ import annotations

from collections.abc import Mapping
import hashlib
import json
from pathlib import Path, PurePosixPath
import re

from stacc.backends.acceptance import acceptance_targets, offline_targets, verify_acceptance_record
from stacc.backends.capabilities import backend_manifest, backend_manifests


def _json(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def verify_backend_manifest(manifest):
    """Require an exact declaration from the current adapter registry."""
    if not isinstance(manifest, Mapping) or not isinstance(manifest.get("target"), str):
        raise ValueError("manifest must identify a target")
    if _json(manifest) != _json(backend_manifest(manifest["target"])):
        raise ValueError("backend manifest differs from the current adapter contract")
    return True


def verify_backend_registry(registry):
    """Reject stale, incomplete or overstated checked-in registry snapshots."""
    expected = {"schema": "rss-backend-registry/2.0", "adapters": backend_manifests(),
                "offline_targets": offline_targets(), "acceptance_targets": acceptance_targets()}
    if not isinstance(registry, Mapping) or _json(registry) != _json(expected):
        raise ValueError("backend registry differs from the current adapter contracts")
    return True


def _artifact_name(name):
    if not isinstance(name, str) or not name or "\\" in name:
        raise ValueError("artifact names must be relative POSIX paths")
    path = PurePosixPath(name)
    if path.is_absolute() or ".." in path.parts or path.as_posix() != name or name == ".":
        raise ValueError("artifact names must be normalized relative POSIX paths")
    return name


def verify_artifact_digests(record, artifacts):
    """Compare all recorded hashes with supplied bytes or an actual package directory.

    This checks file integrity only. Use verify_acceptance_artifacts to also
    replay the offline acceptance contract and validate the model digest.
    """
    if not isinstance(record, Mapping) or record.get("schema") not in {
        "rss-target-acceptance/2.0", "rss-ros2-runtime-acceptance/1.0"
    }:
        raise ValueError("unsupported acceptance record schema")
    if record.get("status") != "passed" or record.get("verification") != "verified":
        raise ValueError("artifact evidence requires a passed verified record")
    expected = record.get("artifacts_sha256")
    if not isinstance(expected, Mapping) or not expected:
        raise ValueError("missing artifact evidence")
    for name, digest in expected.items():
        _artifact_name(name)
        if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
            raise ValueError("invalid artifact digest")

    if isinstance(artifacts, Mapping):
        actual = {}
        for name, content in artifacts.items():
            _artifact_name(name)
            if isinstance(content, str):
                content = content.encode("utf-8")
            if not isinstance(content, bytes):
                raise ValueError("artifact content must be bytes or text")
            actual[name] = hashlib.sha256(content).hexdigest()
    else:
        root = Path(artifacts)
        if root.is_symlink() or not root.is_dir():
            raise ValueError("artifact directory must be a real directory")
        actual = {}
        for path in root.rglob("*"):
            if path.is_symlink():
                raise ValueError("artifact directory may not contain symbolic links")
            if path.is_dir():
                continue
            if not path.is_file():
                raise ValueError("artifact directory contains a non-regular file")
            name = _artifact_name(path.relative_to(root).as_posix())
            actual[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != dict(expected):
        raise ValueError("artifact files or digests differ from acceptance evidence")
    return True


def verify_acceptance_artifacts(model, record, artifacts, *, workspace=None, allow_lossy=False):
    """Replay offline evidence, then verify the supplied actual artifacts."""
    verify_acceptance_record(model, record, workspace=workspace, allow_lossy=allow_lossy)
    return verify_artifact_digests(record, artifacts)
