"""Shared operator-controlled extension schema configuration for RSS tools."""

import os
from pathlib import Path

from stacc.rss.extension_schema_io import load_extension_schemas


def load_configured_schemas(paths=()):
    """Load configured schemas and explicitly selected CLI schemas once each."""
    configured = [p for p in os.environ.get("STACC_RSS_SCHEMAS", "").split(os.pathsep) if p]
    unique = list(dict.fromkeys(str(Path(p).expanduser().resolve()) for p in [*configured, *paths]))
    schemas = list(load_extension_schemas(unique))
    packages = [p for p in os.environ.get("STACC_RSS_EXTENSION_PACKAGES", "").split(os.pathsep) if p]
    if packages:
        from stacc.rss.extension_packages import load_extension_package, load_trust_store
        trust_path = os.environ.get("STACC_RSS_TRUST_STORE")
        if not trust_path:
            raise ValueError("STACC_RSS_TRUST_STORE is required for extension packages")
        trust = load_trust_store(trust_path)
        for package in dict.fromkeys(str(Path(p).expanduser().resolve()) for p in packages):
            schemas.extend(load_extension_package(package, trust))
    from stacc.rss.model import _extension_registry
    _extension_registry(schemas)
    return tuple(schemas)
