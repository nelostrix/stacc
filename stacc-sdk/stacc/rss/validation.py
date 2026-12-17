"""Backend-independent validation entry point for RSS source consumers."""

from __future__ import annotations

from pathlib import Path
from types import MappingProxyType
from typing import Optional, Sequence, Union

from stacc.rss.embed import has_embedded_rss, parse_embedded
from stacc.rss.errors import (RSSBackendUnsupportedError, RSSCompileError, RSSModelError,
                              RSSSyntaxError, RSSVersionError)
from stacc.rss.model import ExtensionSchema, RobotModel, build_model
from stacc.rss.parser import parse


# Top-level codes are a consumer contract. Model rule codes refine RSS-MODEL
# without changing the shape consumed by existing CLI and Studio clients.
_CODES = MappingProxyType({
    "RSS-SYNTAX": ("invalid_rss", "Malformed source text"),
    "RSS-VERSION": ("invalid_rss", "Unsupported or mismatched RSS version"),
    "RSS-IMPORT": ("invalid_rss", "Component resolution failed"),
    "RSS-MODEL": ("invalid_rss", "Invalid semantic model"),
    "RSS-BACKEND-UNSUPPORTED": ("backend_unsupported", "Named backend cannot execute a valid model"),
    "RSS-BACKEND-ASSESSMENT": ("backend_unavailable", "Backend assessment could not be performed"),
    "RSS-VALIDATION": ("tooling", "Validation tooling failed"),
    "RSS-INPUT": ("invalid_input", "Source input is missing or invalid"),
    "RSS-SCHEMA-CONFIG": ("tooling", "Schema configuration could not be loaded"),
    "RSS-MIGRATION-MANUAL": ("migration", "Migration requires an explicit decision"),
    "RSS-MIGRATION-UNIT": ("migration", "Migration requires an explicit unit"),
})
_RULES = MappingProxyType({
    "RSS-ASSET": "Invalid asset declaration",
    "RSS-ASSET-PATH": "Unsafe or unresolved asset path",
    "RSS-ASSET-INTEGRITY": "Asset bytes do not match the declared inventory",
    "RSS-BOUNDS": "Value violates a bound",
    "RSS-CHILD": "Invalid child declaration",
    "RSS-CLOSURE": "Invalid kinematic closure",
    "RSS-COLOR": "Invalid color",
    "RSS-CONSTRAINT": "Invalid constraint",
    "RSS-COORDINATES": "Invalid coordinate convention",
    "RSS-COORDINATION": "Invalid coordination contract",
    "RSS-DEPENDENCY-LOCK": "Dependency lock does not match the workspace",
    "RSS-EQUIPMENT": "Invalid equipment contract",
    "RSS-EXTENSION-FIELD": "Invalid extension field",
    "RSS-EXTENSION-REFERENCE": "Invalid extension reference",
    "RSS-EXTENSION-SCHEMA": "Invalid extension schema or nesting",
    "RSS-EXTENSION-TRUST": "Extension authentication or authorization failed",
    "RSS-EXTENSION-VERSION": "Extension does not support the RSS version",
    "RSS-GEOMETRY": "Invalid geometry",
    "RSS-IDENTITY": "Invalid identity metadata",
    "RSS-IMPORT": "Invalid component import",
    "RSS-INERTIA": "Invalid inertial properties",
    "RSS-KINEMATICS": "Invalid kinematic contract",
    "RSS-MOTOR-CURVE": "Invalid motor curve",
    "RSS-PHYSICS": "Invalid physical parameters",
    "RSS-POWER-BUDGET": "Invalid power budget",
    "RSS-PROJECT-CONTEXT": "Declaration is outside its project context",
    "RSS-REFERENCE": "Invalid or unresolved model reference",
    "RSS-ROOT": "Invalid model root",
    "RSS-SCENARIO": "Invalid scenario",
    "RSS-TEXTURE-BINDING": "Invalid texture binding",
    "RSS-TYPE": "Value has the wrong type or shape",
    "RSS-UNIT": "Incompatible or missing physical units",
    "RSS-UNKNOWN-BLOCK": "Unknown core block",
    "RSS-UNKNOWN-FIELD": "Unknown core field",
})


def diagnostic_catalog() -> dict:
    """Return a JSON-ready snapshot of the stable language diagnostic codes."""
    return {
        "schema": "rss-diagnostic-catalog/1",
        "codes": {code: {"category": category, "summary": summary}
                  for code, (category, summary) in _CODES.items()},
        "model_rules": dict(_RULES),
        "location_policy": "one-based source line and column; absent locations are null",
    }


def diagnostic_location(span=None) -> dict:
    """Use the originating span, including the imported file, when available."""
    return {"line": span.start_line if span else None,
            "col": span.start_col if span else None,
            "file": span.source_name if span else None}


def validate_source(
    source: str,
    *,
    file: Optional[str] = None,
    robot_name: Optional[str] = None,
    search_paths: Sequence[Union[str, Path]] = (),
    extension_schemas: Sequence[ExtensionSchema] = (),
) -> RobotModel:
    """Parse and validate a design without projecting it to a runtime Robot.

    The source file's directory precedes explicit search paths for imports.
    Embedded blocks retain host-file source positions.
    """
    if not isinstance(source, str) or not source.strip():
        raise ValueError("RSS source is required")
    paths = list(search_paths)
    if file:
        paths.insert(0, Path(file).expanduser().resolve().parent)
    if has_embedded_rss(source):
        document, _ = parse_embedded(source, file)
    else:
        document = parse(source, source_name=file)
    return build_model(document, robot_name, search_paths=paths, extension_schemas=extension_schemas)


def source_diagnostics(error: Exception, source: str, file: Optional[str]) -> list[dict]:
    """Recover local statement errors only. Never reparse an imported file as the host."""
    errors = (error,)
    if (isinstance(error, RSSSyntaxError) and error.source_name == file
            and not has_embedded_rss(source)):
        from stacc.rss.parser import syntax_errors
        errors = syntax_errors(source, file) or errors
    lines = source.splitlines()
    result = []
    for item in errors:
        diagnostic = validation_diagnostic(item)
        if file and not diagnostic.get("file"):
            diagnostic["file"] = file
        line = diagnostic.get("line")
        if diagnostic.get("file") == file and line and 0 < line <= len(lines):
            diagnostic.setdefault("source_line", lines[line - 1])
        result.append(diagnostic)
    return result


def validation_diagnostic(error: Exception) -> dict:
    """Convert errors into stable, source-located diagnostics.

    A backend diagnostic makes no claim about other adapters. Unknown
    exceptions are classified as tooling failures rather than invalid RSS.
    """
    if isinstance(error, RSSBackendUnsupportedError):
        span = error.span
        return {
            "severity": "error", "code": "RSS-BACKEND-UNSUPPORTED",
            "category": "backend_unsupported", "backend": error.backend,
            "message": error.message,
            **diagnostic_location(span),
        }
    if isinstance(error, RSSCompileError):
        span = error.span
        return {
            "severity": "error",
            "code": "RSS-VERSION" if isinstance(error, RSSVersionError) else "RSS-IMPORT",
            "category": "invalid_rss", "message": error.message,
            **diagnostic_location(span),
        }
    if isinstance(error, RSSSyntaxError):
        return {
            "severity": "error", "code": "RSS-SYNTAX", "category": "invalid_rss",
            "message": error.message, "line": error.line, "col": error.col,
            "source_line": error.source_line, "file": error.source_name,
        }
    if isinstance(error, RSSModelError):
        span = error.span
        diagnostic = {
            "severity": "error", "code": "RSS-MODEL", "category": "invalid_rss",
            "message": error.message,
            **diagnostic_location(span),
        }
        if error.code != "RSS-MODEL":
            diagnostic["rule"] = error.code
        return diagnostic
    return {
        "severity": "error", "code": "RSS-VALIDATION", "category": "tooling",
        "message": str(error), "line": None, "col": None, "file": None,
    }
