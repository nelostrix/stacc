"""Conservative source tooling for standalone RSS documents.

Formatting preserves tokens and comments. Migration requires explicit unit
choices and produces a reviewable candidate without changing the input.
"""

from dataclasses import dataclass
import difflib
from typing import Mapping, Optional

from stacc.rss.ast_nodes import NumberValue
from stacc.rss.compiler import ROOT_BLOCK_NAMES, LIMB_BLOCK_NAMES
from stacc.rss.errors import RSSCompileError, RSSError
from stacc.rss.lexer import tokenize
from stacc.rss.parser import parse
from stacc.rss.units import UNIT_DEFINITIONS
from stacc.rss.validation import validate_source, validation_diagnostic
from stacc.rss.versions import effective_version, require_model_version


def _offset(lines, line, col):
    return sum(len(part) for part in lines[:line - 1]) + col - 1


def _signature(source):
    return [(t.kind, t.raw) for t in tokenize(source) if t.kind != "EOF"]


def _expand_inline_blocks(source, tokens):
    """Split statements at whitespace-only gaps, keeping comments and literals intact."""
    lines = source.splitlines(keepends=True)
    newline = "\r\n" if "\r\n" in source else "\n"
    edits = []
    for previous, current in zip(tokens, tokens[1:]):
        if previous.end_line != current.line or previous.end_col is None:
            continue
        split = ((previous.kind == "LBRACE" and current.kind != "RBRACE")
                 or (current.kind == "RBRACE" and previous.kind != "LBRACE")
                 or (previous.kind in {"SEMICOLON", "RBRACE"} and current.kind != "RBRACE"))
        if not split:
            continue
        start = _offset(lines, previous.end_line, previous.end_col)
        end = _offset(lines, current.line, current.col)
        if not source[start:end].strip(" \t"):
            edits.append((start, end))
    for start, end in reversed(edits):
        source = source[:start] + newline + source[end:]
    return source


def format_source(source: str, *, indent: int = 4, file: Optional[str] = None) -> str:
    """Format standalone RSS while retaining spelling, comments and existing line breaks.

    Multiline string lines are left untouched. Invalid syntax is rejected.
    """
    if type(indent) is not int or not 1 <= indent <= 8:
        raise ValueError("indent must be an integer between 1 and 8")
    from stacc.rss.embed import has_embedded_rss
    if has_embedded_rss(source):
        raise ValueError("Formatting requires a standalone RSS file; extract the embedded block first")
    doc = parse(source, source_name=file)
    require_model_version(doc.format_version, doc.version_span)
    tokens = [t for t in doc.tokens if t.kind != "EOF"]
    expanded = _expand_inline_blocks(source, tokens)
    if expanded != source:
        tokens = [t for t in tokenize(expanded) if t.kind != "EOF"]
    by_line = {}
    protected = set()
    for token in tokens:
        by_line.setdefault(token.line, []).append(token)
        if token.end_line and token.end_line > token.line:
            protected.update(range(token.line, token.end_line + 1))
    result, depth = [], 0
    for number, line in enumerate(expanded.splitlines(keepends=True), 1):
        items = by_line.get(number, [])
        leading_closes = 0
        for token in items:
            if token.kind != "RBRACE":
                break
            leading_closes += 1
        if number in protected:
            result.append(line)
        else:
            ending = "\r\n" if line.endswith("\r\n") else "\n" if line.endswith("\n") else ""
            body = line[:-len(ending)] if ending else line
            body = body.strip(" \t")
            result.append((" " * (indent * max(0, depth - leading_closes)) + body if body else "") + ending)
        depth += sum(t.kind == "LBRACE" for t in items) - sum(t.kind == "RBRACE" for t in items)
    formatted = "".join(result)
    if _signature(source) != _signature(formatted):
        raise RSSCompileError("Formatting would change RSS tokens")
    parse(formatted)
    return formatted


@dataclass(frozen=True)
class MigrationPreview:
    source: str
    candidate: str
    diagnostics: tuple
    notes: tuple

    @property
    def ready(self):
        return not self.diagnostics

    def diff(self, filename="design.rss"):
        return "".join(difflib.unified_diff(
            self.source.splitlines(keepends=True), self.candidate.splitlines(keepends=True),
            fromfile=filename, tofile=filename + " (RSS 2.0 preview)",
        ))

    def to_dict(self, filename="design.rss"):
        return {"ready": self.ready, "candidate": self.candidate, "diff": self.diff(filename),
                "diagnostics": list(self.diagnostics), "notes": list(self.notes)}


def preview_migration(source: str, *, file: Optional[str] = None,
                      units: Optional[Mapping[str, str]] = None, extension_schemas=(),
                      search_paths=()) -> MigrationPreview:
    """Preview a legacy header upgrade with explicitly selected literal units.

    Unit choices apply to bare numeric literals in properties of the same name.
    Imported files are never rewritten. Embedded host files are rejected.
    """
    from stacc.rss.embed import has_embedded_rss
    if has_embedded_rss(source):
        raise ValueError("Migration requires a standalone RSS file; extract the embedded block first")
    doc = parse(source, source_name=file)
    require_model_version(doc.format_version, doc.version_span)
    if effective_version(doc.format_version) != "1.0":
        raise ValueError("Only RSS 1.0 or unversioned standalone documents can be migrated")
    if not doc.robots:
        raise ValueError("Migration requires a document with at least one robot")
    units = dict(units or {})
    for key, unit in units.items():
        if not isinstance(key, str) or not isinstance(unit, str) or unit not in UNIT_DEFINITIONS:
            raise ValueError(f"Unknown unit mapping {key}={unit}")
    if "origin" in units and ({"origin.translation", "origin.rotation"} & units.keys()):
        raise ValueError("Use origin or its translation and rotation mappings, not both")
    lines = source.splitlines(keepends=True)
    edits = []
    used_units = set()
    if doc.version_span:
        span = doc.version_span
        edits.append((_offset(lines, span.start_line, span.start_col),
                      _offset(lines, span.end_line, span.end_col), '"2.0"'))
    else:
        newline = "\r\n" if "\r\n" in source else "\n"
        edits.append((0, 0, 'rss_version: "2.0";' + newline))

    def values(value, unit):
        if isinstance(value, NumberValue) and value.unit is None and value.span:
            span = value.span
            end = _offset(lines, span.end_line, span.end_col)
            edits.append((end, end, unit))
        elif isinstance(value, list):
            for item in value:
                values(item, unit)

    def unit_key(block, key):
        # A Coulomb coefficient and a joint friction torque share the same
        # spelling. Never write a dimensional suffix to the coefficient.
        if key == "friction" and block.name != "joint":
            return None
        qualified = f"{block.name}.{key}"
        return qualified if qualified in units else key

    def walk(block):
        # Extension fields belong to their registered schema. A core field
        # name such as "mass" can have a different meaning inside a vendor
        # block, so core unit mappings must never rewrite that subtree.
        if "::" in block.name:
            return
        for key, value in block.properties.items():
            if key == "origin" and isinstance(value, list) and len(value) == 6:
                for part, items in (("origin.translation", value[:3]), ("origin.rotation", value[3:])):
                    if part in units:
                        before = len(edits)
                        values(items, units[part])
                        if len(edits) > before:
                            used_units.add(part)
            field = unit_key(block, key)
            if field in units:
                before = len(edits)
                values(value, units[field])
                if len(edits) > before:
                    used_units.add(field)
        for child in block.children:
            walk(child)

    for definition in [*doc.components.values(), *doc.robots]:
        walk(definition.block)
    unused = set(units) - used_units
    if unused:
        raise ValueError(f"No bare numeric literals found for unit fields: {', '.join(sorted(unused))}")
    candidate = source
    for start, end, replacement in sorted(edits, reverse=True):
        candidate = candidate[:start] + replacement + candidate[end:]
    from stacc.rss.migration_shorthand import expand_link_primitives
    candidate, expanded_links, expanded_roots = expand_link_primitives(candidate, file=file)
    diagnostics = []
    unit_diagnostics = []
    # A bare physical literal needs an author-selected unit even if a
    # permissive legacy or future field validator would accept it.
    from stacc.rss.model import _FIELD_DIMENSIONS
    from stacc.rss.units import DIMENSIONLESS
    physical = {key for key, dim in _FIELD_DIMENSIONS.items() if dim != DIMENSIONLESS}
    physical.update({"limits", "lower", "upper", "min_position", "max_position",
                     "max_speed", "max_effort", "effort", "friction", "friction_loss",
                     "damping", "stiffness", "spring_constant", "pitch", "lead",
                     "ixx", "ixy", "ixz", "iyy", "iyz", "izz", "required_power",
                     "min_voltage", "max_voltage", "rated_torque", "peak_torque",
                     "rated_force", "peak_force", "rated_speed", "max_speed",
                     "rotor_inertia", "linear_speed_limit", "max_thrust"})

    def bare_literals(value):
        if isinstance(value, NumberValue):
            return [value] if value.unit is None else []
        if isinstance(value, list):
            return [literal for item in value for literal in bare_literals(item)]
        return []

    def inspect_units(block):
        if "::" in block.name:
            return
        for key, value in block.properties.items():
            if key == "origin" and isinstance(value, list) and len(value) == 6:
                parts = (("origin.translation", value[:3]), ("origin.rotation", value[3:]))
                missing = [(field, items) for field, items in parts if key not in units and field not in units]
            elif (key in physical or key == "origin") and unit_key(block, key) is not None:
                missing = [(key, value)] if unit_key(block, key) not in units else []
            else:
                continue
            for field, items in missing:
                literals = bare_literals(items)
                if not literals:
                    continue
                span = literals[0].span or block.property_spans.get(key, block.span)
                unit_diagnostics.append({
                    "severity": "error", "code": "RSS-MIGRATION-UNIT",
                    "message": f"Unitless {block.name}.{key} is ambiguous; provide --unit {field}=UNIT",
                    "file": span.source_name if span else file,
                    "line": span.start_line if span else None, "col": span.start_col if span else None,
                })
        for child in block.children:
            inspect_units(child)

    for definition in [*doc.components.values(), *doc.robots]:
        inspect_units(definition.block)

    def reject_styles(block):
        if block.name in {"style", "appearance"} or block.selector is not None:
            span = block.span
            diagnostics.append({
                "severity": "error", "code": "RSS-MIGRATION-MANUAL",
                "message": "Legacy style rules require explicit conversion to model properties",
                "file": span.source_name if span else file,
                "line": span.start_line if span else None, "col": span.start_col if span else None,
            })
            return
        for child in block.children:
            reject_styles(child)

    for definition in [*doc.components.values(), *doc.robots]:
        reject_styles(definition.block)
    # These shorthand blocks are expanded by the legacy runtime compiler.
    # A header change cannot reproduce that expansion in the model language.
    for definition in [*doc.components.values(), *doc.robots]:
        for child in definition.block.children:
            if child.name in ROOT_BLOCK_NAMES and any(
                definition is robot and robot.name in expanded_roots for robot in doc.robots
            ):
                continue
            if child.name in ROOT_BLOCK_NAMES | LIMB_BLOCK_NAMES:
                span = child.span
                diagnostics.append({
                    "severity": "error", "code": "RSS-MIGRATION-MANUAL",
                    "message": f"Legacy {child.name!r} shorthand requires manual conversion to explicit model elements",
                    "file": span.source_name if span else file,
                    "line": span.start_line if span else None, "col": span.start_col if span else None,
                })
    for robot in doc.robots:
        for stage, text in (("Legacy source", source), ("RSS 2.0 candidate", candidate)):
            try:
                validate_source(text, file=file, robot_name=robot.name, search_paths=search_paths,
                                extension_schemas=extension_schemas)
            except (RSSError, ValueError, OSError) as error:
                diagnostic = validation_diagnostic(error)
                if diagnostic["code"] == "RSS-VERSION" and stage == "RSS 2.0 candidate":
                    diagnostic["message"] += "; migrate the imported library separately and update the import"
                elif diagnostic["code"] == "RSS-IMPORT" or diagnostic.get("rule") == "RSS-IMPORT":
                    diagnostic["message"] += "; check the library path and component name"
                diagnostic["message"] = f"{stage} ({robot.name}): {diagnostic['message']}"
                diagnostics.append(diagnostic)
    diagnostics.extend(unit_diagnostics)
    notes = ["Review physical units and legacy constructs before applying.",
             "Imported files are unchanged and must satisfy RSS 2.0 version rules."]
    if expanded_links:
        notes.append(f"Expanded {expanded_links} primitive link shorthand declaration(s), including collision and inertia.")
    return MigrationPreview(source, candidate, tuple(diagnostics), tuple(notes))


def tooling_request(request: dict, *, extension_schemas=()) -> dict:
    """Read-only daemon contract for formatting and migration previews."""
    try:
        if not isinstance(request, dict) or not isinstance(request.get("source"), str):
            raise ValueError("RSS source is required")
        source = request["source"]
        file = request.get("file")
        if file is not None and not isinstance(file, str):
            raise ValueError("file must be text")
        operation = request.get("operation")
        if operation == "format":
            return {"ok": True, "text": format_source(source, file=file), "diagnostics": []}
        if operation == "migrate":
            units = request.get("units", {})
            if not isinstance(units, dict):
                raise ValueError("units must be a field-to-unit mapping")
            paths = request.get("search_paths", ())
            if not isinstance(paths, (list, tuple)) or any(not isinstance(p, str) for p in paths):
                raise ValueError("search_paths must be a list of paths")
            preview = preview_migration(source, file=file, units=units, extension_schemas=extension_schemas,
                                        search_paths=paths)
            return {"ok": preview.ready, "preview": preview.to_dict(file or "design.rss"),
                    "diagnostics": list(preview.diagnostics)}
        raise ValueError("operation must be format or migrate")
    except (RSSError, ValueError, OSError) as error:
        return {"ok": False, "diagnostics": [validation_diagnostic(error)]}
