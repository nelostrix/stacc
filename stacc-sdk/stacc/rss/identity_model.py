"""Declared RSS 2.0 identity metadata. No identity or license is inferred."""
from __future__ import annotations

from dataclasses import dataclass
import re
from urllib.parse import urlsplit

from stacc.rss.errors import RSSModelError


@dataclass(frozen=True)
class RobotIdentity:
    id: str | None
    model: str | None
    version: str | None
    license: str | None
    description: str | None
    description_links: tuple[str, ...]
    targets: tuple[str, ...]


def _license_expression(value: str) -> bool:
    # Validate SPDX expression syntax. Identifier membership is deliberately
    # left to the publisher's SPDX registry.
    tokens = re.findall(r"\(|\)|[A-Za-z0-9][A-Za-z0-9.+-]*", value)
    if "".join(tokens) != re.sub(r"\s+", "", value):
        return False
    pos = 0

    def identifier():
        nonlocal pos
        if pos >= len(tokens) or tokens[pos] in {"(", ")", "AND", "OR", "WITH"}:
            return False
        pos += 1
        return True

    def atom():
        nonlocal pos
        if pos < len(tokens) and tokens[pos] == "(":
            pos += 1
            if not expression() or pos >= len(tokens) or tokens[pos] != ")":
                return False
            pos += 1
            return True
        if not identifier():
            return False
        if pos < len(tokens) and tokens[pos] == "WITH":
            pos += 1
            return identifier()
        return True

    def expression():
        nonlocal pos
        if not atom():
            return False
        while pos < len(tokens) and tokens[pos] in {"AND", "OR"}:
            pos += 1
            if not atom():
                return False
        return True

    return bool(tokens) and expression() and pos == len(tokens)


def validate_document_ids(doc):
    """Apply the same definition scope to single robots and project imports."""
    if doc.format_version != "2.0":
        return
    seen = set()
    for robot in doc.robots:
        identifier = robot.block.properties.get("id")
        if isinstance(identifier, str):
            if identifier in seen:
                raise RSSModelError(f"duplicate robot id {identifier!r} in document",
                                    code="RSS-IDENTITY",
                                    span=robot.block.property_spans.get("id", robot.span))
            seen.add(identifier)


def identity_view(model) -> RobotIdentity:
    if model.rss_version != "2.0":
        return RobotIdentity(None, None, None, None, None, (), ())
    return identity_fields(model.properties, model.property_spans, model.source_span)


def identity_fields(properties, spans, source_span) -> RobotIdentity:
    """Validate the same portable identity attributes for a robot or a project."""
    from stacc.rss.model import _symbol_or_text

    def fail(key, message):
        raise RSSModelError(message, code="RSS-IDENTITY",
                            span=spans.get(key, source_span))

    def scalar(key):
        if key not in properties:
            return None
        value = _symbol_or_text(properties[key])
        if not value or not value.strip() or value != value.strip():
            fail(key, f"robot {key} must be nonempty text without surrounding whitespace")
        return value

    def strings(key):
        raw = properties.get(key, ())
        if not isinstance(raw, tuple):
            fail(key, f"robot {key} must be an array of names or text")
        values = tuple(_symbol_or_text(item) for item in raw)
        if any(not item or item != item.strip() for item in values) or len(set(values)) != len(values):
            fail(key, f"robot {key} must contain distinct nonempty values")
        return values

    identifier, model_name, version = scalar("id"), scalar("model"), scalar("version")
    license_id, description = scalar("license"), scalar("description")
    if identifier and not re.fullmatch(r"[A-Za-z][A-Za-z0-9._:/-]*", identifier):
        fail("id", "robot id must be a stable identifier without spaces")
    if version:
        semver = re.fullmatch(
            r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)"
            r"(?:-([0-9A-Za-z-]+(?:\.[0-9A-Za-z-]+)*))?"
            r"(?:\+([0-9A-Za-z-]+(?:\.[0-9A-Za-z-]+)*))?", version
        )
        if not semver or (semver[4] and any(
            part.isdigit() and len(part) > 1 and part.startswith("0") for part in semver[4].split(".")
        )):
            fail("version", "robot version must use major.minor.patch")
    if license_id and not _license_expression(license_id):
        fail("license", "robot license must be an SPDX expression")
    links, targets = strings("description_links"), strings("targets")
    for link in links:
        try:
            url = urlsplit(link)
            valid = (url.scheme in {"http", "https"} and url.hostname and not url.username
                     and not url.password and not any(c.isspace() for c in link)
                     and (url.port is None or 0 < url.port <= 65535))
        except ValueError:
            valid = False
        if not valid:
            fail("description_links", "description links must be HTTP(S) URLs without credentials")
    if any(not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]*", target) for target in targets):
        fail("targets", "target profiles must be identifiers")
    return RobotIdentity(identifier, model_name, version, license_id, description, links, targets)
