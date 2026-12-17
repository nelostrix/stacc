"""Declared design characteristics shared by robot families.

These describe intended use. They never select a runtime, load a policy,
configure a hardware address or grant permission to execute anything.
"""
from __future__ import annotations

from dataclasses import dataclass
import re
from types import MappingProxyType

from stacc.rss.errors import RSSModelError


# Only the autonomy, coordination and structure vocabularies are specified by
# the family roadmap. Other open classifications use distinct bare identifiers.
PROFILE_FIELDS = MappingProxyType({
    "autonomy": ("manual", "supervised", "autonomous"),
    "coordination": ("single", "multi-robot", "swarm"),
    "structure": ("rigid", "soft", "modular"),
    "mobility": (), "control_strategy": (), "application": (), "actuation": (), "policy_type": (),
})


@dataclass(frozen=True)
class DesignProfile:
    name: str
    autonomy: tuple[str, ...] = ()
    coordination: tuple[str, ...] = ()
    structure: tuple[str, ...] = ()
    mobility: tuple[str, ...] = ()
    control_strategy: tuple[str, ...] = ()
    application: tuple[str, ...] = ()
    actuation: tuple[str, ...] = ()
    policy_type: tuple[str, ...] = ()


def design_profiles(model) -> tuple[DesignProfile, ...]:
    """Read named alternatives independently of the robot's executable features."""
    from stacc.rss.model import Symbol

    if model.rss_version != "2.0":
        return ()
    profiles = []
    for item in model.elements:
        if item.kind != "design_profile":
            continue
        if not item.name or item.children or not item.properties:
            raise RSSModelError("design_profile requires a named, nonempty leaf",
                                code="RSS-IDENTITY", span=item.span)
        values = {}
        for key, raw in item.properties.items():
            span = item.property_spans.get(key, item.span)
            if key not in PROFILE_FIELDS:
                raise RSSModelError(f"unknown profile field {key!r}", span=span, code="RSS-UNKNOWN-FIELD")
            if not isinstance(raw, tuple) or not raw or any(
                not isinstance(v, Symbol) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]*", v.value) for v in raw
            ):
                raise RSSModelError(f"{key} requires a nonempty array of identifiers", span=span, code="RSS-TYPE")
            names = tuple(v.value for v in raw)
            choices = PROFILE_FIELDS[key]
            if len(names) != len(set(names)):
                raise RSSModelError(f"duplicate {key} value in design_profile", span=span, code="RSS-IDENTITY")
            if choices and not set(names).issubset(choices):
                raise RSSModelError(f"unsupported {key}, expected values from {', '.join(choices)}",
                                    span=span, code="RSS-IDENTITY")
            values[key] = names
        profiles.append(DesignProfile(item.name, **values))
    return tuple(profiles)
