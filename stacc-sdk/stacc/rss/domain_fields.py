"""Shared source-located checks for RSS domain contracts."""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

from stacc.rss.errors import RSSModelError
from stacc.rss.units import Quantity

if TYPE_CHECKING:
    from stacc.rss.model import ModelElement


def fail(element: "ModelElement", message: str, key=None):
    raise RSSModelError(message, span=element.property_spans.get(key, element.span))


def text(element: "ModelElement", key: str, choices=()) -> str:
    from stacc.rss.model import _symbol_or_text

    value = _symbol_or_text(element.properties.get(key))
    if not value or choices and value not in choices:
        suffix = f" ({', '.join(choices)})" if choices else ""
        fail(element, f"{element.kind} {element.name!r} requires {key}{suffix}", key)
    return value


def number(element: "ModelElement", key: str, dimension, *, positive=False, nonnegative=False) -> Quantity:
    value = element.properties.get(key)
    if not isinstance(value, Quantity) or value.dimension != dimension or not math.isfinite(value.magnitude):
        fail(element, f"{element.kind} {element.name!r} requires {key} with compatible units", key)
    if positive and value.magnitude <= 0 or nonnegative and value.magnitude < 0:
        fail(element, f"{element.kind} {element.name!r} {key} has an invalid magnitude", key)
    return value


def vector(element: "ModelElement", key: str, dimension, size: int, *, unit=False) -> tuple:
    values = element.properties.get(key)
    if not isinstance(values, tuple) or len(values) != size or any(
        not isinstance(v, Quantity) or v.dimension != dimension or not math.isfinite(v.magnitude) for v in values
    ):
        fail(element, f"{element.kind} {key} requires {size} compatible values", key)
    if unit and not math.isclose(sum(v.magnitude ** 2 for v in values), 1.0, rel_tol=1e-6, abs_tol=1e-6):
        fail(element, f"{element.kind} {key} must be a unit vector", key)
    return values


def fields(element: "ModelElement", allowed):
    for key in element.properties:
        if key not in allowed and key != "name":
            fail(element, f"unknown {element.kind} property {key!r}", key)


def reference(element: "ModelElement", key: str, known) -> str:
    value = text(element, key)
    if value not in known:
        fail(element, f"{element.kind} {element.name!r} references unknown {key} {value!r}", key)
    return value
