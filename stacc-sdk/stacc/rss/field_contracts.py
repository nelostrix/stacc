"""Cross-field shape and ordering rules for core RSS 2.0 declarations."""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

from stacc.rss.errors import RSSModelError
from stacc.rss.units import Quantity

if TYPE_CHECKING:
    from stacc.rss.model import ModelElement

# Vector-valued fields are handled by the dimension validator. Restrict these
# scalar rules to core declarations so extension fields keep their own types.
_GEOMETRY = {"visual", "collision", "geometry", "visual_geometry", "collision_geometry"}
_SCALARS = {
    "link": {"mass", "density"},
    "joint": {"position", "lower", "upper", "min_position", "max_position",
              "max_velocity", "velocity", "speed", "max_speed", "max_acceleration",
              "acceleration", "max_effort", "effort", "friction", "friction_loss",
              "damping", "stiffness", "spring_constant", "pitch", "lead", "mimic_offset"},
    "inertia": {"ixx", "ixy", "ixz", "iyy", "iyz", "izz"},
    "asset": {"size_bytes"}, "mesh_asset": {"size_bytes"}, "texture": {"size_bytes"},
    "collision_asset": {"size_bytes"},
}
for _kind in _GEOMETRY:
    _SCALARS[_kind] = {"radius", "length", "width", "height", "thickness", "diameter"}


def validate_field_contracts(element: "ModelElement") -> None:
    """Check scalar shapes and ordered bounds before dimensional validation."""
    def fail(key, message, code):
        raise RSSModelError(message, span=element.property_spans.get(key, element.span), code=code)

    for key in sorted(_SCALARS.get(element.kind, ())):
        if key not in element.properties:
            continue
        value = element.properties[key]
        if not isinstance(value, Quantity) or not math.isfinite(value.magnitude):
            fail(key, f"{element.kind} property {key!r} must be a finite numeric scalar", "RSS-TYPE")

    for low, high in (("min_range", "max_range"), ("min_temperature", "max_temperature")):
        if low not in element.properties or high not in element.properties:
            continue
        a, b = element.properties[low], element.properties[high]
        if isinstance(a, Quantity) and isinstance(b, Quantity) and a.dimension == b.dimension:
            if a.magnitude > b.magnitude:
                fail(high, f"{element.kind} {high} must be at least {low}", "RSS-BOUNDS")
