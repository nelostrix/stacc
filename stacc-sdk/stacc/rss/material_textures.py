"""Typed bindings for RSS material texture references.

Bindings describe source data only. Image decoding, color conversion and
renderer support are separate operations.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple, TYPE_CHECKING

from stacc.rss.ast_nodes import SourceSpan
from stacc.rss.errors import RSSModelError

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


# The legacy texture spelling is an alias for the albedo slot.
_SLOTS = {
    "texture": ("albedo", "srgb"),
    "albedo_map": ("albedo", "srgb"),
    "normal_map": ("normal", "linear"),
    "roughness_map": ("roughness", "linear"),
    "metallic_map": ("metallic", "linear"),
    "emission_map": ("emission", "srgb"),
    "displacement_map": ("displacement", "linear"),
    "height_map": ("height", "linear"),
}


@dataclass(frozen=True)
class MaterialTextureBinding:
    material: str
    slot: str
    asset: str
    color_space: str
    source_field: str
    span: Optional[SourceSpan]


def material_texture_bindings(model: "RobotModel") -> Tuple[MaterialTextureBinding, ...]:
    """Return validated, ordered bindings without reading files or inferring assets.

    Generic assets and explicitly declared textures are accepted. Explicit mesh
    and collision assets cannot serve as image maps.
    """
    from stacc.rss.model import _symbol_or_text

    assets = {asset.name: asset for asset in model.assets}
    result = []
    for material in model.materials:
        occupied = set()
        for key, (slot, color_space) in _SLOTS.items():
            if key not in material.properties:
                continue
            span = material.property_spans.get(key, material.span)
            if slot in occupied:
                raise RSSModelError(f"material {material.name!r} declares the {slot} texture more than once",
                                    code="RSS-TEXTURE-BINDING", span=span)
            occupied.add(slot)
            asset_name = _symbol_or_text(material.properties[key])
            asset = assets.get(asset_name)
            if not asset:
                raise RSSModelError(f"material {material.name!r} references unknown texture asset {asset_name!r}",
                                    code="RSS-TEXTURE-BINDING", span=span)
            if asset.kind in {"mesh_asset", "collision_asset"}:
                raise RSSModelError(f"material {material.name!r} {slot} requires a texture or generic asset, "
                                    f"got {asset.kind} {asset_name!r}",
                                    code="RSS-TEXTURE-BINDING", span=span)
            result.append(MaterialTextureBinding(material.name, slot, asset_name, color_space, key, span))
    return tuple(result)
