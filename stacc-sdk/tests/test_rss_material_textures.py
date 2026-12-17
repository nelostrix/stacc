"""Material texture slots retain references and reject ambiguous bindings."""
import json

import pytest

from stacc.rss import RSSModelError, RobotModel, validate_source
from stacc.rss.material_textures import material_texture_bindings


def source(material):
    return f'''rss_version: "2.0";
robot r {{
    link base {{}}
    texture paint {{ path: "paint.png"; }}
    asset normal {{ path: "normal.png"; }}
    mesh_asset mesh {{ path: "mesh.stl"; }}
    material coating {{ {material} }}
}}'''


def test_bindings_are_typed_and_round_trip():
    model = validate_source(source("texture: paint; normal_map: normal;"), file="textures.rss")
    bindings = material_texture_bindings(model)
    assert [(b.slot, b.asset, b.color_space, b.source_field) for b in bindings] == [
        ("albedo", "paint", "srgb", "texture"), ("normal", "normal", "linear", "normal_map")]
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))
    assert material_texture_bindings(restored) == bindings


@pytest.mark.parametrize("material", [
    "texture: paint; albedo_map: normal;",
    "normal_map: mesh;",
    "height_map: missing;",
    "texture: 42;",
])
def test_invalid_bindings_are_source_located(material):
    with pytest.raises(RSSModelError) as error:
        validate_source(source(material), file="textures.rss")
    assert error.value.span.source_name == "textures.rss"
    assert error.value.span.start_line == 7
