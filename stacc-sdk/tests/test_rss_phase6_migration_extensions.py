"""Core migration unit choices must not reinterpret vendor data."""

import pytest

from stacc.rss import ExtensionField, ExtensionSchema, validate_source
from stacc.rss.tooling import preview_migration, tooling_request


SCHEMA = ExtensionSchema(
    "vendor.reading", "1", "vendor::reading",
    {"mass": ExtensionField(kind="number", required=True)},
)


def test_core_unit_mapping_preserves_extension_values():
    source = 'robot r { link base { mass: 2; } vendor::reading p { mass: 4; } }'
    preview = preview_migration(source, units={"mass": "kg"}, extension_schemas=[SCHEMA])
    assert preview.ready, preview.diagnostics
    assert "mass: 2kg" in preview.candidate
    assert "vendor::reading p { mass: 4; }" in preview.candidate
    before = validate_source(source, extension_schemas=[SCHEMA])
    after = validate_source(preview.candidate, extension_schemas=[SCHEMA])
    assert before.elements[1].properties == after.elements[1].properties


def test_extension_only_field_does_not_consume_core_unit_mapping():
    source = 'robot r { link base {} vendor::reading p { mass: 4; } }'
    with pytest.raises(ValueError, match="No bare numeric literals"):
        preview_migration(source, units={"mass": "kg"}, extension_schemas=[SCHEMA])
    response = tooling_request({"operation": "migrate", "source": source,
                                "units": {"mass": "kg"}}, extension_schemas=[SCHEMA])
    assert not response["ok"]
