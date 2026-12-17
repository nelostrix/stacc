"""Exercise registered extensions through the public source-check boundary."""

from stacc.rss import ExtensionField, ExtensionSchema, LENGTH, RobotModel, check_source


def test_extension_schema_is_required_and_preserved():
    schema = ExtensionSchema(
        schema_id="example.range", version="1", block_kind="example::range",
        fields={"distance": ExtensionField(kind="number", dimension=LENGTH, required=True)},
    )
    source = 'rss_version: "2.0"; robot r { link base {} example::range probe { distance: 25mm; } }'
    missing = check_source(source, file="design.rss")
    assert not missing["ok"]
    assert missing["diagnostics"][0]["code"] == "RSS-MODEL"
    assert missing["diagnostics"][0]["file"] == "design.rss"

    result = check_source(source, extension_schemas=[schema])
    assert result["ok"], result
    record = result["model"]
    assert record["extensions"] == ["example.range@1"]
    assert RobotModel.from_dict(record, extension_schemas=[schema]).to_dict() == record

    wrong_units = check_source(source.replace("25mm", "25kg"), extension_schemas=[schema])
    assert not wrong_units["ok"]
    assert wrong_units["diagnostics"][0]["code"] == "RSS-MODEL"
