"""Public model builds enforce the same import boundaries as source validation."""

import pytest

from stacc.rss import build_model, parse, validate_source
from stacc.rss.errors import RSSModelError


def test_public_build_resolves_relative_import_without_adding_a_lock(tmp_path):
    (tmp_path / "parts.rss").write_text(
        'rss_version: "2.0"; component base_part { link base {} }'
    )
    source = 'rss_version: "2.0"; robot r { use "parts.rss:base_part"; }'
    name = str(tmp_path / "robot.rss")
    direct = build_model(parse(source, source_name=name))
    checked = validate_source(source, file=name)
    assert direct.to_dict() == checked.to_dict()
    assert direct.dependency_records is None


def test_public_build_rejects_symlink_outside_declared_roots(tmp_path):
    workspace = tmp_path / "workspace"
    workspace.mkdir()
    outside = tmp_path / "outside.rss"
    outside.write_text('rss_version: "2.0"; component p { link base {} }')
    (workspace / "parts.rss").symlink_to(outside)
    source = 'rss_version: "2.0"; robot r { use "parts.rss:p"; }'
    name = str(workspace / "robot.rss")
    for build in (
        lambda: build_model(parse(source, source_name=name)),
        lambda: validate_source(source, file=name),
    ):
        with pytest.raises(RSSModelError, match="outside|inside the RSS workspace") as error:
            build()
        assert error.value.span.source_name == name


def test_public_build_accepts_explicit_library_root(tmp_path):
    source_dir, library = tmp_path / "source", tmp_path / "library"
    source_dir.mkdir()
    library.mkdir()
    (library / "parts.rss").write_text(
        'rss_version: "2.0"; component p { link base {} }'
    )
    source = 'rss_version: "2.0"; robot r { use "parts.rss:p"; }'
    name = str(source_dir / "robot.rss")
    model = build_model(parse(source, source_name=name), search_paths=[library])
    assert [link.name for link in model.links] == ["base"]
    assert model.to_dict() == validate_source(
        source, file=name, search_paths=[library]
    ).to_dict()
