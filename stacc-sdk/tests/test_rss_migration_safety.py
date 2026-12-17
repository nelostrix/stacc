"""Regression tests for reviewable, non-destructive RSS migration."""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from stacc.rss import validate_source
from stacc.rss.tooling import format_source, preview_migration, tooling_request


SDK = Path(__file__).resolve().parents[1]


def cli(*args):
    return subprocess.run(
        [sys.executable, "-m", "stacc.cli", "rss", *map(str, args)],
        env={**os.environ, "PYTHONPATH": str(SDK)},
        capture_output=True, text=True, timeout=30,
    )


def tree(element):
    return (element.kind, element.name, element.properties, tuple(map(tree, element.children)))


@pytest.mark.parametrize("newline", ["\n", "\r\n"])
def test_format_preserves_model_and_is_idempotent(newline):
    source = newline.join([
        'rss_version: "2.0";',
        'robot arm { link base { mass: 2kg; } // comment with { braces }',
        'link tip { mass: 1kg; }',
        'joint slide { parent: base; child: tip; type: prismatic;',
        'limits: [0mm, 20mm]; } }',
        '',
    ])
    formatted = format_source(source)
    assert format_source(formatted) == formatted
    assert "// comment with { braces }" in formatted
    assert newline in formatted
    before, after = validate_source(source), validate_source(formatted)
    assert before.properties == after.properties
    assert tuple(map(tree, before.elements)) == tuple(map(tree, after.elements))


def test_ambiguous_units_are_reported_at_the_literal():
    source = 'robot r {\n link base { mass: 2; }\n}'
    preview = preview_migration(source, file="design.rss")
    assert not preview.ready
    diagnostic = next(d for d in preview.diagnostics if d["code"] == "RSS-MIGRATION-UNIT")
    assert diagnostic["file"] == "design.rss"
    assert diagnostic["line"] == 2
    assert "--unit mass=UNIT" in diagnostic["message"]
    assert preview_migration(source, units={"mass": "kg"}).ready
    assert not preview_migration(source, units={"mass": "mm"}).ready


def test_imports_are_checked_at_both_versions_and_never_rewritten(tmp_path):
    lib = tmp_path / "library"
    lib.mkdir()
    component = lib / "parts.rss"
    original = 'rss_version: "1.0"; component part { link base { mass: 2kg; } }'
    component.write_text(original)
    source = 'robot r { use "parts.rss:part"; }'
    path = tmp_path / "design.rss"
    path.write_text(source)
    preview = preview_migration(source, file=str(path), search_paths=[lib])
    assert not preview.ready
    assert any("migrate the imported library separately" in d["message"] for d in preview.diagnostics)
    result = cli("migrate", path, "--rss-path", lib, "--apply", "--json")
    assert result.returncode == 1
    assert not json.loads(result.stdout)["ready"]
    assert path.read_text() == source
    assert component.read_text() == original
    assert not path.with_name(path.name + ".bak").exists()
    request = tooling_request({"operation": "migrate", "source": source, "file": str(path),
                               "search_paths": [str(lib)]})
    assert request["preview"]["diagnostics"] == list(preview.diagnostics)


def test_missing_import_and_style_block_are_never_applied(tmp_path):
    for source in [
        'robot r { use "missing.rss:part"; }',
        'robot r { link base { mass: 2kg; } appearance { link { color: red; } } }',
    ]:
        path = tmp_path / "design.rss"
        path.write_text(source)
        result = cli("migrate", path, "--apply")
        assert result.returncode == 1
        assert path.read_text() == source
        assert not path.with_name(path.name + ".bak").exists()


def test_apply_keeps_exact_backup_and_never_overwrites_it(tmp_path):
    path = tmp_path / "design.rss"
    original = b'// original\r\nrobot r { link base { mass: 2; } }\r\n'
    path.write_bytes(original)
    preview = cli("migrate", path, "--unit", "mass=kg", "--json")
    assert preview.returncode == 0
    assert path.read_bytes() == original
    applied = cli("migrate", path, "--unit", "mass=kg", "--apply")
    assert applied.returncode == 0, applied.stdout + applied.stderr
    backup = path.with_name(path.name + ".bak")
    assert backup.read_bytes() == original
    assert backup.stat().st_mode & 0o077 == 0
    assert cli("validate", path, "--json").returncode == 0
    from stacc.rss.tooling_cli import _replace_with_backup
    current = path.read_bytes()
    with pytest.raises(FileExistsError):
        _replace_with_backup(path, current.decode(), "new")
    assert path.read_bytes() == current
    assert backup.read_bytes() == original


def test_changed_source_and_symlinks_are_rejected_without_backup(tmp_path):
    from stacc.rss.tooling_cli import _replace_with_backup
    target = tmp_path / "target.rss"
    target.write_text("changed")
    with pytest.raises(ValueError, match="source changed"):
        _replace_with_backup(target, "old", "candidate")
    link = tmp_path / "link.rss"
    link.symlink_to(target)
    with pytest.raises(ValueError, match="non-symlink"):
        _replace_with_backup(link, "changed", "candidate")
    assert target.read_text() == "changed"
    assert not list(tmp_path.glob("*.bak"))


@pytest.mark.parametrize("operation", [format_source, preview_migration])
def test_embedded_host_files_require_manual_extraction(operation):
    source = '# host code\n# <<<RSS>>>\n# robot r {}\n# <<</RSS>>>\n'
    with pytest.raises(ValueError, match="standalone RSS"):
        operation(source)


def test_failed_apply_with_existing_backup_emits_one_json_document(tmp_path):
    path = tmp_path / "design.rss"
    original = 'robot r { link base { mass: 2; } }'
    path.write_text(original)
    backup = path.with_name(path.name + ".bak")
    backup.write_text("previous backup")
    result = cli("migrate", path, "--unit", "mass=kg", "--apply", "--json")
    assert result.returncode == 1
    assert json.loads(result.stdout)["code"] == "RSS-VALIDATION"
    assert path.read_text() == original
    assert backup.read_text() == "previous backup"
