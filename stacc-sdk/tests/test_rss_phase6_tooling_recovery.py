"""Phase 6 migration failure and recovery contracts."""
import json
import os
from pathlib import Path
import subprocess
import sys

from stacc.rss import validate_source
from stacc.rss.tooling import format_source, preview_migration, tooling_request

SDK = Path(__file__).resolve().parents[1]


def cli(*args):
    return subprocess.run(
        [sys.executable, "-m", "stacc.cli", "rss", *map(str, args)],
        env={**os.environ, "PYTHONPATH": str(SDK), "PYTHONDONTWRITEBYTECODE": "1"},
        capture_output=True, text=True, timeout=30,
    )


def test_apply_json_identifies_exact_backup_and_does_not_replace_it(tmp_path):
    path = tmp_path / "robot.rss"
    original = b'// original\r\nrobot arm { link base { mass: 2; } }\r\n'
    path.write_bytes(original)
    result = cli("migrate", path, "--unit", "mass=kg", "--apply", "--json")
    assert result.returncode == 0, result.stderr + result.stdout
    payload = json.loads(result.stdout)
    assert payload["ready"] and payload["applied"]
    backup = Path(payload["backup"])
    assert backup.read_bytes() == original
    assert path.read_text().startswith('//') or path.read_text().startswith('rss_version:')
    assert cli("validate", path, "--json").returncode == 0
    migrated = path.read_bytes()
    # A second attempted write cannot replace the original recovery copy.
    path.write_bytes(original)
    assert cli("migrate", path, "--unit", "mass=kg", "--apply", "--json").returncode == 1
    assert path.read_bytes() == original and backup.read_bytes() == original
    assert migrated != original


def test_missing_import_has_same_actionable_preview_in_service(tmp_path):
    path = tmp_path / "robot.rss"
    source = 'robot arm { use "missing.rss:part"; }'
    path.write_text(source)
    preview = preview_migration(source, file=str(path))
    assert not preview.ready
    assert any("check the library path and component name" in d["message"] for d in preview.diagnostics)
    service = tooling_request({"operation": "migrate", "source": source, "file": str(path)})
    result = cli("migrate", path, "--json")
    assert result.returncode == 1
    assert json.loads(result.stdout) == service["preview"] == preview.to_dict(str(path))
    assert path.read_text() == source
    assert not path.with_name(path.name + ".bak").exists()


def test_formatter_is_idempotent_across_mixed_layouts():
    import random

    randomizer = random.Random(42)
    parts = ['rss_version: "2.0";', 'robot r {', 'link base {', 'mass: 1kg;', '}',
             'link tip {', 'mass: 2kg;', '}', '}']
    for _ in range(128):
        source = ''.join(part + randomizer.choice(['', ' ', '  ', '\n', '\r\n', ' // note\n'])
                         for part in parts)
        formatted = format_source(source)
        assert format_source(formatted) == formatted
        before, after = validate_source(source), validate_source(formatted)
        assert [(link.name, link.properties) for link in before.links] == [
            (link.name, link.properties) for link in after.links]


def test_format_check_and_write_keep_original_backup(tmp_path):
    path = tmp_path / "robot.rss"
    original = b'robot arm { link base { mass: 2kg; } }\r\n'
    path.write_bytes(original)
    assert cli("format", path, "--check").returncode == 1
    assert path.read_bytes() == original
    assert cli("format", path, "--write").returncode == 0
    backup = path.with_name(path.name + ".bak")
    assert backup.read_bytes() == original
    assert cli("format", path, "--check").returncode == 0
    assert cli("format", path, "--write").returncode == 0
    assert backup.read_bytes() == original
