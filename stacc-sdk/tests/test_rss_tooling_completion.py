"""Cross-consumer validation and backend assessment contracts."""

import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
from types import ModuleType

import pytest

from stacc.rss.compatibility import compatibility_source
from stacc.rss.model_check import check_source
from stacc.rss.tooling import format_source, preview_migration

SDK = Path(__file__).resolve().parents[1]


def cli(*args):
    return subprocess.run([sys.executable, "-m", "stacc.cli", "rss", *map(str, args)],
                          env={**os.environ, "PYTHONPATH": str(SDK), "PYTHONDONTWRITEBYTECODE": "1"},
                          capture_output=True, text=True, timeout=30)


@pytest.fixture
def daemon(monkeypatch):
    # Import the HTTP handlers with runtime initialization disabled.
    monkeypatch.setitem(sys.modules, "stacc.server", ModuleType("stacc.server"))
    spec = importlib.util.spec_from_file_location("rss_tooling_test_daemon", SDK.parent / "stacc_server.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.RT is None
    return module


@pytest.mark.parametrize("valid", [True, False])
def test_cli_daemon_and_editor_validator_contract_match(tmp_path, daemon, valid):
    parts = tmp_path / "parts.rss"
    parts.write_text('rss_version: "2.0"; component part { link base { mass: 2kg; } }' if valid else
                     'rss_version: "2.0"; component part { link base { mass: 2m; } }')
    path = tmp_path / "design.rss"
    source = 'rss_version: "2.0"; robot arm { use "parts.rss:part"; }'
    path.write_text(source)
    expected = check_source(source, file=str(path))
    response = daemon.rss_model_check({"source": source, "file": str(path)})
    response.pop("execution")
    if not response["ok"]:
        response.pop("error", None)
    assert response == expected
    process = cli("validate", path, "--json")
    assert process.returncode == (0 if valid else 1), process.stderr
    assert json.loads(process.stdout) == expected


def test_compatibility_reports_profiles_without_starting_runtime(tmp_path, daemon):
    source = 'rss_version: "2.0"; robot arm { link base { mass: 1kg; } }'
    path = tmp_path / "arm.rss"
    path.write_text(source)
    expected = compatibility_source(source, file=str(path))
    assert expected["ok"] and expected["execution"] == "not_evaluated"
    backends = {b["name"]: b for b in expected["backends"]}
    assert backends["stacc-runtime"]["status"] == "unsupported"
    assert backends["hardware"]["status"] == "unverified"
    assert backends["urdf"]["status"] == "unsupported"
    assert backends["urdf"]["diagnostics"]
    assert daemon.rss_compatibility({"source": source, "file": str(path)}) == expected
    process = cli("compatibility", path, "--json")
    assert process.returncode == 0, process.stderr
    assert json.loads(process.stdout) == expected


def test_invalid_source_does_not_produce_backend_claims(daemon):
    source = 'rss_version: "2.0"; robot arm { link base { mass: 1m; } }'
    result = daemon.rss_compatibility({"source": source})
    assert not result["ok"] and "backends" not in result
    assert result["diagnostics"] == check_source(source)["diagnostics"]
    assert not daemon.rss_compatibility({"source": 3})["ok"]


def test_compatibility_distinguishes_profile_limits_and_runtime():
    source = (SDK / "tests/fixtures/rss_compat/fixed_arm.rss").read_text()
    result = compatibility_source(source)
    backends = {b["name"]: b for b in result["backends"]}
    assert backends["urdf"]["status"] == "profile_compatible"
    assert backends["mjcf"]["status"] == "limited"
    assert any(d["code"] == "RSS-ADAPTER-VELOCITY" for d in backends["mjcf"]["diagnostics"])
    assert backends["hardware"]["status"] == "unverified"
    legacy = compatibility_source("robot arm { link base { mass: 1; } }")
    assert next(b for b in legacy["backends"] if b["name"] == "stacc-runtime")["status"] == "unchecked"


def test_format_and_migration_previews_preserve_original(tmp_path, daemon):
    path = tmp_path / "legacy.rss"
    source = '// comment\nrobot arm {\nlink base {\nmass: 2;\n}\n}\n'
    path.write_text(source)
    formatted = format_source(source, file=str(path))
    assert format_source(formatted) == formatted
    assert daemon.rss_tooling({"operation": "format", "source": source, "file": str(path)})["text"] == formatted
    preview = preview_migration(source, file=str(path), units={"mass": "kg"})
    assert preview.ready and "mass: 2kg" in preview.candidate
    assert daemon.rss_tooling({"operation": "migrate", "source": source, "file": str(path),
                               "units": {"mass": "kg"}})["preview"] == preview.to_dict(str(path))
    assert path.read_text() == source


def test_formatter_expands_inline_blocks_without_changing_literals_or_comments():
    source = 'rss_version: "2.0"; robot arm { link base { mass: 2kg; } link tip { mass: 1kg; } } // keep { }\n'
    formatted = format_source(source)
    assert 'robot arm {\n    link base {\n        mass: 2kg;\n    }' in formatted
    assert '// keep { }' in formatted
    assert format_source(formatted) == formatted
    assert check_source(source)["ok"] == check_source(formatted)["ok"]


def test_migration_maps_pose_translation_and_rotation_separately():
    source = """robot arm {
        link base { mass: 1kg; }
        link tip { mass: 1kg; }
        joint mount { parent: base; child: tip; type: fixed; origin: [1, 2, 3, 0, 0, 90]; }
    }"""
    preview = preview_migration(source, units={"origin.translation": "mm", "origin.rotation": "deg"})
    assert preview.ready, preview.diagnostics
    assert "[1mm, 2mm, 3mm, 0deg, 0deg, 90deg]" in preview.candidate
    with pytest.raises(ValueError, match="not both"):
        preview_migration(source, units={"origin": "mm", "origin.rotation": "deg"})


def test_trusted_schemas_agree_across_cli_and_daemon(tmp_path, daemon, monkeypatch):
    schema = tmp_path / "range.json"
    schema.write_text(json.dumps({
        "schema_id": "example.range", "version": "1", "block_kind": "example::range",
        "fields": {"distance": {"kind": "number", "dimension": [1, 0, 0, 0, 0, 0]}},
    }))
    monkeypatch.setenv("STACC_RSS_SCHEMAS", str(schema))
    path = tmp_path / "arm.rss"
    source = 'rss_version: "2.0"; robot arm { example::range probe { distance: 2kg; } }'
    path.write_text(source)
    result = daemon.rss_model_check({"source": source, "file": str(path)})
    assert not result["ok"]
    process = cli("validate", path, "--schema", schema, "--json")
    assert process.returncode == 1
    assert json.loads(process.stdout)["diagnostics"] == result["diagnostics"]
    configured = cli("validate", path, "--json")
    assert json.loads(configured.stdout)["diagnostics"] == result["diagnostics"]
    assert daemon.rss_compatibility({"source": source, "file": str(path)})["diagnostics"] == result["diagnostics"]

    legacy = 'robot arm { example::range probe { distance: 2kg; } }'
    preview = daemon.rss_tooling({"operation": "migrate", "source": legacy, "file": str(path)})
    assert not preview["ok"] and preview["diagnostics"]
    path.write_text(legacy)
    process = cli("migrate", path, "--schema", schema, "--json")
    assert process.returncode == 1
    assert json.loads(process.stdout)["diagnostics"] == preview["diagnostics"]


def test_schema_configuration_is_operator_only_and_fails_closed(daemon, monkeypatch, tmp_path):
    source = 'rss_version: "2.0"; robot arm {}'
    for handler in (daemon.rss_model_check, daemon.rss_compatibility, daemon.rss_tooling):
        assert handler({"source": source, "schemas": ["untrusted.json"]})["diagnostics"][0]["code"] == "RSS-INPUT"
    monkeypatch.setenv("STACC_RSS_SCHEMAS", str(tmp_path / "missing.json"))
    for handler in (daemon.rss_model_check, daemon.rss_compatibility, daemon.rss_tooling):
        assert handler({"source": source})["diagnostics"][0]["code"] == "RSS-SCHEMA-CONFIG"
    path = tmp_path / "design.rss"
    path.write_text(source)
    process = cli("validate", path, "--schema", tmp_path / "missing.json", "--json")
    assert process.returncode == 1
    assert json.loads(process.stdout) == daemon.rss_model_check({"source": source})
