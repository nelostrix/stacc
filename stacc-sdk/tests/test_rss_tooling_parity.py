"""CLI, daemon and SDK share source validation and read-only tooling contracts."""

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
from stacc.rss.tooling import tooling_request


@pytest.fixture(scope="module")
def daemon():
    root = Path(__file__).resolve().parents[2]
    with pytest.MonkeyPatch.context() as patch:
        patch.setitem(sys.modules, "stacc.server", ModuleType("stacc.server"))
        spec = importlib.util.spec_from_file_location("rss_tooling_parity_daemon", root / "stacc_server.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        assert module.RT is None
        yield module


def cli(*args):
    sdk = Path(__file__).resolve().parents[1]
    return subprocess.run([sys.executable, "-m", "stacc.cli", "rss", *map(str, args)],
                          env=dict(os.environ, PYTHONPATH=str(sdk)), capture_output=True, text=True, timeout=30)


@pytest.mark.parametrize("source", [
    'rss_version: "2.0"; robot r { link base { mass: 2kg; } }',
    'rss_version: "2.0"; robot r { link base { mass: 2m; } }',
    'rss_version: "9.0"; robot r {}',
    'robot r { link base { mass: ; } }',
    '// <<<RSS>>>\n// rss_version: "2.0";\n// robot r { link base { mass: 2m; } }\n// <<</RSS>>>',
])
def test_validation_agrees_across_interfaces(daemon, tmp_path, source):
    path = (tmp_path / "design.rss").resolve()
    path.write_text(source)
    expected = check_source(source, file=str(path))
    service = daemon.rss_model_check({"source": source, "file": str(path)})
    process = cli("validate", path, "--json")
    assert process.returncode == (0 if expected["ok"] else 1), process.stderr + process.stdout
    assert json.loads(process.stdout) == expected
    assert service["ok"] == expected["ok"]
    assert service["diagnostics"] == expected["diagnostics"]
    if expected["ok"]:
        assert service["model"] == expected["model"]


def test_relative_import_and_migration_preview_agree(daemon, tmp_path):
    tmp_path = tmp_path.resolve()
    (tmp_path / "parts.rss").write_text('component part { link base { mass: 2kg; } }')
    source = 'robot r { use "parts.rss:part"; }'
    path = tmp_path / "design.rss"
    path.write_text(source)
    expected = check_source(source, file=str(path))
    service = daemon.rss_model_check({"source": source, "file": str(path)})
    process = cli("validate", path, "--json")
    assert expected["ok"] and service["model"] == expected["model"]
    assert json.loads(process.stdout) == expected

    source = 'robot r { link base { mass: 2; } }'
    path.write_text(source)
    expected = tooling_request({"operation": "migrate", "source": source, "file": str(path), "units": {"mass": "kg"}})
    service = daemon.rss_tooling({"operation": "migrate", "source": source, "file": str(path), "units": {"mass": "kg"}})
    process = cli("migrate", path, "--unit", "mass=kg", "--json")
    assert expected["ok"] and service == expected
    assert json.loads(process.stdout) == expected["preview"]
    assert path.read_text() == source


def test_compatibility_is_separate_from_validity(daemon, tmp_path):
    source = 'rss_version: "2.0"; robot r { link base { mass: 2kg; } }'
    path = (tmp_path / "r.rss").resolve()
    path.write_text(source)
    expected = compatibility_source(source, file=str(path))
    assert expected["ok"] and expected["execution"] == "not_evaluated"
    statuses = {b["name"]: b["status"] for b in expected["backends"]}
    assert statuses["stacc-runtime"] == "unsupported" and statuses["hardware"] == "unverified"
    assert daemon.rss_compatibility({"source": source, "file": str(path)}) == expected
    assert json.loads(cli("compatibility", path, "--json").stdout) == expected
    bad = 'rss_version: "2.0"; robot r { link base { mass: 2m; } }'
    assert compatibility_source(bad)["diagnostics"] == check_source(bad)["diagnostics"]
