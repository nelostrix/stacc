"""The daemon's language endpoint remains usable without a running simulator."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

import pytest


@pytest.fixture
def daemon_without_runtime(monkeypatch):
    # The daemon catches runtime initialization failures. Simulate an unavailable
    # runtime while keeping the actual RSS SDK importable.
    monkeypatch.setitem(sys.modules, "stacc.server", ModuleType("stacc.server"))
    server_path = Path(__file__).resolve().parents[2] / "stacc_server.py"
    spec = importlib.util.spec_from_file_location("rss_contract_daemon", server_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.RT is None
    assert module.STACC_SDK_AVAILABLE is False
    return module


def test_model_check_preserves_non_runtime_model(daemon_without_runtime):
    source = '''rss_version: "2.0";
robot mechanism {
  link base {}
  link tip {}
  joint hinge { type: revolute; parent: base; child: tip; }
}'''
    result = daemon_without_runtime.rss_model_check({"source": source})
    assert result["ok"] is True
    assert result["execution"] == "not_evaluated"
    assert "robot" not in result
    assert result["model"]["schema"] in {"rss-semantic-model/0.4", "rss-semantic-model/0.5"}
    assert result["model"]["rss_version"] == "2.0"
    from stacc.rss import RobotModel

    restored = RobotModel.from_dict(result["model"])
    assert restored.to_dict() == result["model"]


def test_model_check_reports_host_file_and_location(daemon_without_runtime):
    source = 'prefix\n// <<<RSS>>>\n// rss_version: "2.0";\n// robot bad { link base { mass: 2m; } }\n// <<</RSS>>>'
    result = daemon_without_runtime.rss_model_check({"source": source, "file": "/project/controller.py"})
    assert result["ok"] is False
    assert "model" not in result
    diagnostic = result["diagnostics"][0]
    assert diagnostic["code"] == "RSS-MODEL"
    assert diagnostic["file"] == "/project/controller.py"
    assert diagnostic["line"] == 4
    assert diagnostic["col"] > 0


@pytest.mark.parametrize("payload", [None, [], {}, {"source": 1}, {"source": "robot x {}", "file": 12},
                                    {"source": "robot x {}", "robot": []}])
def test_model_check_rejects_invalid_request(daemon_without_runtime, payload):
    result = daemon_without_runtime.rss_model_check(payload)
    assert result["ok"] is False
    assert result["diagnostics"][0]["code"] == "RSS-INPUT"


def test_tooling_is_read_only_without_a_runtime(daemon_without_runtime, tmp_path):
    path = tmp_path / "robot.rss"
    source = "robot example {\nlink base { mass: 2; }\n}\n"
    path.write_text(source)
    formatted = daemon_without_runtime.rss_tooling({"source": source, "operation": "format", "file": str(path)})
    assert formatted["ok"] is True
    assert formatted["text"] != source
    blocked = daemon_without_runtime.rss_tooling({"source": source, "operation": "migrate", "file": str(path)})
    assert blocked["ok"] is False
    assert blocked["preview"]["ready"] is False
    migrated = daemon_without_runtime.rss_tooling({
        "source": source, "operation": "migrate", "file": str(path), "units": {"mass": "kg"},
    })
    assert migrated["ok"] is True
    assert migrated["preview"]["ready"] is True
    assert "2kg" in migrated["preview"]["candidate"]
    assert path.read_text() == source


def test_runtime_version_diagnostic_preserves_location(daemon_without_runtime):
    from stacc.rss import RSSVersionError, compile_document, parse

    with pytest.raises(RSSVersionError) as error:
        compile_document(parse('rss_version: "2.0"; robot example { link base {} }', source_name="example.rss"))
    diagnostic = daemon_without_runtime._rss_error_diagnostics(error.value)[0]
    assert diagnostic["code"] == "RSS-BACKEND-UNSUPPORTED"
    assert diagnostic["backend"] == "stacc-runtime"
    assert diagnostic["file"] == "example.rss"
