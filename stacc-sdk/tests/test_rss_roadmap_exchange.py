"""Fail closed on implicit loss, forged evidence and unsafe migration."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest

from stacc.backends import assess_backend, run_offline_acceptance, verify_acceptance_record
from stacc.rss import build_model, parse
from stacc.rss.compatibility import compatibility_source
from stacc.rss.tooling import format_source, preview_migration

FIXTURES = Path(__file__).parent / "fixtures"
ARM = FIXTURES / "rss_compat/fixed_arm.rss"
RIGID = FIXTURES / "rss_backend/rigid.rss"
BENCH = FIXTURES / "rss_roadmap/operations.rss"


def load(path):
    return build_model(parse(path.read_text()))


@pytest.mark.parametrize("target", ["mjcf-fixed-tree-offline", "usd-scene-offline", "mujoco-model-load-offline"])
def test_projection_needs_explicit_approval_at_export_and_replay(target):
    model = load(ARM)
    denied = run_offline_acceptance(model, target)
    assert denied["status"] == "failed" and denied["artifacts_sha256"] == {}
    assert denied["diagnostics"][-1]["code"] == "RSS-LOSS-APPROVAL"
    with pytest.raises(ValueError, match="boolean"):
        run_offline_acceptance(model, target, allow_lossy="false")
    approved = run_offline_acceptance(model, target, allow_lossy=True)
    if approved["status"] == "unverified":
        assert any(not check["passed"] for check in approved["checks"])
        pytest.skip(str(approved["checks"]))
    assert approved["scope"] == "offline-projection" and approved["loss_approved"] is True
    assert approved["full_model_verification"] == "unverified"
    assert approved["status"] == "passed" and approved["artifacts_sha256"]
    assert verify_acceptance_record(model, approved, allow_lossy=True)
    with pytest.raises(ValueError, match="differs"):
        verify_acceptance_record(model, approved)
    assert run_offline_acceptance(load(BENCH), target, allow_lossy=True)["status"] == "unsupported"


def test_evidence_json_types_cannot_be_substituted():
    model = load(RIGID)
    good = run_offline_acceptance(model, "urdf-exchange-offline")
    assert verify_acceptance_record(model, good)
    forged = deepcopy(good)
    forged["checks"][0]["passed"] = 1
    assert good == forged  # Python equality treats True as 1, JSON distinguishes them.
    with pytest.raises(ValueError, match="differs"):
        verify_acceptance_record(model, forged)


def test_false_string_is_not_an_explicit_approval():
    from stacc.converters.rss_compat import ConversionError, export_model
    with pytest.raises(ConversionError):
        export_model(load(ARM), "mjcf", allow_lossy="false")


def test_wrong_openusd_version_is_unverified(monkeypatch):
    usd = pytest.importorskip("pxr.Usd")
    monkeypatch.setattr(usd, "GetVersion", lambda: (0, 25, 0))
    evidence = run_offline_acceptance(load(RIGID), "usd-scene-offline")
    assert evidence["status"] == evidence["verification"] == "unverified"
    assert "0.26.11 required" in evidence["checks"][-1]["detail"]


def test_backend_cli_and_duplicate_json_keys(tmp_path):
    def run(*args):
        result = subprocess.run([sys.executable, "-m", "stacc.backends", *map(str, args)],
                                capture_output=True, text=True, timeout=30)
        return result.returncode, json.loads(result.stdout)
    command = ("accept", "mjcf-fixed-tree-offline", ARM)
    code, data = run(*command)
    assert code == 1 and data["verification"] == "unverified"
    code, data = run(*command, "--allow-lossy")
    assert code == 0 and data["scope"] == "offline-projection"
    path = tmp_path / "record.json"
    path.write_text('{"status":"failed","status":"passed"}')
    code, error = run("verify", ARM, path, tmp_path)
    assert code == 1 and "duplicate JSON key" in error["error"]


def test_studio_and_manifest_profiles_share_current_evidence_boundary():
    model = load(BENCH)
    result = compatibility_source(BENCH.read_text())
    assert result["ok"] and result["execution"] == "not_evaluated"
    backends = {item["name"]: item for item in result["backends"]}
    for target in ("urdf", "sdf", "mjcf", "usd", "ros2", "ros2-interfaces"):
        expected = assess_backend(model, target)
        item = backends[target]
        assert (item["adapter_version"], item["verification"], item["scope"]) == (
            expected["adapter_version"], "unverified", expected["scope"])
        assert [d["code"] for d in item["diagnostics"]] == [d["code"] for d in expected["diagnostics"]]
        assert {"controllers", "power", "assemblies"} <= {f["feature"] for f in expected["observed_features"]}
        if target != "ros2-interfaces":
            assert item["status"] == "unsupported"


@pytest.mark.parametrize("mapping", ["joint.friction", "friction"])
def test_migration_distinguishes_torque_from_contact_coefficient(mapping):
    source = (FIXTURES / "rss_family_acceptance/legged.rss").read_text().split("\n", 1)[1]
    assert preview_migration(source).ready
    source = source.replace("joint joint_1 {", "joint joint_1 { friction: 0.1;")
    assert not preview_migration(source).ready
    preview = preview_migration(source, units={mapping: "Nm"})
    assert preview.ready and "friction: 0.8;" in preview.candidate and "friction: 0.1Nm;" in preview.candidate
    assert "friction: 0.8Nm" not in preview.candidate


def test_formatter_keeps_ordered_program_and_declarations():
    formatted = format_source(BENCH.read_text())
    assert format_source(formatted) == formatted
    assert [t.raw for t in parse(formatted).tokens] == [t.raw for t in parse(BENCH.read_text()).tokens]


@pytest.mark.parametrize("target,marker,conditional", [
    ("urdf", "<robot ", False), ("sdf", '<sdf version="1.8"', False),
    ("mjcf", "<mujoco ", True), ("usd", "#usda 1.0", True),
])
def test_export_review_and_checksum(target, marker, conditional):
    from stacc.rss import export_source
    source = ARM.read_text()
    review = next(b["review"] for b in compatibility_source(source)["backends"] if b["name"] == target)
    if conditional:
        result = export_source(source, target, reviewed=review)
        assert "text" not in result and result["diagnostics"][-1]["code"] == "RSS-LOSS-APPROVAL"
    result = export_source(source, target, reviewed=review, allow_lossy=conditional)
    assert result["ok"] and result["text"].startswith(marker)
    assert result["sha256"] == hashlib.sha256(result["text"].encode()).hexdigest()
    assert result["projection"] is conditional and result["verification"] == "unverified"
    stale = export_source(source.replace("fixed_arm", "changed"), target, reviewed=review, allow_lossy=True)
    assert "text" not in stale and stale["diagnostics"][0]["code"] == "RSS-STALE-REVIEW"
    assert not export_source(BENCH.read_text(), target, allow_lossy=True)["ok"]
    assert not export_source(source, target, allow_lossy="false")["ok"]


def test_cli_export_exclusive_file_and_loss_decision(tmp_path):
    output = tmp_path / "arm.xml"
    command = [sys.executable, "-m", "stacc.cli", "rss", "export", str(ARM),
               "--format", "mjcf", "--out", str(output)]
    def run(*extra):
        result = subprocess.run([*command, *extra], capture_output=True, text=True, timeout=30)
        return result.returncode, json.loads(result.stdout)
    code, denied = run()
    assert code == 1 and not denied["ok"] and not output.exists()
    code, approved = run("--allow-lossy")
    assert code == 0 and approved["sha256"] == hashlib.sha256(output.read_bytes()).hexdigest()
    output.write_text("unrelated")
    assert run("--allow-lossy")[0] == 1
    assert output.read_text() == "unrelated"
