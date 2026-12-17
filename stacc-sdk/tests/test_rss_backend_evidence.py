"""Artifact-bound evidence and explicitly opt-in ROS runtime acceptance."""
import copy
from pathlib import Path
import shutil

import pytest

from stacc.backends import (
    backend_manifest, backend_manifests, acceptance_targets, offline_targets,
    generate_ros2_interfaces, run_offline_acceptance,
)
from stacc.backends.evidence import (
    verify_acceptance_artifacts, verify_artifact_digests, verify_backend_manifest, verify_backend_registry,
)
from stacc.backends import ros2_runtime
from stacc.rss import build_model, parse

FIX = Path(__file__).parent / "fixtures/rss_backend"
OPTIONS = dict(package_name="offline_interfaces", maintainer="Offline acceptance",
               email="offline@example.com", license_id="Apache-2.0")


def model(name="interfaces.rss"):
    return build_model(parse((FIX / name).read_text()))


def test_registry_rejects_stale_and_overstated_manifests():
    registry = {"schema": "rss-backend-registry/2.0", "adapters": backend_manifests(),
                "offline_targets": offline_targets(), "acceptance_targets": acceptance_targets()}
    assert verify_backend_registry(registry)
    assert verify_backend_manifest(backend_manifest("ros2-interfaces"))
    for mutate in (
        lambda r: r["adapters"].pop(),
        lambda r: r["adapters"][0]["features"].update(hardware="supported"),
        lambda r: r["acceptance_targets"][0].update(verification="verified"),
        lambda r: r.update(schema="rss-backend-registry/1.0"),
    ):
        stale = copy.deepcopy(registry)
        mutate(stale)
        with pytest.raises(ValueError, match="differs"):
            verify_backend_registry(stale)
    wrong = backend_manifest("ros2-interfaces")
    wrong["features"]["hardware"] = "supported"
    with pytest.raises(ValueError, match="differs"):
        verify_backend_manifest(wrong)


def test_actual_artifacts_and_model_bound_replay(tmp_path):
    source = model()
    record = run_offline_acceptance(source, "ros2-interfaces-offline")
    files, _ = generate_ros2_interfaces(source, **OPTIONS)
    for name, text in files.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    assert verify_acceptance_artifacts(source, record, tmp_path)
    assert verify_acceptance_artifacts(source, record, files)
    (tmp_path / "msg/JointChannel.msg").write_text("string value\n")
    with pytest.raises(ValueError, match="digests"):
        verify_acceptance_artifacts(source, record, tmp_path)
    changed = build_model(parse((FIX / "interfaces.rss").read_text().replace("mass: 2kg", "mass: 3kg")))
    assert changed.to_dict() != source.to_dict()
    with pytest.raises(ValueError, match="different model"):
        verify_acceptance_artifacts(changed, record, files)


@pytest.mark.parametrize("mutation", ["missing", "extra", "hash", "path", "unverified", "symlink"])
def test_missing_or_invalid_artifact_evidence_is_rejected(tmp_path, mutation):
    source = model()
    record = run_offline_acceptance(source, "ros2-interfaces-offline")
    files, _ = generate_ros2_interfaces(source, **OPTIONS)
    if mutation == "missing":
        files.pop("package.xml")
    elif mutation == "extra":
        files["unexpected"] = "extra"
    elif mutation == "hash":
        record["artifacts_sha256"]["package.xml"] = "not-a-hash"
    elif mutation == "path":
        record["artifacts_sha256"]["../escape"] = "0" * 64
    elif mutation == "unverified":
        record["verification"] = "unverified"
    else:
        (tmp_path / "outside").write_text("x")
        (tmp_path / "link").symlink_to(tmp_path / "outside")
        files = tmp_path
    with pytest.raises(ValueError):
        verify_artifact_digests(record, files)


def test_runtime_without_ros_is_unverified(monkeypatch):
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    record = ros2_runtime.run_ros2_humble_acceptance(model("rigid.rss"))
    assert record["status"] == record["verification"] == "unverified"
    assert record["hardware_acceptance"] == "unverified"
    assert not record["artifacts_sha256"]
    monkeypatch.setenv("ROS_DISTRO", "humble")
    monkeypatch.setattr(ros2_runtime.shutil, "which", lambda _: None)
    assert ros2_runtime.run_ros2_humble_acceptance(model("rigid.rss"))["status"] == "unverified"


def test_unsupported_model_is_distinct_from_missing_ros(monkeypatch):
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    source = build_model(parse('''rss_version: "2.0"; robot soft {
        link base { mass: 1kg; }
        material rubber { law: neo_hookean; density: 1000kg/m3; shear_modulus: 100kPa; bulk_modulus: 1MPa; }
        soft_body finger { frame: base; material: rubber; soft_segment segment { length: 20mm; radius: 3mm; } }
    }'''))
    assert run_offline_acceptance(source, "ros2-description-offline")["status"] == "unsupported"
    result = ros2_runtime.run_ros2_humble_acceptance(source)
    assert result["status"] == result["verification"] == "unsupported"
    assert result["diagnostics"][0]["code"] == "RSS-ROS2-RUNTIME-PROFILE"


def test_simulated_runtime_checks_installed_artifacts_and_launch(monkeypatch):
    monkeypatch.setenv("ROS_DISTRO", "humble")
    monkeypatch.setattr(ros2_runtime.shutil, "which", lambda name: "/fake/" + name)
    commands, stopped = [], []

    def run(args, *, cwd, env, timeout):
        commands.append(args)
        assert env["ROS_LOCALHOST_ONLY"] == "1"
        if args[0] == "/fake/colcon":
            package = cwd / "src" / ros2_runtime.PACKAGE
            installed = cwd / "install" / ros2_runtime.PACKAGE / "share" / ros2_runtime.PACKAGE
            shutil.copytree(package, installed)
            return ""
        if "xml" in args:
            return "<package><version>3.3.0</version></package>"
        if "list" in args:
            return "/" + env["RSS_ACCEPTANCE_NAMESPACE"] + "/robot_state_publisher\n"
        if "param" in args:
            from stacc.converters.rss_compat import ros2_description
            files, _ = ros2_description(model("rigid.rss"), package_name=ros2_runtime.PACKAGE,
                                        maintainer="Offline acceptance", email="offline@example.com",
                                        license_id="Apache-2.0")
            return "String value is: " + files["urdf/robot.urdf"] + "\n"
        raise AssertionError(args)

    class Launch:
        def poll(self):
            return None

    monkeypatch.setattr(ros2_runtime, "_run", run)
    monkeypatch.setattr(ros2_runtime.subprocess, "Popen", lambda *a, **kw: Launch())
    monkeypatch.setattr(ros2_runtime, "_stop", stopped.append)
    source = model("rigid.rss")
    record = ros2_runtime.run_ros2_humble_acceptance(source)
    assert record["verification"] == "verified"
    assert record["status"] == "passed"
    assert record["runtime"]["robot_state_publisher"] == "3.3.0"
    assert [c["name"] for c in record["checks"]] == [
        "generated_package_and_launch_contract", "colcon_build_description", "installed_artifact_digests",
        "identify_state_publisher", "launch_state_publisher", "launched_robot_description",
    ]
    assert len(stopped) == 1
    assert any("colcon" in args[0] for args in commands)


def test_runtime_rejects_changed_installed_package(monkeypatch):
    monkeypatch.setenv("ROS_DISTRO", "humble")
    monkeypatch.setattr(ros2_runtime.shutil, "which", lambda name: "/fake/" + name)

    def run(args, *, cwd, env, timeout):
        package = cwd / "src" / ros2_runtime.PACKAGE
        installed = cwd / "install" / ros2_runtime.PACKAGE / "share" / ros2_runtime.PACKAGE
        shutil.copytree(package, installed)
        (installed / "launch/display.launch.py").write_text("changed")
        return ""

    monkeypatch.setattr(ros2_runtime, "_run", run)
    record = ros2_runtime.run_ros2_humble_acceptance(model("rigid.rss"))
    assert record["status"] == "failed" and record["verification"] == "unverified"
    assert "differs" in record["diagnostics"][0]["message"]


def test_runtime_evidence_requires_model_artifacts_and_replay(monkeypatch):
    from stacc.backends.capabilities import model_digest
    from stacc.converters.rss_compat import ros2_description
    source = model("rigid.rss")
    files, _ = ros2_description(source, package_name=ros2_runtime.PACKAGE,
        maintainer="Offline acceptance", email="offline@example.com", license_id="Apache-2.0")
    import hashlib
    record = {"schema": "rss-ros2-runtime-acceptance/1.0", "target": "ros2-humble-runtime",
              "model_sha256": model_digest(source), "status": "passed", "verification": "verified",
              "artifacts_sha256": {name: hashlib.sha256(text.encode()).hexdigest() for name, text in files.items()}}
    calls = []
    monkeypatch.setattr(ros2_runtime, "run_ros2_humble_acceptance",
                        lambda model, timeout: calls.append(model) or record)
    assert ros2_runtime.verify_ros2_runtime_acceptance(source, record, files)
    with pytest.raises(ValueError, match="digests"):
        ros2_runtime.verify_ros2_runtime_acceptance(source, record, files | {"package.xml": "changed"})
    assert len(calls) == 1
    with pytest.raises(ValueError, match="different model"):
        ros2_runtime.verify_ros2_runtime_acceptance(model(), record, files)


def test_cli_verifies_actual_generated_package(tmp_path):
    import json
    import subprocess
    import sys

    def cli(*args):
        return subprocess.run([sys.executable, "-m", "stacc.backends", *map(str, args)],
                              capture_output=True, text=True)

    source = FIX / "interfaces.rss"
    package = tmp_path / "package"
    generated = cli("ros2-interfaces", source, package, "--package", "offline_interfaces",
                    "--maintainer", "Offline acceptance", "--email", "offline@example.com",
                    "--license", "Apache-2.0")
    assert generated.returncode == 0, generated.stdout
    accepted = cli("accept", "ros2-interfaces-offline", source)
    assert accepted.returncode == 0, accepted.stdout
    record = tmp_path / "record.json"
    record.write_text(accepted.stdout)
    assert cli("verify", source, record, package).returncode == 0
    (package / "package.xml").write_text("<package/>")
    failed = cli("verify", source, record, package)
    assert failed.returncode == 1 and json.loads(failed.stdout)["status"] == "failed"


@pytest.mark.parametrize("entry", __import__("json").loads(
    (FIX / "acceptance_records.json").read_text())["records"], ids=lambda e: e["record"]["target"])
def test_recorded_target_artifacts_match_files_on_disk(tmp_path, entry):
    from stacc.converters.rss_compat import export_exchange, export_model, ros2_description

    record = entry["record"]
    source = model(entry["fixture"])
    target = record["target"]
    options = dict(maintainer="Offline acceptance", email="offline@example.com", license_id="Apache-2.0")
    if target.startswith("ros2-interfaces"):
        files, _ = generate_ros2_interfaces(source, package_name="offline_interfaces", **options)
    elif target.startswith("ros2-description"):
        files, _ = ros2_description(source, package_name="offline_description", allow_lossy=True, **options)
    elif record["adapter"] in {"urdf", "sdf"}:
        xml, _ = export_exchange(source, record["adapter"])
        files = {"description.xml": xml}
    else:
        if record["adapter"] == "usd":
            pytest.importorskip("pxr.Usd")
        xml, _ = export_model(source, record["adapter"], allow_lossy=True)
        files = {"description.xml": xml}
    for name, content in files.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")
    assert verify_artifact_digests(record, tmp_path)
