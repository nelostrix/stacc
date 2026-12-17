"""Offline backend contracts never participate in RSS language validation."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from stacc.backends import (
    assess_backend, backend_manifest, backend_manifests, generate_ros2_interfaces, run_offline_acceptance,
)
from stacc.backends.ros2_interfaces import to_si
from stacc.rss import RobotModel, build_model, parse

FIXTURES = Path(__file__).parent / "fixtures" / "rss_backend"
OPTIONS = dict(package_name="instrumented_interfaces", maintainer="Robot Team",
               email="robot@example.com", license_id="Apache-2.0")


def model(source=None):
    return build_model(parse(source or (FIXTURES / "interfaces.rss").read_text()))


def test_manifests_are_versioned_and_independent():
    manifests = backend_manifests()
    assert len({m["target"] for m in manifests}) == len(manifests)
    assert all(m["schema"] == "rss-backend-capabilities/2.0" for m in manifests)
    assert all(m["hardware_acceptance"] == "unverified" for m in manifests)
    manifest = backend_manifest("ros2-interfaces")
    manifest["features"].clear()
    assert backend_manifest("ros2-interfaces")["features"]["hardware"] == "unsupported"
    json.dumps(manifests, allow_nan=False)
    with pytest.raises(ValueError):
        backend_manifest("unknown")


def test_joint_and_sensor_package_contract():
    source = model()
    files, diagnostics = generate_ros2_interfaces(source, **OPTIONS)
    assert all(d["severity"] == "warning" for d in diagnostics)
    manifest = json.loads(files["rss_mappings.json"])
    channels = {c["interface"]: c for c in manifest["joint_channels"]}
    assert channels["shoulder_command"]["mode"] == "command"
    assert channels["shoulder_command"]["si_unit"] == "rad"
    assert to_si(180, channels["shoulder_command"]["source_unit"]) == pytest.approx(3.141592653589793)
    assert channels["shoulder_state"]["si_unit"] == "rad/s"
    assert channels["slide_state"]["si_unit"] == "N"
    assert {s["sample_type"] for s in manifest["sensors"]} == {"sensor_msgs/Imu", "sensor_msgs/Image"}
    for s in manifest["sensors"]:
        assert s["sample_type"] + " sample" in files["msg/" + s["message"].split("/")[-1] + ".msg"]
    package = ET.fromstring(files["package.xml"])
    assert package.findtext("name") == OPTIONS["package_name"]
    assert "rosidl_generate_interfaces" in files["CMakeLists.txt"]
    assert "hardware" not in files["CMakeLists.txt"]
    assert "ros2_control" not in "".join(files.values())
    assert generate_ros2_interfaces(source, **OPTIONS)[0] == files


def test_valid_rss_can_be_unsupported_for_every_relevant_backend():
    source = (FIXTURES / "interfaces.rss").read_text().replace(
        "imu body_imu {", "sensor exotic { type: unknown_sensor; frame: base; }\n    imu body_imu {")
    valid = model(source)
    original = valid.to_dict()
    report = assess_backend(valid, "ros2-interfaces")
    assert report["status"] == "unsupported"
    assert any(d["code"] == "RSS-ROS2-SENSOR" for d in report["diagnostics"])
    with pytest.raises(ValueError, match="mapping failed"):
        generate_ros2_interfaces(valid, **OPTIONS)
    files, diagnostics = generate_ros2_interfaces(valid, **OPTIONS, allow_partial=True)
    assert any(d["severity"] == "error" for d in diagnostics)
    mapping = json.loads(files["rss_mappings.json"])
    assert len(mapping["sensors"]) == 2
    assert mapping["status"] == "partial"
    assert any(d["code"] == "RSS-ROS2-SENSOR" for d in mapping["diagnostics"])
    assert RobotModel.from_dict(original).to_dict() == original == valid.to_dict()


def test_named_offline_acceptance_is_scoped_and_reproducible():
    valid = model()
    record = run_offline_acceptance(valid, "ros2-interfaces-offline")
    assert record["status"] == "passed"
    assert record["scope"] == "offline" and record["hardware_acceptance"] == "unverified"
    assert record == run_offline_acceptance(valid, "ros2-interfaces-offline")
    assert record["artifacts_sha256"]["msg/JointChannel.msg"]
    with pytest.raises(ValueError):
        run_offline_acceptance(valid, "ros2-interfaces-offline", target_version="2.0.0")
    bad = model((FIXTURES / "interfaces.rss").read_text().replace(
        "imu body_imu {", "sensor exotic { type: unknown_sensor; frame: base; }\n    imu body_imu {"))
    assert run_offline_acceptance(bad, "ros2-interfaces-offline")["status"] == "unsupported"


def test_unsupported_joint_interface_and_name_collisions_are_diagnosed():
    source = (FIXTURES / "interfaces.rss").read_text().replace(
        "type: position; unit: deg; channel: position;", "type: current; unit: A; channel: current;")
    report = assess_backend(model(source), "ros2-interfaces")
    assert any(d["code"] == "RSS-ROS2-COORDINATE" for d in report["diagnostics"])
    # Two source names can normalize to the same generated message name.
    source = (FIXTURES / "interfaces.rss").read_text().replace("camera wrist_camera", "camera body_Imu")
    assert any(d["code"] == "RSS-ROS2-COLLISION" for d in assess_backend(model(source), "ros2-interfaces")["diagnostics"])


def test_package_identity_validation():
    with pytest.raises(ValueError):
        generate_ros2_interfaces(model(), **(OPTIONS | {"package_name": "../escape"}))


def test_external_target_configuration_stays_separate():
    from stacc.backends.target_config import ExternalTargetConfig

    config = {"schema": "rss-external-target/1.0", "target": "lab_arm",
              "controller_version": "2.1", "firmware_version": "3.4",
              "binding_refs": {"shoulder_command": "config://lab_arm/shoulder"}}
    assert ExternalTargetConfig.from_dict(config).to_dict() == config
    with pytest.raises(ValueError):
        ExternalTargetConfig.from_dict(config | {"address": "device"})
    with pytest.raises(ValueError):
        ExternalTargetConfig.from_dict(config | {"binding_refs": {"joint": "tcp://device"}})
    files, _ = generate_ros2_interfaces(model(), **OPTIONS)
    assert "config://lab_arm" not in "".join(files.values())


def test_language_validity_never_calls_an_adapter(monkeypatch):
    from stacc import backends
    from stacc.converters import rss_compat

    def forbidden(*args, **kwargs):
        raise AssertionError("language validation selected a backend")

    monkeypatch.setattr(backends, "assess_backend", forbidden)
    monkeypatch.setattr(rss_compat, "assess_model", forbidden)
    monkeypatch.setattr(rss_compat, "export_model", forbidden)
    source = '''rss_version: "2.0"; robot soft {
        link base { mass: 1kg; }
        material rubber { law: neo_hookean; density: 1000kg/m3; shear_modulus: 100kPa; bulk_modulus: 1MPa; }
        soft_body finger { frame: base; material: rubber;
            soft_segment segment { length: 20mm; radius: 3mm; }
        }
    }'''
    valid = model(source)
    record = valid.to_dict()
    assert RobotModel.from_dict(record).to_dict() == record
    monkeypatch.undo()
    for target in ("urdf", "sdf", "mjcf", "usd", "ros2", "ros2-interfaces"):
        assert assess_backend(valid, target)["status"] == "unsupported"
    assert valid.to_dict() == record


def test_checked_in_manifest_registry_matches_api():
    from stacc.backends import acceptance_targets, offline_targets

    snapshot = json.loads((Path(__file__).parents[1] / "docs/rss-backend-capabilities.json").read_text())
    assert snapshot["adapters"] == backend_manifests()
    assert snapshot["offline_targets"] == offline_targets()
    assert snapshot["acceptance_targets"] == acceptance_targets()
    assert backend_manifest("urdf")["field_contracts"]["frame"]["export"]


@pytest.mark.parametrize("entry", json.loads((FIXTURES / "acceptance_records.json").read_text())["records"],
                         ids=lambda e: e["record"]["target"])
def test_named_acceptance_evidence_replays(entry):
    saved = entry["record"]
    if saved["target"] == "mujoco-model-load-offline":
        module = pytest.importorskip("mujoco")
        if module.__version__ != saved["target_version"]:
            pytest.skip("pinned MuJoCo version is unavailable")
    if saved["target"] == "usd-scene-offline":
        usd = pytest.importorskip("pxr.Usd")
        if ".".join(map(str, usd.GetVersion())) != saved["runtime"]["openusd"]:
            pytest.skip("recorded OpenUSD version is unavailable")
    if "cmake" in saved["runtime"]:
        import shutil
        import subprocess
        cmake = shutil.which("cmake")
        if not cmake or subprocess.run([cmake, "--version"], capture_output=True, text=True).stdout.splitlines()[0] != saved["runtime"]["cmake"]:
            pytest.skip("recorded CMake version is unavailable")
    source = model((FIXTURES / entry["fixture"]).read_text())
    assert run_offline_acceptance(source, saved["target"]) == saved


def test_cli_package_generation_refuses_existing_output(tmp_path):
    import os
    import subprocess
    import sys

    output = tmp_path / "interfaces"
    args = [sys.executable, "-m", "stacc.backends", "ros2-interfaces",
            str(FIXTURES / "interfaces.rss"), str(output), "--package", "test_interfaces",
            "--maintainer", "Team", "--email", "team@example.com", "--license", "MIT"]
    env = os.environ.copy()
    first = subprocess.run(args, capture_output=True, text=True, env=env)
    assert first.returncode == 0, first.stderr
    assert (output / "msg/JointChannel.msg").is_file()
    assert json.loads((output / "rss_mappings.json").read_text())["scope"] == "interface-schema-only"
    second = subprocess.run(args, capture_output=True, text=True, env=env)
    assert second.returncode != 0
