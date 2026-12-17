"""Independent offline ROS package and target evidence checks."""
import json
from pathlib import Path
import shutil

import pytest

from stacc.backends import (
    acceptance_targets, assess_backend, generate_ros2_interfaces, run_offline_acceptance,
    validate_ros2_package,
    verify_acceptance_record,
)
from stacc.converters.rss_compat import ros2_description
from stacc.rss import build_model, parse

FIX = Path(__file__).parent / "fixtures/rss_backend"
OPTIONS = dict(package_name="test_robot", maintainer="Robot Team",
               email="team@example.com", license_id="Apache-2.0")


def model(name):
    return build_model(parse((FIX / name).read_text()))


def test_interface_validation_detects_mutated_messages_mapping_and_dependencies():
    source = model("interfaces.rss")
    files, _ = generate_ros2_interfaces(source, **OPTIONS)
    assert validate_ros2_package(files, source, kind="interfaces")["status"] == "passed"
    altered = dict(files)
    altered["msg/JointChannel.msg"] = altered["msg/JointChannel.msg"].replace("float64 value", "string value")
    assert validate_ros2_package(altered, source, kind="interfaces")["status"] == "failed"
    altered = dict(files)
    mapping = json.loads(altered["rss_mappings.json"])
    mapping["joint_channels"][0]["si_unit"] = "m"
    altered["rss_mappings.json"] = json.dumps(mapping)
    report = validate_ros2_package(altered, source, kind="interfaces")
    assert report["diagnostics"][0]["code"] == "RSS-ROS2-PACKAGE"
    altered = dict(files)
    altered["package.xml"] = altered["package.xml"].replace("<depend>sensor_msgs</depend>", "")
    assert validate_ros2_package(altered, source, kind="interfaces")["status"] == "failed"


def test_description_launch_is_parsed_without_executing():
    source = model("rigid.rss")
    files, _ = ros2_description(source, **OPTIONS)
    assert validate_ros2_package(files, source, kind="description")["status"] == "passed"
    altered = dict(files)
    altered["launch/display.launch.py"] = altered["launch/display.launch.py"].replace(
        'executable="robot_state_publisher"', 'executable="controller_manager"')
    assert validate_ros2_package(altered, source, kind="description")["status"] == "failed"
    altered["launch/display.launch.py"] = "def invalid("
    assert validate_ros2_package(altered, source, kind="description")["status"] == "failed"
    altered["launch/display.launch.py"] = files["launch/display.launch.py"] + "\nprint('unexpected')\n"
    assert validate_ros2_package(altered, source, kind="description")["status"] == "failed"
    changed = build_model(parse((FIX / "rigid.rss").read_text().replace("mass: 2kg", "mass: 3kg")))
    altered = dict(files)
    altered["urdf/robot.urdf"] = ros2_description(changed, **OPTIONS)[0]["urdf/robot.urdf"]
    assert validate_ros2_package(altered, source, kind="description")["status"] == "failed"


def test_target_status_distinguishes_offline_runtime_and_hardware():
    source = model("interfaces.rss")
    targets = {t["target"]: t for t in acceptance_targets()}
    assert targets["ros2-humble-runtime"]["verification"] == "unverified"
    assert targets["ros2-control-hardware"]["verification"] == "unsupported"
    offline = run_offline_acceptance(source, "ros2-interfaces-offline")
    assert offline["verification"] == "verified" and offline["scope"] == "offline"
    for target, status in (("ros2-humble-runtime", "unverified"), ("ros2-control-hardware", "unsupported")):
        record = run_offline_acceptance(source, target)
        assert record["status"] == record["verification"] == status
        assert not record["checks"] and not record["artifacts_sha256"]
        assert record["hardware_acceptance"] == "unverified"
    assert assess_backend(source, "ros2-interfaces")["verification"] == "unverified"
    assert verify_acceptance_record(source, offline)
    with pytest.raises(ValueError, match="differs"):
        verify_acceptance_record(source, offline | {"artifacts_sha256": {}})


@pytest.mark.parametrize(("fixture", "target"), [
    ("interfaces.rss", "ros2-interfaces-cmake-offline"),
    ("rigid.rss", "ros2-description-cmake-offline"),
])
def test_cmake_stub_configure(fixture, target):
    if not shutil.which("cmake"):
        pytest.skip("cmake unavailable")
    record = run_offline_acceptance(model(fixture), target)
    assert record["status"] == "passed", record["checks"]
    assert record["runtime"]["cmake"].startswith("cmake version ")
    assert record["hardware_acceptance"] == "unverified"


def test_missing_cmake_is_unverified(monkeypatch):
    monkeypatch.setattr("stacc.backends.ros2_validation.shutil.which", lambda _: None)
    record = run_offline_acceptance(model("interfaces.rss"), "ros2-interfaces-cmake-offline")
    assert record["status"] == record["verification"] == "unverified"
    assert record["checks"][-1]["passed"] is False
