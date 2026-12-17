"""Offline ROS 2 interface package generation from validated RSS models.

These are message schemas and logical topic mappings. No publisher, controller,
hardware plugin, bus address or device configuration is generated.
"""
from __future__ import annotations

import json
import math
import re
import xml.etree.ElementTree as ET

from stacc.rss.model import Symbol
from stacc.rss.units import (
    ANGLE, ANGULAR_SPEED, FORCE, LENGTH, LINEAR_SPEED, TORQUE, Quantity, UNIT_DEFINITIONS,
)

SENSOR_TYPES = {
    "camera": "sensor_msgs/Image", "depth_camera": "sensor_msgs/Image",
    "imu": "sensor_msgs/Imu", "lidar": "sensor_msgs/PointCloud2",
    "gps": "sensor_msgs/NavSatFix", "gnss": "sensor_msgs/NavSatFix",
    "force_torque_sensor": "geometry_msgs/WrenchStamped",
    "proximity_sensor": "sensor_msgs/Range",
}
JOINT_TYPES = {
    "revolute": {"position": (ANGLE, "rad"), "velocity": (ANGULAR_SPEED, "rad/s"), "effort": (TORQUE, "Nm")},
    "continuous": {"position": (ANGLE, "rad"), "velocity": (ANGULAR_SPEED, "rad/s"), "effort": (TORQUE, "Nm")},
    "prismatic": {"position": (LENGTH, "m"), "velocity": (LINEAR_SPEED, "m/s"), "effort": (FORCE, "N")},
}
IDENTIFIER = re.compile(r"[A-Za-z_][A-Za-z0-9_]*\Z")
PACKAGE = re.compile(r"[a-z][a-z0-9_]*\Z")


def _text(value):
    return value.value if isinstance(value, Symbol) else value if isinstance(value, str) else None


def _diagnostic(element, code, message, key=None, severity="error"):
    span = element.property_spans.get(key, element.span) if element else None
    return {"code": code, "severity": severity,
            "path": f"{element.kind}.{element.name}" if element else "robot",
            "message": message, "file": span.source_name if span else None,
            "line": span.start_line if span else None, "col": span.start_col if span else None}


def _message_name(name):
    return "Sensor" + "".join(part[:1].upper() + part[1:] for part in name.split("_") if part) + "Sample"


def assess_ros2_interfaces(model):
    """Return logical mappings and diagnostics without modifying the model."""
    diagnostics, joints, sensors = [], [], []
    if model.rss_version != "2.0":
        diagnostics.append(_diagnostic(None, "RSS-ROS2-VERSION", "Interface generation requires RSS 2.0"))
        return {"joint_channels": [], "sensors": []}, diagnostics
    joint_types = {j.name: j.joint_type for j in model.joints}
    topics, messages = set(), set()

    def reserve(element, topic, message=None):
        if topic in topics or message and message in messages:
            diagnostics.append(_diagnostic(element, "RSS-ROS2-COLLISION", "ROS topic or message name is ambiguous"))
            return False
        topics.add(topic)
        if message:
            messages.add(message)
        return True

    for interface in model.interfaces:
        if interface.kind not in {"command_interface", "state_interface"}:
            if interface.kind == "hardware_interface":
                diagnostics.append(_diagnostic(interface, "RSS-ROS2-HARDWARE-EXTERNAL",
                    "Hardware bindings are excluded from the portable interface package", severity="warning"))
            else:
                diagnostics.append(_diagnostic(interface, "RSS-ROS2-INTERFACE",
                    "Untyped interface has no ROS mapping; declare a command_interface or state_interface"))
            continue
        p = interface.properties
        joint, quantity, unit = (_text(p.get(key)) for key in ("joint", "type", "unit"))
        channel = _text(p.get("channel")) or quantity
        if not joint or not quantity or not unit or not channel:
            diagnostics.append(_diagnostic(interface, "RSS-ROS2-INTERFACE",
                "Only explicit joint position, velocity and effort interfaces are mapped"))
            continue
        coordinate = JOINT_TYPES.get(joint_types.get(joint), {}).get(quantity)
        definition = UNIT_DEFINITIONS.get(unit)
        if not coordinate or not definition or definition.dimension != coordinate[0]:
            diagnostics.append(_diagnostic(interface, "RSS-ROS2-COORDINATE",
                f"Unsupported joint coordinate or unit for {joint!r}: {quantity!r}, {unit!r}", "unit"))
            continue
        if not all(IDENTIFIER.fullmatch(v) for v in (joint, channel)):
            diagnostics.append(_diagnostic(interface, "RSS-ROS2-NAME", "Joint and channel must be ROS name segments"))
            continue
        mode = "command" if interface.kind == "command_interface" else "state"
        topic = f"joints/{joint}/{channel}/{mode}"
        if not reserve(interface, topic):
            continue
        bounds = {}
        for key in ("min", "max"):
            value = p.get(key)
            if isinstance(value, Quantity):
                bounds[key + "_si"] = value.magnitude
        joints.append({"interface": interface.name, "joint": joint, "channel": channel, "mode": mode,
                       "quantity": quantity, "source_unit": unit, "si_unit": coordinate[1],
                       "scale_to_si": definition.scale_to_si, "offset_to_si": definition.offset_to_si,
                       "topic": topic, "message": "JointChannel", **bounds})
        external = sorted(set(p) - {"joint", "type", "unit", "channel", "min", "max"})
        if external or interface.children:
            diagnostics.append(_diagnostic(interface, "RSS-ROS2-BINDING",
                "Unmapped interface fields or children remain external: " + ", ".join(external + [c.kind for c in interface.children]),
                severity="warning"))
        if bounds:
            diagnostics.append(_diagnostic(interface, "RSS-ROS2-LIMIT-METADATA",
                "Channel bounds are metadata and are not enforced by generated messages", severity="warning"))

    for sensor in model.sensors:
        p = sensor.properties
        kind = _text(p.get("type")) if sensor.kind == "sensor" else sensor.kind
        if sensor.kind != "sensor" and "type" in p and _text(p["type"]) != kind:
            diagnostics.append(_diagnostic(sensor, "RSS-ROS2-SENSOR",
                "Sensor block kind and declared type disagree", "type"))
            continue
        frame = _text(p.get("frame")) or _text(p.get("mount"))
        ros_type = SENSOR_TYPES.get(kind)
        if not ros_type:
            diagnostics.append(_diagnostic(sensor, "RSS-ROS2-SENSOR",
                f"No ROS message mapping for sensor kind {kind!r}", "type"))
            continue
        if not sensor.name or not IDENTIFIER.fullmatch(sensor.name) or not frame:
            diagnostics.append(_diagnostic(sensor, "RSS-ROS2-NAME", "Sensor requires a ROS identifier and mount frame"))
            continue
        name = _message_name(sensor.name)
        topic = f"sensors/{sensor.name}/sample"
        if not reserve(sensor, topic, name):
            continue
        sensors.append({"sensor": sensor.name, "kind": kind, "frame": frame,
                        "topic": topic, "message": name, "sample_type": ros_type})
        diagnostics.append(_diagnostic(sensor, "RSS-ROS2-SENSOR-RUNTIME",
            "Message schema only; sensor encoding, calibration, timing and publication remain external",
            severity="warning"))
        extra = sorted(set(p) - {"type", "frame", "mount"}) + [c.kind for c in sensor.children]
        if extra:
            diagnostics.append(_diagnostic(sensor, "RSS-ROS2-SENSOR-METADATA",
                "Sensor fields remain in RSS and are not encoded in the message: " + ", ".join(extra),
                severity="warning"))
    if not joints and not sensors and not any(d["severity"] == "error" for d in diagnostics):
        diagnostics.append(_diagnostic(None, "RSS-ROS2-EMPTY", "No supported explicit interfaces or sensors to map"))
    return {"joint_channels": joints, "sensors": sensors}, diagnostics


def _package_files(mappings, package_name, maintainer, email, license_id):
    types = sorted({entry["sample_type"].split("/")[0] for entry in mappings["sensors"]})
    package = ET.Element("package", format="3")
    for tag, value in (("name", package_name), ("version", "1.0.0"),
                       ("description", "Generated RSS interface schemas")):
        ET.SubElement(package, tag).text = value
    ET.SubElement(package, "maintainer", email=email).text = maintainer
    ET.SubElement(package, "license").text = license_id
    for tag, deps in (("buildtool_depend", ["ament_cmake", "rosidl_default_generators"]),
                      ("depend", ["builtin_interfaces", *types]),
                      ("exec_depend", ["rosidl_default_runtime"]),
                      ("member_of_group", ["rosidl_interface_packages"])):
        for dep in deps:
            ET.SubElement(package, tag).text = dep
    ET.SubElement(ET.SubElement(package, "export"), "build_type").text = "ament_cmake"
    files = {"package.xml": ET.tostring(package, encoding="unicode") + "\n"}
    messages = ["msg/JointChannel.msg"]
    files[messages[0]] = ("# Scalar joint channel. Value is in the SI unit identified by unit.\n"
                          "builtin_interfaces/Time stamp\nstring joint\nstring channel\n"
                          "string quantity\nstring unit\nfloat64 value\n")
    for sensor in mappings["sensors"]:
        path = "msg/" + sensor["message"] + ".msg"
        messages.append(path)
        files[path] = "# Native sample; its header identifies the measurement frame.\n" + sensor["sample_type"] + " sample\n"
        sensor["message"] = package_name + "/msg/" + sensor["message"]
    for channel in mappings["joint_channels"]:
        channel["message"] = package_name + "/msg/JointChannel"
    quoted = "\n".join(f'  "{path}"' for path in messages)
    dependencies = " ".join(["builtin_interfaces", *types])
    finds = "".join(f"find_package({dep} REQUIRED)\n" for dep in ["builtin_interfaces", *types])
    files["CMakeLists.txt"] = (
        f"cmake_minimum_required(VERSION 3.8)\nproject({package_name})\n"
        "find_package(ament_cmake REQUIRED)\nfind_package(rosidl_default_generators REQUIRED)\n"
        + finds + f"rosidl_generate_interfaces(${{PROJECT_NAME}}\n{quoted}\n  DEPENDENCIES {dependencies}\n)\n"
        "ament_export_dependencies(rosidl_default_runtime)\nament_package()\n")
    files["rss_mappings.json"] = json.dumps({"schema": "rss-ros2-mappings/1.0",
                                             "package": package_name, **mappings}, indent=2, sort_keys=True) + "\n"
    files["CMakeLists.txt"] = files["CMakeLists.txt"].replace(
        "ament_package()", "install(FILES rss_mappings.json DESTINATION share/${PROJECT_NAME})\nament_package()")
    return files


def generate_ros2_interfaces(model, *, package_name, maintainer, email, license_id, allow_partial=False):
    """Return package files and diagnostics. Errors require explicit partial opt-in."""
    if not isinstance(package_name, str) or not PACKAGE.fullmatch(package_name):
        raise ValueError("package_name must be a lowercase ROS package identifier")
    if not all(isinstance(v, str) and v.strip() for v in (maintainer, email, license_id)) or "@" not in email:
        raise ValueError("maintainer, email and license_id are required")
    mappings, diagnostics = assess_ros2_interfaces(model)
    if any(d["severity"] == "error" for d in diagnostics) and not allow_partial:
        raise ValueError("ROS 2 interface mapping failed: " + "; ".join(d["message"] for d in diagnostics if d["severity"] == "error"))
    if model.rss_version != "2.0":
        raise ValueError("ROS 2 interface generation requires RSS 2.0")
    files = _package_files(mappings, package_name, maintainer, email, license_id)
    from stacc.backends.capabilities import PROFILE_VERSION, model_digest
    mapping = json.loads(files["rss_mappings.json"])
    mapping.update(adapter_version=PROFILE_VERSION, model_sha256=model_digest(model),
                   scope="interface-schema-only",
                   status="partial" if any(d["severity"] == "error" for d in diagnostics) else
                          "conditional" if diagnostics else "compatible",
                   diagnostics=[{k: d[k] for k in ("code", "severity", "path", "message")}
                                for d in diagnostics])
    files["rss_mappings.json"] = json.dumps(mapping, indent=2, sort_keys=True, allow_nan=False) + "\n"
    return files, diagnostics


def to_si(value, unit):
    """Convert a finite scalar from a declared RSS unit to SI."""
    if not math.isfinite(value) or unit not in UNIT_DEFINITIONS:
        raise ValueError("expected a finite value and registered unit")
    definition = UNIT_DEFINITIONS[unit]
    return value * definition.scale_to_si + definition.offset_to_si
