"""Offline checks for generated ROS 2 packages. Never imports or runs ROS nodes."""
from __future__ import annotations

import ast
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from stacc.backends.ros2_interfaces import PACKAGE, SENSOR_TYPES, assess_ros2_interfaces
from stacc.converters.rss_compat import project_model, read_exported

JOINT_MESSAGE_FIELDS = (
    "builtin_interfaces/Time stamp", "string joint", "string channel",
    "string quantity", "string unit", "float64 value",
)


def validate_ros2_package(files, model, *, kind):
    """Check generated package contents against the RSS model without loading ROS."""
    if kind not in {"interfaces", "description"}:
        raise ValueError("kind must be interfaces or description")
    checks, diagnostics = [], []

    def check(name, fn):
        try:
            fn()
            checks.append({"name": name, "passed": True})
        except (ValueError, KeyError, TypeError, AttributeError, SyntaxError, ET.ParseError) as exc:
            checks.append({"name": name, "passed": False})
            diagnostics.append({"code": "RSS-ROS2-PACKAGE", "severity": "error",
                                "path": name, "message": str(exc)})

    def require(condition, message):
        if not condition:
            raise ValueError(message)

    def package():
        root = ET.fromstring(files["package.xml"])
        require(root.tag == "package" and root.get("format") == "3", "expected package format 3")
        names = root.findall("name")
        require(len(names) == 1 and PACKAGE.fullmatch(names[0].text or ""), "invalid package name")
        require(bool(root.findtext("version")) and bool(root.findtext("license")), "missing version or license")
        require(root.find("maintainer") is not None and "@" in root.find("maintainer").get("email", ""),
                "invalid maintainer")
        require(root.findtext("export/build_type") == "ament_cmake", "expected ament_cmake build type")
        require("ament_cmake" in [x.text for x in root.findall("buildtool_depend")], "missing ament_cmake")
        return names[0].text, root

    identity = None
    try:
        identity = package()
        checks.append({"name": "package_xml", "passed": True})
    except (ValueError, KeyError, TypeError, AttributeError, ET.ParseError) as exc:
        checks.append({"name": "package_xml", "passed": False})
        diagnostics.append({"code": "RSS-ROS2-PACKAGE", "severity": "error",
                            "path": "package_xml", "message": str(exc)})

    def cmake():
        name, root = identity or (None, None)
        text = files["CMakeLists.txt"]
        commands = set(re.findall(r"\b([A-Za-z_][A-Za-z_0-9]*)\s*\(", text))
        require(commands <= {"cmake_minimum_required", "project", "find_package", "rosidl_generate_interfaces",
                             "ament_export_dependencies", "install", "ament_package"},
                "unexpected CMake command")
        require(name and re.search(r"\bproject\(\s*" + re.escape(name) + r"\s*\)", text), "project name mismatch")
        require("find_package(ament_cmake REQUIRED)" in text and "ament_package()" in text, "missing ament configuration")
        deps = {x.text for tag in ("depend", "buildtool_depend", "exec_depend") for x in root.findall(tag)}
        for dep in re.findall(r"find_package\(\s*([a-zA-Z0-9_]+)\s+REQUIRED\s*\)", text):
            require(dep in deps, f"find_package({dep}) lacks package.xml dependency")
        if kind == "interfaces":
            require("rosidl_generate_interfaces" in text, "missing rosidl generation")
            require(root.findtext("member_of_group") == "rosidl_interface_packages", "missing interface group")
            require("install(FILES rss_mappings.json" in text, "mapping file is not installed")
            listed = set(re.findall(r'"(msg/[^"]+\.msg)"', text))
            actual = {p for p in files if p.startswith("msg/") and p.endswith(".msg")}
            require(listed == actual and bool(actual), "CMake message list differs from files")
            for path in actual:
                for dep in re.findall(r"\b([a-z_][a-z0-9_]*)/[A-Za-z][A-Za-z0-9_]*", files[path]):
                    require(dep in deps and f"find_package({dep} REQUIRED)" in text, f"missing message dependency {dep}")
        else:
            require("install(DIRECTORY urdf launch" in text, "description and launch must be installed")
    check("ament_cmake_contract", cmake)

    def interfaces():
        require(identity is not None, "invalid package identity")
        name = identity[0]
        mapping = json.loads(files["rss_mappings.json"])
        require(mapping.get("schema") == "rss-ros2-mappings/1.0", "unexpected mapping schema")
        from stacc.backends.capabilities import model_digest
        require(mapping.get("model_sha256") == model_digest(model), "model digest mismatch")
        require(mapping.get("package") == name, "mapping package mismatch")
        expected, issues = assess_ros2_interfaces(model)
        require(not any(d["severity"] == "error" for d in issues), "RSS interface mapping has errors")
        require(mapping.get("joint_channels") == [dict(c, message=name + "/msg/JointChannel")
                                                  for c in expected["joint_channels"]], "joint channel mapping mismatch")
        require(mapping.get("sensors") == [dict(s, message=name + "/msg/" + s["message"])
                                            for s in expected["sensors"]], "sensor mapping mismatch")
        require(tuple(line.strip() for line in files["msg/JointChannel.msg"].splitlines()
                      if line.strip() and not line.lstrip().startswith("#")) == JOINT_MESSAGE_FIELDS,
                "joint message fields differ from contract")
        for sensor in mapping["sensors"]:
            require(SENSOR_TYPES.get(sensor["kind"]) == sensor["sample_type"], "sensor type mismatch")
            path = "msg/" + sensor["message"].split("/")[-1] + ".msg"
            fields = [line.strip() for line in files[path].splitlines() if line.strip() and not line.lstrip().startswith("#")]
            require(fields == [sensor["sample_type"] + " sample"], f"invalid sensor message {path}")
        expected_files = {"package.xml", "CMakeLists.txt", "rss_mappings.json", "msg/JointChannel.msg"}
        expected_files.update("msg/" + s["message"].split("/")[-1] + ".msg" for s in mapping["sensors"])
        require(set(files) == expected_files, "unexpected or missing interface package files")
    if kind == "interfaces":
        check("joint_and_sensor_mappings", interfaces)
    else:
        def description():
            root = ET.fromstring(files["urdf/robot.urdf"])
            require(root.tag == "robot" and root.get("name") == model.name, "URDF robot identity mismatch")
            require(not root.findall(".//ros2_control"), "hardware control is outside the description contract")
            joints = {j.get("name"): j.get("type") for j in root.findall("joint") if j.get("name") != "__rss_root"}
            require(joints == {j.name: j.joint_type for j in model.joints}, "URDF joint names or types differ from RSS")
            restored = read_exported(files["urdf/robot.urdf"], "ros2")
            expected, _ = project_model(model, "ros2", allow_lossy=True)
            require(restored == expected, "URDF physical fields differ from the RSS model")
        check("description_urdf", description)

        def launch():
            tree = ast.parse(files["launch/display.launch.py"])
            compile(tree, "display.launch.py", "exec")
            funcs = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "generate_launch_description"]
            require(len(funcs) == 1, "missing launch entry point")
            calls = [n for n in ast.walk(funcs[0]) if isinstance(n, ast.Call)]
            named = lambda n, s: isinstance(n.func, ast.Name) and n.func.id == s
            nodes = [n for n in calls if named(n, "Node")]
            require(len(nodes) == 1 and any(named(n, "LaunchDescription") for n in calls), "expected one state publisher launch")
            kw = {k.arg: k.value for k in nodes[0].keywords}
            for key in ("package", "executable"):
                require(isinstance(kw.get(key), ast.Constant) and kw[key].value == "robot_state_publisher",
                        f"invalid launch {key}")
            require(any(isinstance(n.func, ast.Attribute) and n.func.attr == "read_text" for n in calls),
                    "launch must read the installed URDF")
            strings = {n.value for n in ast.walk(funcs[0]) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
            require(identity is not None and {identity[0], "urdf", "robot.urdf", "robot_description"} <= strings,
                    "launch package, URDF path or parameter is incorrect")
            deps = {x.text for tag in ("depend", "exec_depend") for x in identity[1].findall(tag)}
            require({"robot_state_publisher", "launch", "launch_ros", "ament_index_python"} <= deps,
                    "missing launch dependencies")
            expected = f'''from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    path = Path(get_package_share_directory({identity[0]!r})) / "urdf" / "robot.urdf"
    return LaunchDescription([Node(package="robot_state_publisher", executable="robot_state_publisher",
                                   parameters=[{{"robot_description": path.read_text()}}])])
'''
            require(ast.dump(tree) == ast.dump(ast.parse(expected)), "unexpected launch code")
            require(set(files) == {"package.xml", "CMakeLists.txt", "urdf/robot.urdf", "launch/display.launch.py"},
                    "unexpected or missing description package files")
        check("launch_syntax_and_contract", launch)
    return {"schema": "rss-ros2-offline-validation/1.0", "kind": kind,
            "status": "passed" if not diagnostics else "failed", "checks": checks, "diagnostics": diagnostics,
            "ros_runtime": "unverified", "hardware": "unverified"}


def _configure_generated_cmake(files):
    """Configure generator-owned files against local ament/rosidl stubs. Never builds or runs ROS."""
    executable = shutil.which("cmake")
    if not executable:
        raise FileNotFoundError("cmake is unavailable")
    version = subprocess.run([executable, "--version"], check=True, capture_output=True, text=True).stdout.splitlines()[0]
    root = ET.fromstring(files["package.xml"])
    deps = {x.text for tag in ("depend", "buildtool_depend", "exec_depend") for x in root.findall(tag)}
    with tempfile.TemporaryDirectory(prefix="rss-ros2-cmake-") as tmp:
        base = Path(tmp)
        src, prefix = base / "src", base / "prefix"
        src.mkdir()
        for name, content in files.items():
            path = src / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content)
        for dep in deps | {"rosidl_default_generators"}:
            if not re.fullmatch(r"[a-z][a-z0-9_]*", dep or ""):
                raise ValueError("invalid dependency name")
            directory = prefix / "lib" / "cmake" / dep
            directory.mkdir(parents=True)
            stub = ""
            if dep == "ament_cmake":
                stub = "function(ament_package)\nendfunction()\nfunction(ament_export_dependencies)\nendfunction()\n"
            if dep == "rosidl_default_generators":
                stub = ('function(rosidl_generate_interfaces target)\n'
                        '  foreach(arg IN LISTS ARGN)\n'
                        '    if(arg MATCHES "^msg/" AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${arg}")\n'
                        '      message(FATAL_ERROR "Missing message ${arg}")\n'
                        '    endif()\n'
                        '  endforeach()\nendfunction()\n')
            (directory / (dep + "Config.cmake")).write_text(stub)
        result = subprocess.run([executable, "-S", str(src), "-B", str(base / "build"),
                                 "-DCMAKE_PREFIX_PATH=" + str(prefix)],
                                capture_output=True, text=True, timeout=60)
        if result.returncode:
            raise ValueError("stub CMake configure failed: " + result.stderr[-1500:])
    return version
