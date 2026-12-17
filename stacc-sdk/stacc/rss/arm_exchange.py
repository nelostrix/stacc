"""Checked interchange for self-contained box-link RSS arm experiments.

URDF carries the standard rigid-body description. Keep RIR alongside it for
world placement, flange coordinates and the original appearance metadata.
"""
from copy import deepcopy
import json
import math

from stacc.converters.urdf_mjcf_usd import ModelTranspiler
from stacc.core.rir import RIR_VERSION, rir_from_dict, robot_to_rir
from stacc.core.urdf_parser import load_urdf_string
from stacc.rss import compile_document, parse
from stacc.rss.ast_nodes import NumberValue


def _number(value, field, units):
    if (not isinstance(value, NumberValue) or value.unit not in units
            or not math.isfinite(value.value) or value.value <= 0):
        raise ValueError(f"{field} requires a positive value with units {units}")
    return value.value


def _check_source(doc):
    if len(doc.robots) != 1 or doc.components:
        raise ValueError("Use one self-contained RSS arm without library components")
    root = doc.robots[0].block
    if root.uses or root.properties or root.var_decls:
        raise ValueError("Only inline body, arm and optional gripper blocks are supported")
    names = [block.name for block in root.children]
    if names not in (["body", "arm"], ["body", "arm", "gripper"]):
        raise ValueError("Expected a body, one arm and an optional gripper, in order")
    fields = {
        "body": {"shape", "dimensions", "mass", "material", "color"},
        "arm": {"joints", "reach", "mass", "actuator"},
        "gripper": {"type", "fingers", "mass"},
    }
    for block in root.children:
        props = block.properties
        extra = props.keys() - fields[block.name]
        if block.uses or block.children or block.var_decls or extra:
            raise ValueError(f"Unsupported nested block, reference or field in {block.name} {sorted(extra)}")
        if "mass" in props:
            _number(props["mass"], block.name + ".mass", ("kg", "g"))
        if block.name == "body":
            if props.get("shape", "box") != "box":
                raise ValueError("body.shape must be box")
            if "dimensions" in props:
                if not isinstance(props["dimensions"], list) or len(props["dimensions"]) != 3:
                    raise ValueError("body.dimensions requires three lengths")
                for value in props["dimensions"]:
                    _number(value, "body.dimensions", ("m", "cm", "mm"))
        elif block.name == "arm":
            count = _number(props.get("joints"), "arm.joints", (None,))
            if int(count) != count or count + ("gripper" in names) > 16:
                raise ValueError("arm.joints must be integral, at most 16 joints including the gripper")
            _number(props.get("reach"), "arm.reach", ("m", "cm", "mm"))
            if props.get("actuator", "servo") != "servo":
                raise ValueError("Only the reference servo arm is supported")
        elif (props.get("type", "parallel") != "parallel"
              or ("fingers" in props and _number(props["fingers"], "gripper.fingers", (None,)) != 2)):
            raise ValueError("Only the two-finger parallel gripper placeholder is supported")


def _standard_fields(rir):
    result = deepcopy(rir)
    for key in ("spawn_height_m", "rss_flange"):
        result.pop(key, None)
    for link in result["links"].values():
        for kind in ("visual", "collision"):
            geometry = link[kind]
            for key in ("metallic", "roughness", "emission", "material_name"):
                geometry.pop(key, None)
            if kind == "collision":
                geometry.pop("color", None)
    for edge in result["connections"]:
        if edge["offset"] is not None:
            edge["joint"]["origin"][:3] = edge["offset"]
    return result


def exchange(source: str) -> dict:
    """Compile and independently reimport the two serializations before export."""
    doc = parse(source)
    _check_source(doc)
    robot = compile_document(doc, search_paths=[])
    if robot.rss_warnings:
        raise ValueError("Resolve RSS warnings before export " + str(robot.rss_warnings))
    rir = json.loads(json.dumps(robot_to_rir(robot), allow_nan=False))
    if (rir["rir_version"] != RIR_VERSION or not rir["fixed_base"]
            or not rir.get("rss_flange") or "spawn_height_m" not in rir
            or rir["sensors"] or rir["actuators"]):
        raise ValueError("Expected a fixed arm with a flange and no attached devices")
    restored = rir_from_dict(rir)
    if robot_to_rir(restored) != rir:
        raise ValueError("RIR round trip changed the compiled arm")
    urdf = ModelTranspiler.robot_to_urdf(restored)
    parsed = robot_to_rir(load_urdf_string(urdf))
    if _standard_fields(parsed) != _standard_fields(rir):
        raise ValueError("URDF round trip changed arm geometry, dynamics or joint placement")
    return {"rir": rir, "urdf": urdf}


def export_experiment(source, conditions=None):
    """Emit the exact physics input rebuilt from the saved RIR, including fixtures."""
    import platform
    from stacc.sim.arm_reach import apply_conditions
    from stacc.sim.engine import SimulationConfig
    from stacc.sim.mjcf_builder import robot_to_mjcf

    pair = exchange(source)
    # Preserve integer vs floating-point spelling through non-Python clients.
    rir = json.dumps(pair["rir"], indent=2, allow_nan=False) + "\n"
    restored = rir_from_dict(json.loads(rir))
    config = SimulationConfig(duration=2.0, timestep=0.001, headless=True, physics_engine="mujoco")
    xml = apply_conditions(robot_to_mjcf(restored, config), conditions)
    return {"name": restored.name, "rir": rir, "urdf": pair["urdf"],
            "mjcf": xml, "python": platform.python_version()}


if __name__ == "__main__":
    import sys

    request = json.loads(sys.stdin.buffer.read())
    print(json.dumps(export_experiment(request["source"], request.get("conditions")), allow_nan=False))
