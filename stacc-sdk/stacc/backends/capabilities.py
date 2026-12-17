"""Machine-readable, versioned RSS adapter contracts and compatibility reports."""
from __future__ import annotations

import hashlib
import json
from dataclasses import asdict

from stacc.converters.rss_compat import assess_exchange, assess_model, capability_map, exchange_field_capabilities

PROFILE_VERSION = "1.1.0"
FORMATS = ("urdf", "sdf", "mjcf", "usd", "ros2")
ROS_INTERFACES = "ros2-interfaces"


def _contract(status, export, import_=None):
    return {"status": status, "export": export, "import": import_ or "No general native importer"}


def _scene_contracts(target):
    common = {
        "base": _contract("conditional", "Single fixed rooted tree"),
        "joint.type": _contract("conditional", "Fixed, revolute, continuous and prismatic"),
        "joint.axis": _contract("conditional", "Explicit unit axis in joint frame"),
        "joint.origin": _contract("supported", "Child zero pose relative to parent"),
        "link.inertia": _contract("supported", "Explicit positive-definite tensor and inertial pose"),
        "geometry.shape": _contract("conditional", "Box, sphere, cylinder or workspace-verified OBJ"),
        "geometry.material": _contract("conditional", "Named RGBA, metallic and roughness"),
        "frame": _contract("conditional", "Fixed frames relative to world, links, joints or frames"),
        "joint.limits.velocity": _contract("metadata_only", "Metadata only; not enforced"),
    }
    if target == "mjcf":
        common.update({"actuator": _contract("conditional", "Unit-ratio effort motor"),
                       "joint.dynamics": _contract("supported", "Damping and friction loss"),
                       "joint.limits.effort": _contract("supported", "Native force limits"),
                       "geometry.collision": _contract("conditional", "Mesh collision uses a convex hull")})
    elif target == "usd":
        common.update({"actuator": _contract("metadata_only", "Effort motor metadata only"),
                       "joint.dynamics": _contract("conditional", "Drive damping; friction metadata only"),
                       "joint.limits.effort": _contract("metadata_only", "Metadata only; not enforced")})
    else:
        common = {"base": _contract("conditional", "Fixed rooted tree"),
                  "joint.type": _contract("conditional", "Fixed, revolute, continuous and prismatic"),
                  "launch": _contract("supported", "Starts robot_state_publisher only"),
                  "actuator": _contract("metadata_only", "Transmission metadata; no controller or hardware"),
                  "sensor": _contract("unsupported", "Use ros2-interfaces for separate message schemas")}
    return common


def model_digest(model):
    """Digest the complete canonical record, including source provenance."""
    data = json.dumps(model.to_dict(), sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def backend_manifest(target):
    """Return a fresh JSON-ready manifest for a named adapter profile."""
    if target in FORMATS:
        features = capability_map(target)
        scope = "rigid-tree-description-exchange"
        availability = "conditional"
        constraints = [
            "RSS 2.0 rooted rigid tree with explicit physical fields required by the profile",
            "Only declared profile fields are mapped; assess each model before export",
            "Asset-backed geometry requires a verified workspace where supported",
            "Format exchange does not establish simulator or hardware support",
        ]
        if target == "usd":
            constraints.append("OpenUSD Python bindings are required for scene exchange")
        field_contracts = _scene_contracts(target)
        if target in {"urdf", "sdf"}:
            scope = "portable-description-exchange"
            features.update(frames="conditional", mesh_geometry="conditional",
                            effort_motor="conditional" if target == "urdf" else "unsupported",
                            sensors="conditional" if target == "sdf" else "unsupported")
            constraints = ["Strict portable import/export profile; unsupported fields produce errors",
                           "Mesh URIs and scales are exchanged without fetching assets",
                           "Format exchange does not establish simulator or hardware support"]
            field_contracts = exchange_field_capabilities(target)
    elif target == ROS_INTERFACES:
        field_contracts = {
            "command_interface": _contract("conditional", "Scalar joint position, velocity or effort in SI"),
            "state_interface": _contract("conditional", "Scalar joint position, velocity or effort in SI"),
            "interface.bounds": _contract("metadata_only", "Bounds recorded without runtime enforcement"),
            "sensor": _contract("conditional", "Known sensor kinds map to native ROS message fields"),
            "sensor.calibration": _contract("metadata_only", "Calibration and timing remain external"),
            "hardware": _contract("unsupported", "No hardware plugin or device bindings"),
        }
        features = {
            "joint_state_interfaces": "conditional", "joint_command_interfaces": "conditional",
            "sensor_interfaces": "conditional", "custom_message_package": "supported",
            "geometry": "out_of_scope", "dynamics": "out_of_scope", "constraints": "out_of_scope",
            "mobility": "out_of_scope", "soft_bodies": "out_of_scope", "assemblies": "out_of_scope",
            "hardware": "unsupported", "runtime_publishers": "unsupported",
        }
        scope = "interface-schema-only"
        availability = "conditional"
        constraints = [
            "Only explicit joint command/state interfaces are mapped",
            "Scalar revolute, continuous and prismatic joints only",
            "Known sensor kinds map to ROS message types; no driver is generated",
            "Geometry and physical model data remain in RSS",
        ]
    else:
        raise ValueError(f"unknown backend target {target!r}")
    return {
        "schema": "rss-backend-capabilities/2.0", "target": target,
        "adapter_version": PROFILE_VERSION, "rss_versions": ["2.0"],
        "scope": scope, "availability": availability, "features": features,
        "constraints": constraints, "verification": "requires_target_evidence", "hardware_acceptance": "unverified",
        "field_contracts": field_contracts,
    }


def backend_manifests():
    return [backend_manifest(target) for target in (*FORMATS, ROS_INTERFACES)]


def _observed_features(model):
    """Inventory declared features without projecting or validating the model."""
    found = {}

    def add(feature, path):
        found.setdefault(feature, set()).add(path)

    def walk(elements, parent=""):
        for element in elements:
            path = (parent + "/" if parent else "") + element.kind
            if element.name:
                path += "." + element.name
            kind = element.kind
            feature = {
                "link": "fixed_tree", "joint": "scalar_joints", "inertia": "mass_inertia",
                "visual": "primitive_geometry", "collision": "primitive_geometry",
                "frame": "frames", "actuator": "effort_motor", "material": "named_materials",
                "asset": "mesh_geometry", "mesh_asset": "mesh_geometry",
                "command_interface": "joint_command_interfaces", "state_interface": "joint_state_interfaces",
                "hardware_interface": "hardware", "robot_assembly": "assemblies",
                "soft_body": "soft_bodies", "deformable_body": "soft_bodies",
                "continuum_body": "soft_bodies", "flexible_body": "soft_bodies",
                "tendon_route": "soft_bodies", "reduced_order_model": "soft_bodies",
                "reduced_deformable": "soft_bodies",
                "hybrid_mode": "constraints", "mode_transition": "constraints",
                "modular_interface": "assemblies", "module_connection": "assemblies",
                "mobility_physics": "mobility", "rolling_contact": "mobility",
                "power_budget": "power", "power_load": "power",
                "power_cycle": "power", "power_interval": "power",
                "thermal_drive": "power", "drive_point": "power", "belt_route": "mobility",
                "compliant_attachment": "constraints", "attachment_sample": "constraints",
                "gear_train": "transmissions", "gear_stage": "transmissions",
                "design_profile": "design_intent",
                "controller_mapping": "controllers", "assembly": "assemblies",
                "fixture": "assemblies", "attachment": "assemblies", "end_effector": "assemblies",
            }.get(kind)
            if element in model.sensors:
                feature = "sensor_interfaces"
            elif element in model.mobility_systems:
                feature = "mobility"
            elif element in model.constraints:
                feature = "constraints"
            if kind in {"visual", "collision"}:
                shape = element.properties.get("shape")
                shape = getattr(shape, "value", shape)
                if shape in {"mesh", "convex_mesh"}:
                    feature = "mesh_geometry"
                if "color" in element.properties:
                    add("visual_color", path + "/color")
                if "material" in element.properties:
                    add("named_materials", path + "/material")
            if kind == "joint":
                for key, label in (("limits", "joint_limits"), ("max_velocity", "velocity_limits"),
                                   ("max_effort", "effort_limits"), ("damping", "joint_dynamics"),
                                   ("friction", "joint_dynamics")):
                    if key in element.properties:
                        add(label, path + "/" + key)
            if feature:
                add(feature, path)
            elif "::" in kind:
                add("extensions", path)
            walk(element.children, path)
    walk(model.elements)
    return found


def assess_backend(model, target, *, workspace=None):
    """Assess an already validated model. This function never changes validity."""
    manifest = backend_manifest(target)
    if target == ROS_INTERFACES:
        from stacc.backends.ros2_interfaces import assess_ros2_interfaces
        diagnostics = assess_ros2_interfaces(model)[1]
    else:
        report = assess_exchange(model, target) if target in {"urdf", "sdf"} else assess_model(model, target, workspace=workspace)
        diagnostics = [asdict(d) for d in report.diagnostics]
    errors = any(d["severity"] == "error" for d in diagnostics)
    warnings = any(d["severity"] == "warning" for d in diagnostics)
    observed = [
        {"feature": feature, "declared_capability": manifest["features"].get(
             "sensors" if feature == "sensor_interfaces" and target != ROS_INTERFACES else feature,
             "out_of_scope" if target == ROS_INTERFACES else "unspecified"),
         "paths": sorted(paths)}
        for feature, paths in sorted(_observed_features(model).items())
    ]
    for feature in observed:
        cap = feature["declared_capability"]
        feature["verification"] = ("unsupported" if cap == "unsupported" else
                                   "out_of_scope" if cap == "out_of_scope" else "unverified")
        feature["diagnostics"] = [d for d in diagnostics if any(
            d["path"] == path.split("/")[-1] or d["path"].startswith(path.split("/")[-1] + ".")
            for path in feature["paths"])]
    return {
        "schema": "rss-adapter-compatibility/2.0", "target": target,
        "adapter_version": manifest["adapter_version"], "scope": manifest["scope"],
        "rss_version": model.rss_version, "model_sha256": model_digest(model),
        "status": "unsupported" if errors else "conditional" if warnings else "compatible",
        "diagnostics": diagnostics, "hardware_acceptance": "unverified", "verification": "unverified",
        "observed_features": observed,
    }
