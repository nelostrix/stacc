"""Warnings for known losses in the legacy Robot-based conversion paths."""
import warnings


class LegacyConversionWarning(UserWarning):
    """A legacy converter cannot preserve all declared model information."""


def _warn(format, features):
    if features:
        warnings.warn(
            f"Legacy {format} conversion cannot preserve: {', '.join(sorted(set(features)))}. "
            "Use stacc.converters.rss_compat for strict RSS exchange.",
            LegacyConversionWarning, stacklevel=3,
        )


def warn_legacy_export(robot, format):
    features = []
    if format == "USD":
        features.append("articulation, geometry, inertia, transforms and limits (preview dictionary only)")
    if getattr(robot, "frames", None): features.append("named frames")
    if getattr(robot, "sensors", None): features.append("sensors")
    if getattr(robot, "actuators", None): features.append("actuator interfaces")
    if getattr(robot, "end_effectors", None): features.append("end effectors")
    if format in ("URDF", "SDF") and not getattr(robot, "fixed_base", True):
        features.append("free base")
    if format in ("URDF", "SDF") and getattr(robot, "fixed_base", True):
        features.append("world anchoring")
    if format == "SDF":
        features.extend(f"{j.name} joint pose frame semantics" for j in robot.joints if any(j.origin))
        features.extend(f"{j.name} uses a nonstandard continuous joint type" for j in robot.joints if j.type == "continuous")
    for link in robot.links:
        for role in ("visual", "collision"):
            g = getattr(link, role, None)
            if not g: continue
            if getattr(g, "contype", None) is not None or getattr(g, "conaffinity", None) is not None:
                features.append(f"{link.name}.{role} collision filters")
            if format == "URDF" and getattr(g, "has_custom_material", False):
                features.append(f"{link.name}.{role} PBR material")
            if format == "SDF" and any((list(g.origin) + [0]*6)[3:6]):
                features.append(f"{link.name}.{role} rotation")
        if format == "SDF" and any(link.origin):
            features.append(f"{link.name} inertial pose")
    if format == "MJCF":
        features.extend(f"{j.name} velocity limit" for j in robot.joints if j.type != "fixed")
        for link in robot.links:
            visual, collision = getattr(link, "visual", None), getattr(link, "collision", None)
            if collision and (not visual or collision.to_dict() != visual.to_dict()):
                features.append(f"{link.name} separate collision geometry")
    _warn(format, features)


def warn_legacy_import(element, format):
    features = []
    if format == "URDF":
        for child in element:
            if child.tag not in {"link", "joint", "material"}:
                features.append(f"element {child.tag}")
        for tag in ("transmission", "gazebo", "ros2_control"):
            if element.find(tag) is not None: features.append(tag)
        for link in element.findall("link"):
            if link.find("inertial") is None:
                features.append("missing inertial data (legacy defaults are substituted)")
            for tag in ("visual", "collision"):
                if len(link.findall(tag)) > 1: features.append(f"multiple {tag} elements")
                for geometry in link.findall(tag + "/geometry"):
                    if any(child.tag not in {"box", "sphere", "cylinder", "mesh"} for child in geometry):
                        features.append("unsupported geometry shapes")
                    mesh = geometry.find("mesh")
                    if mesh is not None and mesh.get("filename", "").startswith(("package://", "file://")):
                        features.append("mesh URI scheme")
            if link.find("visual/material/texture") is not None:
                features.append("material textures")
        for joint in element.findall("joint"):
            for tag in ("mimic", "safety_controller", "calibration"):
                if joint.find(tag) is not None: features.append(tag)
    elif format == "SDF":
        for link in element.findall("link"):
            if link.find("visual/geometry") is not None or link.find("collision/geometry") is not None:
                features.append("SDF geometry dimensions and mesh URIs")
            if link.find("inertial") is None:
                features.append("missing inertial data (legacy defaults are substituted)")
            for tag in ("pose", "collision"):
                if link.find(tag) is not None: features.append(f"link {tag}")
            if link.find("inertial/pose") is not None: features.append("inertial pose")
            if link.find("visual/pose") is not None: features.append("visual pose")
            if link.find("visual/material") is not None: features.append("visual material")
            if len(link.findall("visual")) > 1: features.append("multiple visual elements")
        for joint in element.findall("joint"):
            if joint.find("pose") is not None: features.append("joint pose/frame semantics")
            for tag in ("effort", "velocity", "dynamics/friction"):
                if joint.find("axis/limit/" + tag) is not None or joint.find("axis/" + tag) is not None:
                    features.append("joint " + tag)
    _warn(format + " import", features)
