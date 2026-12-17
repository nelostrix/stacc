"""Closed field contracts for RSS 2.0 core structural declarations.

Equipment and specialized domain blocks have their own validators. This pass
checks structural field names before dimensional and physical validation.
"""
from __future__ import annotations

from stacc.rss.errors import RSSModelError
from stacc.rss.units import DIMENSIONLESS, LINEAR_ACCELERATION, Quantity


def keys(text):
    return frozenset(text.split())


_METADATA = keys("description note")
_GEOMETRY = keys("""
    shape dimensions radius length width height thickness diameter normal origin
    mesh_scale uri path file asset mesh_path material color opacity transparency metallic roughness emission
    collision_group collision_mask
""") | _METADATA
_ASSET = keys("uri path file source sha256 checksum size_bytes format media_type") | _METADATA
_MATERIAL = keys("""
    law density young_modulus shear_modulus bulk_modulus poisson_ratio yield_strength
    ultimate_strength hardness friction_coefficient restitution color opacity transparency metallic
    roughness emission texture albedo_map normal_map roughness_map metallic_map
    emission_map displacement_map height_map thermal_conductivity specific_heat
    heat_capacity thermal_expansion young_x young_y young_z shear_xy shear_yz shear_zx
    poisson_xy poisson_yz poisson_zx axis_1 axis_2
""") | _METADATA
_JOINT = keys("""
    type parent child axis second_axis origin limits coordinate_limits lower upper min_position max_position
    max_velocity velocity speed max_speed max_acceleration acceleration max_effort effort
    friction friction_loss damping stiffness spring_constant pitch lead mimic mimic_joint
    mimic_multiplier mimic_offset multiplier material
""") | _METADATA
_COMPLIANCE = keys("stiffness linear_stiffness damping linear_damping")
_CONSTRAINT_FIELDS = {
    "constraint": keys("type frames"), "rigid_loop": keys("links"),
    "loop_constraint": keys("joints mechanism lengths input_angle branch"),
    "parallel_constraint": keys("joints"),
    "gear_constraint": keys("joints ratio gear_ratio offset"),
    "coupling_constraint": keys("joints coefficients offset"),
    "contact_constraint": keys("links normal friction") | _COMPLIANCE,
    "tendon_constraint": keys("anchors") | _COMPLIANCE,
}

CORE_FIELDS = {
    "belt_route": keys("drive track path profile friction"),
    "compliant_attachment": keys("joint neutral stiffness damping lever_arm pad_area pressure_limit"),
    "attachment_sample": keys("coordinate rate"),
    "gear_train": keys("transmission"),
    "gear_stage": keys("mesh input_teeth output_teeth efficiency"),
    "thermal_drive": keys("actuator cycle train derate_start cutoff"),
    "drive_point": keys("interval mode transition shaft_speed shaft_torque"),
    "link": keys("mass density origin center_of_mass com material color") | _METADATA,
    "joint": _JOINT,
    "frame": keys("parent origin") | _METADATA,
    "moving_frame": keys("parent origin joint") | _METADATA,
    "inertia": keys("ixx ixy ixz iyy iyz izz") | _METADATA,
    **{kind: _GEOMETRY for kind in ("visual", "collision", "geometry", "visual_geometry", "collision_geometry")},
    **{kind: _ASSET for kind in ("asset", "mesh_asset", "texture", "collision_asset")},
    **{kind: _MATERIAL for kind in ("material", "physics_material")},
    **{kind: fields | _METADATA | {"material"} for kind, fields in _CONSTRAINT_FIELDS.items()},
}
ROOT_FIELDS = keys("id model version description description_links license targets base gravity name note tags coordinate_system")
# Domain validators own the fields and physical rules of these declarations.
DOMAIN_KINDS = keys("""
    sensor camera depth_camera stereo_camera lidar radar imu gps gnss odometry encoder
    force_torque_sensor contact_sensor proximity_sensor event_camera thermal_camera microphone sonar
    actuator motor transmission power power_source battery interface command_interface state_interface
    hardware_interface communication bus network calibration noise
    drive differential_drive ackermann_drive mecanum_drive omni_drive tracked_drive legged_drive
    aerial_propulsion marine_propulsion wheel track steering ground_contact leg rotor propulsor thrust_sample
    soft_body deformable_body continuum_body flexible_body soft_segment segment_attachment relaxation_term
    deformable_node deformable_element deformable_attachment
    tendon_route tendon_waypoint tendon_node_anchor tendon_frame_anchor tendon_pulley
    assembly robot_assembly fixture attachment end_effector assembly_member assembly_mount
    assembly_connection shared_frame attachment_point robot_instance project_assembly
    hybrid_mode mode_transition modular_interface module_connection
    mobility_physics rolling_contact power_budget power_load
    controller_mapping power_cycle power_interval design_profile
    environment workspace obstacle task initial_joint_state frame_goal
    motor_curve motor_point
    reduced_order_model reduced_mode mode_displacement
    reduced_deformable deformation_mode mode_shape
""")
CONTAINERS = keys("""
    sensors actuators transmissions power_system power_sources interfaces mobility locomotion
    constraints materials assets assemblies
""")
STYLE = keys("appearance style")
_SHAPE_FIELDS = {
    "box": keys("dimensions"),
    "sphere": keys("radius"),
    "ellipsoid": keys("dimensions"),
    "cylinder": keys("radius length"),
    "capsule": keys("radius length"),
    "cone": keys("radius length"),
    "plane": keys("normal dimensions"),
    "mesh": keys("uri path file asset mesh_path mesh_scale"),
    "convex_mesh": keys("uri path file asset mesh_path mesh_scale"),
}
_SHAPE_PARAMETERS = frozenset().union(*_SHAPE_FIELDS.values(), keys("width height thickness diameter"))
_GEOMETRY_KINDS = keys("visual collision geometry visual_geometry collision_geometry")
_CHILDREN = {
    "material": keys("relaxation_term"),
    "physics_material": keys("relaxation_term"),
    "link": keys("visual collision visual_geometry collision_geometry inertia frame"),
    "joint": frozenset(),
    "frame": frozenset(),
    "moving_frame": frozenset(),
    "inertia": frozenset(),
    "visual": keys("geometry"),
    "collision": keys("geometry"),
    "visual_geometry": frozenset(),
    "collision_geometry": frozenset(),
    "geometry": frozenset(),
}

# Project documents are validated by load_project. These declarations cannot
# become inert metadata inside a robot model.
_PROJECT_ONLY = keys("""
    project_assembly robot_instance shared_frame attachment_point assembly_connection
    communication_link coordination_group coordination_phase coordination_transition
""")
_PARENTS = {
    "belt_route": {None}, "compliant_attachment": {None}, "attachment_sample": {"compliant_attachment"},
    "gear_train": {None}, "gear_stage": {"gear_train"},
    "thermal_drive": {None}, "drive_point": {"thermal_drive"},
    "link": {None}, "joint": {None}, "frame": {None, "link"}, "moving_frame": {None},
    "inertia": {"link"},
    **{kind: {"link"} for kind in _GEOMETRY_KINDS - {"geometry"}},
    "geometry": {"link", "visual", "collision"},
    **{kind: {None, "materials"} for kind in ("material", "physics_material")},
    "relaxation_term": {"material", "physics_material"},
    "mobility_physics": {None}, "rolling_contact": {"mobility_physics"},
    "power_budget": {None}, "power_load": {"power_budget"},
    "controller_mapping": {None}, "power_cycle": {None}, "power_interval": {"power_cycle"},
    "design_profile": {None},
    "environment": {None}, "workspace": {"environment"}, "obstacle": {"environment"},
    "task": {None}, "initial_joint_state": {"task"}, "frame_goal": {"task"},
    "motor_curve": {"motor"}, "motor_point": {"motor_curve"},
    "reduced_order_model": {None}, "reduced_mode": {"reduced_order_model"},
    "mode_displacement": {"reduced_mode"},
    "reduced_deformable": {None}, "deformation_mode": {"reduced_deformable"},
    "mode_shape": {"deformation_mode"},
    **{kind: {None} for kind in CONTAINERS | STYLE},
    **{kind: {None, "mobility", "locomotion"} for kind in keys("""
        drive differential_drive ackermann_drive mecanum_drive omni_drive tracked_drive
        legged_drive aerial_propulsion marine_propulsion
    """)},
    "wheel": keys("differential_drive ackermann_drive mecanum_drive omni_drive"),
    "steering": keys("differential_drive ackermann_drive mecanum_drive omni_drive"),
    "track": {"tracked_drive"}, "leg": {"legged_drive"},
    "ground_contact": keys("differential_drive ackermann_drive mecanum_drive omni_drive tracked_drive legged_drive"),
    "propulsor": {"aerial_propulsion", "marine_propulsion"}, "thrust_sample": {"propulsor"},
    **{kind: {None} for kind in keys("soft_body continuum_body flexible_body deformable_body tendon_route")},
    **{kind: keys("soft_body continuum_body flexible_body deformable_body")
       for kind in ("soft_segment", "segment_attachment")},
    **{kind: {"deformable_body"} for kind in ("deformable_node", "deformable_element", "deformable_attachment")},
    **{kind: {"tendon_route"} for kind in keys("tendon_waypoint tendon_frame_anchor tendon_node_anchor tendon_pulley")},
    **{kind: {None, "assemblies"} for kind in keys("assembly robot_assembly fixture attachment end_effector")},
    "assembly_member": {"assembly", "robot_assembly"}, "assembly_mount": {"assembly", "robot_assembly"},
    **{kind: {None, "assets"} for kind in ("asset", "mesh_asset", "texture", "collision_asset")},
    **{kind: {None, "constraints"} for kind in (
        "constraint", "rigid_loop", "loop_constraint", "parallel_constraint", "gear_constraint",
        "coupling_constraint", "contact_constraint", "tendon_constraint",
    )},
}


def validate_core_schema(model):
    """Reject unknown core fields and blocks with their original source spans.

    RSS 1.0 stays permissive. Presentation rules and registered namespaced
    extensions are validated by their respective consumers.
    """
    if model.rss_version != "2.0":
        return
    if not model.name.strip():
        raise RSSModelError("robot requires a nonempty name", span=model.source_span, code="RSS-IDENTITY")

    for key in model.properties:
        if key not in ROOT_FIELDS:
            raise RSSModelError(f"robot {model.name!r} has unknown core property {key!r}; "
                                "use a namespaced extension for vendor data",
                                span=model.property_spans.get(key, model.source_span), code="RSS-UNKNOWN-FIELD")
    from stacc.rss.model import _INTERFACE_KINDS, _SENSOR_KINDS, _symbol_or_text
    for key in ("name", "note"):
        if key in model.properties and not (_symbol_or_text(model.properties[key]) or "").strip():
            raise RSSModelError(f"robot {key} must be nonempty text", code="RSS-TYPE",
                                span=model.property_spans.get(key, model.source_span))
    tags = model.properties.get("tags", ())
    if not isinstance(tags, tuple) or any(not (_symbol_or_text(tag) or "").strip() for tag in tags):
        raise RSSModelError("tags must be an array of nonempty text", code="RSS-TYPE",
                            span=model.property_spans.get("tags", model.source_span))
    if "base" in model.properties and _symbol_or_text(model.properties["base"]) not in {"fixed", "free"}:
        raise RSSModelError("base must be fixed or free", code="RSS-COORDINATES",
                            span=model.property_spans.get("base", model.source_span))
    convention = model.properties.get("coordinate_system")
    if convention is not None:
        if _symbol_or_text(convention) != "right_handed_z_up":
            raise RSSModelError("coordinate_system must be right_handed_z_up; convert other conventions before import",
                                span=model.property_spans.get("coordinate_system", model.source_span),
                                code="RSS-COORDINATES")
    gravity = model.properties.get("gravity")
    if gravity is not None and (not isinstance(gravity, tuple) or len(gravity) != 3 or any(
        not isinstance(v, Quantity) or v.dimension != LINEAR_ACCELERATION for v in gravity
    )):
        raise RSSModelError("robot gravity requires three acceleration quantities",
                            span=model.property_spans.get("gravity", model.source_span), code="RSS-COORDINATES")

    # Sensor and actuator containers may contain vendor-defined concrete kinds.
    # Their fields are still checked by the equipment schema.
    equipment = {id(e) for group in (model.sensors, model.actuators, model.transmissions,
                                      model.power_sources, model.interfaces) for e in group}
    equipment_parents = {"motor": {id(e) for e in model.actuators},
                         "calibration": {id(e) for e in model.sensors},
                         "noise": {id(e) for e in model.sensors}}
    owners = {
        **{kind: {"sensors"} for kind in _SENSOR_KINDS},
        **{kind: {"interfaces"} for kind in _INTERFACE_KINDS},
        **{kind: {"power_system", "power_sources"} for kind in ("power", "power_source", "battery")},
        "actuator": {"actuators"}, "transmission": {"transmissions"},
    }

    def visit(element, parent=None):
        kind = element.kind
        if element.selector is not None:
            raise RSSModelError("selectors are valid only inside style or appearance",
                                span=element.span, code="RSS-CHILD")
        if kind in owners and parent is not None and parent.kind not in owners[kind]:
            raise RSSModelError(f"{kind} is not valid inside {parent.kind}",
                                span=element.span, code="RSS-CHILD")
        if kind == "rotor":
            raise RSSModelError("RSS 2.0 rotors require a propulsor with kind: rotor inside aerial_propulsion",
                                span=element.span, code="RSS-CHILD")
        if kind in equipment_parents and id(parent) not in equipment_parents[kind]:
            raise RSSModelError(f"{kind} requires an owning " + ("actuator" if kind == "motor" else "sensor"),
                                span=element.span, code="RSS-CHILD")
        if kind in _PROJECT_ONLY:
            raise RSSModelError(f"{kind} belongs in a project document validated with load_project",
                                span=element.span, code="RSS-PROJECT-CONTEXT")
        if kind in _PARENTS and (parent.kind if parent else None) not in _PARENTS[kind]:
            raise RSSModelError(f"{kind} is not valid inside {parent.kind if parent else 'robot'}",
                                span=element.span, code="RSS-CHILD")
        if kind in STYLE:
            for rule in element.children:
                if rule.children or rule.name or "::" in rule.kind:
                    raise RSSModelError("appearance rules cannot contain model declarations or nested blocks",
                                        span=rule.span, code="RSS-CHILD")
        if "::" in kind or kind in STYLE:
            return
        if "name" in element.properties and (not element.name or
                                               _symbol_or_text(element.properties["name"]) != element.name):
            raise RSSModelError(f"{kind} name must agree with its label", code="RSS-REFERENCE",
                                span=element.property_spans.get("name", element.span))
        if kind in CORE_FIELDS:
            for key in ("description", "note"):
                if key in element.properties and _symbol_or_text(element.properties[key]) is None:
                    raise RSSModelError(f"{kind} {key} must be text", code="RSS-TYPE",
                                        span=element.property_spans.get(key, element.span))
        if kind in CORE_FIELDS:
            allowed = CORE_FIELDS[kind]
        elif kind in CONTAINERS:
            allowed = frozenset()
        elif kind in DOMAIN_KINDS or id(element) in equipment:
            allowed = None
        else:
            raise RSSModelError(f"unknown core block {kind!r}; declare vendor blocks with a namespace",
                                span=element.span, code="RSS-UNKNOWN-BLOCK")
        if allowed is not None:
            for key in element.properties:
                if key not in allowed:
                    raise RSSModelError(f"{kind} {element.name or ''!r} has unknown core property {key!r}",
                                        span=element.property_spans.get(key, element.span),
                                        code="RSS-UNKNOWN-FIELD")
        color = element.properties.get("color")
        if kind in _GEOMETRY_KINDS | {"link", "material", "physics_material"} and color is not None:
            from stacc.rss.model import Symbol
            if not isinstance(color, (tuple, str, Symbol)):
                raise RSSModelError(f"{kind} color must be a name or RGB/RGBA array",
                                    span=element.property_spans.get("color", element.span), code="RSS-TYPE")
        if kind in _GEOMETRY_KINDS | {"link", "material", "physics_material"}:
            for key in ("opacity", "transparency", "metallic", "roughness"):
                if key not in element.properties:
                    continue
                value = element.properties[key]
                if not isinstance(value, Quantity) or value.dimension != DIMENSIONLESS or not 0 <= value.magnitude <= 1:
                    raise RSSModelError(f"{kind} {key} must be dimensionless and in [0, 1]",
                                        span=element.property_spans.get(key, element.span), code="RSS-BOUNDS")
            if "opacity" in element.properties and "transparency" in element.properties:
                raise RSSModelError(f"{kind} must declare only opacity or transparency",
                                    span=element.property_spans.get("transparency", element.span), code="RSS-BOUNDS")
        if kind in _GEOMETRY_KINDS:
            for key in ("collision_group", "collision_mask"):
                if key not in element.properties:
                    continue
                value = element.properties[key]
                if not isinstance(value, Quantity) or value.dimension != DIMENSIONLESS or not (
                    0 <= value.magnitude <= 0xffffffff and value.magnitude.is_integer()
                ):
                    raise RSSModelError(f"{key} must be an unsigned 32-bit integer",
                                        span=element.property_spans.get(key, element.span), code="RSS-BOUNDS")
        if kind in _GEOMETRY_KINDS | {"link", "material", "physics_material"} and isinstance(color, tuple):
            if len(color) not in (3, 4) or any(
                not isinstance(v, Quantity) or v.dimension != DIMENSIONLESS or not 0 <= v.magnitude <= 1
                for v in color
            ):
                raise RSSModelError(f"{kind} color must contain three or four dimensionless values in [0, 1]",
                                    span=element.property_spans.get("color", element.span), code="RSS-BOUNDS")
        if kind in _GEOMETRY_KINDS:
            from stacc.rss.model import _property_text
            shape = _property_text(element, "shape")
            if "shape" in element.properties and not shape:
                raise RSSModelError("geometry shape must be a name", code="RSS-GEOMETRY",
                                    span=element.property_spans.get("shape", element.span))
            if shape in _SHAPE_FIELDS:
                extra = (set(element.properties) & _SHAPE_PARAMETERS) - _SHAPE_FIELDS[shape]
                if extra:
                    key = sorted(extra)[0]
                    raise RSSModelError(f"{shape} geometry does not define {key!r}",
                                        span=element.property_spans.get(key, element.span), code="RSS-GEOMETRY")
            geometry_children = [c for c in element.children if c.kind == "geometry"]
            if geometry_children and _SHAPE_PARAMETERS.intersection(element.properties):
                key = sorted(_SHAPE_PARAMETERS.intersection(element.properties))[0]
                raise RSSModelError(f"move {key!r} into the geometry child",
                                    span=element.property_spans.get(key, element.span), code="RSS-GEOMETRY")
            if not shape and len(geometry_children) != 1:
                raise RSSModelError(f"{kind} requires a shape or one geometry child",
                                    span=element.span, code="RSS-GEOMETRY")
            if shape and shape.startswith("x-"):
                raise RSSModelError("custom geometry requires a registered namespaced extension",
                                    span=element.property_spans.get("shape", element.span), code="RSS-GEOMETRY")
            if shape and geometry_children or len(geometry_children) > 1:
                raise RSSModelError(f"{kind} must declare one shape or one geometry child",
                                    span=element.span, code="RSS-GEOMETRY")
            if shape in {"mesh", "convex_mesh"}:
                sources = set(element.properties) & keys("uri path file asset mesh_path")
                if len(sources) != 1:
                    raise RSSModelError("mesh geometry requires exactly one asset or file source",
                                        span=element.span, code="RSS-ASSET")
        if kind in {"asset", "mesh_asset", "texture", "collision_asset"}:
            sources = set(element.properties) & keys("uri path file source")
            if len(sources) != 1:
                raise RSSModelError("asset requires exactly one uri, path, file or source",
                                    span=element.span, code="RSS-ASSET")
        if kind == "link" and sum(c.kind == "inertia" for c in element.children) > 1:
            raise RSSModelError("link may declare only one inertia block", span=element.span, code="RSS-GEOMETRY")
        if kind == "constraint" and _symbol_or_text(element.properties.get("type")) != "frame":
            raise RSSModelError("constraint requires type: frame or a specialized constraint declaration",
                                span=element.property_spans.get("type", element.span), code="RSS-CONSTRAINT")
        if kind in {"contact_constraint", "tendon_constraint"}:
            from stacc.rss.domain_fields import number, vector
            from stacc.rss.units import LINEAR_DAMPING, LINEAR_STIFFNESS
            if "friction" in element.properties:
                number(element, "friction", DIMENSIONLESS, nonnegative=True)
            if "normal" in element.properties:
                vector(element, "normal", DIMENSIONLESS, 3, unit=True)
            for key, dimension in (("stiffness", LINEAR_STIFFNESS), ("damping", LINEAR_DAMPING)):
                aliases = [k for k in (key, "linear_" + key) if k in element.properties]
                if len(aliases) > 1:
                    raise RSSModelError(f"declare only one {key} field", code="RSS-CONSTRAINT",
                                        span=element.property_spans.get(aliases[-1], element.span))
                if aliases:
                    number(element, aliases[0], dimension, positive=key == "stiffness", nonnegative=True)
        if kind in _CONSTRAINT_FIELDS and any("::" not in child.kind for child in element.children):
            raise RSSModelError(f"{kind} does not accept core child declarations",
                                span=element.span, code="RSS-CHILD")
        for child in element.children:
            if kind in _CHILDREN and child.kind not in _CHILDREN[kind] and "::" not in child.kind:
                raise RSSModelError(f"{child.kind} is not a valid child of {kind}",
                                    span=child.span, code="RSS-CHILD")
            visit(child, element)

    for element in model.elements:
        visit(element)
