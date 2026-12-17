"""JSON-ready authoring registry. Executable validators remain authoritative."""
from copy import deepcopy
from dataclasses import asdict
import math


def _element_rules():
    """Expose the same per-element rules used on source and canonical reload."""
    from stacc.rss import model
    from stacc.rss.units import LINEAR_STIFFNESS, MASS_MOMENT_OF_INERTIA

    return {
        "schema": "rss-element-rules/1",
        "versions": {"1.0": {"allow_unitless": True}, "2.0": {"allow_unitless": False}},
        "scope": "recursive_unqualified_elements",
        "field_dimensions": dict(model._FIELD_DIMENSIONS),
        "joint_overrides": deepcopy(model._JOINT_DIMENSIONS),
        "joint_fallback": dict(model._JOINT_DEFAULT_DIMENSIONS),
        "kind_overrides": {
            "inertia": dict.fromkeys(sorted(model._INERTIA_FIELDS), MASS_MOMENT_OF_INERTIA),
            "tendon_constraint": {"stiffness": LINEAR_STIFFNESS},
        },
        "vectors": {
            "origin": model._ORIGIN_DIMENSIONS,
            **{k: (model._FIELD_DIMENSIONS[k],) * 3
               for k in sorted(model._VECTOR_FIELDS | {"center_of_mass", "com"})},
        },
        "axis_symbols": model._AXIS_LABELS,
        "bounds_si": [
            {"fields": sorted(model._NONNEGATIVE_FIELDS | model._KELVIN_FIELDS), "minimum": 0},
            {"fields": sorted(model._POSITIVE_FIELDS), "exclusive_minimum": 0},
            {"fields": sorted(model._FRACTION_FIELDS), "minimum": 0, "maximum": 1},
            {"fields": sorted(model._FOV_FIELDS), "exclusive_minimum": 0, "maximum": 2 * math.pi},
            {"kind": "tendon_constraint", "fields": ["stiffness"], "exclusive_minimum": 0},
        ],
        "references": deepcopy(model._TYPED_REFERENCE_FIELDS),
        "plural_references": sorted(model._PLURAL_REFERENCE_FIELDS),
    }


def language_catalog(*, extension_schemas=()):
    """Describe the version boundary, rule sets and normalization used by the SDK.

    Dependent fields (for example joint torque versus linear force) require
    semantic validation. This catalog never supplies physical parameter guesses.
    """
    from stacc.rss.compiler import (
        APPEARANCE_CONTAINER_NAMES, CONTAINER_BLOCK_NAMES, EXPLICIT_TREE_BLOCK_NAMES,
        LIMB_BLOCK_NAMES, ROOT_BLOCK_NAMES, SENSOR_CONTAINER_NAMES,
    )
    from stacc.rss.core_schema import (
        CONTAINERS, CORE_FIELDS, DOMAIN_KINDS, ROOT_FIELDS, STYLE, _PARENTS, _SHAPE_FIELDS,
    )
    from stacc.rss.equipment_schema import SCHEMAS
    from stacc.rss.design_profile import PROFILE_FIELDS
    from stacc.rss.kinematics_model import JOINT_COORDINATES
    from stacc.rss.interaction_model import ATTACHMENT_DIMENSIONS, BELT_COLUMNS
    from stacc.rss.extension_schema_io import _validate_declarations
    from stacc.rss.model import _INTERFACE_KINDS, _SENSOR_KINDS, _extension_registry
    from stacc.rss.units import UNIT_DEFINITIONS
    from stacc.rss.validation import diagnostic_catalog
    from stacc.rss.versions import LEGACY_VERSION, MODEL_VERSION, RUNTIME_VERSION

    registry = _extension_registry(extension_schemas)
    _validate_declarations(registry.values())
    # A catalog is never authority to impersonate a trusted package. Only
    # export field declarations, never the loader's authentication record.
    extensions = []
    for kind in sorted(registry):
        data = asdict(registry[kind])
        data.pop("package_provenance")
        extensions.append(data)
    project = {
        "project_assembly": "robot", "robot_instance": "project_assembly",
        "attachment_point": "project_assembly", "assembly_connection": "project_assembly",
        "shared_frame": "project_assembly", "communication_link": "project_assembly",
        "coordination_group": "project_assembly", "coordination_phase": "project_assembly",
        "coordination_transition": "project_assembly",
    }
    parents = {kind: sorted(owner or "robot" for owner in owners) for kind, owners in _PARENTS.items()}
    parents.update({kind: [owner] for kind, owner in project.items()})
    parents.update({kind: ["robot", "sensors"] for kind in _SENSOR_KINDS})
    parents.update({kind: ["robot", "interfaces"] for kind in _INTERFACE_KINDS})
    parents.update({kind: ["robot", "power_system", "power_sources"] for kind in ("power", "power_source", "battery")})
    parents.update(actuator=["robot", "actuators"], transmission=["robot", "transmissions"],
                   motor=["actuator"], calibration=sorted(_SENSOR_KINDS), noise=sorted(_SENSOR_KINDS))
    kinds = set(CORE_FIELDS) | DOMAIN_KINDS | STYLE | CONTAINERS | set(project)
    kinds.discard("rotor")  # legacy shorthand has no standalone RSS 2.0 placement
    return {
        "schema": "rss-language-contract/1",
        "unversioned": LEGACY_VERSION, "runtime": RUNTIME_VERSION, "model": MODEL_VERSION,
        "legacy": {"root_shorthand": sorted(ROOT_BLOCK_NAMES), "limb_shorthand": sorted(LIMB_BLOCK_NAMES),
                   "containers": sorted(CONTAINER_BLOCK_NAMES | APPEARANCE_CONTAINER_NAMES | SENSOR_CONTAINER_NAMES),
                   "explicit_tree": sorted(EXPLICIT_TREE_BLOCK_NAMES),
                   "unknown_fields": "preserve_as_legacy_metadata"},
        "element_rules": _element_rules(),
        "extension_schemas": extensions,
        "extension_loader": "stacc.rss.extension_schema_io.parse_extension_schemas",
        "root_fields": sorted(ROOT_FIELDS),
        "parents": {kind: parents.get(kind, ["robot"]) for kind in sorted(kinds)},
        "project_kinds": sorted(project),
        "design_profile_choices": dict(PROFILE_FIELDS),
        "structural_fields": {kind: sorted(fields) for kind, fields in CORE_FIELDS.items()},
        "shape_fields": {kind: sorted(fields) for kind, fields in _SHAPE_FIELDS.items()},
        "equipment_fields": {kind: {key: asdict(rule) for key, rule in fields.items()}
                             for kind, fields in SCHEMAS.items()},
        "coordinates": JOINT_COORDINATES,
        "interaction_rules": {
            "belt_columns": dict(BELT_COLUMNS),
            "attachment_dimensions": {
                k: dict(zip(("coordinate", "rate", "stiffness", "damping", "effort"), values))
                for k, values in ATTACHMENT_DIMENSIONS.items()
            },
            "gear_stage_mesh": ["external", "internal"],
            "drive_point_order": "power_cycle.intervals",
        },
        "coordinate_limits": {"field": "coordinate_limits", "order": "coordinates",
                              "interval": "closed", "kinds": sorted(
                                  k for k, coords in JOINT_COORDINATES.items() if len(coords) > 1)},
        "dimensions": ["length", "mass", "time", "current", "temperature", "angle"],
        "units": {symbol: asdict(definition) for symbol, definition in UNIT_DEFINITIONS.items()},
        "defaults": {
            "joint.mimic_multiplier": 1, "joint.mimic_offset_si": 0, "gear_constraint.offset_si": 0,
            "coupling_constraint.offset_si": 0, "loop_constraint.four_bar.branch": "positive",
            "joint.planar.normal": [0, 0, 1], "soft_segment.material": "inherit_body_material",
            "power_budget.reserve_W": 0, "mode_transition.min_dwell_s": 0,
            "propulsor.max_reverse_thrust_N": 0,
        },
        "diagnostics": diagnostic_catalog(),
        "validator": "stacc.rss.validate_source",
        "project_validator": "stacc.rss.load_project",
    }
