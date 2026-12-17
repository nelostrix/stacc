"""Backend-independent semantic model for RSS robot descriptions.

This model preserves the RSS design tree and its dimensioned values without
lowering it into STACC's current rigid-tree runtime. In particular, the
kinematic graph can contain loops, multiple roots, and multiple connections;
those are language-level model facts, not adapter errors.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from copy import deepcopy
import math
import re
import sys
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple, Union

from stacc.rss.ast_nodes import (
    Block, ComponentDef, Document, Expression as ParsedExpression, FunctionCall as ParsedFunctionCall,
    IdentifierValue, NumberValue, RobotDef, Selector, SourceSpan, VarRef,
)
from stacc.rss.errors import RSSCompileError, RSSModelError, RSSVersionError
from stacc.rss.units import (
    ANGLE, ANGULAR_ACCELERATION, ANGULAR_SPEED, AREA, CHARGE, CURRENT, DIMENSIONLESS,
    ANGULAR_JERK, DYNAMIC_VISCOSITY, ELECTRICAL_CAPACITANCE, ELECTRICAL_CONDUCTANCE,
    ELECTRICAL_INDUCTANCE, ELECTRICAL_RESISTANCE, ENERGY, FORCE, FREQUENCY,
    HEAT_CAPACITY, HELICAL_PITCH, KINEMATIC_JERK, KINEMATIC_VISCOSITY, LENGTH, LINEAR_ACCELERATION,
    LINEAR_DAMPING, LINEAR_SPEED, LINEAR_STIFFNESS,
    MASS, MASS_DENSITY, MASS_MOMENT_OF_INERTIA, POWER, PRESSURE,
    MAGNETIC_FLUX, MAGNETIC_FLUX_DENSITY, ROTATIONAL_DAMPING, ROTATIONAL_STIFFNESS,
    SPECIFIC_HEAT, TEMPERATURE, THERMAL_CONDUCTIVITY, THERMAL_EXPANSION, TIME, TORQUE,
    TORQUE_CONSTANT, VOLUME,
    VOLTAGE, Quantity, UnitError, quantity,
)


@dataclass(frozen=True)
class Symbol:
    """Bare RSS identifier, retained separately from a quoted string."""

    value: str


@dataclass(frozen=True)
class VariableReference:
    """Unresolved source reference retained for deferred style evaluation."""

    name: str


@dataclass(frozen=True)
class ArithmeticExpression:
    """Deferred arithmetic retained when values belong to style rules."""

    operator: str
    left: Any
    right: Any = None
    span: Optional[SourceSpan] = None


@dataclass(frozen=True)
class FunctionExpression:
    """Deferred function call retained in appearance/style declarations."""

    name: str
    arguments: Tuple[Any, ...]
    span: Optional[SourceSpan] = None


@dataclass(frozen=True)
class ExtensionField:
    """A declarative type rule for one field in a namespaced RSS block."""

    kind: str = "any"  # any, number, string, symbol, boolean, array
    item_kind: Optional[str] = None
    reference_kind: Optional[str] = None
    required: bool = False
    dimension: Optional[Tuple[int, int, int, int, int, int]] = None
    allow_unitless: bool = False
    minimum: Optional[float] = None
    maximum: Optional[float] = None
    choices: Tuple[str, ...] = ()
    min_items: Optional[int] = None
    max_items: Optional[int] = None


@dataclass(frozen=True)
class ExtensionSchema:
    """Versioned, data-only schema for a namespaced robot-domain block.

    Schemas define validation only; they cannot execute code or select a
    simulator/hardware backend.
    """

    schema_id: str
    version: str
    block_kind: str
    fields: Mapping[str, ExtensionField]
    allow_unknown_fields: bool = False
    child_kinds: Optional[Tuple[str, ...]] = None
    provenance: Optional[str] = None
    rss_versions: Tuple[str, ...] = ("1.0", "2.0")
    # Set only by the authenticated package loader, never by schema JSON.
    package_provenance: Optional[Mapping[str, str]] = None

    @property
    def key(self) -> str:
        return f"{self.schema_id}@{self.version}"


@dataclass(frozen=True)
class ModelElement:
    """A typed-by-kind node in the normalized, backend-neutral design tree."""

    kind: str
    name: Optional[str]
    properties: Mapping[str, Any]
    children: Tuple["ModelElement", ...]
    span: Optional[SourceSpan] = None
    property_spans: Mapping[str, SourceSpan] = field(default_factory=dict)
    parameters: Mapping[str, Any] = field(default_factory=dict)
    selector: Optional[Selector] = None


@dataclass(frozen=True)
class KinematicEdge:
    """A joint connection between two rigid bodies, with no tree restriction."""

    name: str
    parent: str
    child: str
    joint_type: str
    properties: Mapping[str, Any]
    span: Optional[SourceSpan] = None


@dataclass(frozen=True)
class RobotModel:
    """Canonical RSS robot design before selecting any execution backend."""

    name: str
    properties: Mapping[str, Any]
    elements: Tuple[ModelElement, ...]
    links: Tuple[ModelElement, ...]
    joints: Tuple[KinematicEdge, ...]
    frames: Tuple[ModelElement, ...]
    actuators: Tuple[ModelElement, ...]
    sensors: Tuple[ModelElement, ...]
    constraints: Tuple[ModelElement, ...]
    transmissions: Tuple[ModelElement, ...]
    power_sources: Tuple[ModelElement, ...]
    source_name: Optional[str] = None
    extension_schemas: Tuple[str, ...] = ()
    soft_bodies: Tuple[ModelElement, ...] = ()
    geometries: Tuple[ModelElement, ...] = ()
    mobility_systems: Tuple[ModelElement, ...] = ()
    interfaces: Tuple[ModelElement, ...] = ()
    assemblies: Tuple[ModelElement, ...] = ()
    materials: Tuple[ModelElement, ...] = ()
    assets: Tuple[ModelElement, ...] = ()
    rss_version: str = "1.0"
    extension_manifest: Tuple[Mapping[str, Any], ...] = ()
    dependency_records: Optional[Mapping[str, Any]] = None
    source_span: Optional[SourceSpan] = None
    property_spans: Mapping[str, SourceSpan] = field(default_factory=dict)
    parameters: Mapping[str, Any] = field(default_factory=dict)

    @property
    def ontology(self):
        """Typed structural, physical, equipment and assembly views."""
        from stacc.rss.core_ontology import core_ontology
        return core_ontology(self)

    @property
    def identity(self):
        """Declared identity metadata, with omitted values left unspecified."""
        from stacc.rss.identity_model import identity_view
        return identity_view(self)

    @property
    def design_profiles(self):
        """Family-independent declarations of design intent."""
        from stacc.rss.design_profile import design_profiles
        return design_profiles(self)

    @property
    def scenarios(self):
        """Typed static environments and tasks, independent of execution."""
        from stacc.rss.scenario_model import scenario_views
        return scenario_views(self)

    @property
    def controllers(self):
        """Declared command ownership and state feedback, without execution."""
        from stacc.rss.operating_model import controller_mappings
        return controller_mappings(self)

    @property
    def power_cycles(self):
        """Rated power interval results for each independently declared cycle."""
        from stacc.rss.operating_model import power_cycles
        return power_cycles(self)

    @property
    def interactions(self):
        """Coupled load, transmission, attachment and operating-point contracts."""
        from stacc.rss.interaction_model import interaction_views
        return interaction_views(self)

    @property
    def kinematics(self):
        """Typed kinematic graph and constraint views."""
        from stacc.rss.kinematics_model import kinematics_view
        return kinematics_view(self)

    @property
    def structure(self):
        """Typed index of named entities, references and coordinates."""
        from stacc.rss.semantic_structure import semantic_structure
        return semantic_structure(self)

    def to_dict(self) -> Dict[str, Any]:
        """Serialize the full semantic model to a stable JSON-ready record."""
        return {
            "schema": "rss-semantic-model/0.5",
            "name": self.name,
            "rss_version": self.rss_version,
            "properties": _encode(self.properties),
            "elements": [_element_to_dict(element) for element in self.elements],
            "source_name": self.source_name,
            "extensions": list(self.extension_schemas),
            "structure": self.structure.to_dict(),
            "extension_manifest": [dict(item) for item in self.extension_manifest],
            "dependencies": deepcopy(self.dependency_records),
            "root": {"span": _span_data(self.source_span),
                     "property_spans": {key: _span_data(span) for key, span in self.property_spans.items()},
                     "parameters": _encode(self.parameters)},
        }

    @classmethod
    def from_dict(
        cls,
        data: Mapping[str, Any],
        *,
        extension_schemas: Sequence[ExtensionSchema] = (),
    ) -> "RobotModel":
        """Restore a semantic model record and rerun graph/reference checks."""
        if not isinstance(data, Mapping):
            raise RSSModelError("semantic model record has an invalid shape")
        version = data.get("schema")
        supported = {"rss-semantic-model/0.1", "rss-semantic-model/0.2", "rss-semantic-model/0.3",
                     "rss-semantic-model/0.4", "rss-semantic-model/0.5"}
        if not isinstance(version, str) or version not in supported:
            raise RSSModelError(f"unsupported semantic model schema {version!r}")
        required = {"schema", "name", "properties", "elements", "source_name"}
        if version == "rss-semantic-model/0.5":
            required.update({"structure", "extension_manifest", "dependencies", "root"})
        if version in {"rss-semantic-model/0.2", "rss-semantic-model/0.3", "rss-semantic-model/0.4", "rss-semantic-model/0.5"}:
            required.add("extensions")
        if version in {"rss-semantic-model/0.3", "rss-semantic-model/0.4", "rss-semantic-model/0.5"}:
            required.add("rss_version")
        if set(data) != required:
            raise RSSModelError("semantic model record has an invalid shape")
        if not isinstance(data["name"], str) or not isinstance(data["properties"], Mapping):
            raise RSSModelError("semantic model name or properties have an invalid type")
        if data["source_name"] is not None and not isinstance(data["source_name"], str):
            raise RSSModelError("semantic model source name must be text or null")
        rss_version = data.get("rss_version", "1.0")
        if not isinstance(rss_version, str) or rss_version not in {"1.0", "2.0"}:
            raise RSSModelError(f"unsupported RSS version {rss_version!r} in semantic model")
        if not isinstance(data["elements"], list):
            raise RSSModelError("semantic model elements must be a list")
        extensions = data.get("extensions", [])
        if not isinstance(extensions, list) or any(not isinstance(item, str) for item in extensions):
            raise RSSModelError("semantic model extension schemas must be a list of names")
        elements = tuple(_element_from_dict(element) for element in data["elements"])
        model = _create_robot_model(
            data["name"],
            _decode_mapping(data["properties"], "robot properties"),
            elements,
            data["source_name"],
            tuple(extensions),
            rss_version,
        )
        if version == "rss-semantic-model/0.5":
            root = data["root"]
            if not isinstance(root, Mapping) or set(root) != {"span", "property_spans", "parameters"}:
                raise RSSModelError("semantic model root metadata has an invalid shape")
            if not isinstance(root["property_spans"], Mapping) or not isinstance(root["parameters"], Mapping):
                raise RSSModelError("semantic model root property spans and parameters must be mappings")
            spans = {key: _span_from_data(value) for key, value in root["property_spans"].items()}
            if any(span is None for span in spans.values()):
                raise RSSModelError("root property source spans cannot be null")
            model = replace(model, source_span=_span_from_data(root["span"]),
                            property_spans=spans, parameters=_decode_mapping(root["parameters"], "root parameters"))
        used_extensions = _validate_robot_model(model, extension_schemas=extension_schemas)
        if tuple(sorted(used_extensions)) != tuple(sorted(model.extension_schemas)):
            raise RSSModelError("semantic model extension registry does not match its serialized schema list")
        from stacc.rss.extension_provenance import extension_manifest, verify_extension_manifest
        if version == "rss-semantic-model/0.5":
            verify_extension_manifest(data["extension_manifest"], extension_schemas, used_extensions)
        dependencies = data.get("dependencies")
        if dependencies is not None:
            from stacc.rss.dependencies import validate_dependency_record
            try:
                validate_dependency_record(dependencies)
            except (ValueError, TypeError) as exc:
                raise RSSModelError(f"invalid semantic model dependencies: {exc}") from exc
        model = replace(model, extension_manifest=tuple(extension_manifest(extension_schemas, used_extensions)),
                        dependency_records=dependencies)
        if version == "rss-semantic-model/0.5":
            # Compare JSON encodings to distinguish booleans from numeric indices.
            import json
            try:
                actual = json.dumps(data["structure"], sort_keys=True, allow_nan=False)
                expected = json.dumps(model.structure.to_dict(), sort_keys=True, allow_nan=False)
            except (TypeError, ValueError) as exc:
                raise RSSModelError("semantic model structure must be JSON data") from exc
            if actual != expected:
                raise RSSModelError("semantic model structure does not match its elements")
        return model


def migrate_semantic_record(
    data: Mapping[str, Any], *, extension_schemas: Sequence[ExtensionSchema] = (),
) -> Dict[str, Any]:
    """Validate a supported record and write the current schema without changing RSS version."""
    return RobotModel.from_dict(data, extension_schemas=extension_schemas).to_dict()


_JOINT_KINDS = {
    "fixed", "revolute", "continuous", "prismatic", "spherical", "planar",
    "floating", "universal", "helical", "screw",
}
_FIELD_DIMENSIONS = {
    "mass": MASS,
    "density": MASS_DENSITY,
    "area": AREA,
    "volume": VOLUME,
    "radius": LENGTH,
    "wheel_radius": LENGTH,
    "length": LENGTH,
    "width": LENGTH,
    "height": LENGTH,
    "thickness": LENGTH,
    "diameter": LENGTH,
    "track_width": LENGTH,
    "wheel_base": LENGTH,
    "wheel_separation": LENGTH,
    "dimensions": LENGTH,
    "axis": DIMENSIONLESS,
    "second_axis": DIMENSIONLESS,
    "normal": DIMENSIONLESS,
    "range": LENGTH,
    "min_range": LENGTH,
    "max_range": LENGTH,
    "slack_length": LENGTH,
    "center_of_mass": LENGTH,
    "com": LENGTH,
    "fov": ANGLE,
    "fov_h": ANGLE,
    "fov_v": ANGLE,
    "angle": ANGLE,
    "frequency": FREQUENCY,
    "sample_rate": FREQUENCY,
    "update_rate": FREQUENCY,
    "latency": TIME,
    "duration": TIME,
    "period": TIME,
    "velocity": LINEAR_SPEED,
    "max_velocity": LINEAR_SPEED,
    "speed": ANGULAR_SPEED,
    "angular_velocity": ANGULAR_SPEED,
    "linear_velocity": LINEAR_SPEED,
    "acceleration": LINEAR_ACCELERATION,
    "max_acceleration": LINEAR_ACCELERATION,
    "angular_acceleration": ANGULAR_ACCELERATION,
    "linear_acceleration": LINEAR_ACCELERATION,
    "gravity": LINEAR_ACCELERATION,
    "gravitational_acceleration": LINEAR_ACCELERATION,
    "jerk": KINEMATIC_JERK,
    "linear_jerk": KINEMATIC_JERK,
    "angular_jerk": ANGULAR_JERK,
    "thrust": FORCE,
    "force": FORCE,
    "weight": FORCE,
    "current": CURRENT,
    "current_limit": CURRENT,
    "voltage": VOLTAGE,
    "power": POWER,
    "energy": ENERGY,
    "capacity": CHARGE,
    "charge_capacity": CHARGE,
    "energy_capacity": ENERGY,
    "charge": CHARGE,
    "temperature": TEMPERATURE,
    "min_temperature": TEMPERATURE,
    "max_temperature": TEMPERATURE,
    "pressure": PRESSURE,
    "torque": TORQUE,
    "torque_constant": TORQUE_CONSTANT,
    "young_modulus": PRESSURE,
    "shear_modulus": PRESSURE,
    "bulk_modulus": PRESSURE,
    "yield_strength": PRESSURE,
    "ultimate_strength": PRESSURE,
    "hardness": PRESSURE,
    "dynamic_viscosity": DYNAMIC_VISCOSITY,
    "kinematic_viscosity": KINEMATIC_VISCOSITY,
    "thermal_conductivity": THERMAL_CONDUCTIVITY,
    "specific_heat": SPECIFIC_HEAT,
    "heat_capacity": HEAT_CAPACITY,
    "thermal_expansion": THERMAL_EXPANSION,
    "magnetic_flux": MAGNETIC_FLUX,
    "magnetic_flux_density": MAGNETIC_FLUX_DENSITY,
    "capacitance": ELECTRICAL_CAPACITANCE,
    "conductance": ELECTRICAL_CONDUCTANCE,
    "linear_stiffness": LINEAR_STIFFNESS,
    "rotational_stiffness": ROTATIONAL_STIFFNESS,
    "linear_damping": LINEAR_DAMPING,
    "rotational_damping": ROTATIONAL_DAMPING,
    "resistance": ELECTRICAL_RESISTANCE,
    "inductance": ELECTRICAL_INDUCTANCE,
    "friction_coefficient": DIMENSIONLESS,
    "poisson_ratio": DIMENSIONLESS,
    "restitution": DIMENSIONLESS,
    "state_of_charge": DIMENSIONLESS,
    "efficiency": DIMENSIONLESS,
    "gear_ratio": DIMENSIONLESS,
    "ratio": DIMENSIONLESS,
    "coefficients": DIMENSIONLESS,
    "phase": ANGLE,
    "mimic_multiplier": DIMENSIONLESS,
    "mimic_offset": ANGLE,
    "multiplier": DIMENSIONLESS,
    "mesh_scale": DIMENSIONLESS,
}

_INERTIA_FIELDS = {"ixx", "ixy", "ixz", "iyy", "iyz", "izz"}
_SENSOR_KINDS = {
    "sensor", "camera", "depth_camera", "stereo_camera", "lidar", "radar", "imu",
    "gps", "gnss", "odometry", "encoder", "force_torque_sensor", "contact_sensor",
    "proximity_sensor", "event_camera", "thermal_camera", "microphone", "sonar",
}
_CONSTRAINT_KINDS = {
    "constraint", "rigid_loop", "loop_constraint", "gear_constraint", "tendon_constraint",
    "coupling_constraint", "contact_constraint", "parallel_constraint",
}
_SOFT_BODY_KINDS = {"soft_body", "deformable_body", "continuum_body", "flexible_body"}
_GEOMETRY_KINDS = {"geometry", "visual", "collision", "collision_geometry", "visual_geometry"}
_MOBILITY_KINDS = {
    "drive", "differential_drive", "ackermann_drive",
    "mecanum_drive", "omni_drive", "tracked_drive", "legged_drive", "aerial_propulsion",
    "marine_propulsion",
}
_INTERFACE_KINDS = {
    "interface", "command_interface", "state_interface", "hardware_interface",
    "communication", "bus", "network",
}
_ASSEMBLY_KINDS = {"assembly", "robot_assembly", "fixture", "attachment", "end_effector"}
_MATERIAL_KINDS = {"material", "physics_material", "constitutive_law"}
_ASSET_KINDS = {"asset", "mesh_asset", "texture", "collision_asset"}
_PLURAL_REFERENCE_FIELDS = {
    "actuators", "anchors", "contact_links", "frames", "joints", "leg_joints", "links",
    "motors", "propellers", "propeller_joints", "rotor_joints", "rotors", "steering_joints",
    "track_joints", "track_links", "wheel_joints", "wheels",
}


def _span_data(span: Optional[SourceSpan]) -> Optional[List[Any]]:
    return None if span is None else [
        span.start_line, span.start_col, span.end_line, span.end_col, span.source_name,
    ]


def _span_from_data(value: Any) -> Optional[SourceSpan]:
    if value is None:
        return None
    if not isinstance(value, list) or len(value) not in {4, 5} or any(type(part) is not int for part in value[:4]):
        raise RSSModelError("semantic source span must contain four coordinates and an optional source name")
    if len(value) == 5 and value[4] is not None and not isinstance(value[4], str):
        raise RSSModelError("semantic source span source name must be text or null")
    return SourceSpan(*value)


def _encode(value: Any) -> Any:
    if isinstance(value, Quantity):
        return {"$type": "quantity", "magnitude": value.magnitude,
                "dimension": list(value.dimension), "source_unit": value.source_unit}
    if isinstance(value, Symbol):
        return {"$type": "symbol", "value": value.value}
    if isinstance(value, VariableReference):
        return {"$type": "variable_reference", "name": value.name}
    if isinstance(value, ArithmeticExpression):
        return {"$type": "expression", "operator": value.operator,
                "left": _encode(value.left), "right": _encode(value.right),
                "span": _span_data(value.span)}
    if isinstance(value, FunctionExpression):
        return {"$type": "function", "name": value.name,
                "arguments": _encode(value.arguments), "span": _span_data(value.span)}
    if isinstance(value, Mapping):
        return {str(key): _encode(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_encode(item) for item in value]
    if type(value) is float and not math.isfinite(value):
        raise RSSModelError("semantic numeric values must be finite")
    if value is None or type(value) in (str, int, float, bool):
        return value
    raise RSSModelError(f"cannot serialize semantic value of type {type(value).__name__}")


def _decode(value: Any) -> Any:
    if isinstance(value, list):
        return tuple(_decode(item) for item in value)
    if isinstance(value, Mapping):
        kind = value.get("$type")
        if kind == "quantity":
            if set(value) != {"$type", "magnitude", "dimension", "source_unit"}:
                raise RSSModelError("serialized quantity has an invalid shape")
            dimension = value["dimension"]
            if not isinstance(dimension, list) or len(dimension) != 6 or any(type(n) is not int for n in dimension):
                raise RSSModelError("serialized quantity dimension must contain six integer powers")
            magnitude, unit = value["magnitude"], value["source_unit"]
            if type(magnitude) not in (int, float) or not -sys.float_info.max <= magnitude <= sys.float_info.max:
                raise RSSModelError("serialized quantity magnitude must be finite")
            if unit is not None and not isinstance(unit, str):
                raise RSSModelError("serialized quantity source unit must be text or null")
            if unit is not None:
                from stacc.rss.units import UNIT_DEFINITIONS
                if unit not in UNIT_DEFINITIONS or UNIT_DEFINITIONS[unit].dimension != tuple(dimension):
                    raise RSSModelError("serialized quantity source unit disagrees with its dimension", code="RSS-UNIT")
            return Quantity(float(magnitude), tuple(dimension), unit)
        if kind == "symbol":
            if set(value) != {"$type", "value"} or not isinstance(value["value"], str):
                raise RSSModelError("serialized symbol has an invalid shape")
            return Symbol(value["value"])
        if kind == "variable_reference":
            if set(value) != {"$type", "name"} or not isinstance(value["name"], str):
                raise RSSModelError("serialized variable reference has an invalid shape")
            return VariableReference(value["name"])
        if kind == "expression":
            if set(value) != {"$type", "operator", "left", "right", "span"}:
                raise RSSModelError("serialized arithmetic expression has an invalid shape")
            if not isinstance(value["operator"], str):
                raise RSSModelError("serialized arithmetic operator must be text")
            return ArithmeticExpression(value["operator"], _decode(value["left"]),
                                        _decode(value["right"]), _span_from_data(value["span"]))
        if kind == "function":
            if set(value) != {"$type", "name", "arguments", "span"}:
                raise RSSModelError("serialized function expression has an invalid shape")
            if not isinstance(value["name"], str) or not isinstance(value["arguments"], list):
                raise RSSModelError("serialized function name or arguments have an invalid type")
            return FunctionExpression(value["name"], tuple(_decode(value["arguments"])),
                                      _span_from_data(value["span"]))
        if "$type" in value:
            raise RSSModelError(f"unknown semantic value type {kind!r}")
        return {key: _decode(item) for key, item in value.items()}
    if type(value) is float and not math.isfinite(value):
        raise RSSModelError("semantic numeric values must be finite")
    return value


def _decode_mapping(value: Any, label: str) -> Mapping[str, Any]:
    decoded = _decode(value)
    if not isinstance(decoded, Mapping) or any(not isinstance(key, str) for key in decoded):
        raise RSSModelError(f"semantic {label} must be a mapping with text keys")
    return decoded


def _element_to_dict(element: ModelElement) -> Dict[str, Any]:
    selector = None
    if element.selector is not None:
        selector = {"element": element.selector.element, "id": element.selector.id,
                    "classes": list(element.selector.classes),
                    "attr": list(element.selector.attr) if element.selector.attr else None}
    return {
        "kind": element.kind,
        "name": element.name,
        "properties": _encode(element.properties),
        "children": [_element_to_dict(child) for child in element.children],
        "span": _span_data(element.span),
        "property_spans": {key: _span_data(span) for key, span in element.property_spans.items()},
        "parameters": _encode(element.parameters),
        "selector": selector,
    }


def _element_from_dict(value: Any) -> ModelElement:
    keys = {"kind", "name", "properties", "children", "span", "property_spans", "parameters", "selector"}
    if not isinstance(value, Mapping) or set(value) != keys:
        raise RSSModelError("semantic model element has an invalid shape")
    if not isinstance(value["kind"], str) or (value["name"] is not None and not isinstance(value["name"], str)):
        raise RSSModelError("semantic model element kind or name has an invalid type")
    if not isinstance(value["properties"], Mapping) or not isinstance(value["parameters"], Mapping):
        raise RSSModelError("semantic model properties and parameters must be mappings")
    if not isinstance(value["children"], list) or not isinstance(value["property_spans"], Mapping):
        raise RSSModelError("semantic model children or property spans have an invalid type")
    selector = value["selector"]
    if selector is not None:
        selector_keys = {"element", "id", "classes", "attr"}
        if not isinstance(selector, Mapping) or set(selector) != selector_keys or not isinstance(selector["classes"], list):
            raise RSSModelError("semantic selector has an invalid shape")
        if (any(value is not None and not isinstance(value, str)
                for value in (selector["element"], selector["id"])) or
                any(not isinstance(name, str) for name in selector["classes"])):
            raise RSSModelError("semantic selector identifiers must be strings")
        attr = selector["attr"]
        if attr is not None:
            if not isinstance(attr, list) or len(attr) != 2 or not all(isinstance(part, str) for part in attr):
                raise RSSModelError("semantic selector attribute must contain two strings")
            attr = tuple(attr)
        selector = Selector(selector["element"], selector["id"], list(selector["classes"]), attr)
    spans = {key: _span_from_data(span) for key, span in value["property_spans"].items()}
    if any(span is None for span in spans.values()):
        raise RSSModelError("property source spans cannot be null")
    return ModelElement(
        kind=value["kind"], name=value["name"], properties=_decode_mapping(value["properties"], "element properties"),
        children=tuple(_element_from_dict(child) for child in value["children"]),
        span=_span_from_data(value["span"]), property_spans=spans,
        parameters=_decode_mapping(value["parameters"], "element parameters"), selector=selector,
    )


def _symbol_or_text(value: Any) -> Optional[str]:
    if isinstance(value, Symbol):
        return value.value
    if isinstance(value, str):
        return value
    return None


def _value(value: Any, source_name: Optional[str]) -> Any:
    if isinstance(value, NumberValue):
        try:
            return quantity(value.value, value.unit)
        except UnitError as exc:
            where = ""
            if value.span is not None:
                origin = value.span.source_name or source_name or "<rss>"
                where = f" at {origin}:{value.span.start_line}:{value.span.start_col}"
            raise RSSModelError(f"invalid dimensioned value{where}: {exc}", span=value.span) from exc
    if isinstance(value, IdentifierValue):
        return Symbol(str(value))
    if isinstance(value, VarRef):
        return VariableReference(value.name)
    if isinstance(value, ParsedExpression):
        return ArithmeticExpression(
            value.operator,
            _value(value.left, source_name),
            _value(value.right, source_name) if value.right is not None else None,
            value.span,
        )
    if isinstance(value, ParsedFunctionCall):
        return FunctionExpression(
            value.name,
            tuple(_value(argument, source_name) for argument in value.arguments),
            value.span,
        )
    if isinstance(value, list):
        return tuple(_value(item, source_name) for item in value)
    return value


def _element(block: Block, source_name: Optional[str]) -> ModelElement:
    properties = {key: _value(value, source_name) for key, value in block.properties.items()}
    declared_name = _symbol_or_text(properties.get("name"))
    return ModelElement(
        kind=block.name,
        name=block.label or declared_name,
        properties=properties,
        children=tuple(_element(child, source_name) for child in block.children),
        span=block.span,
        property_spans=dict(block.property_spans),
        parameters={key: _value(value, source_name) for key, value in block.var_decls.items()},
        selector=block.selector,
    )


def _walk(elements: Iterable[ModelElement], *, include_rules=False) -> Iterable[ModelElement]:
    for element in elements:
        yield element
        # A bare type selector such as style { link { ... } } describes
        # presentation. Its spelling does not declare a second physical link.
        if include_rules or element.kind not in {"style", "appearance"}:
            yield from _walk(element.children, include_rules=include_rules)


def _unique_elements(elements: Iterable[ModelElement]) -> Tuple[ModelElement, ...]:
    seen: set[int] = set()
    unique: List[ModelElement] = []
    for element in elements:
        identity = id(element)
        if identity not in seen:
            seen.add(identity)
            unique.append(element)
    return tuple(unique)


def _create_robot_model(
    name: str,
    properties: Mapping[str, Any],
    elements: Tuple[ModelElement, ...],
    source_name: Optional[str],
    extension_schemas: Tuple[str, ...] = (),
    rss_version: str = "1.0",
) -> RobotModel:
    flat = tuple(_walk(elements, include_rules=rss_version == "1.0"))

    def members(*containers):
        return tuple(child for element in flat if element.kind in containers for child in element.children
                     if rss_version == "1.0" or "::" not in child.kind)
    joints = tuple(
        KinematicEdge(
            name=element.name or "",
            parent=_property_text(element, "parent") or "",
            child=_property_text(element, "child") or "",
            joint_type=_property_text(element, "type") or "",
            properties=element.properties,
            span=element.span,
        )
        for element in flat
        if element.kind == "joint"
    )
    return RobotModel(
        name=name,
        properties=properties,
        elements=elements,
        links=tuple(element for element in flat if element.kind == "link"),
        joints=joints,
        frames=tuple(element for element in flat if element.kind == "frame" or
                     (rss_version == "2.0" and element.kind == "moving_frame")),
        actuators=_unique_elements(
            tuple(element for element in flat if element.kind == "actuator")
            + members("actuators")
        ),
        sensors=_unique_elements(
            tuple(element for element in flat if element.kind in _SENSOR_KINDS)
            + members("sensors")
        ),
        constraints=_unique_elements(
            tuple(element for element in flat if element.kind in _CONSTRAINT_KINDS)
            + members("constraints")
        ),
        transmissions=_unique_elements(
            tuple(element for element in flat if element.kind == "transmission")
            + members("transmissions")
        ),
        power_sources=_unique_elements(
            tuple(element for element in flat if element.kind in {"power", "power_source", "battery"})
            + members("power_system", "power_sources")
        ),
        source_name=source_name,
        extension_schemas=extension_schemas,
        soft_bodies=tuple(element for element in flat if element.kind in _SOFT_BODY_KINDS),
        geometries=tuple(element for element in flat if element.kind in _GEOMETRY_KINDS),
        mobility_systems=_unique_elements(
            tuple(element for element in flat if element.kind in _MOBILITY_KINDS or
                  element.kind in {"mobility", "locomotion"} and element.name)
            + members("mobility", "locomotion")
        ),
        interfaces=_unique_elements(
            tuple(element for element in flat if element.kind in _INTERFACE_KINDS)
            + members("interfaces")
        ),
        assemblies=_unique_elements(
            tuple(element for element in flat if element.kind in _ASSEMBLY_KINDS)
            + members("assemblies")
        ),
        materials=_unique_elements(
            tuple(element for element in flat if element.kind in _MATERIAL_KINDS)
            + members("materials")
        ),
        assets=_unique_elements(
            tuple(element for element in flat if element.kind in _ASSET_KINDS)
            + members("assets")
        ),
        rss_version=rss_version,
    )


def _require_named(elements: Sequence[ModelElement], kind: str) -> Dict[str, ModelElement]:
    found: Dict[str, ModelElement] = {}
    for element in elements:
        if element.kind != kind:
            continue
        if not element.name:
            raise RSSModelError(f"{kind} blocks need a label or a non-empty name property", span=element.span)
        if element.name in found:
            raise RSSModelError(f"duplicate {kind} name {element.name!r}", span=element.span)
        found[element.name] = element
    return found


def _require_unique_instances(elements: Sequence[ModelElement], category: str) -> None:
    seen: set[str] = set()
    for element in elements:
        if not element.name:
            raise RSSModelError(f"{category} entries need stable names", span=element.span)
        if element.name in seen:
            raise RSSModelError(f"duplicate {category} name {element.name!r}", span=element.span)
        seen.add(element.name)


def _property_text(element: ModelElement, key: str) -> Optional[str]:
    return _symbol_or_text(element.properties.get(key))


def _reference_values(value: Any, *, span: Optional[SourceSpan] = None) -> Tuple[str, ...]:
    values = value if isinstance(value, tuple) else (value,)
    references = tuple(_symbol_or_text(item) for item in values)
    if any(reference is None for reference in references):
        raise RSSModelError("model reference properties must contain names", span=span)
    return tuple(reference for reference in references if reference is not None)


def _require_reference_count(
    element: ModelElement,
    property_name: str,
    *,
    minimum: int,
    maximum: Optional[int] = None,
) -> Tuple[str, ...]:
    span = element.property_spans.get(property_name, element.span)
    if property_name not in element.properties:
        count_rule = f"at least {minimum}" if maximum is None else f"between {minimum} and {maximum}"
        raise RSSModelError(
            f"{element.kind} {element.name or '<unnamed>'!r} requires {count_rule} {property_name}",
            span=span,
        )
    references = _reference_values(element.properties[property_name], span=span)
    if len(set(references)) != len(references):
        raise RSSModelError(
            f"{element.kind} {element.name or '<unnamed>'!r} {property_name} cannot contain duplicates",
            span=span,
        )
    if len(references) < minimum or (maximum is not None and len(references) > maximum):
        count_rule = f"at least {minimum}" if maximum is None else f"between {minimum} and {maximum}"
        raise RSSModelError(
            f"{element.kind} {element.name or '<unnamed>'!r} requires {count_rule} {property_name}",
            span=span,
        )
    return references


def _extension_registry(schemas: Sequence[ExtensionSchema]) -> Dict[str, ExtensionSchema]:
    by_kind: Dict[str, ExtensionSchema] = {}
    ids: set[str] = set()
    for schema in schemas:
        if (not isinstance(schema.schema_id, str) or not schema.schema_id or
                not isinstance(schema.version, str) or not schema.version or
                not isinstance(schema.block_kind, str) or "::" not in schema.block_kind):
            raise RSSModelError("extension schemas need an id, version, and qualified block kind")
        if ("@" in schema.schema_id or "@" in schema.version or
                not schema.schema_id.strip() or not schema.version.strip()):
            raise RSSModelError("extension schema id and version must be non-empty and cannot contain @")
        if schema.provenance is not None and (
            not isinstance(schema.provenance, str) or not schema.provenance.strip()
        ):
            raise RSSModelError(f"extension schema {schema.key!r} provenance must be non-empty text")
        if type(schema.allow_unknown_fields) is not bool:
            raise RSSModelError(f"extension schema {schema.key!r} allow_unknown_fields must be boolean")
        if not isinstance(schema.fields, Mapping):
            raise RSSModelError(f"extension schema {schema.key!r} fields must be a mapping")
        if schema.child_kinds is not None and (
            not isinstance(schema.child_kinds, tuple) or
            any(not isinstance(kind, str) for kind in schema.child_kinds)
        ):
            raise RSSModelError(f"extension schema {schema.key!r} child kinds must be text")
        if schema.block_kind in by_kind:
            raise RSSModelError(f"duplicate extension schema for {schema.block_kind!r}")
        if schema.key in ids:
            raise RSSModelError(f"duplicate extension schema id {schema.key!r}")
        for field_name, rule in schema.fields.items():
            if not isinstance(field_name, str) or not field_name or not isinstance(rule, ExtensionField):
                raise RSSModelError(f"invalid field declaration in extension schema {schema.key!r}")
            if not isinstance(rule.kind, str) or rule.kind not in {"any", "number", "string", "symbol", "boolean", "array"}:
                raise RSSModelError(f"unsupported extension field type {rule.kind!r}")
            if rule.item_kind is not None and (
                not isinstance(rule.item_kind, str) or rule.item_kind not in {"number", "string", "symbol", "boolean"}
            ):
                raise RSSModelError(f"unsupported extension array item type {rule.item_kind!r}")
            if rule.reference_kind is not None and (
                not isinstance(rule.reference_kind, str) or not rule.reference_kind.strip()
            ):
                raise RSSModelError(f"extension field {field_name!r} reference type must be non-empty text")
            if rule.item_kind is not None and rule.kind != "array":
                raise RSSModelError(f"extension field {field_name!r} item_kind requires kind=array")
            if rule.reference_kind is not None and rule.kind not in {"symbol", "array"}:
                raise RSSModelError(f"extension field {field_name!r} references must be symbols or symbol arrays")
            if rule.reference_kind is not None and rule.kind == "array" and rule.item_kind != "symbol":
                raise RSSModelError(
                    f"extension field {field_name!r} reference arrays must declare item_kind=symbol"
                )
            if type(rule.required) is not bool or type(rule.allow_unitless) is not bool:
                raise RSSModelError(f"extension field {field_name!r} flags must be boolean")
            if rule.dimension is not None and (
                not isinstance(rule.dimension, tuple) or len(rule.dimension) != 6 or
                any(type(power) is not int for power in rule.dimension)
            ):
                raise RSSModelError(f"extension field {field_name!r} dimension must contain six integer powers")
            for bound in (rule.minimum, rule.maximum):
                if bound is not None and (type(bound) not in (int, float) or not math.isfinite(float(bound))):
                    raise RSSModelError(f"extension field {field_name!r} bounds must be finite numbers")
            if not isinstance(rule.choices, tuple) or any(not isinstance(choice, str) for choice in rule.choices):
                raise RSSModelError(f"extension field {field_name!r} choices must be text")
            for count in (rule.min_items, rule.max_items):
                if count is not None and (type(count) is not int or count < 0):
                    raise RSSModelError(f"extension field {field_name!r} item bounds must be non-negative integers")
            if rule.minimum is not None and rule.maximum is not None and rule.minimum > rule.maximum:
                raise RSSModelError(f"invalid bounds for extension field {field_name!r}")
            if rule.min_items is not None and rule.max_items is not None and rule.min_items > rule.max_items:
                raise RSSModelError(f"invalid array bounds for extension field {field_name!r}")
        by_kind[schema.block_kind] = schema
        ids.add(schema.key)
    return by_kind


def _validate_extension_field(
    element: ModelElement,
    name: str,
    value: Any,
    rule: ExtensionField,
    references: Mapping[str, Mapping[str, ModelElement]],
) -> None:
    span = element.property_spans.get(name, element.span)
    if rule.kind == "string" and not isinstance(value, str):
        raise RSSModelError(f"extension field {name!r} must be a string", span=span, code="RSS-EXTENSION-FIELD")
    if rule.kind == "symbol" and not isinstance(value, Symbol):
        raise RSSModelError(f"extension field {name!r} must be a bare symbol", span=span, code="RSS-EXTENSION-FIELD")
    if rule.kind == "boolean":
        is_bool = type(value) is bool or isinstance(value, Symbol) and value.value in {"true", "false"}
        if not is_bool:
            raise RSSModelError(f"extension field {name!r} must be a boolean", span=span, code="RSS-EXTENSION-FIELD")
    if rule.kind == "array" and not isinstance(value, tuple):
        raise RSSModelError(f"extension field {name!r} must be an array", span=span, code="RSS-EXTENSION-FIELD")

    values = value if isinstance(value, tuple) else (value,)
    item_kind = rule.item_kind if rule.kind == "array" else None
    for item in values:
        expected_kind = item_kind
        if expected_kind == "number" and not isinstance(item, Quantity):
            raise RSSModelError(f"extension field {name!r} items must be numeric", span=span, code="RSS-EXTENSION-FIELD")
        if expected_kind == "string" and not isinstance(item, str):
            raise RSSModelError(f"extension field {name!r} items must be strings", span=span, code="RSS-EXTENSION-FIELD")
        if expected_kind == "symbol" and not isinstance(item, Symbol):
            raise RSSModelError(f"extension field {name!r} items must be symbols", span=span, code="RSS-EXTENSION-FIELD")
        if expected_kind == "boolean":
            if not (type(item) is bool or isinstance(item, Symbol) and item.value in {"true", "false"}):
                raise RSSModelError(f"extension field {name!r} items must be booleans", span=span, code="RSS-EXTENSION-FIELD")
    numeric = tuple(item for item in values if isinstance(item, Quantity))
    if rule.kind == "number" and (len(numeric) != 1 or isinstance(value, tuple)):
        raise RSSModelError(f"extension field {name!r} must be a number", span=span, code="RSS-EXTENSION-FIELD")
    if rule.dimension is not None:
        if len(numeric) != len(values):
            raise RSSModelError(f"extension field {name!r} must contain numeric values", span=span, code="RSS-EXTENSION-FIELD")
        for index, item in enumerate(numeric):
            allowed_dimensions = {rule.dimension}
            if rule.allow_unitless:
                allowed_dimensions.add(DIMENSIONLESS)
            if item.dimension not in allowed_dimensions:
                raise RSSModelError(f"extension field {name!r} has incompatible physical units", span=span, code="RSS-EXTENSION-FIELD")
            if rule.minimum is not None and item.magnitude < rule.minimum:
                raise RSSModelError(f"extension field {name!r} is below its minimum", span=span, code="RSS-EXTENSION-FIELD")
            if rule.maximum is not None and item.magnitude > rule.maximum:
                raise RSSModelError(f"extension field {name!r} is above its maximum", span=span, code="RSS-EXTENSION-FIELD")
    elif rule.minimum is not None or rule.maximum is not None:
        if len(numeric) != len(values):
            raise RSSModelError(f"extension field {name!r} must be numeric to apply bounds", span=span, code="RSS-EXTENSION-FIELD")
        for item in numeric:
            if rule.minimum is not None and item.magnitude < rule.minimum:
                raise RSSModelError(f"extension field {name!r} is below its minimum", span=span, code="RSS-EXTENSION-FIELD")
            if rule.maximum is not None and item.magnitude > rule.maximum:
                raise RSSModelError(f"extension field {name!r} is above its maximum", span=span, code="RSS-EXTENSION-FIELD")
    if rule.min_items is not None or rule.max_items is not None:
        if not isinstance(value, tuple):
            raise RSSModelError(f"extension field {name!r} must be an array", span=span, code="RSS-EXTENSION-FIELD")
        if rule.min_items is not None and len(value) < rule.min_items:
            raise RSSModelError(f"extension field {name!r} has too few items", span=span, code="RSS-EXTENSION-FIELD")
        if rule.max_items is not None and len(value) > rule.max_items:
            raise RSSModelError(f"extension field {name!r} has too many items", span=span, code="RSS-EXTENSION-FIELD")
    if rule.choices:
        candidates = values if isinstance(value, tuple) else (value,)
        for item in candidates:
            candidate = item.value if isinstance(item, Symbol) else item
            if candidate not in rule.choices:
                raise RSSModelError(f"extension field {name!r} has unsupported value {candidate!r}", span=span, code="RSS-EXTENSION-FIELD")
    if rule.reference_kind is not None:
        if not isinstance(value, tuple) and not isinstance(value, Symbol):
            raise RSSModelError(f"extension field {name!r} must contain named references", span=span, code="RSS-EXTENSION-FIELD")
        ref_values = values if isinstance(value, tuple) else (value,)
        known = references.get(rule.reference_kind, {})
        for reference in ref_values:
            reference_name = _symbol_or_text(reference)
            if reference_name is None or reference_name not in known:
                raise RSSModelError(
                    f"extension field {name!r} references unknown {rule.reference_kind} {reference_name!r}",
                    span=span, code="RSS-EXTENSION-REFERENCE",
                )


def _validate_extension_elements(
    elements: Sequence[ModelElement], schemas: Sequence[ExtensionSchema],
    references: Mapping[str, Mapping[str, ModelElement]],
) -> Tuple[str, ...]:
    by_kind = _extension_registry(schemas)
    used: set[str] = set()
    for element in _walk(elements):
        if "::" not in element.kind:
            continue
        schema = by_kind.get(element.kind)
        if schema is None:
            raise RSSModelError(
                f"namespaced block {element.kind!r} has no registered extension schema",
                span=element.span, code="RSS-EXTENSION-SCHEMA",
            )
        used.add(schema.key)
        for field_name, rule in schema.fields.items():
            if rule.required and field_name not in element.properties:
                raise RSSModelError(
                    f"{element.kind} requires extension field {field_name!r}", span=element.span, code="RSS-EXTENSION-FIELD"
                )
        if not schema.allow_unknown_fields:
            unknown = set(element.properties) - set(schema.fields)
            if unknown:
                name = sorted(unknown)[0]
                raise RSSModelError(
                    f"{element.kind} has undeclared extension field {name!r}",
                    span=element.property_spans.get(name, element.span), code="RSS-EXTENSION-FIELD",
                )
        for field_name, value in element.properties.items():
            rule = schema.fields.get(field_name)
            if rule is not None:
                _validate_extension_field(element, field_name, value, rule, references)
        if schema.child_kinds is not None:
            invalid = [child.kind for child in element.children if child.kind not in schema.child_kinds]
            if invalid:
                raise RSSModelError(
                    f"{element.kind} does not allow child block {invalid[0]!r}",
                    span=element.span, code="RSS-EXTENSION-SCHEMA",
                )
    return tuple(sorted(used))


_TYPED_REFERENCE_FIELDS = {
    "drive": {"base_frame": "frame_or_link", "joints": "joint", "actuators": "actuator"},
    "interface": {
        "joint": "joint", "joints": "joint", "actuator": "actuator",
        "actuators": "actuator", "link": "link", "links": "link", "frame": "frame",
    },
    "command_interface": {
        "joint": "joint", "actuator": "actuator", "frame": "frame", "link": "link",
    },
    "state_interface": {
        "joint": "joint", "actuator": "actuator", "frame": "frame", "link": "link",
    },
    "hardware_interface": {
        "joint": "joint", "joints": "joint", "actuator": "actuator",
        "actuators": "actuator", "frame": "frame", "link": "link",
    },
    "differential_drive": {
        "left_wheel": "link", "right_wheel": "link", "wheel_joints": "joint",
        "joints": "joint", "actuators": "actuator", "motors": "actuator",
        "base_frame": "frame_or_link",
    },
    "ackermann_drive": {
        "wheel_joints": "joint", "steering_joints": "joint", "joints": "joint",
        "wheels": "link", "links": "link", "actuators": "actuator", "base_frame": "frame_or_link",
    },
    "mecanum_drive": {
        "wheel_joints": "joint", "joints": "joint", "wheels": "link",
        "actuators": "actuator", "base_frame": "frame_or_link",
    },
    "omni_drive": {
        "wheel_joints": "joint", "joints": "joint", "wheels": "link",
        "actuators": "actuator", "base_frame": "frame_or_link",
    },
    "tracked_drive": {
        "track_joints": "joint", "joints": "joint", "track_links": "link",
        "links": "link", "actuators": "actuator", "base_frame": "frame_or_link",
    },
    "legged_drive": {
        "joints": "joint", "leg_joints": "joint", "contact_links": "link",
        "links": "link", "actuators": "actuator", "base_frame": "frame_or_link",
    },
    "aerial_propulsion": {
        "rotor_joints": "joint", "joints": "joint", "rotors": "link",
        "actuators": "actuator", "base_frame": "frame_or_link",
    },
    "marine_propulsion": {
        "propeller_joints": "joint", "joints": "joint", "propellers": "link",
        "actuators": "actuator", "base_frame": "frame_or_link",
    },
    "tendon_constraint": {
        "anchors": "frame_or_link",
    },
}


def _validate_robot_model(
    model: RobotModel,
    *,
    extension_schemas: Sequence[ExtensionSchema] = (),
) -> Tuple[str, ...]:
    from stacc.rss.core_schema import validate_core_schema
    validate_core_schema(model)
    from stacc.rss.identity_model import identity_view
    identity_view(model)
    from stacc.rss.design_profile import design_profiles
    design_profiles(model)
    from stacc.rss.extension_schema_io import validate_extension_versions
    validate_extension_versions(model, extension_schemas)
    all_elements = tuple(_walk(model.elements, include_rules=model.rss_version == "1.0"))
    for element in all_elements:
        # Namespaced fields belong exclusively to their registered schema.
        if "::" not in element.kind:
            if model.rss_version == "2.0":
                from stacc.rss.field_contracts import validate_field_contracts
                validate_field_contracts(element)
            _validate_model_fields(element, strict_units=model.rss_version == "2.0")
            _validate_geometry_element(element)
    links = _require_named(all_elements, "link")
    joints_by_name = _require_named(all_elements, "joint")
    frames = _require_named(all_elements, "frame")
    if model.rss_version == "2.0":
        for name, element in _require_named(all_elements, "moving_frame").items():
            if name in frames:
                raise RSSModelError(f"duplicate frame name {name!r}", span=element.span)
            frames[name] = element
    _require_named(all_elements, "actuator")
    _require_named(all_elements, "sensor")
    _require_named(all_elements, "constraint")
    _require_named(all_elements, "transmission")
    _require_unique_instances(model.sensors, "sensor")
    _require_unique_instances(model.actuators, "actuator")
    _require_unique_instances(model.constraints, "constraint")
    _require_unique_instances(model.transmissions, "transmission")
    _require_unique_instances(model.power_sources, "power source")
    _require_unique_instances(model.soft_bodies, "soft body")
    _require_unique_instances(model.mobility_systems, "mobility system")
    _require_unique_instances(model.interfaces, "interface")
    _require_unique_instances(model.assemblies, "assembly")
    _require_unique_instances(model.materials, "material")
    _require_unique_instances(model.assets, "asset")
    materials = {element.name: element for element in model.materials if element.name}
    assets = {element.name: element for element in model.assets if element.name}
    for material in materials.values():
        _validate_material(material)
    # RSS 2.0 soft-body semantics are independent of runtime projection.
    from stacc.rss.soft_model import soft_body_views
    soft_body_views(model)
    from stacc.rss.assembly_model import assembly_views
    assembly_views(model)
    for asset in assets.values():
        _validate_asset(asset)
    for group in (links, frames, joints_by_name):
        if "world" in group:
            raise RSSModelError("'world' is reserved and cannot name a link, joint, or frame",
                                span=group["world"].span, code="RSS-REFERENCE")
    structural_names = [set(links), set(joints_by_name), set(frames)]
    for left_index, left in enumerate(structural_names):
        for right in structural_names[left_index + 1:]:
            collisions = left & right
            if collisions:
                collision = sorted(collisions)[0]
                raise RSSModelError(
                    f"structural model element name {collision!r} must be unique across links, joints, and frames",
                    span=next(e.span for e in reversed(all_elements)
                              if e.kind in {"link", "frame", "moving_frame", "joint"} and e.name == collision),
                    code="RSS-REFERENCE",
                )

    edges: List[KinematicEdge] = []
    for name, element in joints_by_name.items():
        parent = _property_text(element, "parent")
        child = _property_text(element, "child")
        joint_type = _property_text(element, "type")
        if not parent or not child or not joint_type:
            raise RSSModelError(
                f"joint {name!r} requires parent, child, and type properties", span=element.span
            )
        if parent not in links:
            raise RSSModelError(f"joint {name!r} references unknown parent link {parent!r}",
                                code="RSS-REFERENCE", span=element.property_spans.get("parent", element.span))
        if child not in links:
            raise RSSModelError(f"joint {name!r} references unknown child link {child!r}",
                                code="RSS-REFERENCE", span=element.property_spans.get("child", element.span))
        if parent == child:
            raise RSSModelError(f"joint {name!r} cannot connect a link to itself", span=element.span)
        if joint_type not in _JOINT_KINDS and not joint_type.startswith("x-"):
            allowed = ", ".join(sorted(_JOINT_KINDS))
            raise RSSModelError(
                f"joint {name!r} has unknown type {joint_type!r}; expected a standard joint kind "
                f"or a namespaced x-* kind ({allowed})",
                span=element.span,
            )
        limits = element.properties.get("limits")
        if limits is not None:
            if joint_type not in {"revolute", "prismatic", "helical", "screw"}:
                raise RSSModelError(
                    f"joint {name!r} uses scalar limits with non-scalar type {joint_type!r}",
                    span=element.property_spans.get("limits", element.span),
                )
            if not isinstance(limits, tuple) or len(limits) != 2:
                raise RSSModelError(
                    f"joint {name!r} limits must be a [lower, upper] pair",
                    span=element.property_spans.get("limits", element.span),
                )
            lower, upper = limits
            limit_span = element.property_spans.get("limits", element.span)
            if not isinstance(lower, Quantity) or not isinstance(upper, Quantity):
                raise RSSModelError(f"joint {name!r} limits must be numeric", span=limit_span)
            if lower.dimension != upper.dimension:
                raise RSSModelError(f"joint {name!r} limits must use matching units", span=limit_span)
            if lower.magnitude >= upper.magnitude:
                raise RSSModelError(
                    f"joint {name!r} lower limit must be less than its upper limit",
                    span=limit_span,
                )
        for lower_key, upper_key in (("lower", "upper"), ("min_position", "max_position")):
            if lower_key not in element.properties or upper_key not in element.properties:
                continue
            lower = element.properties[lower_key]
            upper = element.properties[upper_key]
            bounds_span = element.property_spans.get(lower_key, element.span)
            if not isinstance(lower, Quantity) or not isinstance(upper, Quantity):
                raise RSSModelError(
                    f"joint {name!r} {lower_key}/{upper_key} bounds must be numeric",
                    span=bounds_span,
                )
            if lower.dimension != upper.dimension:
                raise RSSModelError(
                    f"joint {name!r} {lower_key}/{upper_key} bounds must use matching units",
                    span=bounds_span,
                )
            if lower.magnitude >= upper.magnitude:
                raise RSSModelError(
                    f"joint {name!r} {lower_key} must be less than {upper_key}",
                    span=bounds_span,
                )
        edges.append(KinematicEdge(name, parent, child, joint_type, element.properties, element.span))

    for frame in frames.values():
        parent = _property_text(frame, "parent")
        if not parent:
            raise RSSModelError(f"frame {frame.name!r} requires a parent", span=frame.span)
        if parent != "world" and parent not in links and parent not in frames and parent not in joints_by_name:
            raise RSSModelError(f"frame {frame.name!r} references unknown parent {parent!r}",
                                code="RSS-REFERENCE", span=frame.property_spans.get("parent", frame.span))
    for frame_name in frames:
        visited: set[str] = set()
        current = frame_name
        while current in frames:
            if current in visited:
                raise RSSModelError(f"frame graph contains a cycle at {current!r}", span=frames[current].span)
            visited.add(current)
            next_parent = _property_text(frames[current], "parent")
            if next_parent is None:
                break
            current = next_parent

    for actuator in model.actuators:
        target = _property_text(actuator, "joint")
        if target is not None and target not in joints_by_name:
            raise RSSModelError(
                f"actuator {actuator.name or '<unnamed>'!r} references unknown joint {target!r}",
                span=actuator.span,
            )

    mimic_targets: Dict[str, str] = {}
    for element in all_elements:
        if element.kind == "joint":
            mimic_values = {
                property_name: _property_text(element, property_name)
                for property_name in ("mimic", "mimic_joint")
                if property_name in element.properties
            }
            if any(target is None for target in mimic_values.values()):
                property_name = next(key for key, target in mimic_values.items() if target is None)
                raise RSSModelError(
                    f"joint {element.name!r} {property_name} must name another joint",
                    span=element.property_spans.get(property_name, element.span),
                )
            targets = {target for target in mimic_values.values() if target is not None}
            if len(targets) > 1:
                raise RSSModelError(
                    f"joint {element.name!r} gives conflicting mimic references",
                    span=element.span,
                )
            target = next(iter(targets), None)
            if target is not None:
                if target not in joints_by_name:
                    raise RSSModelError(
                        f"joint {element.name!r} references unknown mimic joint {target!r}",
                        span=element.property_spans.get("mimic", element.property_spans.get("mimic_joint", element.span)),
                    )
                if target == element.name:
                    raise RSSModelError(f"joint {element.name!r} cannot mimic itself", span=element.span)
                slave_type = _property_text(element, "type")
                master_type = _property_text(joints_by_name[target], "type")
                scalar_joint_types = {"revolute", "continuous", "prismatic", "helical", "screw"}
                if slave_type not in scalar_joint_types or master_type not in scalar_joint_types:
                    raise RSSModelError(
                        f"mimic joints must both have scalar coordinates ({element.name!r} -> {target!r})",
                        span=element.span,
                    )
                slave_dimension = LENGTH if slave_type == "prismatic" else ANGLE
                master_dimension = LENGTH if master_type == "prismatic" else ANGLE
                if slave_dimension != master_dimension:
                    raise RSSModelError(
                        f"mimic joints {element.name!r} and {target!r} use incompatible coordinates",
                        span=element.span,
                    )
                mimic_targets[element.name or ""] = target

        if element.kind in (_CONSTRAINT_KINDS | {"transmission"}):
            for property_name, known in (("links", links), ("link", links),
                                         ("joints", joints_by_name), ("joint", joints_by_name),
                                         ("frames", frames), ("frame", frames)):
                if property_name not in element.properties:
                    continue
                for reference in _reference_values(
                    element.properties[property_name], span=element.property_spans.get(property_name, element.span)
                ):
                    if reference not in known:
                        raise RSSModelError(
                            f"{element.kind} {element.name or '<unnamed>'!r} references unknown "
                            f"{property_name.rstrip('s')} {reference!r}",
                            span=element.property_spans.get(property_name, element.span),
                        )

    for sensor in model.sensors:
        mount_property = "frame" if "frame" in sensor.properties else "mount" if "mount" in sensor.properties else None
        if mount_property is None:
            if model.rss_version == "2.0":
                raise RSSModelError(
                    f"sensor {sensor.name or sensor.kind!r} requires a frame or mount reference in RSS 2.0",
                    span=sensor.span,
                )
            continue
        if mount_property is not None:
            mounts = _reference_values(
                sensor.properties[mount_property],
                span=sensor.property_spans.get(mount_property, sensor.span),
            )
            if len(mounts) != 1 or (mounts[0] != "world" and mounts[0] not in links and mounts[0] not in frames and mounts[0] not in joints_by_name):
                target = mounts[0] if mounts else "<none>"
                raise RSSModelError(
                    f"sensor {sensor.name or sensor.kind!r} references unknown mount {target!r}",
                    span=sensor.property_spans.get(mount_property, sensor.span),
                )
    for element in all_elements:
        material_name = _property_text(element, "material")
        if element.kind in _GEOMETRY_KINDS and (material_name is not None or
                model.rss_version == "2.0" and "material" in element.properties):
            if material_name not in materials:
                raise RSSModelError(
                    (f"{element.kind} {element.name or '<unnamed>'!r} references unknown material {material_name!r}"
                     if material_name else f"{element.kind} material must name a declared material"),
                    code="RSS-REFERENCE",
                    span=element.property_spans.get("material", element.span),
                )
        asset_fields = ("asset", "texture", "albedo_map", "normal_map", "roughness_map",
                        "metallic_map", "emission_map", "displacement_map", "height_map")
        if element.kind in _GEOMETRY_KINDS | _MATERIAL_KINDS:
            for property_name in asset_fields:
                if property_name not in element.properties:
                    continue
                asset_name = _property_text(element, property_name)
                if asset_name is None:
                    raise RSSModelError(
                        f"{element.kind} property {property_name!r} must name a declared asset",
                        span=element.property_spans.get(property_name, element.span),
                    )
                if asset_name not in assets:
                    raise RSSModelError(
                        f"{element.kind} {element.name or '<unnamed>'!r} references unknown asset {asset_name!r}",
                        span=element.property_spans.get(property_name, element.span),
                    )
    # Body nodes, modal samples and assembly members have a local namespace.
    # An unqualified extension reference must still identify exactly one target.
    scoped = {"deformable_node", "deformable_element", "deformable_attachment",
              "soft_segment", "segment_attachment", "assembly_member", "assembly_mount",
              "mode_displacement", "mode_shape", "reduced_mode", "deformation_mode",
              "power_interval", "power_load", "motor_point", "thrust_sample",
              "attachment_sample", "gear_stage", "drive_point",
              "track", "wheel", "steering", "leg", "ground_contact", "propulsor",
              "tendon_node_anchor", "tendon_frame_anchor", "tendon_pulley", "tendon_waypoint"}
    ambiguous = set()
    references: Dict[str, Dict[str, ModelElement]] = {}
    for element in all_elements:
        if not element.name:
            continue
        by_name = references.setdefault(element.kind, {})
        identity = (element.kind, element.name)
        if identity in ambiguous:
            continue
        if element.name in by_name:
            if model.rss_version == "2.0" and element.kind in scoped:
                ambiguous.add(identity)
                del by_name[element.name]
                continue
            raise RSSModelError(
                f"duplicate {element.kind} name {element.name!r} makes extension references ambiguous",
                span=element.span,
            )
        by_name[element.name] = element
    # Standard category aliases resolve all concrete sensor and actuator kinds.
    references["sensor"] = {element.name: element for element in model.sensors if element.name}
    references["actuator"] = {element.name: element for element in model.actuators if element.name}
    references["material"] = {element.name: element for element in model.materials if element.name}
    references["asset"] = {element.name: element for element in model.assets if element.name}
    references["link"] = links
    references["joint"] = joints_by_name
    references["frame"] = frames
    for element in all_elements:
        property_types = _TYPED_REFERENCE_FIELDS.get(element.kind, {})
        for property_name, target_kind in property_types.items():
            if property_name not in element.properties:
                continue
            target_map = references.get(target_kind, {})
            if target_kind == "frame_or_link":
                target_map = {**references.get("frame", {}), **references.get("link", {})}
            span = element.property_spans.get(property_name, element.span)
            found = _reference_values(element.properties[property_name], span=span)
            expected_count = None if property_name in _PLURAL_REFERENCE_FIELDS else 1
            if not found or (expected_count is not None and len(found) != expected_count):
                expectation = "one or more names" if expected_count is None else "one name"
                raise RSSModelError(
                    f"{element.kind} property {property_name!r} must contain {expectation}",
                    span=span,
                )
            for reference in found:
                if reference not in target_map:
                    target_label = "frame or link" if target_kind == "frame_or_link" else target_kind
                    raise RSSModelError(
                        f"{element.kind} {element.name or '<unnamed>'!r} references unknown "
                        f"{target_label} {reference!r}", span=span,
                    )

    for element in model.constraints:
        if element.kind == "gear_constraint":
            joints = _require_reference_count(element, "joints", minimum=2, maximum=2)
            if joints[0] == joints[1]:
                raise RSSModelError("gear_constraint needs two distinct joints", span=element.span)
            for joint_name in joints:
                joint_type = _property_text(joints_by_name[joint_name], "type")
                if joint_type not in {"revolute", "continuous"}:
                    raise RSSModelError(
                        "gear_constraint currently couples revolute or continuous joints",
                        span=element.span,
                    )
            if "ratio" in element.properties and "gear_ratio" in element.properties:
                raise RSSModelError(
                    "gear_constraint must use either ratio or gear_ratio, not both",
                    span=element.span,
                )
            ratio_key = "ratio" if "ratio" in element.properties else "gear_ratio"
            ratio = element.properties.get(ratio_key)
            if not isinstance(ratio, Quantity) or ratio.dimension != DIMENSIONLESS or ratio.magnitude == 0:
                raise RSSModelError(
                    "gear_constraint requires a non-zero dimensionless ratio",
                    span=element.property_spans.get(ratio_key, element.span),
                )
        elif element.kind == "coupling_constraint":
            joint_refs = _require_reference_count(element, "joints", minimum=2)
            scalar_joint_types = {"revolute", "continuous", "prismatic", "helical", "screw"}
            coordinate_dimensions = set()
            for joint_name in joint_refs:
                joint_type = _property_text(joints_by_name[joint_name], "type")
                if joint_type not in scalar_joint_types:
                    raise RSSModelError(
                        "coupling_constraint requires joints with scalar coordinates",
                        span=element.span,
                    )
                coordinate_dimensions.add(LENGTH if joint_type == "prismatic" else ANGLE)
            if len(coordinate_dimensions) != 1:
                raise RSSModelError(
                    "coupling_constraint joints must use compatible coordinate dimensions",
                    span=element.span,
                )
            coefficients = element.properties.get("coefficients")
            if not isinstance(coefficients, tuple) or len(coefficients) != len(joint_refs):
                raise RSSModelError(
                    "coupling_constraint coefficients must match the number of joints",
                    span=element.property_spans.get("coefficients", element.span),
                )
            if any(not isinstance(value, Quantity) or value.dimension != DIMENSIONLESS for value in coefficients):
                raise RSSModelError(
                    "coupling_constraint coefficients must be dimensionless numbers",
                    span=element.property_spans.get("coefficients", element.span),
                )
            if all(value.magnitude == 0 for value in coefficients):
                raise RSSModelError(
                    "coupling_constraint coefficients cannot all be zero",
                    span=element.property_spans.get("coefficients", element.span),
                )
        elif element.kind == "contact_constraint":
            link_refs = _require_reference_count(element, "links", minimum=2, maximum=2)
            if link_refs[0] == link_refs[1]:
                raise RSSModelError("contact_constraint needs two distinct links", span=element.span)
        elif element.kind == "tendon_constraint":
            _require_reference_count(element, "anchors", minimum=2)
            if "stiffness" not in element.properties and "linear_stiffness" not in element.properties:
                raise RSSModelError(
                    "tendon_constraint requires stiffness or linear_stiffness",
                    span=element.span,
                )
        elif element.kind in {"loop_constraint", "parallel_constraint"}:
            joint_refs = _require_reference_count(element, "joints", minimum=2)
            if element.kind == "loop_constraint" and model.rss_version == "2.0":
                from stacc.rss.graph_cycles import closed_joint_cycle_error

                edge_by_name = {edge.name: edge for edge in edges}
                error = closed_joint_cycle_error(
                    (name, edge_by_name[name].parent, edge_by_name[name].child)
                    for name in joint_refs
                )
                if error:
                    raise RSSModelError(
                        f"loop_constraint {element.name or '<unnamed>'!r} {error}",
                        span=element.property_spans.get("joints", element.span),
                    )
        elif element.kind == "rigid_loop":
            link_refs = _require_reference_count(element, "links", minimum=2, maximum=2)
            if link_refs[0] == link_refs[1]:
                raise RSSModelError("rigid_loop needs two distinct links", span=element.span)

    for element in model.mobility_systems:
        if element.kind == "differential_drive":
            has_any_wheel_link = "left_wheel" in element.properties or "right_wheel" in element.properties
            has_wheel_pair = "left_wheel" in element.properties and "right_wheel" in element.properties
            has_wheel_joints = "wheel_joints" in element.properties
            if has_any_wheel_link and not has_wheel_pair:
                raise RSSModelError(
                    "differential_drive must specify both left_wheel and right_wheel",
                    span=element.span,
                )
            if has_wheel_pair == has_wheel_joints:
                raise RSSModelError(
                    "differential_drive requires either left/right wheel links or exactly two wheel_joints",
                    span=element.span,
                )
            if has_wheel_pair:
                if _property_text(element, "left_wheel") == _property_text(element, "right_wheel"):
                    raise RSSModelError("differential_drive needs two distinct wheel links", span=element.span)
            else:
                _require_reference_count(element, "wheel_joints", minimum=2, maximum=2)
            if "wheel_radius" not in element.properties and "radius" not in element.properties:
                raise RSSModelError("differential_drive requires wheel_radius", span=element.span)
            spacing_fields = ("track_width", "wheel_separation") if model.rss_version == "2.0" else (
                "track_width", "wheel_separation", "wheel_base"
            )
            if not any(key in element.properties for key in spacing_fields):
                raise RSSModelError("differential_drive requires track_width or wheel_separation", span=element.span)
        elif element.kind == "ackermann_drive":
            _require_reference_count(element, "wheel_joints", minimum=2)
            _require_reference_count(element, "steering_joints", minimum=1)
        elif element.kind == "mecanum_drive":
            _require_reference_count(element, "wheel_joints", minimum=4, maximum=4)
        elif element.kind == "tracked_drive":
            _require_reference_count(element, "track_joints", minimum=2, maximum=2)
        elif element.kind == "omni_drive":
            _require_reference_count(element, "wheel_joints", minimum=3)
        elif element.kind == "legged_drive":
            _require_reference_count(element, "leg_joints", minimum=2)
        elif element.kind == "aerial_propulsion":
            if "rotor_joints" in element.properties or not any(c.kind == "propulsor" for c in element.children):
                _require_reference_count(element, "rotor_joints", minimum=1)
        elif element.kind == "marine_propulsion":
            if "propeller_joints" in element.properties or not any(c.kind == "propulsor" for c in element.children):
                _require_reference_count(element, "propeller_joints", minimum=1)

    completed_mimics: set[str] = set()
    active_mimics: set[str] = set()

    def visit_mimic(name: str) -> None:
        if name in active_mimics:
            raise RSSModelError(f"mimic joint graph contains a cycle at {name!r}", span=joints_by_name[name].span)
        if name in completed_mimics:
            return
        active_mimics.add(name)
        target = mimic_targets.get(name)
        if target is not None:
            visit_mimic(target)
        active_mimics.remove(name)
        completed_mimics.add(name)

    for name in mimic_targets:
        visit_mimic(name)
    from stacc.rss.kinematics_model import validate_kinematics
    validate_kinematics(model)
    from stacc.rss.scenario_model import scenario_views
    scenario_views(model)
    from stacc.rss.mobility_model import mobility_views
    mobility = mobility_views(model)
    from stacc.rss.mobility_physics import mobility_physics_views
    mobility_physics_views(model)
    from stacc.rss.power_budget import power_budget_views
    budgets = power_budget_views(model)
    from stacc.rss.coordination_contracts import coordination_views
    coordination = coordination_views(model)
    from stacc.rss.equipment_schema import validate_equipment
    validate_equipment(model)
    from stacc.rss.operating_model import controller_mappings, power_cycles
    controller_mappings(model)
    cycles = power_cycles(model, budgets=budgets)
    from stacc.rss.interaction_model import _interaction_views
    _interaction_views(model, mobility=mobility, coordination=coordination, budgets=budgets, cycles=cycles)
    from stacc.rss.core_ontology import validate_core_physics
    validate_core_physics(model)
    used_extensions = _validate_extension_elements(model.elements, extension_schemas, references)
    # Report specific declaration errors before the missing structural anchor.
    from stacc.rss.root_policy import validate_structural_root
    validate_structural_root(model)
    return used_extensions



# Both versions use this data for every ordinary declaration. Legacy values
# can also be unitless. Qualified declarations use their own extension schema.
def _joint_dimensions(kind):
    linear = kind == "prismatic"
    screw = kind in {"helical", "screw"}
    axis = LENGTH if linear else ANGLE
    fields = {
        **dict.fromkeys(("max_velocity", "velocity", "speed", "max_speed"), LINEAR_SPEED if linear else ANGULAR_SPEED),
        **dict.fromkeys(("max_acceleration", "acceleration"), LINEAR_ACCELERATION if linear else ANGULAR_ACCELERATION),
        **dict.fromkeys(("max_effort", "effort", "friction", "friction_loss"), FORCE if linear else TORQUE),
        "damping": LINEAR_DAMPING if linear else ROTATIONAL_DAMPING,
        **dict.fromkeys(("stiffness", "spring_constant"), LINEAR_STIFFNESS if linear else ROTATIONAL_STIFFNESS),
        **dict.fromkeys(("position", "lower", "upper", "min_position", "max_position", "mimic_offset"), axis),
        **dict.fromkeys(("pitch", "lead"), HELICAL_PITCH if screw else LENGTH),
    }
    if linear or screw or kind in {"revolute", "continuous", "spherical", "universal"}:
        fields["limits"] = axis
    return fields


_JOINT_DEFAULT_DIMENSIONS = _joint_dimensions(None)
_JOINT_DIMENSIONS = {kind: _joint_dimensions(kind) for kind in sorted(_JOINT_KINDS)}
_ORIGIN_DIMENSIONS = (LENGTH,) * 3 + (ANGLE,) * 3
_VECTOR_FIELDS = frozenset(("dimensions", "axis", "second_axis", "normal", "mesh_scale", "gravity"))
_AXIS_LABELS = ("x", "y", "z")
_NONNEGATIVE_FIELDS = frozenset({"mass", "density", "radius", "length", "width", "height", "thickness", "diameter",
                   "range", "min_range", "max_range", "frequency", "sample_rate", "update_rate",
                   "current_limit", "voltage", "power", "energy", "capacity", "linear_stiffness",
                   "rotational_stiffness", "linear_damping", "rotational_damping", "friction_coefficient",
                   "dynamic_viscosity", "kinematic_viscosity", "thermal_conductivity", "specific_heat",
                   "heat_capacity", "young_modulus", "shear_modulus", "bulk_modulus", "yield_strength",
                   "ultimate_strength", "hardness", "capacitance", "conductance"})
_POSITIVE_FIELDS = frozenset({"dimensions", "radius", "wheel_radius", "track_width", "wheel_base", "wheel_separation",
                   "length", "width", "height", "thickness", "diameter",
                   "range", "max_range", "frequency", "sample_rate", "update_rate", "current_limit",
                   "voltage", "power", "energy", "capacity", "density", "thermal_conductivity",
                   "specific_heat", "heat_capacity", "young_modulus", "shear_modulus", "bulk_modulus",
                   "yield_strength", "ultimate_strength", "hardness"})
_KELVIN_FIELDS = frozenset({"temperature", "min_temperature", "max_temperature"})
_FRACTION_FIELDS = frozenset({"state_of_charge", "efficiency"})
_FOV_FIELDS = frozenset({"fov", "fov_h", "fov_v"})


def _validate_model_fields(element: ModelElement, *, strict_units: bool = False) -> None:
    """Apply the shared dimension registry to common robot-model fields."""
    joint_type = _property_text(element, "type") if element.kind == "joint" else None
    for key, raw in element.properties.items():
        expected = _FIELD_DIMENSIONS.get(key)
        if element.kind == "joint":
            expected = _JOINT_DIMENSIONS.get(joint_type, _JOINT_DEFAULT_DIMENSIONS).get(key, expected)
        elif key == "stiffness" and element.kind == "tendon_constraint":
            expected = LINEAR_STIFFNESS

        if key == "origin":
            if not isinstance(raw, tuple) or len(raw) != len(_ORIGIN_DIMENSIONS):
                raise RSSModelError(f"{element.kind} origin must contain six values", span=element.property_spans.get(key, element.span))
            for index, value in enumerate(raw):
                dimension = _ORIGIN_DIMENSIONS[index]
                _require_quantity_dimension(element, key, value, dimension, index, allow_unitless=not strict_units)
        elif key in _VECTOR_FIELDS:
            if key == "axis" and isinstance(raw, Symbol) and raw.value in _AXIS_LABELS:
                continue
            if not isinstance(raw, tuple) or len(raw) != 3:
                raise RSSModelError(f"{element.kind} {key} must contain three values", span=element.property_spans.get(key, element.span))
            if expected is not None:
                for index, value in enumerate(raw):
                    _require_quantity_dimension(element, key, value, expected, index, allow_unitless=not strict_units)
        elif key in {"center_of_mass", "com"}:
            if not isinstance(raw, tuple) or len(raw) != 3:
                raise RSSModelError(
                    f"{element.kind} {key} must contain three values",
                    span=element.property_spans.get(key, element.span),
                )
            for index, value in enumerate(raw):
                _require_quantity_dimension(element, key, value, LENGTH, index, allow_unitless=not strict_units)
        elif expected is not None:
            values = raw if isinstance(raw, tuple) else (raw,)
            for index, value in enumerate(values):
                _require_quantity_dimension(element, key, value, expected, index, allow_unitless=not strict_units)

        if key in _NONNEGATIVE_FIELDS:
            values = raw if isinstance(raw, tuple) else (raw,)
            for value in values:
                if isinstance(value, Quantity) and value.magnitude < 0:
                    raise RSSModelError(
                        f"{element.kind} property {key!r} cannot be negative",
                        span=element.property_spans.get(key, element.span),
                    )
        if key in _POSITIVE_FIELDS:
            values = raw if isinstance(raw, tuple) else (raw,)
            for value in values:
                if isinstance(value, Quantity) and value.magnitude <= 0:
                    raise RSSModelError(
                        f"{element.kind} property {key!r} must be greater than zero",
                        span=element.property_spans.get(key, element.span),
                    )
        if key in _KELVIN_FIELDS:
            values = raw if isinstance(raw, tuple) else (raw,)
            for value in values:
                if isinstance(value, Quantity) and value.magnitude < 0:
                    raise RSSModelError(
                        f"{element.kind} property {key!r} cannot be below absolute zero",
                        span=element.property_spans.get(key, element.span),
                    )
        if key in _FRACTION_FIELDS:
            values = raw if isinstance(raw, tuple) else (raw,)
            for value in values:
                if isinstance(value, Quantity) and not 0.0 <= value.magnitude <= 1.0:
                    raise RSSModelError(
                        f"{element.kind} property {key!r} must be between 0 and 1",
                        span=element.property_spans.get(key, element.span),
                    )
        if key == "stiffness" and element.kind == "tendon_constraint":
            values = raw if isinstance(raw, tuple) else (raw,)
            if any(isinstance(value, Quantity) and value.magnitude <= 0 for value in values):
                raise RSSModelError(
                    "tendon_constraint stiffness must be greater than zero",
                    span=element.property_spans.get(key, element.span),
                )
        if key in _FOV_FIELDS:
            values = raw if isinstance(raw, tuple) else (raw,)
            for value in values:
                if isinstance(value, Quantity) and not 0 < value.magnitude <= 2 * math.pi:
                    raise RSSModelError(
                        f"{element.kind} field of view must be greater than 0 and at most 360 degrees",
                        span=element.property_spans.get(key, element.span),
                    )

        if key == "axis" and isinstance(raw, tuple):
            if all(isinstance(value, Quantity) and value.magnitude == 0 for value in raw):
                raise RSSModelError(
                    f"{element.kind} axis cannot be a zero vector",
                    span=element.property_spans.get(key, element.span),
                )

    if element.kind == "inertia":
        _validate_inertia(element, strict_units=strict_units)


def _validate_geometry_element(element: ModelElement) -> None:
    if element.kind not in _GEOMETRY_KINDS:
        return
    shape = _property_text(element, "shape")
    if shape is None:
        if element.children:
            return
        raise RSSModelError(
            f"{element.kind} requires a shape or a typed geometry child",
            code="RSS-GEOMETRY", span=element.span,
        )
    standard_shapes = {"box", "sphere", "ellipsoid", "cylinder", "capsule", "cone", "plane", "mesh", "convex_mesh"}
    if shape not in standard_shapes and not shape.startswith("x-"):
        raise RSSModelError(
            f"{element.kind} has unknown shape {shape!r}; use a standard shape or a namespaced x-* shape",
            code="RSS-GEOMETRY", span=element.property_spans.get("shape", element.span),
        )
    properties = element.properties
    if shape == "box" and "dimensions" not in properties:
        raise RSSModelError("box geometry requires three dimensions", code="RSS-GEOMETRY", span=element.span)
    if shape in {"sphere", "cylinder", "capsule", "cone"} and "radius" not in properties:
        raise RSSModelError(f"{shape} geometry requires a radius", code="RSS-GEOMETRY", span=element.span)
    if shape in {"cylinder", "capsule", "cone"} and "length" not in properties:
        raise RSSModelError(f"{shape} geometry requires a length", code="RSS-GEOMETRY", span=element.span)
    if shape == "ellipsoid" and "dimensions" not in properties:
        raise RSSModelError("ellipsoid geometry requires three dimensions", code="RSS-GEOMETRY", span=element.span)
    if shape == "plane" and "normal" not in properties:
        raise RSSModelError("plane geometry requires a normal vector", code="RSS-GEOMETRY", span=element.span)
    for field_name in ("radius", "length", "width", "height", "thickness"):
        value = properties.get(field_name)
        if isinstance(value, Quantity) and value.magnitude <= 0:
            raise RSSModelError(
                f"{shape} geometry {field_name} must be greater than zero",
                code="RSS-GEOMETRY", span=element.property_spans.get(field_name, element.span),
            )
    if shape == "plane":
        normal = properties.get("normal")
        if not isinstance(normal, tuple) or len(normal) != 3 or any(not isinstance(value, Quantity) for value in normal):
            raise RSSModelError("plane normal must contain three numeric values", code="RSS-GEOMETRY", span=element.property_spans.get("normal", element.span))
        if all(value.magnitude == 0 for value in normal):
            raise RSSModelError("plane normal cannot be a zero vector", code="RSS-GEOMETRY", span=element.property_spans.get("normal", element.span))
    mesh_scale = properties.get("mesh_scale")
    if mesh_scale is not None:
        if not isinstance(mesh_scale, tuple) or len(mesh_scale) != 3:
            raise RSSModelError("mesh scale must contain three values", code="RSS-GEOMETRY", span=element.property_spans.get("mesh_scale", element.span))
        if any(not isinstance(value, Quantity) or value.magnitude <= 0 for value in mesh_scale):
            raise RSSModelError("mesh scale values must be numeric and greater than zero", code="RSS-GEOMETRY", span=element.property_spans.get("mesh_scale", element.span))
    if shape in {"mesh", "convex_mesh"}:
        asset = next((properties[key] for key in ("uri", "path", "file", "asset", "mesh_path") if key in properties), None)
        if not isinstance(asset, (str, Symbol)) or not str(asset).strip():
            raise RSSModelError(f"{shape} geometry requires a text uri/path/file/asset reference", code="RSS-GEOMETRY", span=element.span)


def _validate_asset(element: ModelElement) -> None:
    source_key = next((key for key in ("uri", "path", "file", "source") if key in element.properties), None)
    if source_key is None or _property_text(element, source_key) is None or not _property_text(element, source_key).strip():
        raise RSSModelError(
            f"asset {element.name or '<unnamed>'!r} requires a non-empty uri, path, file, or source",
            span=element.span,
        )
    declared_digests = []
    for digest_key in ("sha256", "checksum"):
        if digest_key not in element.properties:
            continue
        digest_text = _symbol_or_text(element.properties[digest_key])
        if digest_text is not None and digest_text.startswith("sha256:"):
            digest_text = digest_text[7:]
        if digest_text is None or len(digest_text) != 64 or any(char not in "0123456789abcdefABCDEF" for char in digest_text):
            raise RSSModelError(
                f"asset {element.name!r} checksum must be a 64-character SHA-256 digest",
                span=element.property_spans.get(digest_key, element.span),
            )
        declared_digests.append((digest_key, digest_text))
    if len({digest.lower() for _, digest in declared_digests}) > 1:
        raise RSSModelError(
            f"asset {element.name!r} has conflicting SHA-256 declarations",
            span=element.property_spans.get("checksum", element.span),
        )
    byte_size = element.properties.get("size_bytes")
    if byte_size is not None:
        if not isinstance(byte_size, Quantity) or byte_size.dimension != DIMENSIONLESS or byte_size.magnitude < 0 or not byte_size.magnitude.is_integer():
            raise RSSModelError(
                f"asset {element.name!r} size_bytes must be a non-negative integer",
                span=element.property_spans.get("size_bytes", element.span),
            )


def _validate_material(element: ModelElement) -> None:
    for key in ("young_modulus", "shear_modulus", "bulk_modulus"):
        value = element.properties.get(key)
        if isinstance(value, Quantity) and value.magnitude <= 0:
            raise RSSModelError(
                f"material {element.name!r} property {key!r} must be greater than zero",
                span=element.property_spans.get(key, element.span),
            )
    poisson = element.properties.get("poisson_ratio")
    if poisson is not None:
        if not isinstance(poisson, Quantity) or poisson.dimension != DIMENSIONLESS or not -1.0 < poisson.magnitude < 0.5:
            raise RSSModelError(
                f"material {element.name!r} poisson_ratio must be dimensionless and between -1 and 0.5",
                span=element.property_spans.get("poisson_ratio", element.span),
            )


def _validate_inertia(element: ModelElement, *, strict_units: bool = False) -> None:
    values = {key: element.properties[key] for key in _INERTIA_FIELDS if key in element.properties}
    if not values:
        return
    missing = {"ixx", "iyy", "izz"} - set(values)
    if missing:
        raise RSSModelError(
            f"inertia block requires diagonal terms (missing {', '.join(sorted(missing))})",
            code="RSS-INERTIA", span=element.span,
        )
    for key, value in values.items():
        _require_quantity_dimension(
            element, key, value, MASS_MOMENT_OF_INERTIA, 0, allow_unitless=not strict_units
        )
        if not isinstance(value, Quantity) or (key in {"ixx", "iyy", "izz"} and value.magnitude < 0):
            raise RSSModelError(
                f"inertia property {key!r} must be numeric and diagonal terms cannot be negative",
                code="RSS-INERTIA", span=element.property_spans.get(key, element.span),
            )
    ixy = values.get("ixy", Quantity(0.0, MASS_MOMENT_OF_INERTIA)).magnitude
    ixz = values.get("ixz", Quantity(0.0, MASS_MOMENT_OF_INERTIA)).magnitude
    iyz = values.get("iyz", Quantity(0.0, MASS_MOMENT_OF_INERTIA)).magnitude
    ixx, iyy, izz = (values[key].magnitude for key in ("ixx", "iyy", "izz"))
    inertia_matrix = ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz))

    def positive_semidefinite(matrix: Tuple[Tuple[float, float, float], ...]) -> bool:
        scale = max(abs(value) for row in matrix for value in row)
        first_tolerance = 1e-12 * scale
        second_tolerance = 1e-12 * scale * scale
        third_tolerance = 1e-12 * scale * scale * scale
        a, b, c = matrix[0][0], matrix[1][1], matrix[2][2]
        d, e, f = matrix[0][1], matrix[0][2], matrix[1][2]
        minors = (a * b - d * d, a * c - e * e, b * c - f * f)
        determinant = a * b * c + 2 * d * e * f - a * f * f - b * e * e - c * d * d
        return (
            a >= -first_tolerance and b >= -first_tolerance and c >= -first_tolerance
            and all(minor >= -second_tolerance for minor in minors)
            and determinant >= -third_tolerance
        )

    if not positive_semidefinite(inertia_matrix):
        raise RSSModelError("inertia tensor must be positive semidefinite", code="RSS-INERTIA", span=element.span)

    # The physical triangle inequalities on the principal moments are
    # equivalent to (trace(I) / 2) * identity - I being positive
    # semidefinite. This checks the eigenvalue condition without introducing
    # a numerical-library dependency into RSS model validation.
    half_trace = (ixx + iyy + izz) / 2.0
    triangle_matrix = (
        (half_trace - ixx, -ixy, -ixz),
        (-ixy, half_trace - iyy, -iyz),
        (-ixz, -iyz, half_trace - izz),
    )
    if not positive_semidefinite(triangle_matrix):
        raise RSSModelError(
            "principal inertia moments must satisfy the rigid-body triangle inequalities",
            code="RSS-INERTIA", span=element.span,
        )


def _require_quantity_dimension(
    element: ModelElement,
    key: str,
    value: Any,
    expected: Tuple[int, int, int, int, int, int],
    index: int,
    *,
    allow_unitless: bool = True,
) -> None:
    if not isinstance(value, Quantity):
        raise RSSModelError(
            f"{element.kind} property {key!r} must contain numeric values",
            code="RSS-TYPE", span=element.property_spans.get(key, element.span),
        )
    # RSS 1.0 retains unitless legacy fields. The expected dimension is only
    # enforced when the author supplied an explicit physical unit.
    allowed_dimensions = {expected}
    if allow_unitless:
        allowed_dimensions.add(DIMENSIONLESS)
    if value.dimension not in allowed_dimensions:
        position = f"[{index}]" if isinstance(element.properties.get(key), tuple) else ""
        raise RSSModelError(
            f"{element.kind} property {key!r}{position} has incompatible physical units",
            code="RSS-UNIT", span=element.property_spans.get(key, element.span),
        )


def _select_robot(doc: Document, robot_name: Optional[str]) -> RobotDef:
    from stacc.rss.versions import require_model_version

    require_model_version(doc.format_version, doc.version_span)
    if not doc.robots:
        raise RSSModelError("document contains no robot definitions", span=doc.span)
    if robot_name is not None:
        for robot in doc.robots:
            if robot.name == robot_name:
                return robot
        raise RSSModelError(f"no robot named {robot_name!r} in document", span=doc.span)
    if len(doc.robots) > 1:
        names = ", ".join(robot.name for robot in doc.robots)
        raise RSSModelError(f"document defines multiple robots ({names}); select one by name",
                            span=doc.robots[1].name_span or doc.robots[1].span)
    return doc.robots[0]


def build_robot_model(
    robot: RobotDef,
    components: Mapping[str, ComponentDef],
    *,
    search_paths: Optional[Sequence[Union[str, Path]]] = None,
    source_name: Optional[str] = None,
    extension_schemas: Sequence[ExtensionSchema] = (),
    rss_version: str = "1.0",
    dependency_resolver=None,
) -> RobotModel:
    """Expand reusable parts and validate robot semantics without a backend.

    Unlike ``compile_robot``, this accepts general kinematic graphs. It does
    not promise that STACC's current simulator or any file format can execute
    the model.
    """
    from stacc.rss.compiler import _resolve_block_uses, _resolve_vars_in_block

    if rss_version not in {"1.0", "2.0"}:
        raise RSSModelError(f"unsupported RSS version {rss_version!r}")

    # Public model builds must apply the same import confinement as validation.
    # A supplied workspace resolver retains its own (possibly narrower) policy.
    def has_external_use(block):
        return (any(re.search(r"(?<!:):(?!:)", ref) for ref in block.uses)
                or any(has_external_use(child) for child in block.children))

    automatic_resolver = None
    if dependency_resolver is None and any(
        has_external_use(block) for block in
        (robot.block, *(component.block for component in components.values()))
    ):
        import os
        from stacc.rss.dependencies import DependencyResolver

        roots = [Path(path).expanduser().resolve() for path in (search_paths or ())]
        if source_name:
            roots.insert(0, Path(source_name).expanduser().resolve().parent)
        if not roots:
            roots = [Path.cwd()]
        workspace = Path(os.path.commonpath(roots))
        while not workspace.exists() and workspace != workspace.parent:
            workspace = workspace.parent
        automatic_resolver = DependencyResolver(
            workspace, allowed_roots=roots, source_base=Path.cwd(),
            preserve_legacy_metadata=True,
        )
        dependency_resolver = automatic_resolver
        search_paths = roots

    try:
        resolved = _resolve_block_uses(
            robot.block,
            dict(components),
            frozenset(),
            [Path(path) for path in (search_paths or [])],
            {},
            expected_format_version=rss_version,
            dependency_resolver=dependency_resolver,
        )
        resolved = _resolve_vars_in_block(resolved, {})
    except RSSVersionError:
        raise
    except RSSCompileError as exc:
        raise RSSModelError(exc.message, span=getattr(exc, "span", None) or robot.span,
                            code="RSS-IMPORT") from exc

    elements = tuple(_element(child, source_name) for child in resolved.children)
    model = _create_robot_model(
        robot.name,
        {key: _value(value, source_name) for key, value in resolved.properties.items()},
        elements,
        source_name,
        rss_version=rss_version,
    )
    model = replace(model, source_span=robot.span, property_spans=dict(resolved.property_spans),
                    parameters={key: _value(value, source_name) for key, value in resolved.var_decls.items()})
    used_extensions = _validate_robot_model(model, extension_schemas=extension_schemas)
    from stacc.rss.extension_provenance import extension_manifest
    dependencies = (dependency_resolver.to_dict()
                    if dependency_resolver is not None and automatic_resolver is None else None)
    if dependencies is not None:
        from stacc.rss.dependencies import validate_dependency_record
        try:
            validate_dependency_record(dependencies)
        except (ValueError, TypeError) as exc:
            raise RSSModelError(f"invalid semantic model dependencies: {exc}") from exc
    return replace(model, extension_schemas=used_extensions,
                   extension_manifest=tuple(extension_manifest(extension_schemas, used_extensions)),
                   dependency_records=dependencies)


def build_model(
    doc: Document,
    robot_name: Optional[str] = None,
    *,
    search_paths: Optional[Sequence[Union[str, Path]]] = None,
    extension_schemas: Sequence[ExtensionSchema] = (),
    dependency_resolver=None,
) -> RobotModel:
    """Build a validated canonical robot model from a parsed RSS document."""
    from stacc.rss.identity_model import validate_document_ids
    validate_document_ids(doc)
    robot = _select_robot(doc, robot_name)
    return build_robot_model(
        robot,
        doc.components,
        search_paths=search_paths,
        source_name=doc.source_name,
        extension_schemas=extension_schemas,
        rss_version=doc.format_version or "1.0",
        dependency_resolver=dependency_resolver,
    )
