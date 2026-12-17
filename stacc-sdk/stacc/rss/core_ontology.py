"""Typed, read-only views of the canonical RSS element tree.

No defaults, geometry, mass, transforms, or device capabilities are inferred.
The original elements remain the serialization authority.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Optional, Tuple, TYPE_CHECKING

from stacc.rss.ast_nodes import SourceSpan
from stacc.rss.units import Quantity

if TYPE_CHECKING:
    from stacc.rss.model import ModelElement, RobotModel
    from stacc.rss.kinematics_model import KinematicsView
    from stacc.rss.assembly_model import MountedPart, RobotAssembly
    from stacc.rss.coordination_contracts import CoordinationView
    from stacc.rss.deformable_model import DeformableBody, ReducedDeformable, ReducedOrderModel
    from stacc.rss.design_profile import DesignProfile
    from stacc.rss.identity_model import RobotIdentity
    from stacc.rss.interaction_model import InteractionView
    from stacc.rss.material_textures import MaterialTextureBinding
    from stacc.rss.mobility_model import MobilitySystem
    from stacc.rss.mobility_physics import MobilityPhysics
    from stacc.rss.operating_model import ControllerMapping, PowerCycle
    from stacc.rss.power_budget import PowerBudget
    from stacc.rss.scenario_model import Environment, Task
    from stacc.rss.soft_model import SegmentedSoftBody
    from stacc.rss.tendon_model import TendonRoute
    from stacc.rss.equipment_schema import Field


@dataclass(frozen=True)
class Pose:
    """Parent-relative XYZ translation and roll/pitch/yaw, in SI quantities."""
    translation: Tuple[Quantity, Quantity, Quantity]
    rpy: Tuple[Quantity, Quantity, Quantity]


@dataclass(frozen=True)
class CoordinateSystem:
    """Explicit root coordinate convention and optional gravity in m/s²."""
    convention: Optional[str]
    gravity: Optional[Tuple[Quantity, Quantity, Quantity]]


@dataclass(frozen=True)
class AppearanceView:
    """Source color values and dimensionless PBR parameters, without defaults."""
    color: Any
    emission: Any
    opacity: Optional[Quantity]
    transparency: Optional[Quantity]
    metallic: Optional[Quantity]
    roughness: Optional[Quantity]


@dataclass(frozen=True)
class CollisionFilter:
    """Nonnegative integer bit masks. Missing values remain unspecified."""
    group: Optional[int]
    mask: Optional[int]


@dataclass(frozen=True)
class EntityReference:
    kind: str
    name: str


@dataclass(frozen=True)
class InertiaTensor:
    """Symmetric inertia about the declared inertial origin, in kg m².

    Missing off-diagonal terms remain unspecified in the source view.
    """
    ixx: Optional[Quantity]
    iyy: Optional[Quantity]
    izz: Optional[Quantity]
    ixy: Optional[Quantity]
    ixz: Optional[Quantity]
    iyz: Optional[Quantity]


@dataclass(frozen=True)
class GeometryView:
    role: str
    name: Optional[str]
    shape: Optional[str]
    origin: Optional[Pose]
    material: Optional[EntityReference]
    asset: Optional[EntityReference]
    properties: Mapping[str, Any]
    children: Tuple["GeometryView", ...]
    span: Optional[SourceSpan]

    @property
    def appearance(self) -> "AppearanceView":
        return appearance_view(self.properties)

    @property
    def collision_filter(self) -> "CollisionFilter":
        def integer(key):
            value = self.properties.get(key)
            return int(value.magnitude) if isinstance(value, Quantity) and value.magnitude == int(value.magnitude) else None
        return CollisionFilter(integer("collision_group"), integer("collision_mask"))


@dataclass(frozen=True)
class LinkView:
    name: str
    mass: Optional[Quantity]
    density: Optional[Quantity]
    center_of_mass: Optional[Tuple[Quantity, Quantity, Quantity]]
    inertial_origin: Optional[Pose]
    inertia: Optional[InertiaTensor]
    visual: Tuple[GeometryView, ...]
    collision: Tuple[GeometryView, ...]
    properties: Mapping[str, Any]
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class MaterialView:
    name: str
    density: Optional[Quantity]
    young_modulus: Optional[Quantity]
    shear_modulus: Optional[Quantity]
    bulk_modulus: Optional[Quantity]
    poisson_ratio: Optional[Quantity]
    law: Optional[str]
    properties: Mapping[str, Any]
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class EquipmentView:
    """Typed fields use Quantity values and named references from the equipment schema.

    All fields and nested declarations remain available, including text,
    dimensionless values and optional calibration, noise or motor blocks.
    """
    category: str
    kind: str
    name: Optional[str]
    fields: Mapping[str, Any]
    references: Mapping[str, EntityReference]
    children: Tuple["EquipmentView", ...]
    span: Optional[SourceSpan]
    contracts: Mapping[str, "Field"]

    def quantity(self, field: str) -> Optional[Quantity]:
        value = self.fields.get(field)
        return value if isinstance(value, Quantity) else None


@dataclass(frozen=True)
class SensorView(EquipmentView):
    @property
    def mount(self) -> Optional[EntityReference]:
        return self.references.get("frame", self.references.get("mount"))

    @property
    def sample_rate(self) -> Optional[Quantity]:
        return self.quantity("sample_rate") or self.quantity("update_rate")

    @property
    def latency(self) -> Optional[Quantity]:
        return self.quantity("latency")


@dataclass(frozen=True)
class ActuatorView(EquipmentView):
    @property
    def joint(self) -> Optional[EntityReference]:
        return self.references.get("joint")

    @property
    def power_source(self) -> Optional[EntityReference]:
        return self.references.get("power_source")

    @property
    def motor(self) -> Optional[EquipmentView]:
        return next((c for c in self.children if c.kind == "motor"), None)


@dataclass(frozen=True)
class TransmissionView(EquipmentView):
    @property
    def ratio(self) -> Optional[Quantity]:
        return self.quantity("ratio") or self.quantity("gear_ratio")


@dataclass(frozen=True)
class PowerView(EquipmentView):
    @property
    def voltage(self) -> Optional[Quantity]:
        return self.quantity("voltage")

    @property
    def energy_capacity(self) -> Optional[Quantity]:
        return self.quantity("energy_capacity")


@dataclass(frozen=True)
class InterfaceView(EquipmentView):
    @property
    def target(self) -> Optional[EntityReference]:
        return next((self.references[k] for k in ("joint", "actuator", "sensor", "link", "frame")
                     if k in self.references), None)


@dataclass(frozen=True)
class ParameterScope:
    path: Tuple[int, ...]
    bindings: Mapping[str, Any]


@dataclass(frozen=True)
class CoreOntology:
    links: Tuple[LinkView, ...]
    materials: Tuple[MaterialView, ...]
    geometries: Tuple[GeometryView, ...]
    sensors: Tuple[SensorView, ...]
    actuators: Tuple[ActuatorView, ...]
    transmissions: Tuple[TransmissionView, ...]
    power_sources: Tuple[PowerView, ...]
    interfaces: Tuple[InterfaceView, ...]
    parameters: Mapping[str, Any]
    parameter_scopes: Tuple[ParameterScope, ...]
    dependencies: Optional[Mapping[str, Any]]
    coordinate_system: CoordinateSystem
    kinematics: "KinematicsView"
    assemblies: Tuple["RobotAssembly", ...]
    identity: "RobotIdentity"
    design_profiles: Tuple["DesignProfile", ...]
    assets: Tuple["ModelElement", ...]
    textures: Tuple["MaterialTextureBinding", ...]
    mobility: Tuple["MobilitySystem", ...]
    mobility_physics: Tuple["MobilityPhysics", ...]
    soft_bodies: Tuple["SegmentedSoftBody", ...]
    deformable_bodies: Tuple["DeformableBody", ...]
    reduced_order_models: Tuple["ReducedOrderModel", ...]
    reduced_deformables: Tuple["ReducedDeformable", ...]
    tendons: Tuple["TendonRoute", ...]
    mounted_parts: Tuple["MountedPart", ...]
    coordination: "CoordinationView"
    controllers: Tuple["ControllerMapping", ...]
    power_budgets: Tuple["PowerBudget", ...]
    power_cycles: Tuple["PowerCycle", ...]
    interactions: "InteractionView"
    environments: Tuple["Environment", ...]
    tasks: Tuple["Task", ...]


def appearance_view(properties: Mapping[str, Any]) -> AppearanceView:
    return AppearanceView(*(properties.get(k) for k in ("color", "emission", "opacity", "transparency", "metallic", "roughness")))


def core_ontology(model: "RobotModel") -> CoreOntology:
    """Return structured views without modifying or projecting the model.

    Quantities retain source units and SI magnitudes. Optional fields are None
    when absent. For RSS 1.0 the views are best effort and may lack typed values.
    """
    from stacc.rss.assembly_model import assembly_views, mounted_part_views
    from stacc.rss.coordination_contracts import coordination_views
    from stacc.rss.deformable_model import deformable_body_views, reduced_deformable_views, reduced_order_views
    from stacc.rss.interaction_model import _interaction_views
    from stacc.rss.material_textures import material_texture_bindings
    from stacc.rss.mobility_model import mobility_views
    from stacc.rss.mobility_physics import mobility_physics_views
    from stacc.rss.operating_model import power_cycles
    from stacc.rss.power_budget import power_budget_views
    from stacc.rss.soft_model import soft_body_views
    from stacc.rss.tendon_model import tendon_route_views
    from stacc.rss.equipment_schema import SCHEMAS
    from stacc.rss.model import _GEOMETRY_KINDS, _symbol_or_text

    def pose(value):
        return Pose(value[:3], value[3:]) if isinstance(value, tuple) and len(value) == 6 else None

    def reference(kind, value):
        name = _symbol_or_text(value)
        return EntityReference(kind, name) if name else None

    def geometry(e):
        p = e.properties
        role = {"visual_geometry": "visual", "collision_geometry": "collision"}.get(e.kind, e.kind)
        return GeometryView(role, e.name, _symbol_or_text(p.get("shape")), pose(p.get("origin")),
                            reference("material", p.get("material")),
                            reference("asset", p.get("asset")),
                            p, tuple(geometry(c) for c in e.children if c.kind in _GEOMETRY_KINDS), e.span)

    links = []
    for e in model.links:
        p = e.properties
        inertias = [c for c in e.children if c.kind == "inertia"]
        tensor = None
        if inertias:
            ip = inertias[0].properties
            tensor = InertiaTensor(*(ip.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")))
        geoms = tuple(geometry(c) for c in e.children if c.kind in _GEOMETRY_KINDS)
        links.append(LinkView(e.name, p.get("mass"), p.get("density"),
                              p.get("center_of_mass", p.get("com")), pose(p.get("origin")),
                              tensor, tuple(g for g in geoms if g.role == "visual"),
                              tuple(g for g in geoms if g.role == "collision"), p, e.span))

    materials = []
    for e in model.materials:
        p = e.properties
        materials.append(MaterialView(e.name, p.get("density"), p.get("young_modulus"),
                                      p.get("shear_modulus"), p.get("bulk_modulus"),
                                      p.get("poisson_ratio"), _symbol_or_text(p.get("law")), p, e.span))

    def equipment(e: "ModelElement", category: str) -> EquipmentView:
        schema = SCHEMAS.get(e.kind, SCHEMAS.get(category, {}))
        refs = {}
        for key, value in e.properties.items():
            rule = schema.get(key)
            if rule and rule.reference:
                ref = reference(rule.reference, value)
                if ref:
                    refs[key] = ref
        view_type = {"sensor": SensorView, "actuator": ActuatorView, "transmission": TransmissionView,
                     "power": PowerView, "interface": InterfaceView}.get(category, EquipmentView)
        return view_type(category, e.kind, e.name, e.properties, refs,
                         tuple(equipment(c, c.kind) for c in e.children), e.span, schema)

    def group(elements, category):
        return tuple(equipment(e, category) for e in elements)

    scopes = []

    def visit(elements, path=()):
        for index, element in enumerate(elements):
            current = path + (index,)
            if element.parameters:
                scopes.append(ParameterScope(current, element.parameters))
            visit(element.children, current)

    visit(model.elements)
    environments, tasks = model.scenarios
    coordination = coordination_views(model)
    mobility = mobility_views(model)
    budgets = power_budget_views(model)
    cycles = power_cycles(model, budgets=budgets)
    interactions = _interaction_views(model, mobility=mobility, coordination=coordination,
                                      budgets=budgets, cycles=cycles)
    return CoreOntology(tuple(links), tuple(materials), tuple(geometry(e) for e in model.geometries),
                        group(model.sensors, "sensor"),
                        group(model.actuators, "actuator"), group(model.transmissions, "transmission"),
                        group(model.power_sources, "power"), group(model.interfaces, "interface"),
                        model.parameters, tuple(scopes), model.dependency_records,
                        CoordinateSystem(_symbol_or_text(model.properties.get("coordinate_system")),
                                         model.properties.get("gravity")),
                        model.kinematics, assembly_views(model),
                        identity=model.identity, design_profiles=model.design_profiles, assets=model.assets,
                        textures=material_texture_bindings(model) if model.rss_version == "2.0" else (),
                        mobility=mobility, mobility_physics=mobility_physics_views(model),
                        soft_bodies=soft_body_views(model), deformable_bodies=deformable_body_views(model),
                        reduced_order_models=reduced_order_views(model),
                        reduced_deformables=reduced_deformable_views(model), tendons=tendon_route_views(model),
                        mounted_parts=mounted_part_views(model), coordination=coordination,
                        controllers=model.controllers, power_budgets=budgets, power_cycles=cycles,
                        interactions=interactions, environments=environments, tasks=tasks)


def validate_core_physics(model: "RobotModel") -> None:
    """Check physical relationships that span fields or nested declarations."""
    if model.rss_version != "2.0":
        return
    from stacc.rss.material_textures import material_texture_bindings
    material_texture_bindings(model)
    import math
    import re
    from stacc.rss.errors import RSSModelError
    from stacc.rss.model import _symbol_or_text

    materials = {m.name for m in model.materials}
    from stacc.rss.units import DIMENSIONLESS, LINEAR_ACCELERATION

    gravity = model.properties.get("gravity")
    if gravity is not None and (not isinstance(gravity, tuple) or len(gravity) != 3 or any(
        not isinstance(v, Quantity) or v.dimension != LINEAR_ACCELERATION or not math.isfinite(v.magnitude)
        for v in gravity
    )):
        raise RSSModelError("robot gravity must contain three acceleration quantities",
                            code="RSS-COORDINATES", span=model.property_spans.get("gravity", model.source_span))

    from stacc.rss.model import _walk
    visual_kinds = {"visual", "collision", "geometry", "visual_geometry", "collision_geometry",
                    "link", "material", "physics_material"}
    for element in _walk(model.elements):
        if element.kind in visual_kinds:
            for key in ("color", "emission"):
                if key not in element.properties:
                    continue
                value = element.properties[key]
                text = _symbol_or_text(value)
                valid_text = bool(text and (re.fullmatch(r"#[0-9a-fA-F]{6}([0-9a-fA-F]{2})?", text)
                                  or text.lower() in {"black", "white", "red", "green", "blue",
                                                      "yellow", "cyan", "magenta", "gray", "grey", "orange", "purple",
                                                      "silver", "gold", "brown", "transparent"}))
                valid_vector = isinstance(value, tuple) and len(value) in (3, 4) and all(
                    isinstance(v, Quantity) and v.dimension == DIMENSIONLESS and
                    math.isfinite(v.magnitude) and 0 <= v.magnitude <= 1 for v in value)
                if not valid_text and not valid_vector:
                    raise RSSModelError(f"{element.kind} {key} must be a color name, hex color or RGB(A) in [0, 1]",
                                        code="RSS-COLOR", span=element.property_spans.get(key, element.span))
        if element.kind in {"joint", "constraint", "rigid_loop", "loop_constraint", "parallel_constraint",
                            "gear_constraint", "coupling_constraint", "contact_constraint", "tendon_constraint"}:
            if "material" in element.properties and _symbol_or_text(element.properties["material"]) not in materials:
                raise RSSModelError(f"{element.kind} references unknown material",
                                    code="RSS-REFERENCE", span=element.property_spans.get("material", element.span))

    def fail(element, key, message):
        raise RSSModelError(message, code="RSS-PHYSICS", span=element.property_spans.get(key, element.span))

    for link in model.links:
        p = link.properties
        if "material" in p:
            name = _symbol_or_text(p["material"])
            if name not in materials:
                fail(link, "material", f"link {link.name!r} references unknown material {name!r}")
        inertias = [c for c in link.children if c.kind == "inertia"]
        if len(inertias) > 1:
            fail(link, "", f"link {link.name!r} may declare only one inertia tensor")
        if "com" in p and "center_of_mass" in p:
            fail(link, "com", f"link {link.name!r} must use only one center-of-mass field")
        center = p.get("center_of_mass", p.get("com"))
        origin = p.get("origin")
        if isinstance(center, tuple) and isinstance(origin, tuple):
            if any(not math.isclose(a.magnitude, b.magnitude, rel_tol=1e-9, abs_tol=1e-12)
                   for a, b in zip(center, origin[:3])):
                fail(link, "origin", f"link {link.name!r} inertial origin disagrees with center of mass")
        mass = p.get("mass")
        if isinstance(mass, Quantity) and mass.magnitude == 0 and inertias:
            if any(isinstance(v, Quantity) and v.magnitude != 0
                   for k, v in inertias[0].properties.items()
                   if k in {"ixx", "iyy", "izz", "ixy", "ixz", "iyz"}):
                fail(link, "mass", f"massless link {link.name!r} cannot have nonzero inertia")
