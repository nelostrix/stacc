"""Typed, backend-independent views of the authoritative RSS element tree.

Paths are zero-based child-index tuples within one model revision. They identify
anonymous elements too, and are never advertised as stable IDs across edits.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional, Tuple, TYPE_CHECKING

from stacc.rss.ast_nodes import SourceSpan
from stacc.rss.units import Quantity

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel

ElementPath = Tuple[int, ...]


@dataclass(frozen=True)
class NamedEntity:
    path: ElementPath
    kind: str
    name: str
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class ModelReference:
    owner: ElementPath
    field: str
    target_kind: str
    target_name: str
    target_path: Optional[ElementPath]
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class ModelCoordinate:
    owner: ElementPath
    field: str
    representation: str
    values: Tuple[Quantity, ...]
    span: Optional[SourceSpan]


@dataclass(frozen=True)
class SemanticStructure:
    entities: Tuple[NamedEntity, ...]
    references: Tuple[ModelReference, ...]
    coordinates: Tuple[ModelCoordinate, ...]

    def to_dict(self) -> dict[str, Any]:
        from stacc.rss.model import _encode, _span_data

        return {
            "entities": [
                {"path": list(e.path), "kind": e.kind, "name": e.name, "span": _span_data(e.span)}
                for e in self.entities
            ],
            "references": [
                {"owner": list(r.owner), "field": r.field, "target_kind": r.target_kind,
                 "target_name": r.target_name,
                 "target_path": list(r.target_path) if r.target_path is not None else None,
                 "span": _span_data(r.span)}
                for r in self.references
            ],
            "coordinates": [
                {"owner": list(c.owner), "field": c.field, "representation": c.representation,
                 "values": _encode(c.values), "span": _span_data(c.span)}
                for c in self.coordinates
            ],
        }


def semantic_structure(model: "RobotModel") -> SemanticStructure:
    """Build the typed index without lowering any element into a runtime robot.

    Reference contracts come from the same table as core validation. Unknown
    fields and extension payloads remain in the authoritative element tree.
    Unresolved legacy references have a null target path; world is a built-in
    frame and has no element path.
    """
    from stacc.rss.model import (
        _CONSTRAINT_KINDS, _GEOMETRY_KINDS, _MATERIAL_KINDS, _SENSOR_KINDS,
        _TYPED_REFERENCE_FIELDS, _symbol_or_text,
    )

    nodes = []

    def visit(elements, prefix=()):
        for i, element in enumerate(elements):
            path = prefix + (i,)
            nodes.append((path, element))
            visit(element.children, path)

    visit(model.elements)
    entities = tuple(NamedEntity(path, e.kind, e.name, e.span) for path, e in nodes if e.name)
    paths = {id(element): path for path, element in nodes}
    categories = {
        "link": model.links, "joint": tuple(e for _, e in nodes if e.kind == "joint"),
        "frame": model.frames, "actuator": model.actuators, "sensor": model.sensors,
        "material": model.materials, "asset": model.assets,
        "power": model.power_sources, "transmission": model.transmissions,
        **{kind: tuple(e for _, e in nodes if e.kind == kind)
           for kind in ("power_budget", "command_interface", "state_interface", "bus")},
        "hardware": tuple(e for e in model.interfaces if e.kind == "hardware_interface"),
        "frame_or_link": model.frames + model.links,
        "frame_link_or_joint": model.frames + model.links + tuple(e for _, e in nodes if e.kind == "joint"),
    }
    targets = {kind: {e.name: paths[id(e)] for e in items if e.name and id(e) in paths}
               for kind, items in categories.items()}
    targets["soft_body"] = {e.name: paths[id(e)] for e in model.soft_bodies if e.name and id(e) in paths}
    node_by_path = dict(nodes)
    targets["mount"] = targets["frame_link_or_joint"]
    if model.rss_version == "2.0":
        for kind in ("power_cycle", "hybrid_mode", "mode_transition", "gear_train"):
            targets[kind] = {e.name: paths[id(e)] for e in model.elements if e.kind == kind}
        targets["tracked_drive"] = {e.name: paths[id(e)] for e in model.mobility_systems if e.kind == "tracked_drive"}
    references = []
    coordinates = []
    for path, element in nodes:
        kind = element.kind
        fields = dict(_TYPED_REFERENCE_FIELDS.get(kind, {}))
        if kind == "controller_mapping":
            fields.update(commands="command_interface", states="state_interface", bus="bus")
        if kind == "power_cycle":
            fields["source"] = "power"
        if kind == "power_interval":
            fields["budget"] = "power_budget"
        if kind in {"fixture", "attachment", "end_effector"}:
            fields["frame"] = "frame_or_link"
        from stacc.rss.equipment_schema import SCHEMAS
        equipment_kind = ("sensor" if kind in _SENSOR_KINDS else
                          "power" if kind in {"power_source", "battery"} else kind)
        for key, rule in SCHEMAS.get(equipment_kind, {}).items():
            if rule.reference:
                fields[key] = rule.reference
        if kind == "joint":
            fields.update(parent="link", child="link", mimic="joint", mimic_joint="joint")
        if kind in {"frame", "moving_frame"}:
            fields["parent"] = "frame_link_or_joint"
        if kind == "moving_frame":
            fields["joint"] = "joint"
        if kind == "actuator":
            fields["joint"] = "joint"
        if kind in _SENSOR_KINDS:
            fields.update(frame="frame_link_or_joint", mount="frame_link_or_joint")
        if kind in _CONSTRAINT_KINDS or kind == "transmission":
            fields.update(link="link", links="link", joint="joint", joints="joint",
                          frame="frame", frames="frame")
        if kind in _GEOMETRY_KINDS:
            fields["material"] = "material"
        if kind in _GEOMETRY_KINDS | _MATERIAL_KINDS:
            for key in ("asset", "texture", "albedo_map", "normal_map", "roughness_map",
                        "metallic_map", "emission_map", "displacement_map", "height_map"):
                fields[key] = "asset"
        if kind in {"soft_body", "deformable_body", "continuum_body", "flexible_body"}:
            fields.update(frame="frame_or_link", material="material")
        if kind == "soft_segment":
            fields["material"] = "material"
        if kind in {"wheel", "track", "steering"}:
            fields["joint"] = "joint"
        if kind in {"ground_contact", "propulsor"}:
            fields["frame"] = "frame_or_link"
        if kind == "propulsor":
            fields["joint"] = "joint"
        if kind == "tendon_route":
            fields["body"] = "soft_body"
        if kind in {"tendon_frame_anchor", "deformable_attachment"}:
            fields["frame"] = "frame_or_link"
        if kind in {"deformable_attachment", "tendon_node_anchor"}:
            fields["node"] = "deformable_node"
        if kind == "deformable_element":
            fields.update(nodes="deformable_node", material="material")
        if kind == "tendon_waypoint":
            fields["segment"] = "soft_segment"

        # Assembly member names are scoped to their containing assembly.
        local_members = {}
        if kind in {"robot_assembly", "assembly"}:
            local_members = {child.name: paths[id(child)] for child in element.children
                             if child.kind == "assembly_member" and child.name}
            fields["root"] = "assembly_member"
        elif kind in {"assembly_member", "assembly_mount"}:
            parent_path = path[:-1]
            parent = node_by_path.get(parent_path)
            if parent is not None and parent.kind in {"robot_assembly", "assembly"}:
                local_members = {child.name: paths[id(child)] for child in parent.children
                                 if child.kind == "assembly_member" and child.name}
                if kind == "assembly_member":
                    fields["frame"] = "frame_or_link"
                else:
                    fields.update(parent="assembly_member", child="assembly_member")

        scoped_targets = {}
        parent = node_by_path.get(path[:-1])
        if model.rss_version == "2.0":
            if kind == "belt_route":
                fields.update(drive="tracked_drive", track="track")
                owner = node_by_path.get(targets["tracked_drive"].get(_symbol_or_text(element.properties.get("drive"))))
                if owner:
                    scoped_targets["track"] = {c.name: paths[id(c)] for c in owner.children if c.kind == "track"}
            elif kind == "compliant_attachment":
                fields["joint"] = "joint"
            elif kind == "gear_train":
                fields["transmission"] = "transmission"
            elif kind == "thermal_drive":
                fields.update(actuator="actuator", cycle="power_cycle", train="gear_train")
            elif kind == "drive_point" and parent and parent.kind == "thermal_drive":
                fields.update(interval="power_interval", mode="hybrid_mode", transition="mode_transition")
                owner = node_by_path.get(targets["power_cycle"].get(_symbol_or_text(parent.properties.get("cycle"))))
                if owner:
                    scoped_targets["power_interval"] = {c.name: paths[id(c)] for c in owner.children}
        if parent is not None and parent.kind == "tendon_route":
            body_name = _symbol_or_text(parent.properties.get("body"))
            body = next((b for b in model.soft_bodies if b.name == body_name), None)
            if body is not None:
                scoped_targets = {k: {c.name: paths[id(c)] for c in body.children if c.kind == k and c.name}
                                  for k in ("deformable_node", "soft_segment")}
        elif parent is not None and parent.kind == "deformable_body":
            scoped_targets["deformable_node"] = {
                c.name: paths[id(c)] for c in parent.children if c.kind == "deformable_node" and c.name
            }

        for field, target_kind in fields.items():
            if field not in element.properties:
                continue
            raw = element.properties[field]
            values = raw if isinstance(raw, tuple) else (raw,)
            for value in values:
                name = _symbol_or_text(value)
                if name is None:
                    continue
                lookup = (local_members if target_kind == "assembly_member" else
                          scoped_targets.get(target_kind, targets.get(target_kind, {})))
                references.append(ModelReference(path, field, target_kind, name, lookup.get(name),
                                                 element.property_spans.get(field, element.span)))
        for field, representation, size in (
            ("origin", "xyz_rpy", 6), ("axis", "axis_vector", 3),
            ("normal", "normal_vector", 3), ("center_of_mass", "position", 3),
            ("com", "position", 3), ("position", "position", 3), ("gravity", "acceleration_vector", 3),
        ):
            value = element.properties.get(field)
            if (model.rss_version == "2.0" and kind == "initial_joint_state"
                    and field == "position" and isinstance(value, tuple)):
                representation, size = "joint_coordinates", len(value)
            if isinstance(value, tuple) and len(value) == size and all(isinstance(v, Quantity) for v in value):
                coordinates.append(ModelCoordinate(path, field, representation, value,
                                                   element.property_spans.get(field, element.span)))
    return SemanticStructure(entities, tuple(references), tuple(coordinates))
