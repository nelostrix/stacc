"""Spatial rest meshes for RSS 2.0 deformable bodies.

Tetrahedra describe volumes and triangles describe membranes. Connectivity,
material assignment and fixed boundary attachments are preserved without
selecting a finite-element solver.
"""
from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
import math
from typing import TYPE_CHECKING, Tuple

from stacc.rss.domain_fields import fail, fields, number, reference, text, vector
from stacc.rss.soft_model import SoftMaterialLaw, soft_material_view
from stacc.rss.units import (
    DIMENSIONLESS, ENERGY, FORCE, LENGTH, LINEAR_ACCELERATION, LINEAR_DAMPING,
    LINEAR_SPEED, LINEAR_STIFFNESS, MASS, POWER, Quantity,
)

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


@dataclass(frozen=True)
class DeformableNode:
    name: str
    position: tuple


@dataclass(frozen=True)
class DeformableElement:
    name: str
    nodes: Tuple[str, ...]
    material: SoftMaterialLaw
    thickness: Quantity | None


@dataclass(frozen=True)
class DeformableAttachment:
    name: str
    node: str
    frame: str
    position: tuple


@dataclass(frozen=True)
class DeformableBody:
    name: str
    frame: str
    topology: str
    material: SoftMaterialLaw
    nodes: Tuple[DeformableNode, ...]
    elements: Tuple[DeformableElement, ...]
    attachments: Tuple[DeformableAttachment, ...]


@dataclass(frozen=True)
class ReducedResponse:
    energy: Quantity
    generalized_forces: tuple
    volume_ratios: tuple


@dataclass(frozen=True)
class ReducedOrderModel:
    name: str
    body: DeformableBody
    modes: tuple


def reduced_order_views(model: "RobotModel") -> Tuple[ReducedOrderModel, ...]:
    """Validate RSS displacement bases on tetrahedral neo-Hookean bodies.

    Each reduced_mode contains one mode_displacement per body node. Vectors
    are dimensionless and coordinates supplied to the evaluator have length units.
    """
    if model.rss_version != "2.0":
        return ()
    bodies = {b.name: b for b in deformable_body_views(model)}
    result, names = [], set()
    for item in model.elements:
        if item.kind != "reduced_order_model":
            continue
        if not item.name or item.name in names:
            fail(item, "reduced_order_model requires a unique name")
        names.add(item.name)
        fields(item, {"body"})
        body = bodies[reference(item, "body", bodies)]
        modes, mode_names = [], set()
        for child in item.children:
            if child.kind != "reduced_mode" or not child.name or child.name in mode_names:
                fail(child, "reduced_order_model requires uniquely named reduced_mode children")
            mode_names.add(child.name)
            fields(child, set())
            values = {}
            labels = set()
            for entry in child.children:
                if entry.kind != "mode_displacement" or entry.children or not entry.name or entry.name in labels:
                    fail(entry, "reduced_mode requires uniquely named mode_displacement leaves")
                labels.add(entry.name)
                fields(entry, {"node", "vector"})
                node = reference(entry, "node", {n.name for n in body.nodes})
                if node in values:
                    fail(entry, "duplicate mode displacement for node", "node")
                values[node] = vector(entry, "vector", DIMENSIONLESS, 3)
            modes.append((child.name, values))
        try:
            reduced_tetrahedral_response(body, [v for _, v in modes], [Quantity(0., LENGTH)] * len(modes))
        except ValueError as exc:
            fail(item, str(exc))
        result.append(ReducedOrderModel(item.name, body, tuple(modes)))
    return tuple(result)


def reduced_tetrahedral_response(body: DeformableBody, modes, coordinates) -> ReducedResponse:
    """Evaluate a displacement-basis solid with piecewise affine tetrahedra.

    Each mode maps every node name to a dimensionless displacement vector.
    Coordinates have length units. Forces are negative energy derivatives.
    Attached nodes are fixed in the reference frame. No time integration,
    contact, mass reduction or membrane constitutive law is provided.
    """
    import numpy as np
    from stacc.rss.soft_model import neo_hookean_response

    if body.topology != "tetrahedral" or not modes or len(modes) != len(coordinates):
        raise ValueError("tetrahedral body and one coordinate per mode required")
    def magnitude(q, dim):
        if not isinstance(q, Quantity) or q.dimension != dim or not math.isfinite(q.magnitude):
            raise ValueError("finite quantities with compatible dimensions required")
        return q.magnitude
    names = [n.name for n in body.nodes]
    positions = np.array([[magnitude(q, LENGTH) for q in n.position] for n in body.nodes])
    if positions.shape != (len(names), 3):
        raise ValueError("node positions must be 3-vectors")
    basis = []
    fixed = {a.node for a in body.attachments}
    for mode in modes:
        if set(mode) != set(names) or any(len(mode[n]) != 3 for n in names):
            raise ValueError("each mode must specify a 3-vector for every node")
        values = np.array([[magnitude(q, DIMENSIONLESS) for q in mode[n]] for n in names])
        if any(np.any(values[names.index(n)] != 0) for n in fixed):
            raise ValueError("modes must respect fixed node attachments")
        basis.append(values)
    basis = np.array(basis)
    if np.linalg.matrix_rank(basis.reshape(len(modes), -1)) != len(modes):
        raise ValueError("displacement modes must be linearly independent")
    amplitudes = np.array([magnitude(q, LENGTH) for q in coordinates])
    displacement = np.einsum("m,mni->ni", amplitudes, basis)
    energy, forces, ratios = 0., np.zeros(len(modes)), []
    for cell in body.elements:
        if len(cell.nodes) != 4:
            raise ValueError("tetrahedral elements require four nodes")
        ids = [names.index(n) for n in cell.nodes]
        x = positions[ids]
        dm = (x[1:] - x[0]).T
        det = float(np.linalg.det(dm))
        if not math.isfinite(det) or det <= 0:
            raise ValueError("positive reference tetrahedron volume required")
        inv = np.linalg.inv(dm)
        u = displacement[ids]
        f = np.eye(3) + (u[1:] - u[0]).T @ inv
        gradient = tuple(tuple(Quantity(float(v), DIMENSIONLESS) for v in row) for row in f)
        response = neo_hookean_response(cell.material, gradient)
        volume = det / 6
        energy += volume * response.energy_density.magnitude
        stress = np.array([[q.magnitude for q in row] for row in response.first_piola])
        ratios.append(response.jacobian)
        for i, mode in enumerate(basis):
            v = mode[ids]
            df = (v[1:] - v[0]).T @ inv
            forces[i] -= volume * float(np.sum(stress * df))
    if not math.isfinite(energy) or not np.isfinite(forces).all():
        raise ValueError("reduced response exceeds finite numeric range")
    return ReducedResponse(Quantity(energy, ENERGY), tuple(Quantity(float(f), FORCE) for f in forces), tuple(ratios))


def _subtract(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def deformable_body_views(model: "RobotModel") -> Tuple[DeformableBody, ...]:
    """Validate and expose spatial deformable bodies with explicit rest meshes."""
    from stacc.rss.model import _reference_values

    if model.rss_version != "2.0":
        return ()
    frames = {"world"} | {f.name for f in model.frames} | {link.name for link in model.links}
    result = []
    for body in model.soft_bodies:
        if body.kind != "deformable_body" or "topology" not in body.properties:
            continue
        fields(body, {"frame", "material", "topology"})
        frame = reference(body, "frame", frames)
        topology = text(body, "topology", ("tetrahedral", "membrane"))
        material = soft_material_view(model, text(body, "material"), body)
        nodes = {}
        elements = []
        attachments = []
        names = set()
        for child in body.children:
            if not child.name or child.name in names:
                fail(child, "deformable mesh entries require unique names")
            names.add(child.name)
            if child.children:
                fail(child, f"{child.kind} cannot contain child blocks")
            if child.kind == "deformable_node":
                fields(child, {"position"})
                nodes[child.name] = DeformableNode(child.name, vector(child, "position", LENGTH, 3))
            elif child.kind == "deformable_element":
                elements.append(child)
            elif child.kind == "deformable_attachment":
                attachments.append(child)
            else:
                fail(child, f"unexpected {child.kind!r} in deformable_body")
        if not nodes or not elements:
            fail(body, "deformable_body requires nodes and elements")
        cells = []
        used_nodes = set()
        seen_cells = set()
        facets = {}
        for child in elements:
            allowed = {"nodes", "material"} | ({"thickness"} if topology == "membrane" else set())
            fields(child, allowed)
            refs = _reference_values(child.properties.get("nodes"), span=child.property_spans.get("nodes", child.span))
            count = 4 if topology == "tetrahedral" else 3
            if len(refs) != count or len(set(refs)) != count or any(ref not in nodes for ref in refs):
                fail(child, f"{topology} element requires {count} distinct declared nodes", "nodes")
            key = frozenset(refs)
            if key in seen_cells:
                fail(child, "duplicate deformable element", "nodes")
            seen_cells.add(key)
            used_nodes.update(refs)
            positions = [tuple(q.magnitude for q in nodes[ref].position) for ref in refs]
            edges = [_subtract(p, positions[0]) for p in positions[1:]]
            scale = max(math.dist(a, b) for a, b in combinations(positions, 2))
            if not math.isfinite(scale) or scale == 0:
                fail(child, "degenerate deformable element", "nodes")
            edges = [tuple(x / scale for x in edge) for edge in edges]
            normal = _cross(edges[0], edges[1])
            if topology == "tetrahedral":
                volume = _dot(normal, edges[2])
                if volume <= 1e-12:
                    fail(child, "tetrahedral element must have positive nondegenerate orientation", "nodes")
                face_size = 3
            else:
                if math.sqrt(_dot(normal, normal)) <= 1e-12:
                    fail(child, "degenerate membrane element", "nodes")
                face_size = 2
            for facet in combinations(refs, face_size):
                fkey = frozenset(facet)
                omitted = next(i for i, ref in enumerate(refs) if ref not in fkey)
                inversions = sum(a > b for i, a in enumerate(facet) for b in facet[i + 1:])
                orientation = (-1) ** (omitted + inversions)
                count, first_orientation = facets.get(fkey, (0, orientation))
                if count >= 2:
                    fail(child, "deformable mesh has a non-manifold facet", "nodes")
                if count == 1 and first_orientation == orientation:
                    fail(child, "adjacent deformable elements have inconsistent facet orientation", "nodes")
                facets[fkey] = (count + 1, first_orientation)
            cell_material = soft_material_view(model, text(child, "material"), child) if "material" in child.properties else material
            thickness = number(child, "thickness", LENGTH, positive=True) if topology == "membrane" else None
            cells.append(DeformableElement(child.name, refs, cell_material, thickness))
        if used_nodes != set(nodes):
            fail(body, "deformable mesh contains unused nodes")
        boundary = []
        attached = set()
        for child in attachments:
            fields(child, {"node", "frame", "position"})
            node = reference(child, "node", nodes)
            if node in attached:
                fail(child, "deformable node has multiple fixed attachments", "node")
            attached.add(node)
            boundary.append(DeformableAttachment(child.name, node, reference(child, "frame", frames),
                                                 vector(child, "position", LENGTH, 3)))
        result.append(DeformableBody(body.name, frame, topology, material, tuple(nodes.values()),
                                     tuple(cells), tuple(boundary)))
    return tuple(result)


@dataclass(frozen=True)
class DeformationMode:
    name: str
    mass: Quantity
    stiffness: Quantity
    damping: Quantity
    shape: tuple


@dataclass(frozen=True)
class ReducedDeformable:
    name: str
    body: str
    modes: Tuple[DeformationMode, ...]


def reduced_deformable_views(model: "RobotModel") -> Tuple[ReducedDeformable, ...]:
    """Validate diagonal, independent modal coordinates on a rest mesh."""
    if model.rss_version != "2.0":
        return ()
    bodies = {body.name: body for body in deformable_body_views(model)}
    result = []
    names = set()
    for element in model.elements:
        if element.kind != "reduced_deformable":
            continue
        if not element.name or element.name in names:
            fail(element, "reduced_deformable requires a unique name")
        names.add(element.name)
        fields(element, {"body"})
        body = reference(element, "body", bodies)
        nodes = tuple(node.name for node in bodies[body].nodes)
        fixed = {attachment.node for attachment in bodies[body].attachments}
        modes, basis, mode_names = [], [], set()
        for mode in element.children:
            if mode.kind != "deformation_mode" or not mode.name or mode.name in mode_names:
                fail(mode, "expected uniquely named deformation_mode")
            mode_names.add(mode.name)
            fields(mode, {"mass", "stiffness", "damping"})
            shape, shape_names = {}, set()
            for point in mode.children:
                if point.kind != "mode_shape" or point.children or not point.name or point.name in shape_names:
                    fail(point, "expected named mode_shape leaf")
                shape_names.add(point.name)
                fields(point, {"node", "displacement"})
                node = reference(point, "node", nodes)
                if node in shape:
                    fail(point, "duplicate mode_shape node", "node")
                shape[node] = vector(point, "displacement", DIMENSIONLESS, 3)
                if node in fixed and any(q.magnitude != 0 for q in shape[node]):
                    fail(point, "fixed node attachments must have zero modal displacement", "displacement")
            if set(shape) != set(nodes):
                fail(mode, "mode_shape must cover every rest mesh node")
            # Modified Gram-Schmidt rejects zero and dependent modal shapes.
            v = [q.magnitude for node in nodes for q in shape[node]]
            norm = math.hypot(*v)
            if not math.isfinite(norm) or norm == 0:
                fail(mode, "mode shape must be finite and nonzero")
            v = [x / norm for x in v]
            for _ in range(2):
                for b in basis:
                    projection = sum(x*y for x, y in zip(v, b))
                    v = [x - projection*y for x, y in zip(v, b)]
            residual = math.hypot(*v)
            if residual <= 1e-10:
                fail(mode, "mode shapes must be linearly independent")
            basis.append(tuple(x / residual for x in v))
            modes.append(DeformationMode(mode.name, number(mode, "mass", MASS, positive=True),
                                         number(mode, "stiffness", LINEAR_STIFFNESS, positive=True),
                                         number(mode, "damping", LINEAR_DAMPING, nonnegative=True),
                                         tuple((node, shape[node]) for node in nodes)))
        if not modes:
            fail(element, "reduced_deformable requires at least one deformation_mode")
        result.append(ReducedDeformable(element.name, body, tuple(modes)))
    return tuple(result)


@dataclass(frozen=True)
class ModalResponse:
    acceleration: Quantity
    potential_energy: Quantity
    dissipated_power: Quantity


def modal_response(reduced, *, coordinates, velocities, forces):
    """Evaluate uncoupled linear modes with length-valued modal coordinates."""
    names = {mode.name for mode in reduced.modes}
    if any(set(values) != names for values in (coordinates, velocities, forces)):
        raise ValueError("coordinates, velocities and forces must name every mode")
    def scalar(q, dimension):
        if not isinstance(q, Quantity) or q.dimension != dimension or not math.isfinite(q.magnitude):
            raise ValueError("modal inputs require finite compatible quantities")
        return q.magnitude
    result = {}
    for mode in reduced.modes:
        q = scalar(coordinates[mode.name], LENGTH)
        v = scalar(velocities[mode.name], LINEAR_SPEED)
        f = scalar(forces[mode.name], FORCE)
        m, k, c = mode.mass.magnitude, mode.stiffness.magnitude, mode.damping.magnitude
        a, energy, power = (f-k*q-c*v)/m, k*q*q/2, c*v*v
        if not all(math.isfinite(x) for x in (a, energy, power)):
            raise ValueError("modal response exceeds finite numeric range")
        result[mode.name] = ModalResponse(Quantity(a, LINEAR_ACCELERATION), Quantity(energy, ENERGY), Quantity(power, POWER))
    return result
