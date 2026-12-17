"""Language-only contracts for RSS 2.0 segmented soft bodies.

The ordered segments describe a rest shape along the body's local +Z axis.
No dynamics solver or backend mapping is implied.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple, TYPE_CHECKING

from stacc.rss.errors import RSSModelError
from stacc.rss.units import DIMENSIONLESS, LENGTH, MASS_DENSITY, PRESSURE, Quantity
from stacc.rss.viscoelastic_model import RelaxationTerm, relaxation_terms

if TYPE_CHECKING:
    from stacc.rss.model import ModelElement, RobotModel


@dataclass(frozen=True)
class SoftMaterialLaw:
    name: str
    law: str
    density: Quantity
    parameters: Tuple[Tuple[str, Quantity], ...]
    axes: Optional[tuple] = None
    relaxation_terms: Tuple[RelaxationTerm, ...] = ()


@dataclass(frozen=True)
class SoftSegment:
    name: str
    length: Quantity
    radius: Quantity
    material: SoftMaterialLaw


@dataclass(frozen=True)
class SegmentAttachment:
    name: str
    segment: str
    axial: Quantity
    offset: tuple
    frame: str
    position: tuple


@dataclass(frozen=True)
class SegmentedSoftBody:
    name: str
    frame: str
    material: SoftMaterialLaw
    segments: Tuple[SoftSegment, ...]
    attachments: Tuple[SegmentAttachment, ...] = ()


def _error(element: "ModelElement", message: str, key: Optional[str] = None) -> None:
    raise RSSModelError(message, span=element.property_spans.get(key, element.span))


def _text(element: "ModelElement", key: str) -> str:
    from stacc.rss.model import _symbol_or_text

    value = _symbol_or_text(element.properties.get(key))
    if not value:
        _error(element, f"{element.kind} {element.name!r} requires a name for {key}", key)
    return value


def _quantity(element: "ModelElement", key: str, dimension: tuple, *, positive: bool = True) -> Quantity:
    value = element.properties.get(key)
    if not isinstance(value, Quantity) or value.dimension != dimension or not math.isfinite(value.magnitude):
        _error(element, f"{element.kind} {element.name!r} requires {key} with compatible units", key)
    if positive and value.magnitude <= 0:
        _error(element, f"{element.kind} {element.name!r} {key} must be positive", key)
    return value


def _fields(element: "ModelElement", allowed: set[str]) -> None:
    for key in element.properties:
        if key not in allowed and key != "name":
            _error(element, f"unknown {element.kind} property {key!r}", key)


def soft_material_view(model: "RobotModel", name: str, owner: "ModelElement") -> SoftMaterialLaw:
    """Resolve a referenced constitutive law with its physical parameters."""
    materials = {item.name: item for item in model.materials}
    if name not in materials:
        _error(owner, f"{owner.kind} {owner.name!r} references unknown material {name!r}", "material")
    item = materials[name]
    law = _text(item, "law")
    axes = None
    if law in {"linear_elastic", "linear_viscoelastic"}:
        young = _quantity(item, "young_modulus", PRESSURE)
        poisson = _quantity(item, "poisson_ratio", DIMENSIONLESS, positive=False)
        if not -1 < poisson.magnitude < 0.5:
            _error(item, f"{law} poisson_ratio must be between -1 and 0.5", "poisson_ratio")
        parameters = (("young_modulus", young), ("poisson_ratio", poisson))
    elif law == "neo_hookean":
        parameters = tuple((key, _quantity(item, key, PRESSURE)) for key in ("shear_modulus", "bulk_modulus"))
    elif law == "orthotropic_linear_elastic":
        from stacc.rss.domain_fields import vector

        elastic = tuple(_quantity(item, key, PRESSURE) for key in ("young_x", "young_y", "young_z"))
        shear = tuple(_quantity(item, key, PRESSURE) for key in ("shear_xy", "shear_yz", "shear_zx"))
        ratios = tuple(_quantity(item, key, DIMENSIONLESS, positive=False) for key in ("poisson_xy", "poisson_yz", "poisson_zx"))
        ex, ey, ez = (q.magnitude for q in elastic)
        xy, yz, zx = (q.magnitude for q in ratios)
        # Normalize the symmetric compliance matrix to unit diagonal.
        a, b, c = xy * math.sqrt(ey / ex), yz * math.sqrt(ez / ey), zx * math.sqrt(ex / ez)
        if any(abs(v) >= 1 for v in (a, b, c)) or 1 - a*a - b*b - c*c - 2*a*b*c <= 1e-12:
            _error(item, "orthotropic compliance must be positive definite")
        x = vector(item, "axis_1", DIMENSIONLESS, 3, unit=True)
        y = vector(item, "axis_2", DIMENSIONLESS, 3, unit=True)
        if abs(sum(u.magnitude * v.magnitude for u, v in zip(x, y))) > 1e-6:
            _error(item, "orthotropic material axes must be orthogonal", "axis_2")
        axes = (x, y)
        parameters = tuple(zip(("young_x", "young_y", "young_z", "shear_xy", "shear_yz", "shear_zx",
                                "poisson_xy", "poisson_yz", "poisson_zx"), elastic + shear + ratios))
    else:
        _error(item, f"unsupported soft material law {law!r}", "law")
    active = {key for key, _ in parameters}
    constitutive_keys = {"young_modulus", "poisson_ratio", "shear_modulus", "bulk_modulus",
                         "young_x", "young_y", "young_z", "shear_xy", "shear_yz", "shear_zx",
                         "poisson_xy", "poisson_yz", "poisson_zx", "axis_1", "axis_2"}
    if axes is not None:
        active.update(("axis_1", "axis_2"))
    for key in sorted(constitutive_keys - active):
        if key in item.properties:
            _error(item, f"{law} does not define {key}", key)
    terms = ()
    if law == "linear_viscoelastic":
        terms = relaxation_terms(item)
    elif any(child.kind == "relaxation_term" for child in item.children):
        _error(item, f"{law} does not define relaxation_term", "law")
    density = _quantity(item, "density", MASS_DENSITY)
    return SoftMaterialLaw(name, law, density, parameters, axes, terms)


def soft_body_views(model: "RobotModel") -> Tuple[SegmentedSoftBody, ...]:
    """Validate segmented bodies and the other RSS 2.0 deformable contracts."""
    if model.rss_version != "2.0":
        return ()
    frames = {"world"} | {item.name for item in model.frames} | {item.name for item in model.links}
    # Constitutive declarations are valid independently of whether a body uses them.
    for item in model.materials:
        if "law" in item.properties or any(child.kind == "relaxation_term" for child in item.children):
            soft_material_view(model, item.name, item)

    bodies = []
    for body in model.soft_bodies:
        if body.kind == "deformable_body" and "topology" in body.properties:
            continue
        _fields(body, {"material", "frame"})
        frame = _text(body, "frame")
        if frame not in frames:
            _error(body, f"{body.kind} {body.name!r} references unknown frame or link {frame!r}", "frame")
        default_material = soft_material_view(model, _text(body, "material"), body)
        segments = []
        attachment_elements = []
        names = set()
        for child in body.children:
            if child.kind == "segment_attachment":
                attachment_elements.append(child)
                continue
            if child.kind != "soft_segment":
                _error(child, f"unexpected {child.kind!r} in {body.kind}")
            if not child.name or child.name in names:
                _error(child, "soft_segment requires a unique name within its body")
            names.add(child.name)
            _fields(child, {"length", "radius", "material"})
            if child.children:
                _error(child, "soft_segment cannot contain child blocks")
            segment_material = soft_material_view(model, _text(child, "material"), child) if "material" in child.properties else default_material
            segments.append(SoftSegment(child.name, _quantity(child, "length", LENGTH),
                                        _quantity(child, "radius", LENGTH), segment_material))
        if not segments:
            _error(body, f"{body.kind} {body.name!r} requires at least one soft_segment")
        from stacc.rss.domain_fields import number, reference, vector
        segment_map = {segment.name: segment for segment in segments}
        attachments = []
        attachment_names = set()
        for child in attachment_elements:
            _fields(child, {"segment", "axial", "offset", "frame", "position"})
            if not child.name or child.name in attachment_names or child.children:
                _error(child, "segment_attachment requires a unique name and no children")
            attachment_names.add(child.name)
            segment = reference(child, "segment", segment_map)
            axial = number(child, "axial", DIMENSIONLESS)
            if not 0 <= axial.magnitude <= 1:
                _error(child, "segment_attachment axial must be between 0 and 1", "axial")
            offset = vector(child, "offset", LENGTH, 2)
            if math.hypot(*(v.magnitude for v in offset)) > segment_map[segment].radius.magnitude + 1e-12:
                _error(child, "segment_attachment offset exceeds segment radius", "offset")
            attachments.append(SegmentAttachment(child.name, segment, axial, offset, reference(child, "frame", frames),
                                                 vector(child, "position", LENGTH, 3)))
        bodies.append(SegmentedSoftBody(body.name, frame, default_material, tuple(segments), tuple(attachments)))
    from stacc.rss.tendon_model import tendon_route_views
    from stacc.rss.deformable_model import deformable_body_views
    deformable_body_views(model)
    from stacc.rss.deformable_model import reduced_deformable_views, reduced_order_views
    reduced_order_views(model)
    reduced_deformable_views(model)
    tendon_route_views(model)
    return tuple(bodies)


@dataclass(frozen=True)
class FiniteStrainResponse:
    jacobian: Quantity
    energy_density: Quantity
    first_piola: tuple


def neo_hookean_response(material: SoftMaterialLaw, deformation_gradient) -> FiniteStrainResponse:
    """Compressible isochoric neo-Hookean response per reference volume.

    F is a dimensionless 3x3 matrix. W = mu/2 (J^(-2/3) I1 - 3)
    + K/2 (ln J)^2. The stress is dW/dF, in reference coordinates.
    """
    if material.law != "neo_hookean":
        raise ValueError("neo_hookean material required")
    if not isinstance(deformation_gradient, (tuple, list)) or len(deformation_gradient) != 3:
        raise ValueError("deformation_gradient must be a dimensionless 3x3 matrix")
    f = []
    for row in deformation_gradient:
        if not isinstance(row, (tuple, list)) or len(row) != 3 or any(
            not isinstance(v, Quantity) or v.dimension != DIMENSIONLESS or not math.isfinite(v.magnitude)
            for v in row
        ):
            raise ValueError("deformation_gradient must be a finite dimensionless 3x3 matrix")
        f.append(tuple(v.magnitude for v in row))
    def cross(a, b):
        return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
    cof = (cross(f[1], f[2]), cross(f[2], f[0]), cross(f[0], f[1]))
    j = sum(a*b for a, b in zip(f[0], cof[0]))
    if not math.isfinite(j) or j <= 0:
        raise ValueError("deformation gradient must have positive finite determinant")
    params = dict(material.parameters)
    moduli = tuple(params.get(k) for k in ("shear_modulus", "bulk_modulus"))
    if any(not isinstance(q, Quantity) or q.dimension != PRESSURE or not math.isfinite(q.magnitude)
           or q.magnitude <= 0 for q in moduli):
        raise ValueError("positive finite shear and bulk moduli required")
    mu, bulk = (q.magnitude for q in moduli)
    try:
        i1 = sum(x*x for row in f for x in row)
        scale = j ** (-2/3)
        logj = math.log(j)
        energy = mu/2 * (scale*i1 - 3) + bulk/2 * logj**2
        stress = tuple(tuple(mu*scale*(f[i][k] - i1/3 * cof[i][k]/j)
                             + bulk*logj*cof[i][k]/j for k in range(3)) for i in range(3))
    except (OverflowError, ZeroDivisionError) as error:
        raise ValueError("finite-strain response exceeds numeric range") from error
    if not all(math.isfinite(v) for v in (energy, *(x for row in stress for x in row))):
        raise ValueError("finite-strain response exceeds numeric range")
    return FiniteStrainResponse(Quantity(j, DIMENSIONLESS), Quantity(energy, PRESSURE),
                                tuple(tuple(Quantity(x, PRESSURE) for x in row) for row in stress))
