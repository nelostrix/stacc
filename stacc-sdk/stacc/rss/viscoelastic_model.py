"""Isotropic linear viscoelastic relaxation data for RSS 2.0 materials.

Fractions multiply the instantaneous shear and bulk moduli independently.
This module validates model data and does not integrate a constitutive law.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING, Tuple

from stacc.rss.domain_fields import fail, fields, number
from stacc.rss.units import DIMENSIONLESS, PRESSURE, TIME, Quantity

if TYPE_CHECKING:
    from stacc.rss.model import ModelElement
    from stacc.rss.soft_model import SoftMaterialLaw


@dataclass(frozen=True)
class RelaxationTerm:
    name: str
    time: Quantity
    shear_fraction: Quantity
    bulk_fraction: Quantity


def relaxation_terms(material: "ModelElement") -> Tuple[RelaxationTerm, ...]:
    """Read ordered Prony terms for a linear_viscoelastic material."""
    terms = []
    names = set()
    shear_sum = bulk_sum = 0.0
    previous_time = 0.0
    for child in material.children:
        if child.kind != "relaxation_term":
            continue
        if not child.name or child.name in names:
            fail(child, "relaxation_term requires a unique name within its material")
        names.add(child.name)
        fields(child, {"time", "shear_fraction", "bulk_fraction"})
        if child.children:
            fail(child, "relaxation_term cannot contain child blocks")
        time = number(child, "time", TIME, positive=True)
        shear = number(child, "shear_fraction", DIMENSIONLESS, nonnegative=True)
        bulk = number(child, "bulk_fraction", DIMENSIONLESS, nonnegative=True)
        if time.magnitude <= previous_time:
            fail(child, "relaxation times must be strictly increasing", "time")
        if shear.magnitude == 0 and bulk.magnitude == 0:
            fail(child, "relaxation_term must relax shear or bulk")
        shear_sum += shear.magnitude
        bulk_sum += bulk.magnitude
        if shear_sum >= 1 or bulk_sum >= 1:
            fail(child, "total shear and bulk relaxation fractions must each be less than one")
        previous_time = time.magnitude
        terms.append(RelaxationTerm(child.name, time, shear, bulk))
    if not terms:
        fail(material, "linear_viscoelastic requires at least one relaxation_term", "law")
    return tuple(terms)


def relaxed_moduli(material: "SoftMaterialLaw", elapsed: Quantity) -> Tuple[Quantity, Quantity]:
    """Return shear and bulk relaxation moduli after a unit step in strain."""
    if material.law != "linear_viscoelastic" or not material.relaxation_terms:
        raise ValueError("a linear_viscoelastic material is required")
    if not isinstance(elapsed, Quantity) or elapsed.dimension != TIME or not math.isfinite(elapsed.magnitude) or elapsed.magnitude < 0:
        raise ValueError("elapsed must be a finite nonnegative time")
    parameters = dict(material.parameters)
    young = parameters["young_modulus"].magnitude
    poisson = parameters["poisson_ratio"].magnitude
    shear0 = young / (2 * (1 + poisson))
    bulk0 = young / (3 * (1 - 2 * poisson))
    terms = material.relaxation_terms
    shear = shear0 * (1 + math.fsum(t.shear_fraction.magnitude * math.expm1(-elapsed.magnitude / t.time.magnitude) for t in terms))
    bulk = bulk0 * (1 + math.fsum(t.bulk_fraction.magnitude * math.expm1(-elapsed.magnitude / t.time.magnitude) for t in terms))
    return Quantity(shear, PRESSURE), Quantity(bulk, PRESSURE)
