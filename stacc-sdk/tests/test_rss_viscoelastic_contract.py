"""Independent source, physical-value and reload checks for relaxation spectra."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, validate_source, validation_diagnostic
from stacc.rss.deformable_model import deformable_body_views
from stacc.rss.soft_model import soft_body_views
from stacc.rss.tendon_model import tendon_route_views
from stacc.rss.units import quantity
from stacc.rss.viscoelastic_model import relaxed_moduli

FIXTURES = Path(__file__).parent / "fixtures" / "rss_viscoelastic"


def load(path):
    return validate_source(path.read_text(encoding="utf-8"), file=str(path))


def test_rigid_soft_relaxation_semantics_and_reload():
    model = load(FIXTURES / "rigid_soft_pad.rss")
    body, = soft_body_views(model)
    material = body.material
    assert material.law == "linear_viscoelastic"
    assert material.density.magnitude == 1100
    assert dict(material.parameters)["young_modulus"].magnitude == 300000
    assert dict(material.parameters)["poisson_ratio"].magnitude == 0.25
    assert [(t.name, t.time.magnitude, t.shear_fraction.magnitude, t.bulk_fraction.magnitude)
            for t in material.relaxation_terms] == [("fast", 1, 0.2, 0.1), ("slow", 10, 0.3, 0.15)]
    # E=300 kPa and nu=0.25 imply G0=120 kPa and K0=200 kPa.
    g0, k0 = relaxed_moduli(material, quantity(0, "s"))
    assert (g0.magnitude, k0.magnitude) == pytest.approx((120000, 200000))
    g, k = relaxed_moduli(material, quantity(1, "s"))
    assert g.magnitude == pytest.approx(120000 * (0.5 + 0.2 / math.e + 0.3 * math.exp(-0.1)))
    assert k.magnitude == pytest.approx(200000 * (0.75 + 0.1 / math.e + 0.15 * math.exp(-0.1)))
    g_inf, k_inf = relaxed_moduli(material, quantity(10000, "s"))
    assert (g_inf.magnitude, k_inf.magnitude) == pytest.approx((60000, 150000))
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert restored.structure == model.structure
    assert soft_body_views(restored) == soft_body_views(model)


@pytest.mark.parametrize(("name", "message"), [
    ("wrong_time_unit", "compatible units"),
    ("zero_time", "invalid magnitude"),
    ("unordered_times", "strictly increasing"),
    ("duplicate_name", "unique name"),
    ("negative_fraction", "invalid magnitude"),
    ("excessive_shear", "less than one"),
    ("excessive_bulk", "less than one"),
    ("zero_term", "relax shear or bulk"),
    ("missing_fraction", "compatible units"),
    ("wrong_law", "does not define relaxation_term"),
    ("unknown_field", "unknown relaxation_term property"),
    ("no_terms", "at least one relaxation_term"),
])
def test_invalid_relaxation_contract(name, message):
    path = FIXTURES / "negative" / f"{name}.rss"
    with pytest.raises(RSSModelError, match=message) as caught:
        load(path)
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["file"] == str(path)
    assert diagnostic["line"] > 0 and diagnostic["col"] > 0


def test_reload_revalidates_relaxation_fractions():
    record = load(FIXTURES / "rigid_soft_pad.rss").to_dict()
    material = next(e for e in record["elements"] if e["kind"] == "material")
    material["children"][1]["properties"]["shear_fraction"]["magnitude"] = 0.9
    with pytest.raises(RSSModelError, match="less than one"):
        RobotModel.from_dict(record)


def test_spatial_membrane_and_tendon_preserve_material():
    model = load(FIXTURES / "spatial_tendon.rss")
    body, = deformable_body_views(model)
    assert body.topology == "membrane"
    assert body.elements[0].material == body.material
    assert body.material.relaxation_terms[0].time.magnitude == pytest.approx(0.5)
    assert tendon_route_views(model)[0].body == "sheet"
    shear, bulk = relaxed_moduli(body.material, quantity(0.5, "s"))
    assert shear.magnitude == pytest.approx(80000 * (0.6 + 0.4 / math.e))
    assert bulk.magnitude == pytest.approx(200000 / 1.5)
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    assert restored.to_dict() == model.to_dict()
    assert deformable_body_views(restored) == deformable_body_views(model)
    assert tendon_route_views(restored) == tendon_route_views(model)


def test_relaxation_evaluation_requires_time_and_correct_law():
    material = soft_body_views(load(FIXTURES / "rigid_soft_pad.rss"))[0].material
    for elapsed in (quantity(-1, "s"), quantity(1, "mm")):
        with pytest.raises(ValueError, match="nonnegative time"):
            relaxed_moduli(material, elapsed)
