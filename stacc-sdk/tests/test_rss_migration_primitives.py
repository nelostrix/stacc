"""Primitive shorthand migration preserves the legacy geometry and inertia."""

import pytest

from stacc.rss import compile_document, parse, validate_source
from stacc.rss.tooling import preview_migration


@pytest.mark.parametrize("geometry", [
    "shape: box; dimensions: [200mm, 300mm, 400mm];",
    "shape: sphere; radius: 100mm;",
    "shape: cylinder; radius: 100mm; length: 300mm;",
])
def test_primitive_expansion_matches_legacy_inertia(geometry):
    source = f"robot r {{ link base {{ mass: 2kg; {geometry} }} }}"
    legacy = compile_document(parse(source)).links[0]
    preview = preview_migration(source)
    assert preview.ready, preview.diagnostics
    model = validate_source(preview.candidate)
    link = next(e for e in model.elements if e.kind == "link")
    visual = next(e for e in link.children if e.kind == "visual")
    collision = next(e for e in link.children if e.kind == "collision")
    inertia = next(e for e in link.children if e.kind == "inertia")
    assert visual.properties == collision.properties
    for key, value in legacy.inertia.to_dict().items():
        assert inertia.properties[key].magnitude == pytest.approx(value)
    assert "Expanded 1 primitive" in preview.notes[-1]


def test_explicit_units_and_existing_inertia_are_preserved():
    source = """robot r {
  link base {
    mass: 2;
    shape: sphere;
    radius: 10;
    inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; }
    // keep this comment
  }
}
"""
    preview = preview_migration(source, units={"mass": "kg", "radius": "mm"})
    assert preview.ready, preview.diagnostics
    assert preview.candidate.count("inertia {") == 1
    assert "// keep this comment" in preview.candidate
    assert "radius: 10mm" in preview.candidate


def test_unhandled_shorthand_remains_blocked():
    source = "robot r { link base { mass: 2kg; shape: box; dimensions: [1m, 1m, 1m]; color: [1, 0, 0, 1]; } }"
    preview = preview_migration(source)
    assert not preview.ready
    assert "color:" in preview.candidate
    assert "shape: box" in preview.candidate


@pytest.mark.parametrize("root_kind", ["body", "chassis"])
def test_stationary_primitive_root_migrates_without_changing_inertia(root_kind):
    source = f"robot r {{ {root_kind} {{ mass: 2kg; shape: box; dimensions: [20cm, 30cm, 40cm]; }} }}"
    legacy = compile_document(parse(source))
    preview = preview_migration(source)
    assert legacy.fixed_base and preview.ready, preview.diagnostics
    model = validate_source(preview.candidate)
    assert "base: fixed" in preview.candidate
    link = next(e for e in model.elements if e.kind == "link" and e.name == "base")
    inertia = next(e for e in link.children if e.kind == "inertia")
    for key, value in legacy.links[0].inertia.to_dict().items():
        assert inertia.properties[key].magnitude == pytest.approx(value)
