"""Normative conformance probes for Phase 4 requirements."""

from pathlib import Path

import pytest

from stacc.rss import RSSModelError, validate_source, validation_diagnostic

FIXTURES = Path(__file__).parent / "fixtures" / "rss_language_gate" / "conformance"


@pytest.mark.parametrize(("name", "rule"), [
    ("unknown_property", "RSS-UNKNOWN-FIELD"),
    ("unknown_block", "RSS-UNKNOWN-BLOCK"),
])
def test_unknown_core_rejected(name, rule):
    path = FIXTURES / f"{name}.rss"
    with pytest.raises(RSSModelError) as caught:
        validate_source(path.read_text(encoding="utf-8"), file=str(path))
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["rule"] == rule
    assert diagnostic["file"] == str(path)
    assert diagnostic["line"] > 0


def test_empty_robot_requires_root():
    path = FIXTURES / "missing_root.rss"
    with pytest.raises(RSSModelError) as caught:
        validate_source(path.read_text(encoding="utf-8"), file=str(path))
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["rule"] == "RSS-ROOT"
    assert diagnostic["file"] == str(path)


def test_unspecified_mass_is_not_invented():
    # The positive-mass rule in the spec describes the runtime tree subset.
    path = FIXTURES / "missing_mass.rss"
    model = validate_source(path.read_text(encoding="utf-8"), file=str(path))
    assert "mass" not in model.links[0].properties
