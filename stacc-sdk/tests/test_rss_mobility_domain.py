"""Language-only mobility and deformable routing acceptance."""
import json
from pathlib import Path
from unittest.mock import patch

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse
from stacc.rss.mobility_model import mobility_views
from stacc.rss.tendon_model import FrameAnchor, SegmentWaypoint, tendon_route_views

FIXTURES = Path(__file__).parent / "fixtures" / "rss_mobility_domain"


def load(path):
    return build_model(parse(path.read_text(), source_name=path.name))


@pytest.mark.parametrize(("name", "kind", "counts"), [
    ("wheeled", "ackermann_drive", (2, 0, 1, 1, 0)),
    ("tracked", "tracked_drive", (0, 2, 0, 1, 0)),
    ("legged", "legged_drive", (0, 0, 0, 2, 0)),
    ("aerial", "aerial_propulsion", (0, 0, 0, 0, 2)),
    ("underwater", "marine_propulsion", (0, 0, 0, 0, 1)),
    ("surface", "marine_propulsion", (0, 0, 0, 0, 1)),
])
def test_detailed_mobility_round_trip(name, kind, counts):
    with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime projection")):
        model = load(FIXTURES / f"{name}.rss")
        record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
        restored = RobotModel.from_dict(record)
        assert restored.to_dict() == record
        system, = mobility_views(restored)
        assert system.kind == kind
        assert tuple(map(len, (system.wheels, system.tracks, system.steering,
                               system.contacts, system.propulsors))) == counts
        assert mobility_views(model) == (system,)
        if name == "underwater":
            assert system.medium == "underwater"
            assert system.propulsors[0].joint is None
            assert system.propulsors[0].max_thrust.magnitude == 30
            assert system.propulsors[0].max_reverse_thrust.magnitude == 20
            assert system.propulsors[0].max_power.magnitude == 100
            assert system.center_of_buoyancy[2].magnitude == pytest.approx(0.015)
        if name == "surface":
            assert system.medium == "surface_water"
        if name == "aerial":
            assert system.medium == "air"


def test_tendon_route_round_trip():
    model = load(FIXTURES / "tendon.rss")
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    route, = tendon_route_views(restored)
    assert route.body == "finger"
    assert isinstance(route.points[0], FrameAnchor)
    assert isinstance(route.points[1], SegmentWaypoint)
    assert route.points[2].segment == "distal"
    assert route.stiffness.magnitude == 100
    assert tendon_route_views(model) == (route,)


@pytest.mark.parametrize("path", sorted((FIXTURES / "invalid").glob("*.rss")), ids=lambda p: p.stem)
def test_invalid_domain_fixture_is_rejected_at_model_check(path):
    with pytest.raises(RSSModelError) as error:
        load(path)
    assert error.value.span is not None
    assert error.value.span.source_name == path.name


def test_sparse_legacy_mobility_does_not_infer_geometry():
    source = '''rss_version: "2.0"; robot sparse {
        link a { mass: 1kg; } link b { mass: 1kg; }
        joint j { parent: a; child: b; type: continuous; }
        marine_propulsion drive { propeller_joints: [j]; }
    }'''
    system, = mobility_views(build_model(parse(source)))
    assert system.medium is None
    assert system.propulsors == ()
    assert system.dimensions == ()


@pytest.mark.parametrize(("name", "topology", "node_count"), [
    ("volume", "tetrahedral", 4), ("membrane", "membrane", 3),
])
def test_spatial_deformable_mesh_round_trip(name, topology, node_count):
    from stacc.rss.deformable_model import deformable_body_views
    from stacc.rss.tendon_model import NodeAnchor

    model = load(FIXTURES / f"{name}.rss")
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    body, = deformable_body_views(restored)
    assert body.topology == topology
    assert len(body.elements[0].nodes) == node_count
    assert body == deformable_body_views(model)[0]
    if topology == "tetrahedral":
        assert body.attachments[0].node == "a"
        route, = tendon_route_views(restored)
        assert all(isinstance(point, NodeAnchor) for point in route.points)
    else:
        assert body.elements[0].thickness.magnitude == pytest.approx(0.0005)


@pytest.mark.parametrize(("kind", "count"), [
    ("differential_drive", 2), ("omni_drive", 3), ("mecanum_drive", 4),
])
def test_wheel_layouts_preserve_geometry(kind, count):
    model = load(FIXTURES / f"{kind}.rss")
    system, = mobility_views(RobotModel.from_dict(model.to_dict()))
    assert len(system.wheels) == count
    assert system.wheels[0].radius.magnitude == pytest.approx(0.08)
    if kind == "mecanum_drive":
        assert system.wheels[0].roller_angle.magnitude > 0
        assert system.wheels[1].roller_angle.magnitude < 0


def test_deserialization_revalidates_mesh_orientation():
    record = load(FIXTURES / "volume.rss").to_dict()
    body = next(e for e in record["elements"] if e["kind"] == "deformable_body")
    cell = next(e for e in body["children"] if e["kind"] == "deformable_element")
    cell["properties"]["nodes"][1], cell["properties"]["nodes"][2] = (
        cell["properties"]["nodes"][2], cell["properties"]["nodes"][1])
    with pytest.raises(RSSModelError, match="orientation"):
        RobotModel.from_dict(record)


def test_adjacent_membrane_elements_have_consistent_winding():
    from stacc.rss.deformable_model import deformable_body_views

    body, = deformable_body_views(load(FIXTURES / "membrane_patch.rss"))
    assert len(body.elements) == 2
