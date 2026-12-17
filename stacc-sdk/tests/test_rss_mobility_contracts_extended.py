"""Extended mobility and constitutive contracts remain backend independent."""

import json
from pathlib import Path
from unittest.mock import patch

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse
from stacc.rss.deformable_model import deformable_body_views
from stacc.rss.mobility_model import mobility_views
from stacc.rss.soft_model import soft_body_views
from stacc.rss.tendon_model import tendon_route_views

FIXTURES = Path(__file__).parent / "fixtures" / "rss_mobility_domain"


def load(name):
    path = FIXTURES / f"{name}.rss"
    return build_model(parse(path.read_text(), source_name=str(path)))


@pytest.mark.parametrize("name", ["humanoid", "orthotropic_segment", "combined_propulsion"])
def test_extended_views_round_trip_without_runtime(name):
    with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime projection")):
        model = load(name)
        record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
        restored = RobotModel.from_dict(record)
        assert restored.to_dict() == record
        for view in (mobility_views, soft_body_views, deformable_body_views, tendon_route_views):
            assert view(restored) == view(model)

    if name == "humanoid":
        drive, = mobility_views(restored)
        assert drive.locomotion_type == "biped"
        assert drive.legs[0].joints == ("hip_l", "knee_l")
        assert drive.contacts[0].footprint[0].magnitude == pytest.approx(0.25)
        assert drive.contacts[0].max_normal_force.magnitude == 600
    elif name == "orthotropic_segment":
        from stacc.rss.tendon_model import PulleyGuide

        body, = soft_body_views(restored)
        assert body.material.law == "orthotropic_linear_elastic"
        assert len(body.material.parameters) == 9
        assert body.material.axes[0][0].magnitude == 1
        assert body.attachments[0].segment == "tip"
        assert isinstance(tendon_route_views(restored)[0].points[1], PulleyGuide)
    else:
        drive, = mobility_views(restored)
        assert drive.propulsors[0].thrust_samples[-1].thrust.magnitude == 30
        assert deformable_body_views(restored)[0].attachments[0].node == "a"
        assert tendon_route_views(restored)[0].body == "membrane"


@pytest.mark.parametrize(("name", "before", "after", "message"), [
    ("humanoid", "joints: [hip_l, knee_l]", "joints: [knee_l, hip_l]", "connected chain"),
    ("humanoid", "foot_frame: sole_l", "foot_frame: sole_r", "terminal leg link"),
    ("humanoid", "contact: contact_l", "contact: absent", "unknown ground_contact"),
    ("humanoid", "max_step_height: 200mm", "max_step_height: 200kg", "compatible units"),
    ("humanoid", "footprint: [250mm, 100mm]", "footprint: [0mm, 100mm]", "positive"),
    ("humanoid", "locomotion_type: biped", "locomotion_type: quadruped", "requires 4 legs"),
    ("humanoid", "leg_joints: [hip_l, knee_l, hip_r, knee_r]", "leg_joints: [hip_l, knee_l]", "must match"),
    ("orthotropic_segment", "poisson_xy: 0.2", "poisson_xy: 3", "positive definite"),
    ("orthotropic_segment", "axis_2: [0, 1, 0]", "axis_2: [1, 0, 0]", "orthogonal"),
    ("orthotropic_segment", "segment: tip; axial: 0", "segment: missing; axial: 0", "unknown segment"),
    ("orthotropic_segment", "offset: [0mm, 0mm]", "offset: [20mm, 0mm]", "exceeds segment radius"),
    ("orthotropic_segment", "wrap_angle: 90deg", "wrap_angle: 400deg", "wrap_angle"),
    ("combined_propulsion", "angular_speed: 200rad/s; thrust:", "angular_speed: 201rad/s; thrust:", "exceeds propulsor limits"),
    ("combined_propulsion", "; thrust: 30N", "; thrust: 31N", "exceeds propulsor limits"),
    ("combined_propulsion", "pitch: 60mm", "pitch: 60kg", "compatible units"),
    ("combined_propulsion", "angular_speed: 200rad/s; thrust:", "angular_speed: 0rad/s; thrust:", "increasing angular_speed"),
])
def test_extended_invalid_contracts_are_source_located(name, before, after, message):
    path = FIXTURES / f"{name}.rss"
    source = path.read_text()
    assert before in source
    with pytest.raises(RSSModelError, match=message) as error:
        build_model(parse(source.replace(before, after), source_name=str(path)))
    assert error.value.span.source_name == str(path)


def test_reload_revalidates_constitutive_and_propulsion_parameters():
    record = load("orthotropic_segment").to_dict()
    material = next(e for e in record["elements"] if e["kind"] == "material")
    material["properties"]["poisson_xy"]["magnitude"] = 3
    with pytest.raises(RSSModelError, match="positive definite"):
        RobotModel.from_dict(record)

    record = load("combined_propulsion").to_dict()
    drive = next(e for e in record["elements"] if e["kind"] == "marine_propulsion")
    sample = drive["children"][0]["children"][1]
    sample["properties"]["thrust"]["magnitude"] = 31
    with pytest.raises(RSSModelError, match="exceeds propulsor limits"):
        RobotModel.from_dict(record)


def test_unused_constitutive_material_is_validated():
    source = '''rss_version: "2.0"; robot r {
        material unused { law: neo_hookean; density: 1000kg/m3; shear_modulus: 2kg; bulk_modulus: 1MPa; }
    }'''
    with pytest.raises(RSSModelError, match="shear_modulus") as error:
        build_model(parse(source, source_name="unused.rss"))
    assert error.value.span.source_name == "unused.rss"


def test_wheel_track_hybrid_preserves_physical_parameters():
    model = load("wheel_track_hybrid")
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    wheels, tracks = mobility_views(restored)
    assert wheels.wheels[0].rotational_inertia.magnitude == pytest.approx(0.01)
    assert wheels.wheels[0].rolling_resistance.magnitude == pytest.approx(0.02)
    assert tracks.tracks[0].shoe_count == 40
    assert tracks.tracks[0].shoe_pitch.magnitude == pytest.approx(0.025)
    assert tracks.tracks[0].belt_speed_limit.magnitude == 2
    assert mobility_views(model) == mobility_views(restored)


@pytest.mark.parametrize(("before", "after", "message"), [
    ("shoe_count: 40", "shoe_count: 2.5", "integer"),
    ("shoe_pitch: 25mm; shoe_count: 40;", "shoe_count: 40;", "declared together"),
    ("belt_speed_limit: 2m/s", "belt_speed_limit: 2kg", "compatible units"),
    ("rotational_inertia: 0.01kgm2", "rotational_inertia: 0.01kg", "compatible units"),
])
def test_wheel_track_invalid_parameters(before, after, message):
    path = FIXTURES / "wheel_track_hybrid.rss"
    with pytest.raises(RSSModelError, match=message):
        build_model(parse(path.read_text().replace(before, after), source_name=str(path)))


@pytest.mark.parametrize("name", ["humanoid", "orthotropic_segment", "combined_propulsion", "wheel_track_hybrid"])
def test_valid_domain_models_do_not_claim_runtime_support(name):
    from stacc.rss import compile_document
    from stacc.rss.errors import RSSBackendUnsupportedError

    path = FIXTURES / f"{name}.rss"
    with pytest.raises(RSSBackendUnsupportedError) as error:
        compile_document(parse(path.read_text(), source_name=str(path)))
    assert error.value.backend == "stacc-runtime"
