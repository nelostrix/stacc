"""Independent SI and fail-closed checks for the coupled Phase 2 contracts."""
import hashlib
import json
import math
from pathlib import Path

import pytest

from stacc.backends import assess_backend
from stacc.rss import (
    ANGULAR_SPEED, ENERGY, FORCE, LENGTH, POWER, PRESSURE, TEMPERATURE, TORQUE,
    RSSModelError, RobotModel, asset_dependency_record, interaction_views,
    language_catalog, validate_source,
)
from stacc.rss.tooling import format_source

ROOT = Path(__file__).parent / "fixtures/rss_phase2_ontology"
SOURCE = (ROOT / "coupled.rss").read_text()


def read(src=SOURCE):
    return validate_source(src, file=str(ROOT / "coupled.rss"))


def models():
    m = read()
    yield m
    yield RobotModel.from_dict(json.loads(json.dumps(m.to_dict(), allow_nan=False)))


def check(value, expected, dimension):
    assert value.dimension == dimension
    assert value.magnitude == pytest.approx(expected, rel=1e-12, abs=1e-15)


def test_integrated_load_and_first_moment_with_off_center_station():
    for m in models():
        belt, = m.ontology.interactions.belts
        assert (belt.drive, belt.track) == ("tracks", "left")
        check(belt.perimeter, .6, LENGTH)
        # p(x) = 20,000 x Pa. A triangular load acts at 2L/3.
        check(belt.normal_force, 40, FORCE)
        check(belt.shear_force, 10, FORCE)
        check(belt.center_of_pressure, 2*.2/3, LENGTH)
    zero = SOURCE.replace("1kPa, 250Pa", "0Pa, 0Pa").replace("4kPa, 1kPa", "0Pa, 0Pa")
    assert read(zero).interactions.belts[0].center_of_pressure is None
    reverse = SOURCE.replace("250Pa", "-250Pa").replace("4kPa, 1kPa", "4kPa, -1kPa")
    check(read(reverse).interactions.belts[0].shear_force, -10, FORCE)


def test_rotational_and_linear_pad_reactions():
    for m in models():
        brace, slide = m.interactions.attachments
        assert (brace.parent, brace.child, slide.parent, slide.child) == ("base", "cuff", "cuff", "slide")
        forward, backward = brace.samples
        check(forward.effort, -3, TORQUE)
        check(backward.effort, 3, TORQUE)
        check(forward.pressure, 3000, PRESSURE)
        check(backward.pressure, 3000, PRESSURE)
        check(forward.elastic_energy, .2, ENERGY)
        check(forward.dissipated_power, .5, POWER)
        sample, = slide.samples
        check(sample.effort, -12, FORCE)
        check(sample.pressure, 1200, PRESSURE)
        check(sample.elastic_energy, .05, ENERGY)
        check(sample.dissipated_power, .2, POWER)


def test_gear_train_and_mode_dependent_motor_derating():
    for m in models():
        v = m.ontology
        assert v.interactions == interaction_views(m)
        train, = v.interactions.trains
        assert [(s.name, s.input_teeth, s.output_teeth) for s in train.stages] == [
            ("primary", 10, 20), ("final", 12, 36)]
        assert train.ratio.magnitude == 6
        assert train.efficiency.magnitude == pytest.approx(.72)
        duty, = v.interactions.drives
        first, wait, last = duty.points
        assert [p.transition for p in duty.points] == [None, "stop", "start"]
        assert [p.mode for p in duty.points] == ["travel", "parked", "travel"]
        # Heating equilibrium 304 K and ambient 300 K, each interval one time constant.
        peak = 300 + 4 * (1 - math.exp(-1))
        restart_peak = peak + (peak - 300) * math.exp(-2)
        check(first.limiting_temperature, peak, TEMPERATURE)
        check(wait.limiting_temperature, peak, TEMPERATURE)
        check(last.limiting_temperature, restart_peak, TEMPERATURE)
        check(first.available_torque, 2.4*(305 - peak)/4, TORQUE)
        check(last.available_torque, 2.4*(305 - restart_peak)/4, TORQUE)
        check(first.electrical_input, 20, POWER)
        check(wait.electrical_input, 0, POWER)
        check(first.output_speed, 4/6, ANGULAR_SPEED)
        check(first.output_torque, 6.048, TORQUE)
        check(last.output_torque, 5.184, TORQUE)
        check(v.power_cycles[0].intervals[-1].remaining_energy, 1320, ENERGY)


def test_signed_gearing_and_explicit_direct_drive():
    mixed = SOURCE.replace("mesh: external", "mesh: internal", 1).replace("ratio: 6", "ratio: -6")
    point = read(mixed).interactions.drives[0].points[0]
    check(point.output_speed, -4/6, ANGULAR_SPEED)
    check(point.output_torque, -6.048, TORQUE)
    direct = SOURCE[:SOURCE.index("    transmissions {")] + SOURCE[SOURCE.index("    power_budget run"):]
    direct = direct.replace("transmission: box; ", "").replace("train: reduction; ", "")
    point = read(direct).interactions.drives[0].points[0]
    check(point.output_speed, 4, ANGULAR_SPEED)
    check(point.output_torque, 1.4, TORQUE)


@pytest.mark.parametrize("before,after,reason", [
    ("track: left", "track: nowhere", "unknown track"),
    ("drive: tracks", "drive: missing", "unknown drive"),
    ("[200mm, 0mm]", "[20mm, 0mm]", "first edge"),
    ("[200mm, 100mm]", "[0mm, 100mm]", "convex"),
    ("shoe_count: 60", "shoe_count: 61", "pitch polygon perimeter"),
    ("50mm, 1kPa", "0mm, 1kPa", "increasing"),
    ("50mm, 1kPa", "50mm, 1N", "compatible units"),
    ("50mm, 1kPa", "50mm, -1kPa", "pressure"),
    ("250Pa", "-501Pa", "friction cone"),
    ("200mm, 4kPa", "100mm, 4kPa", "span zero"),
    ("neutral: 0.1rad", "neutral: 1mm", "neutral"),
    ("stiffness: 10Nm/rad", "stiffness: 10N/m", "stiffness"),
    ("damping: 2Nms/rad", "damping: -2Nms/rad", "damping"),
    ("lever_arm: 100mm", "lever_arm: 0mm", "lever_arm"),
    ("coordinate: 20mm", "coordinate: 40mm", "joint limits"),
    ("rate: 0.1m/s", "rate: 0.1rad/s", "rate"),
    ("pad_area: 100cm2", "pad_area: 100cm", "pad_area"),
    ("pressure_limit: 5kPa", "pressure_limit: 2kPa", "pad pressure"),
    ("input_teeth: 10", "input_teeth: 10.1", "teeth"),
    ("mesh: external", "mesh: internal", "stage product"),
    ("efficiency: 0.72", "efficiency: 0.75", "stage efficiency"),
    ("gear_stage final", "gear_stage primary", "uniquely named"),
    ("train: reduction;", "", "explicit train"),
    ("max_torque: 12Nm", "max_torque: 5Nm", "max_torque"),
    ("max_effort: 15Nm", "max_effort: 5Nm", "max_effort"),
    ("max_velocity: 5rad/s", "max_velocity: 0.6rad/s", "max_velocity"),
    ("derate_start: 301K", "derate_start: 306K", "cutoff"),
    ("derate_start: 301K", "derate_start: 301W", "derate_start"),
    ("shaft_torque: 1.2Nm", "shaft_torque: 1.4Nm", "thermally derated"),
    ("shaft_speed: 4rad/s", "shaft_speed: 14rad/s", "outside the declared curve"),
    ("shaft_speed: 4rad/s", "shaft_speed: 4m/s", "shaft_speed"),
    ("efficiency: 0.8;", "efficiency: 0.1;", "electrical input"),
    ("interval: pull", "interval: resume", "cycle order"),
    ("mode: travel;", "mode: parked;", "initial hybrid mode"),
    ("transition: stop", "transition: start", "successive modes"),
    ("min_dwell: 8s", "min_dwell: 11s", "min_dwell"),
    ("transition: start;", "", "transition"),
    ("budget: idle", "budget: run", "inactive actuator"),
    ("drive_point inbound", "drive_point pause", "uniquely named"),
    ("profile: [", "untyped: 5; profile: [", "unknown core property"),
])
def test_invalid_contract_is_source_located(before, after, reason):
    assert before in SOURCE
    src = SOURCE.replace(before, after, 1)
    with pytest.raises(RSSModelError, match=reason) as error:
        read(src)
    assert error.value.span.start_line > 1
    assert Path(error.value.span.source_name).name == "coupled.rss"


@pytest.mark.parametrize("name,key,value", [
    ("terrain", "profile", -1), ("brace", "lever_arm", 0), ("reduction", "input_teeth", 3.5),
    ("duty", "shaft_torque", 100),
])
def test_canonical_record_recomputes_physical_invariants(name, key, value):
    record = read().to_dict()
    element = next(e for e in record["elements"] if e["name"] == name)
    if key in {"input_teeth", "shaft_torque"}:
        element = element["children"][0]
    item = element["properties"][key]
    if key == "profile":
        item = item[1][1]
    item["magnitude"] = value
    with pytest.raises(RSSModelError):
        RobotModel.from_dict(record)


def test_owning_paths_and_canonical_catalog():
    m = read()
    registry = language_catalog()
    assert registry["interaction_rules"]["belt_columns"]["profile"] == (LENGTH, PRESSURE, PRESSURE)
    assert registry["interaction_rules"]["attachment_dimensions"]["revolute"]["effort"] == TORQUE
    assert registry["coordinate_limits"]["kinds"] == ["floating", "planar", "spherical", "universal"]
    for child, parent in [("drive_point", "thermal_drive"), ("attachment_sample", "compliant_attachment"),
                          ("gear_stage", "gear_train")]:
        assert registry["parents"][child] == [parent]
    edges = m.structure.references
    by_field = {r.field: r.target_kind for r in edges}
    assert by_field["interval"] == "power_interval"
    assert by_field["train"] == "gear_train"
    assert by_field["track"] == "track"
    assert all(r.target_path for r in edges)
    record = m.to_dict()
    interval = next(r for r in record["structure"]["references"] if r["field"] == "interval")
    interval["target_path"] = [0]
    with pytest.raises(RSSModelError, match="structure"):
        RobotModel.from_dict(record)
    assert format_source(format_source(SOURCE)) == format_source(SOURCE)
    assert read(format_source(SOURCE)).interactions == m.interactions


def test_repeated_local_track_labels_resolve_within_selected_drive():
    start = SOURCE.index("        tracked_drive tracks")
    end = SOURCE.index("    }\n    belt_route")
    extra = SOURCE[start:end].replace("tracked_drive tracks", "tracked_drive backup").replace(
        "width: 100mm", "width: 50mm")
    src = (SOURCE[:end] + extra + SOURCE[end:]).replace("drive: tracks;", "drive: backup;")
    robot = read(src)
    for m in (robot, RobotModel.from_dict(robot.to_dict())):
        check(m.interactions.belts[0].normal_force, 20, FORCE)
        edge, = (r for r in m.structure.references if r.field == "track")
        container, drive, track = edge.target_path
        owner = m.elements[container].children[drive]
        assert (owner.name, owner.children[track].name) == ("backup", "left")


def test_cycle_and_motor_form_a_single_schedule():
    src = SOURCE.replace("actuator traction {", """
        actuator spare {
            joint: axle_b; power_source: pack; required_power: 20W;
            motor auxiliary {
                motor_curve second { regime: continuous; interpolation: linear;
                    motor_point low { speed: 0rad/s; torque: 2Nm; }
                    motor_point high { speed: 10rad/s; torque: 0Nm; }
                }
            }
        }
        actuator traction {""").replace("power_load motor_load", """
        power_load spare_load { actuator: spare; fraction: 0; }
        power_load motor_load""")
    spare = """
    thermal_drive redundant {
        actuator: spare; cycle: mission; derate_start: 301K; cutoff: 305K;
        drive_point first { interval: pull; mode: travel; shaft_speed: 0rad/s; shaft_torque: 0Nm; }
        drive_point pause { interval: wait; mode: parked; transition: stop; shaft_speed: 0rad/s; shaft_torque: 0Nm; }
        drive_point last { interval: resume; mode: travel; transition: start; shaft_speed: 0rad/s; shaft_torque: 0Nm; }
    }
    """
    prefix = src.rsplit("}", 1)[0]
    assert len(read(prefix + spare + "}").interactions.drives) == 2
    with pytest.raises(RSSModelError, match="inconsistent mode schedules"):
        read(prefix + spare.replace("mode: travel; transition: start;", "mode: parked;") + "}")


def test_legacy_does_not_gain_new_semantics():
    m = read('robot old { body { mass: 4; } thermal_drive dummy { unknown: legacy; } }')
    assert not m.ontology.interactions.drives
    assert m.elements[1].name == "dummy"


def test_survey_assets_and_typed_ontology():
    src = (ROOT / "survey.rss").read_text()
    m = validate_source(src, file=str(ROOT / "survey.rss"))
    for robot in (m, RobotModel.from_dict(m.to_dict())):
        manifest = asset_dependency_record(robot, ROOT)
        assert [a["name"] for a in manifest["assets"]] == ["cover", "guard", "manifest", "paint"]
        for asset in manifest["assets"]:
            assert asset["sha256"] == hashlib.sha256((ROOT / asset["path"]).read_bytes()).hexdigest()
        view = robot.ontology
        assert view.links[0].collision[0].collision_filter.mask == 3
        assert view.textures[0].asset == "paint"
        assert len(view.assets) == 4
        assert len(view.sensors) == 9
        assert len(view.soft_bodies) == 2
        assert view.tasks[0].name == "survey_arc"
        assert view.environments[0].name == "workspace_a"


@pytest.mark.parametrize("target", ["urdf", "sdf", "mjcf", "usd", "ros2"])
def test_runtime_projection_rejects_each_unmapped_feature(target):
    m = read()
    report = assess_backend(m, target)
    assert report["status"] == "unsupported"
    paths = {d["path"] for d in report["diagnostics"] if d["severity"] == "error"}
    assert {"belt_route.terrain", "compliant_attachment.brace", "gear_train.reduction", "thermal_drive.duty"} <= paths
    assert RobotModel.from_dict(m.to_dict()).interactions == m.interactions
