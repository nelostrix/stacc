"""Public core ontology views, physical invariants and serialization contracts."""
import json

import pytest

from stacc.rss import (
    ActuatorView, EntityReference, InterfaceView, PowerView, RobotModel, RSSModelError,
    SensorView, validate_source,
)

SOURCE = '''rss_version: "2.0";
component panel {
    --width: 200mm;
    visual { shape: box; dimensions: [var(--width), 100mm, 20mm]; material: alloy; }
}
robot station {
    material alloy { density: 2700kg/m3; young_modulus: 70GPa; poisson_ratio: 0.33; }
    asset mesh { path: "meshes/cover.stl"; }
    link base {
        mass: 2kg;
        center_of_mass: [0mm, 0mm, 10mm];
        origin: [0mm, 0mm, 10mm, 0deg, 0deg, 0deg];
        inertia { ixx: 0.02kgm2; iyy: 0.02kgm2; izz: 0.03kgm2; ixy: -0.001kgm2; }
        --width: 300mm;
        use panel;
        collision { shape: sphere; radius: 30mm; }
    }
    link tip { mass: 1kg; visual { shape: mesh; asset: mesh; } }
    joint hinge { parent: base; child: tip; type: revolute; axis: [0, 0, 1]; limits: [-90deg, 90deg]; }
    frame mount { parent: tip; origin: [0mm, 0mm, 10mm, 0deg, 0deg, 0deg]; }
    camera eye { frame: mount; sample_rate: 30Hz; latency: 10ms; power_source: supply; }
    actuator drive { joint: hinge; power_source: supply; motor { rated_torque: 2Nm; peak_torque: 3Nm; } }
    transmission reducer { input: drive; output: hinge; ratio: 10; }
    battery supply { voltage: 24V; energy_capacity: 100Wh; power: 200W; }
    hardware_interface bus { protocol: can; }
    command_interface command { joint: hinge; type: position; unit: rad; hardware: bus; }
}'''


def test_core_views_and_lossless_round_trip():
    model = validate_source(SOURCE, file="station.rss")
    core = model.ontology
    base = core.links[0]
    assert base.mass.magnitude == 2
    assert base.center_of_mass[2].magnitude == pytest.approx(0.01)
    assert base.inertia.ixy.magnitude == -0.001
    assert base.visual[0].material == EntityReference("material", "alloy")
    assert base.visual[0].properties["dimensions"][0].magnitude == pytest.approx(0.3)
    assert base.collision[0].shape == "sphere"
    assert core.links[1].visual[0].asset == EntityReference("asset", "mesh")
    assert isinstance(core.sensors[0], SensorView)
    assert core.sensors[0].mount.name == "mount"
    assert core.sensors[0].sample_rate.magnitude == 30
    assert isinstance(core.actuators[0], ActuatorView)
    assert core.actuators[0].motor.quantity("rated_torque").magnitude == 2
    assert core.actuators[0].joint.name == "hinge"
    assert isinstance(core.power_sources[0], PowerView)
    assert core.power_sources[0].energy_capacity.magnitude == 360000
    assert isinstance(core.interfaces[-1], InterfaceView)
    assert core.interfaces[-1].target.name == "hinge"
    assert core.kinematics.frames[0].parent == "tip"
    record = json.loads(json.dumps(model.to_dict()))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert restored.ontology == core


@pytest.mark.parametrize(("body", "message"), [
    ("link b { mass: 0kg; inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } }", "massless"),
    ("link b { center_of_mass: [0m, 0m, 1m]; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }", "disagrees"),
    ("link b { com: [0m, 0m, 0m]; center_of_mass: [0m, 0m, 0m]; }", "only one"),
    ("link b { mass: 1kg; inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } }", "only one inertia"),
    ("link b { material: missing; }", "unknown material"),
    ("link b { mass: 2m; }", "units"),
    ("frame f { parent: missing; }", "unknown parent"),
    ("link b { visual { shape: box; dimensions: [1m, 2m]; } }", "three"),
    ("camera eye { frame: missing; }", "unknown"),
    ("battery supply { voltage: 24V; max_voltage: 12V; }", "voltage"),
])
def test_core_negative_contracts(body, message):
    with pytest.raises(RSSModelError, match=message) as error:
        validate_source(f'rss_version: "2.0";\nrobot r {{\n{body}\nlink anchor {{}}\n}}', file="bad.rss")
    assert error.value.span.source_name == "bad.rss"
    assert error.value.span.start_line == 3


def test_legacy_record_read_preserves_units_and_tree():
    model = validate_source(SOURCE)
    current = model.to_dict()
    legacy = {k: current[k] for k in ("name", "rss_version", "properties", "elements", "source_name", "extensions")}
    legacy["schema"] = "rss-semantic-model/0.4"
    restored = RobotModel.from_dict(legacy)
    assert restored.to_dict()["elements"] == current["elements"]
    assert restored.ontology.links[0].inertia.ixy.source_unit == "kgm2"


def test_coordinate_appearance_and_collision_filter_views():
    model = validate_source('''rss_version: "2.0";
    robot r {
      coordinate_system: right_handed_z_up;
      gravity: [0m/s^2, 0m/s^2, -9.81m/s^2];
      link base {
        visual { shape: sphere; radius: 1m; color: "#00ffaa"; opacity: 0.5; metallic: 0.8; }
        collision { shape: sphere; radius: 1m; collision_group: 2; collision_mask: 7; }
      }
    }''')
    core = model.ontology
    assert core.coordinate_system.convention == "right_handed_z_up"
    assert core.coordinate_system.gravity[2].magnitude == -9.81
    assert core.links[0].visual[0].appearance.metallic.magnitude == 0.8
    assert core.links[0].collision[0].collision_filter.group == 2
    assert core.links[0].collision[0].collision_filter.mask == 7
    assert RobotModel.from_dict(model.to_dict()).ontology == core


@pytest.mark.parametrize(("body", "code"), [
    ("gravity: [0m, 0m, 1m];", "RSS-COORDINATES"),
    ('link b { visual { shape: sphere; radius: 1m; color: "nonsense"; } }', "RSS-COLOR"),
    ('material m { emission: 42; }', "RSS-COLOR"),
])
def test_additional_core_diagnostics(body, code):
    with pytest.raises(RSSModelError) as error:
        validate_source(f'rss_version: "2.0"; robot r {{ {body} link anchor {{}} }}', file="bad.rss")
    assert error.value.code == code
    assert error.value.span.source_name == "bad.rss"
