"""Independent numerical and language checks for bounded Phase 2 contracts."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import RobotModel, RSSModelError, build_model, parse
from stacc.rss.deformable_model import modal_response, reduced_deformable_views
from stacc.rss.mobility_model import (
    buoyancy_force, longitudinal_slip, mobility_views, propulsor_shaft_power,
    propulsor_thrust, saturated_traction, spatial_contact_wrench, track_belt_speed,
    track_pitch_length, track_shear_force, wheel_traction,
)
from stacc.rss.soft_model import neo_hookean_response, soft_material_view
from stacc.rss.tendon_model import capstan_tension_bounds, pulley_path_length, tendon_route_views, tendon_tension
from stacc.rss.units import quantity

FIXTURE = Path(__file__).parent / "fixtures/rss_phase2_mobility_deformable/combined.rss"


def load(source=None):
    return build_model(parse(FIXTURE.read_text() if source is None else source, source_name=str(FIXTURE)))


def vec(values, unit=None):
    return tuple(quantity(v, unit) for v in values)


def test_combined_round_trip_and_views():
    model = load()
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    assert restored.to_dict() == model.to_dict()
    assert mobility_views(restored) == mobility_views(model)
    assert reduced_deformable_views(restored) == reduced_deformable_views(model)
    assert tendon_route_views(restored) == tendon_route_views(model)
    assert len(mobility_views(model)) == 5


def test_signed_slip_and_friction_circle():
    slip = longitudinal_slip(quantity(100, "mm"), quantity(20, "rad/s"), quantity(1.5, "m/s"),
                             speed_floor=quantity(0.1, "m/s"))
    assert slip.magnitude == pytest.approx(0.25)
    assert longitudinal_slip(quantity(1, "m"), quantity(-1, "rad/s"), quantity(1, "m/s"),
                             speed_floor=quantity(0.1, "m/s")).magnitude == -2
    force = saturated_traction(quantity(1), quantity(100, "N"), quantity(10, "N"), quantity(1),
                               lateral_force=quantity(6, "N"))
    assert force.magnitude == pytest.approx(8)
    wheel = mobility_views(load())[0].wheels[0]
    slip, traction = wheel_traction(wheel, quantity(20, "rad/s"), quantity(1.5, "m/s"),
                                    speed_floor=quantity(0.1, "m/s"), normal_load=quantity(100, "N"),
                                    friction=quantity(0.8), lateral_force=quantity(0, "N"))
    assert slip.magnitude == pytest.approx(0.25)
    assert traction.magnitude == pytest.approx(80)
    with pytest.raises(ValueError):
        saturated_traction(quantity(1), quantity(100, "N"), quantity(10, "N"), quantity(1),
                           lateral_force=quantity(11, "N"))
    with pytest.raises(ValueError):
        longitudinal_slip(quantity(1, "kg"), quantity(1, "rad/s"), quantity(1, "m/s"),
                          speed_floor=quantity(1, "m/s"))


def test_track_pitch_speed_and_shear():
    track = mobility_views(load())[1].tracks[0]
    assert track_pitch_length(track).magnitude == pytest.approx(1)
    assert track_belt_speed(track, quantity(10, "rad/s")).magnitude == pytest.approx(0.8)
    assert track_shear_force(track, quantity(-0.02, "m"), normal_load=quantity(10, "N"),
                             friction=quantity(0.5)).magnitude == -5
    with pytest.raises(ValueError, match="limit"):
        track_belt_speed(track, quantity(30, "rad/s"))


def test_spatial_multicontact_wrench():
    drive = mobility_views(load())[2]
    force, moment = spatial_contact_wrench(drive)
    assert [q.magnitude for q in force] == pytest.approx([10, 0, 100])
    assert [q.magnitude for q in moment] == pytest.approx([0, 0, 0])


def test_propulsion_interpolation_power_and_buoyancy():
    air, water = mobility_views(load())[3:]
    rotor = air.propulsors[0]
    assert propulsor_thrust(rotor, quantity(25, "rad/s")).magnitude == pytest.approx(10)
    assert propulsor_shaft_power(rotor, torque=quantity(1, "Nm"),
                                 angular_speed=quantity(50, "rad/s")).magnitude == pytest.approx(50)
    with pytest.raises(ValueError, match="power"):
        propulsor_shaft_power(rotor, torque=quantity(2, "Nm"), angular_speed=quantity(100, "rad/s"))
    with pytest.raises(ValueError, match="outside"):
        propulsor_thrust(rotor, quantity(101, "rad/s"))
    assert [v.magnitude for v in buoyancy_force(water, vec([0, 0, -9.81], "m/s^2"))] == pytest.approx([0, 0, 98.1])


def material():
    model = load()
    return soft_material_view(model, "rubber", model.soft_bodies[0])


def gradient(rows):
    return tuple(vec(row) for row in rows)


def test_finite_strain_identity_rotation_and_dilation():
    mat = material()
    rot = gradient([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    response = neo_hookean_response(mat, rot)
    assert response.jacobian.magnitude == pytest.approx(1)
    assert response.energy_density.magnitude == pytest.approx(0)
    assert [q.magnitude for row in response.first_piola for q in row] == pytest.approx([0]*9, abs=1e-9)
    response = neo_hookean_response(mat, gradient([[2, 0, 0], [0, 2, 0], [0, 0, 2]]))
    assert response.jacobian.magnitude == 8
    assert response.energy_density.magnitude == pytest.approx(1e6/2 * math.log(8)**2)
    assert response.first_piola[0][0].magnitude == pytest.approx(1e6 * math.log(8)/2)


def test_finite_strain_stress_is_energy_derivative():
    mat = material()
    f = [[1.2, 0.2, 0.1], [0.0, 0.9, 0.1], [0.05, 0, 1.1]]
    stress = neo_hookean_response(mat, gradient(f)).first_piola
    h = 1e-6
    for i in range(3):
        for j in range(3):
            plus, minus = [r[:] for r in f], [r[:] for r in f]
            plus[i][j] += h
            minus[i][j] -= h
            derivative = (neo_hookean_response(mat, gradient(plus)).energy_density.magnitude -
                          neo_hookean_response(mat, gradient(minus)).energy_density.magnitude)/(2*h)
            assert stress[i][j].magnitude == pytest.approx(derivative, rel=1e-6, abs=1e-4)


@pytest.mark.parametrize("f", [
    [[-1, 0, 0], [0, 1, 0], [0, 0, 1]],
    [[0, 0, 0], [0, 1, 0], [0, 0, 1]],
])
def test_invalid_deformation_gradient(f):
    with pytest.raises(ValueError, match="determinant"):
        neo_hookean_response(material(), gradient(f))


def test_reduced_mode_response():
    reduced, = reduced_deformable_views(load())
    response = modal_response(reduced, coordinates={"bend": quantity(0.5, "m")},
                              velocities={"bend": quantity(2, "m/s")}, forces={"bend": quantity(12, "N")})["bend"]
    assert response.acceleration.magnitude == pytest.approx(2)
    assert response.potential_energy.magnitude == pytest.approx(1)
    assert response.dissipated_power.magnitude == pytest.approx(8)
    with pytest.raises(ValueError, match="every mode"):
        modal_response(reduced, coordinates={}, velocities={}, forces={})


def test_tendon_tension_and_capstan():
    route, = tendon_route_views(load())
    assert tendon_tension(route, quantity(1.1, "m"), quantity(0.5, "m/s")).magnitude == pytest.approx(11)
    assert tendon_tension(route, quantity(0.9, "m"), quantity(10, "m/s")).magnitude == 0
    with pytest.raises(ValueError, match="limit"):
        tendon_tension(route, quantity(2, "m"), quantity(0, "m/s"))
    lo, hi = capstan_tension_bounds(quantity(10, "N"), quantity(0.2), quantity(90, "deg"))
    assert lo.magnitude == 10
    assert hi.magnitude == pytest.approx(10 * math.exp(0.2 * math.pi/2))


def test_pulley_tangent_geometry():
    args = dict(start=vec([1, -2, 0], "m"), entry=vec([1, 0, 0], "m"),
                exit=vec([0, 1, 0], "m"), end=vec([-3, 1, 0], "m"), center=vec([0, 0, 0], "m"),
                axis=vec([0, 0, 1]), radius=quantity(1, "m"), wrap_angle=quantity(90, "deg"))
    assert pulley_path_length(**args).magnitude == pytest.approx(5 + math.pi/2)
    with pytest.raises(ValueError, match="tangent"):
        pulley_path_length(**dict(args, start=vec([2, -2, 0], "m")))
    with pytest.raises(ValueError, match="wrap_angle"):
        pulley_path_length(**dict(args, wrap_angle=quantity(45, "deg")))


@pytest.mark.parametrize(("old", "new", "message"), [
    ("longitudinal_slip_stiffness: 500N", "longitudinal_slip_stiffness: 500kg", "compatible units"),
    ("shear_stiffness: 1000N/m", "shear_stiffness: -1N/m", "invalid magnitude"),
    ("load_force: [10N, 0N, 50N]", "load_force: [30N, 0N, 50N]", "friction cone"),
    ("load_force: [10N, 0N, 50N]", "load_force: [0N, 0N, -1N]", "friction cone"),
    ("load_force: [10N, 0N, 50N]", "load_force: [0N, 0N, 101N]", "max_normal_force"),
    ("load_normal: [0, 0, 1]", "load_normal: [0, 0, 2]", "unit vector"),
    ("mass: 2kg; stiffness: 8N/m", "mass: 2N; stiffness: 8N/m", "incompatible physical units"),
    ("damping: 2Ns/m;", "damping: -2Ns/m;", "invalid magnitude"),
    ("node: c; displacement: [0, 0, 1]", "node: b; displacement: [0, 0, 1]", "duplicate mode_shape"),
    ("node: b; displacement: [0, 0, 1]", "node: absent; displacement: [0, 0, 1]", "unknown node"),
    ("node: b; displacement: [0, 0, 1]", "node: b; displacement: [0m, 0, 1]", "compatible values"),
    ("node: a; displacement: [0, 0, 0]", "node: a; displacement: [0, 0, 1]", "fixed node"),
])
def test_invalid_contracts_are_located(old, new, message):
    source = FIXTURE.read_text()
    assert old in source
    with pytest.raises(RSSModelError, match=message) as error:
        load(source.replace(old, new))
    assert error.value.span.source_name == str(FIXTURE)


def test_dependent_modes_rejected():
    source = FIXTURE.read_text()
    mode = source[source.index("deformation_mode bend"):source.index("\n    }\n    tendon_route")]
    second = mode.replace("deformation_mode bend", "deformation_mode duplicate")
    source = source.replace(mode, mode + "\n        " + second)
    with pytest.raises(RSSModelError, match="linearly independent"):
        load(source)
