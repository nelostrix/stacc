"""Independent checks of bounded RSS mobility and solid response contracts."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import RSSModelError, RobotModel, build_model, parse
from stacc.rss.deformable_model import (
    modal_response, reduced_deformable_views, reduced_order_views, reduced_tetrahedral_response,
)
from stacc.rss.mobility_model import (
    buoyancy_force, interpolated_thrust, longitudinal_slip, mobility_views, multi_contact_wrench,
    propulsion_wrench, saturated_traction, track_response, track_pitch_length, track_shear_force,
    propulsor_shaft_power,
)
from stacc.rss.soft_model import neo_hookean_response, soft_material_view
from stacc.rss.tendon_model import (
    capstan_tension_bounds, pulley_path_length, straight_tendon_response, tendon_route_views,
)
from stacc.rss.units import DIMENSIONLESS, LENGTH, Quantity, quantity

SOURCE = (Path(__file__).parent / "fixtures/rss_phase2_contract_numerics/combined.rss").read_text()


def load(source=SOURCE):
    return build_model(parse(source, source_name="combined.rss"))


def vec(values, dimension):
    return tuple(Quantity(x, dimension) for x in values)


def gradient(rows):
    return tuple(vec(row, DIMENSIONLESS) for row in rows)


def magnitudes(values):
    return [q.magnitude for q in values]


def test_combined_round_trip_preserves_all_contracts():
    model = load()
    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
    restored = RobotModel.from_dict(record)
    assert restored.to_dict() == record
    assert mobility_views(restored) == mobility_views(model)
    assert reduced_order_views(restored) == reduced_order_views(model)
    assert reduced_deformable_views(restored) == reduced_deformable_views(model)
    assert tendon_route_views(restored) == tendon_route_views(model)


def test_neo_hookean_rotation_dilation_and_stress_derivative():
    model = load()
    material = soft_material_view(model, "rubber", model.materials[0])
    rotation = gradient(((0, -1, 0), (1, 0, 0), (0, 0, 1)))
    result = neo_hookean_response(material, rotation)
    assert result.jacobian.magnitude == pytest.approx(1)
    assert result.energy_density.magnitude == pytest.approx(0)
    assert max(abs(q.magnitude) for row in result.first_piola for q in row) == pytest.approx(0)
    stretch = 1.2
    result = neo_hookean_response(material, gradient(((stretch, 0, 0), (0, stretch, 0), (0, 0, stretch))))
    assert result.energy_density.magnitude == pytest.approx(1e6 * math.log(stretch**3)**2)
    assert result.first_piola[0][0].magnitude == pytest.approx(2e6 * math.log(stretch**3) / stretch)
    f = [[1.1, .2, 0], [.05, .9, .1], [0, 0, 1.05]]
    result = neo_hookean_response(material, gradient(f))
    h = 1e-6
    for i in range(3):
        for j in range(3):
            plus, minus = [r[:] for r in f], [r[:] for r in f]
            plus[i][j] += h
            minus[i][j] -= h
            derivative = (neo_hookean_response(material, gradient(plus)).energy_density.magnitude
                          - neo_hookean_response(material, gradient(minus)).energy_density.magnitude) / (2*h)
            assert result.first_piola[i][j].magnitude == pytest.approx(derivative, rel=1e-6, abs=1e-4)
    with pytest.raises(ValueError, match="positive finite determinant"):
        neo_hookean_response(material, gradient(((-1, 0, 0), (0, 1, 0), (0, 0, 1))))
    with pytest.raises(ValueError, match="dimensionless"):
        neo_hookean_response(material, (vec((1, 0, 0), LENGTH),)*3)


def test_reduced_tetrahedron_force_is_negative_energy_derivative():
    reduced, = reduced_order_views(load())
    modes = [values for _, values in reduced.modes]
    def evaluate(q):
        return reduced_tetrahedral_response(reduced.body, modes, [Quantity(q, LENGTH)])
    h, q = 1e-6, .15
    result = evaluate(q)
    derivative = (evaluate(q+h).energy.magnitude - evaluate(q-h).energy.magnitude)/(2*h)
    assert result.generalized_forces[0].magnitude == pytest.approx(-derivative, rel=1e-7)
    assert result.volume_ratios[0].magnitude == pytest.approx(1+q)
    assert evaluate(0).energy.magnitude == pytest.approx(0)
    with pytest.raises(ValueError, match="fixed node"):
        bad = dict(modes[0], a=vec((1, 0, 0), DIMENSIONLESS))
        reduced_tetrahedral_response(reduced.body, [bad], [Quantity(0, LENGTH)])
    with pytest.raises(ValueError, match="independent"):
        reduced_tetrahedral_response(reduced.body, modes*2, [Quantity(0, LENGTH)]*2)
    with pytest.raises(ValueError, match="positive finite determinant"):
        evaluate(-1)


@pytest.mark.parametrize(("before", "after", "error"), [
    ("node: b; vector: [1, 0, 0]", "node: a; vector: [1, 0, 0]", "duplicate"),
    ("node: b; vector: [1, 0, 0]", "node: b; vector: [1m, 0m, 0m]", "compatible"),
    ("node: a; vector: [0, 0, 0]", "node: a; vector: [1, 0, 0]", "fixed node"),
    ("node: b; vector: [1, 0, 0]", "node: b; vector: [0, 0, 0]", "independent"),
])
def test_reduced_basis_invalid_at_model_boundary(before, after, error):
    with pytest.raises(RSSModelError, match=error) as caught:
        load(SOURCE.replace(before, after))
    assert caught.value.span.source_name == "combined.rss"


def test_track_power_and_propulsor_curve_limits():
    drives = {s.name: s for s in mobility_views(load())}
    track = drives["belts"].tracks[0]
    response = track_response(track, quantity(10, "rad/s"), quantity(120, "N"), quantity(20, "N"))
    assert response.belt_speed.magnitude == pytest.approx(1)
    assert response.sprocket_torque.magnitude == pytest.approx(10)
    assert response.mechanical_power.magnitude == pytest.approx(100)
    with pytest.raises(ValueError, match="speed exceeds"):
        track_response(track, quantity(21, "rad/s"), quantity(120, "N"), quantity(20, "N"))
    with pytest.raises(ValueError, match="ordered"):
        track_response(track, quantity(1, "rad/s"), quantity(1, "N"), quantity(2, "N"))
    rotor = drives["lift"].propulsors[0]
    assert interpolated_thrust(rotor, quantity(25, "rad/s")).magnitude == pytest.approx(5)
    with pytest.raises(ValueError, match="curve"):
        interpolated_thrust(rotor, quantity(101, "rad/s"))
    wrench = propulsion_wrench(drives["lift"], positions={"rotor": vec((1, 0, 0), LENGTH)},
                               directions={"rotor": vec((0, 0, 1), DIMENSIONLESS)},
                               thrusts={"rotor": quantity(10, "N")},
                               reaction_torques={"rotor": quantity(1, "Nm")})
    assert magnitudes(wrench.force) == pytest.approx([0, 0, 10])
    assert magnitudes(wrench.moment) == pytest.approx([0, -10, 1])
    with pytest.raises(ValueError, match="thrust limits"):
        propulsion_wrench(drives["swim"], positions={"screw": vec((0, 0, 0), LENGTH)},
                          directions={"screw": vec((1, 0, 0), DIMENSIONLESS)},
                          thrusts={"screw": quantity(-11, "N")}, reaction_torques={"screw": quantity(0, "Nm")})


def test_multicontact_unilateral_friction_and_moment():
    legs = next(s for s in mobility_views(load()) if s.name == "legs")
    positions = {"left_contact": vec((0, 1, 0), LENGTH), "right_contact": vec((0, -1, 0), LENGTH)}
    normals = {name: vec((0, 0, 1), DIMENSIONLESS) for name in positions}
    from stacc.rss.units import FORCE
    forces = {"left_contact": vec((20, 0, 50), FORCE), "right_contact": vec((0, 0, 30), FORCE)}
    wrench = multi_contact_wrench(legs, positions=positions, normals=normals, forces=forces)
    assert magnitudes(wrench.force) == pytest.approx([20, 0, 80])
    assert magnitudes(wrench.moment) == pytest.approx([20, 0, -20])
    for invalid in ((26, 0, 50), (0, 0, -1), (0, 0, 101)):
        with pytest.raises(ValueError, match="Coulomb|normal force"):
            multi_contact_wrench(legs, positions=positions, normals=normals,
                                 forces=dict(forces, left_contact=vec(invalid, FORCE)))


def test_tendon_straight_route_forces_slack_and_limit():
    route, = tendon_route_views(load())
    positions = {"start": vec((0, 0, 0), LENGTH), "end": vec((0, 0, 1), LENGTH)}
    result = straight_tendon_response(route, positions, quantity(.1, "m/s"))
    assert result.length.magnitude == pytest.approx(1)
    assert result.tension.magnitude == pytest.approx(1.2)
    assert magnitudes(result.point_forces[0][1]) == pytest.approx([0, 0, 1.2])
    assert magnitudes(result.point_forces[1][1]) == pytest.approx([0, 0, -1.2])
    slack = straight_tendon_response(route, dict(positions, end=vec((0, 0, .5), LENGTH)), quantity(1, "m/s"))
    assert slack.tension.magnitude == 0
    with pytest.raises(ValueError, match="limit"):
        straight_tendon_response(route, dict(positions, end=vec((0, 0, 3), LENGTH)), quantity(0, "m/s"))
    with pytest.raises(ValueError, match="distinct"):
        straight_tendon_response(route, dict(positions, end=positions["start"]), quantity(0, "m/s"))


def test_wheel_slip_track_shear_and_propulsion_limits():
    drives = {s.name: s for s in mobility_views(load())}
    wheel = drives["wheels"].wheels[0]
    slip = longitudinal_slip(wheel.radius, quantity(10, "rad/s"), quantity(.6, "m/s"),
                             speed_floor=quantity(.01, "m/s"))
    assert slip.magnitude == pytest.approx(.25)
    traction = saturated_traction(slip, quantity(100, "N"), quantity(100, "N"),
                                  Quantity(.5, DIMENSIONLESS), lateral_force=quantity(40, "N"))
    assert traction.magnitude == pytest.approx(25)
    capped = saturated_traction(Quantity(1, DIMENSIONLESS), quantity(100, "N"), quantity(100, "N"),
                                Quantity(.5, DIMENSIONLESS), lateral_force=quantity(40, "N"))
    assert capped.magnitude == pytest.approx(30)
    with pytest.raises(ValueError, match="capacity"):
        saturated_traction(slip, quantity(100, "N"), quantity(100, "N"), Quantity(.5, DIMENSIONLESS),
                           lateral_force=quantity(51, "N"))
    source = SOURCE.replace("contact_length: 300mm; belt_speed_limit: 2m/s;",
                            "contact_length: 300mm; belt_speed_limit: 2m/s; shoe_pitch: 25mm; "
                            "shoe_count: 40; shear_stiffness: 1000N/m;")
    track = next(s for s in mobility_views(load(source)) if s.name == "belts").tracks[0]
    assert track_pitch_length(track).magnitude == pytest.approx(1)
    assert track_shear_force(track, quantity(.1, "m"), normal_load=quantity(50, "N"),
                             friction=Quantity(.5, DIMENSIONLESS)).magnitude == pytest.approx(25)
    rotor = drives["lift"].propulsors[0]
    assert propulsor_shaft_power(rotor, torque=quantity(1, "Nm"),
                                angular_speed=quantity(10, "rad/s")).magnitude == pytest.approx(10)
    with pytest.raises(ValueError, match="torque"):
        propulsor_shaft_power(rotor, torque=quantity(3, "Nm"), angular_speed=quantity(10, "rad/s"))
    from stacc.rss.units import LINEAR_ACCELERATION
    buoyancy = buoyancy_force(drives["swim"], vec((0, 0, -9.81), LINEAR_ACCELERATION))
    assert magnitudes(buoyancy) == pytest.approx([0, 0, 1025 * .01 * 9.81])


def test_linear_modal_contract_and_fixed_nodes():
    reduced, = reduced_deformable_views(load())
    response = modal_response(reduced, coordinates={"axial": quantity(.1, "m")},
                              velocities={"axial": quantity(.2, "m/s")}, forces={"axial": quantity(20, "N")})
    mode = response["axial"]
    assert mode.acceleration.magnitude == pytest.approx((20 - 10 - .6)/2)
    assert mode.potential_energy.magnitude == pytest.approx(.5)
    assert mode.dissipated_power.magnitude == pytest.approx(.12)
    source = SOURCE.replace("node: a; displacement: [0, 0, 0]", "node: a; displacement: [1, 0, 0]")
    with pytest.raises(RSSModelError, match="fixed node"):
        load(source)


def test_pulley_geometry_and_capstan_bounds():
    # A quarter-circle of radius one with straight tangent legs of length two.
    result = pulley_path_length(start=vec((1, -2, 0), LENGTH), entry=vec((1, 0, 0), LENGTH),
                                exit=vec((0, 1, 0), LENGTH), end=vec((-2, 1, 0), LENGTH),
                                center=vec((0, 0, 0), LENGTH), axis=vec((0, 0, 1), DIMENSIONLESS),
                                radius=quantity(1, "m"), wrap_angle=quantity(90, "deg"))
    assert result.magnitude == pytest.approx(4 + math.pi/2)
    low, high = capstan_tension_bounds(quantity(10, "N"), Quantity(.2, DIMENSIONLESS), quantity(90, "deg"))
    assert (low.magnitude, high.magnitude) == pytest.approx((10, 10 * math.exp(.2 * math.pi/2)))
    with pytest.raises(ValueError, match="nonnegative"):
        capstan_tension_bounds(quantity(-1, "N"), Quantity(.2, DIMENSIONLESS), quantity(90, "deg"))
