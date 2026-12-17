"""Independent source-to-model expectations for the representative family fixtures.

Values are authored from the fixture design in SI units. This oracle checks
declared values, not the output of a second call to the model builder.
"""
import json
import math
from pathlib import Path
from unittest.mock import patch

import pytest

from stacc.rss import RobotModel, build_model, parse
from stacc.rss.model import Symbol
from stacc.rss.units import ANGLE, DIMENSIONLESS, LENGTH, MASS, Quantity

FIX = Path(__file__).parent / "fixtures/rss_family_acceptance"
Z, Y = (0, 0, 1), (0, 1, 0)


def edge(parent, child, kind="revolute", axis=Z, xyz=(0, 0, 40), limits=True):
    # Positions in mm, angular limits in degrees. None means omitted in source.
    return (parent, child, kind, axis, xyz, limits)


def serial(names, kind="revolute", axis=Z, xyz=(0, 0, 40), limits=True):
    return [edge(a, b, kind, axis, xyz, limits) for a, b in zip(names, names[1:])]


def radial(names, axis=Z, positions=None, kind="continuous", parent="base", limits=False):
    return [edge(parent, n, kind, axis, p, limits) for n, p in zip(names, positions)]


WHEELS = radial(["left_wheel", "right_wheel"], Y, [(0, -175, 0), (0, 175, 0)])
STEER = [edge("base", "left_wheel", axis=Y, xyz=(0, -175, 40)),
         edge("base", "right_wheel", axis=Y, xyz=(0, 175, 40)),
         edge("base", "steering", xyz=(100, 0, 40))]
MARINE = radial(["part_0", "part_1"], Z, [(0, -80, 40), (0, 80, 40)])
# Each entry specifies the complete ordered joint graph. Empty graphs are intentional.
GRAPHS = {
    "industrial": serial(["base", "upper_arm", "tool"]),
    "humanoid": radial(["left_leg", "right_leg"], Y, [(0, -60, -20), (0, 60, -20)],
                       kind="revolute", parent="torso", limits=True),
    "wheeled": WHEELS, "tracked": radial(["part_0", "part_1"], Y, [(0, -175, 0), (0, 175, 0)]),
    "legged": radial(["part_0", "part_1", "part_2", "part_3"], Y,
                     [(120, -60, -20), (120, 60, -20), (-120, -60, -20), (-120, 60, -20)]),
    "aerial": radial(["part_0", "part_1", "part_2", "part_3"], Z,
                     [(100, 100, 20), (100, -100, 20), (-100, 100, 20), (-100, -100, 20)]),
    "underwater": MARINE, "surface_marine": MARINE,
    "space": serial(["base", "arm", "grapple"]),
    "collaborative": serial(["base", "arm", "tool"]),
    "medical": serial(["base", "stage", "instrument"], "prismatic"),
    "service": WHEELS + [edge("base", "arm", axis=Y, xyz=(0, 0, 80))],
    "agricultural": STEER, "autonomous_vehicle": STEER,
    "soft": [], "swarm": [],
    "modular": serial(["base", "module", "tool"], "fixed", limits=False),
    "micro_nano": [],
    "wearable": serial(["base", "cuff", "shank"]),
    "hybrid": radial(["leg_a", "leg_b"], Y, [(0, -60, -20), (0, 60, -20)])
              + radial(["rotor"], Z, [(0, 0, 40)]),
}

# Independent expectations for family-specific references, quantities and choices.
# Values are SI; tuple values are vectors or reference lists.
DOMAIN = {
    "industrial": [("actuator", "motor", {"joint": "joint_1", "type": "servo"})],
    "humanoid": [("imu", "torso_imu", {"frame": "torso"}), ("ground_contact", "left", {"frame": "left_leg", "friction": .7, "normal": (0, 0, 1)})],
    "wheeled": [("differential_drive", "drive", {"wheel_joints": ("joint_1", "joint_2"), "wheel_radius": .08, "track_width": .35, "base_frame": "base"}),
                ("wheel", "left", {"joint": "joint_1", "radius": .08, "width": .03})],
    "tracked": [("tracked_drive", "drive", {"track_joints": ("joint_1", "joint_2")}),
                ("track", "right", {"joint": "joint_2", "sprocket_radius": .04, "width": .06, "contact_length": .2})],
    "legged": [("legged_drive", "drive", {"leg_joints": ("joint_1", "joint_2", "joint_3", "joint_4"), "base_frame": "locomotion_mount"}),
               ("ground_contact", "foot", {"frame": "part_0", "friction": .8})],
    "aerial": [("aerial_propulsion", "drive", {"medium": "air", "rotor_joints": ("joint_1", "joint_2", "joint_3", "joint_4")}),
               ("propulsor", "rotor_4", {"frame": "part_3", "joint": "joint_4", "direction": (0, 0, 1), "diameter": .07, "max_thrust": 12})],
    "underwater": [("marine_propulsion", "drive", {"medium": "underwater", "fluid_density": 1025, "displaced_volume": .002}),
                   ("propulsor", "screw_2", {"joint": "joint_2", "direction": (1, 0, 0), "diameter": .05, "max_thrust": 8}), ("sonar", "rangefinder", {"frame": "base"})],
    "surface_marine": [("marine_propulsion", "drive", {"medium": "surface_water", "fluid_density": 1025, "displaced_volume": .002}),
                       ("propulsor", "screw_1", {"frame": "part_0", "joint": "joint_1", "max_thrust": 8}), ("gnss", "navigation", {"frame": "base"})],
    "space": [("camera", "inspection", {"frame": "grapple"})],
    "collaborative": [("force_torque_sensor", "wrist", {"frame": "tool"})],
    "medical": [("frame", "tip", {"parent": "instrument", "origin": (0, 0, .02, 0, 0, 0)})],
    "service": [("differential_drive", "drive", {"wheel_radius": .08, "track_width": .35}), ("camera", "head_camera", {"frame": "arm"})],
    "agricultural": [("ackermann_drive", "drive", {"steering_joints": ("joint_3",)}), ("steering", "front", {"joint": "joint_3", "limits": (-math.pi/ 180*35, math.pi/180*35)}), ("lidar", "canopy", {"frame": "base"})],
    "autonomous_vehicle": [("ackermann_drive", "drive", {"wheel_joints": ("joint_1", "joint_2")}), ("radar", "forward_radar", {"frame": "base"})],
    "soft": [("material", "elastomer", {"density": 1050, "young_modulus": 200000, "poisson_ratio": .45}),
             ("soft_segment", "distal", {"length": .015, "radius": .003})],
    "swarm": [("camera", "local_camera", {"frame": "base"}), ("frame", "peer_marker", {"parent": "base"})],
    "modular": [("assembly_mount", "tool_mount", {"parent": "carrier", "child": "end_tool", "origin": (0, 0, .08, 0, 0, 0)}),
                ("modular_interface", "tool_port", {"frame": "tool", "polarity": "male", "max_force": 100, "max_torque": 8})],
    "micro_nano": [("link", "base", {"mass": 1e-6}), ("soft_segment", "proximal", {"length": 20e-6, "radius": 4e-6})],
    "wearable": [("contact_sensor", "cuff_contact", {"frame": "cuff"})],
    "hybrid": [("hybrid_mode", "grounded", {"mobility": ("gait",), "initial": "true"}),
               ("mode_transition", "takeoff", {"source": "grounded", "target": "airborne", "min_dwell": .5}),
               ("propulsor", "rotor_3", {"joint": "joint_3", "max_thrust": 12})],
}


def value(v):
    if isinstance(v, Quantity):
        return v.magnitude
    if isinstance(v, Symbol):
        return v.value
    if isinstance(v, tuple):
        return tuple(value(x) for x in v)
    return v


def elements(items):
    for item in items:
        yield item
        yield from elements(item.children)


@pytest.mark.parametrize("family", sorted(GRAPHS))
def test_declared_rigid_structure_and_physics(family):
    source = (FIX / f"{family}.rss").read_text()
    with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime lowering")), patch(
        "stacc.rss.compiler.compile_robot", side_effect=AssertionError("runtime lowering")
    ):
        model = build_model(parse(source, source_name=f"{family}.rss"))
        restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    assert restored.to_dict() == model.to_dict()
    assert restored.name == family
    assert restored.rss_version == "2.0"
    expected = GRAPHS[family]
    assert [(j.parent, j.child, j.joint_type) for j in restored.joints] == [
        (p, c, kind) for p, c, kind, _, _, _ in expected
    ]
    joint_names = [f"joint_{i + 1}" for i in range(len(expected))]
    if family == "service":
        joint_names[-1] = "arm_joint"
    assert [j.name for j in restored.joints] == joint_names
    for joint, (_, _, kind, axis, xyz, limited) in zip(restored.joints, expected):
        props = joint.properties
        assert set(props) == ({"parent", "child", "type", "axis"}
                              | ({"origin"} if xyz is not None else set())
                              | ({"limits"} if limited else set()))
        assert all(q.dimension == DIMENSIONLESS for q in props["axis"])
        assert value(props["axis"]) == pytest.approx(axis)
        if xyz is None:
            assert "origin" not in props
        else:
            assert tuple(q.dimension for q in props["origin"]) == (LENGTH,) * 3 + (ANGLE,) * 3
            assert value(props["origin"]) == pytest.approx(tuple(x / 1000 for x in xyz) + (0, 0, 0))
        if limited:
            assert all(q.dimension == (LENGTH if kind == "prismatic" else ANGLE) for q in props["limits"])
            bounds = (0, .05) if kind == "prismatic" else (-math.pi / 2, math.pi / 2)
            assert value(props["limits"]) == pytest.approx(bounds)
        else:
            assert "limits" not in props
    root = "torso" if family == "humanoid" else "base"
    names = {root} | {c for _, c, *_ in expected}
    assert {l.name for l in restored.links} == names
    for link in restored.links:
        assert set(link.properties) == {"mass"}
        mass = (1e-6 if family == "micro_nano" else 2 if family == "swarm" else
                .5 if link.name in {"left_wheel", "right_wheel"} else 1)
        assert value(link.properties["mass"]) == pytest.approx(mass)
        assert link.properties["mass"].dimension == MASS
        assert not any(c.kind == "inertia" for c in link.children)  # no inferred inertia
        assert link.property_spans["mass"].source_name == f"{family}.rss"
        for role in ("visual", "collision"):
            geometry, = (c for c in link.children if c.kind == role)
            props = geometry.properties
            if link.name == root:
                assert set(props) == {"shape", "dimensions"}
                assert value(props["shape"]) == "box"
                scale = 1e-3 if family == "micro_nano" else 1
                assert value(props["dimensions"]) == pytest.approx(tuple(x * scale for x in (.2, .12, .04)))
            elif link.name in {"left_wheel", "right_wheel"}:
                assert set(props) == {"shape", "radius", "length", "origin"}
                radius = .08 if family == "service" or family == "wheeled" else .12
                assert value(props["shape"]) == "cylinder"
                assert value(props["radius"]) == pytest.approx(radius)
                assert value(props["length"]) == pytest.approx(.03)
                assert value(props["origin"]) == pytest.approx((0, 0, 0, math.pi / 2, 0, 0))
            else:
                assert set(props) == {"shape", "radius"}
                assert value(props["shape"]) == "sphere"
                assert value(props["radius"]) == pytest.approx(.01)


@pytest.mark.parametrize("family", sorted(DOMAIN))
def test_family_domain_values_survive_reload(family):
    source = (FIX / f"{family}.rss").read_text()
    model = build_model(parse(source, source_name=f"{family}.rss"))
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    lookup = {(e.kind, e.name): e for e in elements(restored.elements)}
    for kind, name, expected in DOMAIN[family]:
        element = lookup[kind, name]
        for key, wanted in expected.items():
            actual = value(element.properties[key])
            if isinstance(wanted, (int, float)) and not isinstance(wanted, bool):
                assert actual == pytest.approx(wanted)
            elif isinstance(wanted, tuple) and wanted and isinstance(wanted[0], (int, float)):
                assert actual == pytest.approx(wanted)
            else:
                assert actual == wanted


@pytest.mark.parametrize("family", sorted(GRAPHS))
@pytest.mark.parametrize("bad_mass", ["-1kg", "1s"])
def test_every_family_rejects_invalid_mass_at_source(family, bad_mass):
    import re
    from stacc.rss import RSSModelError

    source = (FIX / f"{family}.rss").read_text()
    changed, count = re.subn(r"mass: [0-9.]+(?:kg|mg)", f"mass: {bad_mass}", source, count=1)
    assert count == 1
    with pytest.raises(RSSModelError) as error:
        build_model(parse(changed, source_name=f"{family}.rss"))
    assert error.value.span.source_name == f"{family}.rss"
    assert error.value.span.start_line > 0


def test_project_placement_and_distinct_instances_are_backend_independent():
    from stacc.rss.project_assembly import ProjectAssembly, load_project

    workspace = Path(__file__).parent / "fixtures/rss_language_gate/projects"
    with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime lowering")), patch(
        "stacc.rss.compiler.compile_robot", side_effect=AssertionError("runtime lowering")
    ):
        project = load_project("two_inspection_nodes.rss", workspace, project_name="inspection_team")
        restored = ProjectAssembly.from_dict(json.loads(json.dumps(project.to_dict(), allow_nan=False)))
    assert [(i.name, i.model.name) for i in restored.instances] == [
        ("node_a", "inspection_node"), ("node_b", "inspection_node")]
    assert [(c.parent, c.child) for c in restored.connections] == [("station", "mount_a"), ("station", "mount_b")]
    assert [tuple(value(x) for x in c.origin) for c in restored.connections] == [
        (0, 0, 0, 0, 0, 0), (.5, 0, 0, 0, 0, 0)]
    assert restored.to_dict() == project.to_dict()


def test_heterogeneous_mobile_soft_project():
    from stacc.rss.project_assembly import ProjectAssembly, load_project
    from stacc.rss.mobility_model import mobility_views
    from stacc.rss.soft_model import soft_body_views

    workspace = Path(__file__).parent / "fixtures/rss_family_combinations"
    with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime lowering")), patch(
        "stacc.rss.compiler.compile_robot", side_effect=AssertionError("runtime lowering")
    ):
        project = load_project("mobile_probe_cell.rss", workspace, project_name="inspection_cell")
        restored = ProjectAssembly.from_dict(json.loads(json.dumps(project.to_dict(), allow_nan=False)))
    assert [(i.name, i.model.name) for i in restored.instances] == [("cart", "carrier"), ("tool", "probe")]
    cart, tool = (i.model for i in restored.instances)
    drive, = mobility_views(cart)
    assert value(dict(drive.dimensions)["track_width"]) == pytest.approx(.35)
    body, = soft_body_views(tool)
    assert [s.length.magnitude for s in body.segments] == pytest.approx([.03, .02])
    assert value(restored.frames[0].origin) == pytest.approx((1, 0, 0, 0, 0, math.pi / 2))
    assert [(c.parent, c.child) for c in restored.connections] == [
        ("station", "cart_base"), ("cart_tool", "tool_base")]
    assert value(restored.connections[1].origin) == pytest.approx((0, 0, .01, 0, 0, 0))
    assert restored.to_dict() == project.to_dict()


# Complete the family-specific declaration oracle. These are source expectations,
# including repeated child blocks, and are intentionally independent of model output.
def add(family, block_kind, name, **properties):
    for k, n, expected in DOMAIN[family]:
        if (k, n) == (block_kind, name):
            assert all(properties[key] == expected[key] for key in set(properties) & set(expected))
            expected.update(properties)
            return
    DOMAIN[family].append((block_kind, name, properties))


for family in ("agricultural", "autonomous_vehicle"):
    add(family, "ackermann_drive", "drive", base_frame="base")
    if family == "agricultural":
        add(family, "ackermann_drive", "drive", wheel_joints=("joint_1", "joint_2"))
    else:
        add(family, "ackermann_drive", "drive", steering_joints=("joint_3",))
        add(family, "steering", "front", joint="joint_3", limits=(-math.radians(35), math.radians(35)))
    for name, joint in (("left", "joint_1"), ("right", "joint_2")):
        add(family, "wheel", name, joint=joint, radius=.12, width=.03)

for family in ("wheeled", "service"):
    for name, joint in (("left", "joint_1"), ("right", "joint_2")):
        add(family, "wheel", name, joint=joint, radius=.08, width=.03)
add("service", "differential_drive", "drive", base_frame="base", wheel_joints=("joint_1", "joint_2"))
for family in ("humanoid", "legged", "hybrid"):
    add(family, "frame", "locomotion_mount", parent="torso" if family == "humanoid" else "base")
    add(family, "legged_drive", "gait" if family != "legged" else "drive",
        base_frame="locomotion_mount", leg_joints=("joint_1", "joint_2") if family != "legged"
        else ("joint_1", "joint_2", "joint_3", "joint_4"))
add("legged", "ground_contact", "foot", normal=(0, 0, 1))
add("hybrid", "ground_contact", "foot", frame="leg_a", friction=.6, normal=(0, 0, 1))
add("tracked", "tracked_drive", "drive", base_frame="base")
for name, joint in (("left", "joint_1"), ("right", "joint_2")):
    add("tracked", "track", name, joint=joint, sprocket_radius=.04, width=.06, contact_length=.2)

add("aerial", "aerial_propulsion", "drive", base_frame="base")
for n in range(1, 5):
    props = dict(kind="rotor", frame=f"part_{n-1}", joint=f"joint_{n}",
                 direction=(0, 0, 1), diameter=.07, max_thrust=12)
    if n == 4:
        props.pop("frame"); props.pop("joint"); props.pop("direction")
        props.pop("diameter"); props.pop("max_thrust")
    add("aerial", "propulsor", f"rotor_{n}", **props)
for family in ("underwater", "surface_marine"):
    add(family, "marine_propulsion", "drive", base_frame="base", propeller_joints=("joint_1", "joint_2"))
    for n in (1, 2):
        props = dict(kind="propeller", frame=f"part_{n-1}", joint=f"joint_{n}",
                     direction=(1, 0, 0), diameter=.05, max_thrust=8)
        existing = next((p for k, name, p in DOMAIN[family] if (k, name) == ("propulsor", f"screw_{n}")), {})
        add(family, "propulsor", f"screw_{n}", **{k: v for k, v in props.items() if k not in existing})

for family in ("soft", "micro_nano"):
    add(family, "frame", "mount", parent="base")
    props = dict(law="linear_elastic", density=1050, young_modulus=200000, poisson_ratio=.45)
    existing = next((p for k, n, p in DOMAIN[family] if (k, n) == ("material", "elastomer")), {})
    add(family, "material", "elastomer", **{k: v for k, v in props.items() if k not in existing})
    add(family, "soft_body", "segment_body", frame="mount", material="elastomer")
    add(family, "soft_segment", "proximal", **({} if family == "micro_nano" else dict(length=.02, radius=.004)))
    add(family, "soft_segment", "distal", **(dict(length=15e-6, radius=3e-6) if family == "micro_nano" else dict(length=.015, radius=.003)))

add("modular", "robot_assembly", "cell", root="carrier")
add("modular", "assembly_member", "carrier", frame="base")
add("modular", "assembly_member", "end_tool", frame="tool")
add("modular", "modular_interface", "carrier_port", frame="base", standard="tool-plate", polarity="female",
    latch="releasable", max_force=150, max_torque=10)
add("modular", "modular_interface", "tool_port", standard="tool-plate", latch="releasable")
add("modular", "module_connection", "tool_dock", parent="carrier_port", child="tool_port",
    origin=(0, 0, .08, 0, 0, 0))
add("hybrid", "aerial_propulsion", "lift", base_frame="base", medium="air", rotor_joints=("joint_3",))
add("hybrid", "propulsor", "rotor_3", kind="rotor", frame="rotor", direction=(0, 0, 1), diameter=.07)
add("hybrid", "hybrid_mode", "airborne", mobility=("lift",), initial="false")
add("hybrid", "mode_transition", "takeoff", event="lift_requested")
add("hybrid", "mode_transition", "landing", source="airborne", target="grounded", event="ground_contact", min_dwell=.25)


@pytest.mark.parametrize("family", sorted(DOMAIN))
def test_family_oracle_accounts_for_every_domain_field(family):
    model = build_model(parse((FIX / f"{family}.rss").read_text()))
    expected = {(k, n): set(props) for k, n, props in DOMAIN[family]}
    for e in elements(model.elements):
        if e.kind in {"link", "joint", "visual", "collision", "sensors"}:
            continue
        assert (e.kind, e.name) in expected, (family, e.kind, e.name)
        assert set(e.properties) == expected[e.kind, e.name], (family, e.kind, e.name)
