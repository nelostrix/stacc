"""Source witnesses for literal RSS fixtures. No production tokenizer or unit
table is used to derive expected values. For computed values see the separate
expression, reuse and physical-contract tests.
"""
from itertools import combinations
import json
import math
from pathlib import Path
import re

import pytest

from stacc.rss import RobotModel, Symbol, build_model, parse, RSSModelError
from stacc.rss.ast_nodes import IdentifierValue, NumberValue
from stacc.rss.project_assembly import ProjectAssembly, load_project

FIXTURES = Path(__file__).parent / "fixtures"
FAMILY = FIXTURES / "rss_family_acceptance"
NAMES = """aerial agricultural autonomous_vehicle collaborative humanoid hybrid industrial legged medical
micro_nano modular service soft space surface_marine swarm tracked underwater wearable wheeled""".split()
KINDS = set("""
attachment_sample belt_route compliant_attachment drive_point gear_stage gear_train thermal_drive
ackermann_drive actuator actuators aerial_propulsion appearance assemblies assembly assembly_connection
assembly_member assembly_mount asset assets attachment attachment_point battery bus calibration camera
collision collision_asset collision_geometry command_interface communication constraint constraints
contact_constraint contact_sensor continuum_body controller_mapping coupling_constraint deformable_attachment
deformable_body deformable_element deformable_node deformation_mode depth_camera differential_drive drive
design_profile encoder end_effector environment event_camera fixture flexible_body force_torque_sensor frame frame_goal
gear_constraint geometry gnss gps ground_contact hardware_interface hybrid_mode imu inertia initial_joint_state
interface interfaces joint leg legged_drive lidar link locomotion loop_constraint marine_propulsion material
materials mecanum_drive mesh_asset microphone mobility mobility_physics mode_displacement mode_shape
mode_transition modular_interface module_connection motor motor_curve motor_point moving_frame network noise
obstacle odometry omni_drive parallel_constraint physics_material power power_budget power_cycle power_interval
power_load power_source power_sources power_system project_assembly propulsor proximity_sensor radar
reduced_deformable reduced_mode reduced_order_model relaxation_term rigid_loop robot_assembly robot_instance
rolling_contact rotor segment_attachment sensor sensors shared_frame soft_body soft_segment sonar state_interface
steering stereo_camera style task tendon_constraint tendon_frame_anchor tendon_node_anchor tendon_pulley
tendon_route tendon_waypoint texture thermal_camera thrust_sample track tracked_drive transmission
transmissions visual visual_geometry wheel workspace
""".split())
PROJECT = "communication_link coordination_group coordination_phase coordination_transition".split()


def test_declaration_inventory_and_syntax():
    from stacc.rss.core_schema import CONTAINERS, CORE_FIELDS, DOMAIN_KINDS, STYLE
    assert KINDS == set(CORE_FIELDS) | DOMAIN_KINDS | CONTAINERS | STYLE
    assert {p.stem for p in FAMILY.glob("*.rss")} == set(NAMES)
    # This is a parser witness only. Placement/type checks use complete models.
    for kind in sorted(KINDS | set(PROJECT) | {"lab::prototype"}):
        block = kind + ' item { key: "a"; subchild {} list: [item, -4mm]; }'
        source = 'rss_version: "2.0";\ncomponent C {}\nrobot unit { ' + block + ' }'
        doc = parse(source, "inventory.rss")
        assert doc.source_text == source
        assert [(i.kind, i.key) for i in doc.items] == [
            ("version", "rss_version"), ("component", "C"), ("robot", "unit")]
        item, = doc.robots[0].block.children
        assert (item.name, item.label, item.children[0].name) == (kind, "item", "subchild")
        assert [(i.kind, i.key) for i in item.items] == [("property", "key"), ("child", 0), ("property", "list")]
        line = source.splitlines()[-1]
        for span, text in [(item.span, block), (item.label_span, "item"), (item.value_spans["key"], '"a"'),
                           (item.property_spans["list"], "list: [item, -4mm];")]:
            assert (span.source_name, span.start_line, span.end_line) == ("inventory.rss", 3, 3)
            assert line[span.start_col - 1:span.end_col - 1] == text


# length, mass, time, current, temperature, angle
UNITS = {None: (1, (0, 0, 0, 0, 0, 0))}
for dimension, scales in [
    ((1,0,0,0,0,0), {"m":1, "cm":.01, "mm":.001, "um":1e-6}),
    ((2,0,0,0,0,0), {"cm2":1e-4}),
    ((1,0,-2,0,0,0), {"m/s^2":1}),
    ((2,1,0,0,0,0), {"kgm2":1}),
    ((2,1,-2,0,0,-2), {"Nm/rad":1}),
    ((2,1,-1,0,0,-2), {"Nms/rad":1}),
    ((1,0,0,0,0,-1), {"mm/rad":.001}),
    ((3,0,0,0,0,0), {"m3":1, "cm3":1e-6}),
    ((0,1,0,0,0,0), {"kg":1, "g":.001, "mg":1e-6}),
    ((0,0,1,0,0,0), {"s":1, "ms":.001}),
    ((0,0,0,0,0,1), {"rad":1, "deg":math.pi/180}),
    ((0,0,-1,0,0,1), {"rpm":math.pi/30, "rad/s":1}),
    ((0,0,-1,0,0,0), {"Hz":1, "kHz":1000}),
    ((1,0,-1,0,0,0), {"m/s":1}),
    ((1,1,-2,0,0,0), {"N":1}),
    ((2,1,-2,0,0,-1), {"Nm":1}),
    ((2,1,-2,-1,0,-1), {"Nm/A":1}),
    ((0,1,-2,0,0,0), {"N/m":1}),
    ((0,1,-1,0,0,0), {"Ns/m":1}),
    ((-1,1,-2,0,0,0), {"Pa":1, "kPa":1e3, "MPa":1e6}),
    ((-3,1,0,0,0,0), {"kg/m3":1}),
    ((0,0,0,1,0,0), {"A":1, "mA":.001}),
    ((0,0,1,1,0,0), {"Ah":3600}),
    ((2,1,-3,-1,0,0), {"V":1}),
    ((2,1,-3,-2,0,0), {"ohm":1}),
    ((2,1,-2,-2,0,0), {"mH":.001}),
    ((2,1,-3,0,0,0), {"W":1}),
    ((2,1,-2,0,0,0), {"Wh":3600}),
    ((2,1,-2,0,-1,0), {"J/K":1}),
    ((0,0,0,0,1,0), {"K":1}),
]:
    UNITS.update({key: (scale, dimension) for key, scale in scales.items()})

NUM = r'([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)([A-Za-z][A-Za-z0-9/^*]*)?'
TOKEN = re.compile(r'\s+|//[^\n]*|"(?:\\.|[^"\\])*"|[a-zA-Z_][\w-]*|[{}:;,\[\]]|' + NUM)


def witness(source, model, doc=None):
    """Consume every source token in order while checking the corresponding tree."""
    tokens, pos = [], 0
    while pos < len(source):
        match = TOKEN.match(source, pos)
        assert match, source[pos:pos+50]
        word = match[0]
        if not word.isspace() and not word.startswith("//"):
            tokens.append(match)
        pos = match.end()
    if doc:
        assert [t.raw for t in doc.tokens[:-1]] == [t[0] for t in tokens]
    index = 0

    def take(expected=None):
        nonlocal index
        word = tokens[index][0]
        index += 1
        if expected is not None:
            assert word == expected
        return word

    def located(span, start):
        assert span
        for offset, line, col in [(tokens[start].start(), span.start_line, span.start_col),
                                  (tokens[index-1].end(), span.end_line, span.end_col)]:
            assert line == source.count("\n", 0, offset) + 1
            assert col == offset - source.rfind("\n", 0, offset)

    def value(actual, ast):
        start = index
        word = take()
        if word == "[":
            assert isinstance(actual, tuple)
            for i, child in enumerate(actual):
                if i:
                    take(",")
                before = index
                value(child, ast[i] if doc else None)
                if doc:
                    located(ast.item_spans[i], before)
            take("]")
            if doc:
                assert len(ast) == len(actual)
                located(ast.span, start)
        elif word.startswith('"'):
            assert type(actual) is str and actual == json.loads(word)
            if doc:
                assert type(ast) is str and ast == actual
        elif number := re.fullmatch(NUM, word):
            magnitude, unit = float(number[1]), number[2]
            scale, dimension = UNITS[unit]
            assert (actual.source_unit, actual.dimension) == (unit, dimension)
            assert actual.magnitude == pytest.approx(magnitude * scale, rel=1e-13, abs=1e-18)
            if doc:
                assert isinstance(ast, NumberValue) and (ast.value, ast.unit) == (magnitude, unit)
                located(ast.span, start)
        else:
            assert isinstance(actual, Symbol) and actual.value == word
            if doc:
                assert isinstance(ast, IdentifierValue) and ast == word
                located(ast.span, start)

    def node(actual, ast, root=False):
        start = index
        kind = take()
        label = take() if tokens[index][0] != "{" else None
        assert (kind, label) == ("robot" if root else actual.kind, actual.name)
        if doc and not root:
            assert (ast.name, ast.label) == (kind, label)
        take("{")
        fields, children, items = set(), 0, []
        while tokens[index][0] != "}":
            if tokens[index+1][0] == ":":
                at = index
                key = take()
                assert key not in fields
                fields.add(key)
                items.append(("property", key))
                take(":")
                before = index
                value(actual.properties[key], ast.properties[key] if doc else None)
                if doc:
                    located(ast.value_spans[key], before)
                take(";")
                located(actual.property_spans[key], at)
            else:
                items.append(("child", children))
                node((actual.elements if root else actual.children)[children], ast.children[children] if doc else None)
                children += 1
        take("}")
        assert fields == set(actual.properties)
        assert children == len(actual.elements if root else actual.children)
        located(actual.source_span if root else actual.span, start)
        if doc:
            assert items == [(i.kind, i.key) for i in ast.items]
            assert fields == set(ast.properties) and children == len(ast.children)
            if not root:
                located(ast.span, start)

    take("rss_version")
    take(":")
    take('"2.0"')
    take(";")
    assert model.rss_version == "2.0"
    node(model, doc.robots[0].block if doc else None, True)
    assert index == len(tokens)


LITERALS = ([FAMILY / (name + ".rss") for name in NAMES]
            + sorted(FIXTURES.glob("rss_phase2*/combined.rss"))
            + sorted(FIXTURES.glob("rss_language_gate/positive/*.rss"))
            + [FIXTURES / path for path in (
                "rss_roadmap/operations.rss", "rss_phase2_ontology/coupled.rss",
                "rss_phase2_ontology/coordinates.rss",
                "rss_phase2_ontology/survey.rss", "rss_mobility_domain/orthotropic_segment.rss",
                "rss_physics/powered_drive.rss", "rss_nonlinear_feasibility/linkage.rss",
                "kinematics_semantic/coupled.rss", "rss_viscoelastic/spatial_tendon.rss",
                "rss_mobility_domain/omni_drive.rss", "rss_mobility_domain/mecanum_drive.rss",
            )])


def test_complete_robot_declaration_inventory_without_lowering(monkeypatch):
    from stacc.rss import compiler, language_catalog

    def forbidden(*args, **kwargs):
        pytest.fail("model conformance cannot depend on a runtime tree")

    monkeypatch.setattr(compiler, "compile_document", forbidden)
    monkeypatch.setattr(compiler, "Robot", forbidden)
    project = set(PROJECT) | {"project_assembly", "robot_instance", "assembly_connection",
                              "attachment_point", "shared_frame"}
    expected = KINDS - {"rotor"} - project
    catalog = language_catalog()
    assert set(catalog["parents"]) == expected | project
    assert set(catalog["project_kinds"]) == project
    seen = set()

    def collect(elements):
        for item in elements:
            seen.add(item.kind)
            if item.kind not in {"appearance", "style"}:
                collect(item.children)

    for path in LITERALS:
        source = path.read_text()
        m = build_model(parse(source, path.name))
        reloaded = RobotModel.from_dict(json.loads(json.dumps(m.to_dict(), allow_nan=False)))
        assert m.ontology == reloaded.ontology
        collect(reloaded.elements)
        witness(source, reloaded)
    assert seen == expected
    # The project grammar is a separate document type. Check all nine
    # declarations on an instance graph with actual connections and phases.
    root = FIXTURES / "rss_assembly_semantics"
    record = load_project("cell.rss", root).to_dict()
    saved = ProjectAssembly.from_dict(json.loads(json.dumps(record, allow_nan=False)))
    assert saved.name == "station" and saved.project_robot == "cell"
    assert [i.name for i in saved.instances] == ["first", "second"]
    assert [f.name for f in saved.frames] == ["table"]
    assert [a.frame for a in saved.attachments] == ["base", "tip", "base"]
    assert [(c.parent, c.child) for c in saved.connections] == [
        ("table", "first_base"), ("first_tip", "second_base")]
    assert [(l.source, l.target, l.latency, l.reliability) for l in saved.communication_links] == [
        ("first", "second", .02, .99), ("second", "first", .03, .98)]
    assert [(g.mode, g.links) for g in saved.coordination_groups] == [
        ("leader_follower", ("forward",)), ("consensus", ("forward", "reverse"))]
    assert [(p.group, p.initial) for p in saved.coordination_phases] == [("leader", True), ("peers", False)]
    assert [(t.source, t.target, t.event, t.min_dwell) for t in saved.coordination_transitions] == [
        ("approach", "inspect", "ready", .1), ("inspect", "approach", "reset", 1)]
    assert saved.to_dict() == record


@pytest.mark.parametrize("path", LITERALS, ids=lambda p: p.parent.name + "-" + p.stem)
def test_direct_source_witness(path):
    src = path.read_text()
    doc = parse(src, path.name)
    model = build_model(doc)
    witness(src, model, doc)
    witness(src, RobotModel.from_dict(json.loads(json.dumps(model.to_dict()))))


CELL = '''rss_version: "2.0";
robot team {
    id: "lab:team"; version: "2.3.1"; license: "MIT"; targets: [inspection];
    description_links: ["https://example.org/team"];
    project_assembly bench {
        robot_instance first { robot: "LEFT.rss:LEFT"; }
        robot_instance second { robot: "RIGHT.rss:RIGHT"; }
        shared_frame table { parent: world; origin: [0m, 0m, 30cm, 0deg, 0deg, 90deg]; }
        attachment_point a { instance: first; frame: LEFT_ROOT; }
        attachment_point b { instance: second; frame: RIGHT_ROOT; }
        assembly_connection mount_a { parent: table; child: a; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
        assembly_connection mount_b { parent: table; child: b; origin: [1m, 0m, 0m, 0deg, 0deg, 0deg]; }
        communication_link forward { source: first; target: second; latency: 20ms; reliability: 0.99; }
        communication_link reverse { source: second; target: first; latency: 30ms; reliability: 0.98; }
        coordination_group peers { mode: consensus; members: [first, second]; links: [forward, reverse]; }
    }
}
'''


def cell(tmp_path, left, right):
    src = CELL
    for key, name in (("LEFT", left), ("RIGHT", right)):
        content = (FAMILY / (name+".rss")).read_text()
        (tmp_path / (name+".rss")).write_text(content)
        src = src.replace(key+"_ROOT", "torso" if name == "humanoid" else "base").replace(key, name)
    (tmp_path / "cell.rss").write_text(src)
    return load_project("cell.rss", tmp_path)


@pytest.mark.parametrize("left,right", list(combinations(NAMES, 2)))
def test_two_family_projects(tmp_path, left, right):
    team = cell(tmp_path, left, right)
    for project in (team, ProjectAssembly.from_dict(json.loads(json.dumps(team.to_dict())))):
        project.verify(tmp_path)
        assert (project.project_robot, project.name, project.identity.id) == ("team", "bench", "lab:team")
        assert (project.identity.version, project.identity.license, project.identity.targets) == (
            "2.3.1", "MIT", ("inspection",))
        assert project.identity.description_links == ("https://example.org/team",)
        assert project.frames[0].origin == pytest.approx((0, 0, .3, 0, 0, math.pi/2))
        assert [c.origin[0] for c in project.connections] == [0, 1]
        assert project.coordination_groups[0].members == ("first", "second")
        assert [c.latency for c in project.communication_links] == [.02, .03]
        assert [i.robot for i in project.instances] == [left, right]
        for instance in project.instances:
            witness((FAMILY / (instance.robot+".rss")).read_text(), instance.model)


def test_invalid_project_identity_source_and_record(tmp_path):
    project = cell(tmp_path, "industrial", "soft")
    data = project.to_dict()
    data["identity"]["version"] = "v1"
    with pytest.raises(RSSModelError, match="major.minor.patch"):
        ProjectAssembly.from_dict(data)
    path = tmp_path / "cell.rss"
    path.write_text(path.read_text().replace("lab:team", "not valid"))
    with pytest.raises(RSSModelError, match="stable identifier") as caught:
        load_project(path, tmp_path)
    assert caught.value.span.start_line == 3


def test_project_wrapper_survives_reload_without_metadata(tmp_path):
    from stacc.rss import project_lock
    cell(tmp_path, "industrial", "soft")
    path = tmp_path / "cell.rss"
    path.write_text('rss_version: "2.0"; robot team {\n' + path.read_text().split("\n", 4)[4])
    model = load_project(path, tmp_path)
    record = json.loads(json.dumps(model.to_dict()))
    assert record["schema"] == "rss-project-assembly/2"
    restored = ProjectAssembly.from_dict(record)
    assert restored.project_robot == "team" and restored.identity is None
    assert project_lock(restored, path, tmp_path) == project_lock(model, path, tmp_path)
    with pytest.raises(RSSModelError, match="project robot name"):
        ProjectAssembly.from_dict(dict(record, project_robot=False))
    del record["project_robot"]
    historical = ProjectAssembly.from_dict(record)
    assert historical.project_robot is None and historical.to_dict() == record
    with pytest.raises(RSSModelError, match="named project robot"):
        project_lock(historical, path, tmp_path)


@pytest.mark.parametrize("target", ["industrial", "cell"])
def test_duplicate_definition_ids_in_project_inputs(tmp_path, target):
    cell(tmp_path, "industrial", "soft")
    path = tmp_path / (target + ".rss")
    src = path.read_text().replace("robot industrial {", 'robot industrial { id: "lab:team";')
    path.write_text(src + '\nrobot duplicate { id: "lab:team"; link spare {} }')
    with pytest.raises(RSSModelError, match="duplicate robot id") as caught:
        load_project("cell.rss", tmp_path)
    assert Path(caught.value.span.source_name).name == path.name


# Fixture-only rewriting. Rename declaration labels and references, never
# physical identifiers such as kind: rotor or quoted connector standards.
REFERENCE_KEYS = ("parent child frame root base_frame joint material mobility source target "
                  "wheel_joints rotor_joints steering_joints leg_joints propeller_joints track_joints")


def subsystem(name):
    source = (FAMILY / (name + ".rss")).read_text()
    body = source.split("robot " + name + " {", 1)[1].rsplit("}", 1)[0]
    labels = set(re.findall(r"\b\w+\s+(\w+)\s*\{", body))
    body = re.sub(r"(\b\w+\s+)(\w+)(?=\s*\{)", lambda m: m[1] + name + "_" + m[2], body)

    def references(m):
        def scoped(symbol):
            assert symbol[0] in labels, (name, symbol[0])
            return name + "_" + symbol[0]
        return m[1] + re.sub(r"\b\w+\b", scoped, m[2])

    body = re.sub(r"(\b(?:" + "|".join(REFERENCE_KEYS.split()) + r")\s*:)([^;]+)", references, body)
    return body, name + ("_torso" if name == "humanoid" else "_base")


@pytest.mark.parametrize("families", [*combinations(NAMES, 2), tuple(NAMES)],
                         ids=lambda group: "-".join(group) if len(group) == 2 else "all")
def test_single_robot_combinations(families):
    # A fixed instrumentation rack provides one root and disjoint placements.
    # The test concerns language composition, with no inference of dynamics.
    source = 'rss_version: "2.0";\nrobot rack {\n    link rail { mass: 5kg; }\n'
    for position, name in enumerate(families, start=1):
        body, root = subsystem(name)
        source += body + f"""    joint dock_{name} {{
        parent: rail; child: {root}; type: fixed;
        origin: [{position}m, 0m, 0m, 0deg, 0deg, 0deg];
    }}
"""
    source += "}\n"
    doc = parse(source, "rack.rss")
    model = build_model(doc)
    witness(source, model, doc)
    restored = RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
    witness(source, restored)
    assert [j.name for j in restored.joints if j.name.startswith("dock_")] == [
        "dock_" + family for family in families]
    with pytest.raises(RSSModelError, match="unknown") as caught:
        build_model(parse(source.replace("parent: rail;", "parent: missing;", 1)))
    assert caught.value.span.start_line > 2


def test_lock_binds_imports_assets_and_schema_fingerprints(tmp_path):
    from stacc.rss import ExtensionSchema, load_locked_project, project_lock
    cell(tmp_path, "industrial", "soft")
    arm = tmp_path / "industrial.rss"
    arm.write_text(arm.read_text().rstrip()[:-1] + 'asset skin { path: "paint.bin"; } lab::data extra {} }')
    skin = tmp_path / "paint.bin"
    skin.write_bytes(b"test")
    schema = ExtensionSchema("lab.data", "1", "lab::data", {})
    project = load_project("cell.rss", tmp_path, extension_schemas=[schema])
    lock = project_lock(project, "cell.rss", tmp_path)
    assert str(tmp_path) not in json.dumps(lock)
    assert lock["instances"][0]["extensions"][0]["schema_id"] == "lab.data"
    assert lock["instances"][0]["assets"]["assets"][0]["size_bytes"] == 4
    assert load_locked_project("cell.rss", tmp_path, lock, extension_schemas=[schema]).name == "bench"
    with pytest.raises(RSSModelError, match="project lock"):
        load_locked_project("cell.rss", tmp_path, lock, extension_schemas=[
            ExtensionSchema("lab.data", "1", "lab::data", {}, allow_unknown_fields=True)])
    skin.write_bytes(b"edit")
    with pytest.raises(RSSModelError, match="project lock"):
        load_locked_project("cell.rss", tmp_path, lock, extension_schemas=[schema])
    skin.write_bytes(b"test")
    arm.write_text(arm.read_text() + "\n// modified library")
    with pytest.raises(RSSModelError, match="project lock"):
        load_locked_project("cell.rss", tmp_path, lock, extension_schemas=[schema])
