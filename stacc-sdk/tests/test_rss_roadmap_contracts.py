"""Independent operating-point, grammar, diagnostic and integrity regressions."""
import json
import math
from pathlib import Path

import pytest

from stacc.rss import (
    CURRENT, ENERGY, TEMPERATURE, VOLTAGE, RSSModelError, RobotModel, build_model,
    check_source, controller_mappings, extract_rss_blocks, mounted_part_views, parse,
    power_cycles, semantic_structure, syntax_errors,
)
from stacc.rss.ast_nodes import Expression, FunctionCall, IdentifierValue, VarRef

ROOT = Path(__file__).parent / "fixtures"
SOURCE = (ROOT / "rss_roadmap/operations.rss").read_text()
HEADER = 'rss_version: "2.0";\n'


def build(source):
    return build_model(parse(source, "input.rss"))


def test_operating_points_and_bindings_before_and_after_reload():
    model = build(SOURCE)
    for m in (model, RobotModel.from_dict(json.loads(json.dumps(model.to_dict())))):
        intent, = m.design_profiles
        assert (intent.name, intent.autonomy, intent.coordination, intent.structure) == (
            "drawing", ("manual", "supervised"), ("single", "multi-robot"), ("rigid",))
        assert (intent.mobility, intent.application, intent.control_strategy, intent.actuation, intent.policy_type) == (
            ("stationary",), ("drawing", "inspection"), ("position",), ("electric",), ("scripted",))
        mapping, = controller_mappings(m)
        assert (mapping.commands, mapping.states, mapping.bus, mapping.lifecycle) == (
            ("setpoint",), ("encoder_a",), "fieldbus", "inactive")
        assert mapping.sample_rate.magnitude == 50
        cycle, = power_cycles(m)
        stroke, rest = cycle.intervals
        assert (stroke.name, rest.name) == ("stroke", "rest")
        # 20 W = (12 V - 2 A * 1 ohm) * 2 A. Reserve isn't a load.
        assert (stroke.current.magnitude, stroke.current.dimension) == (2, CURRENT)
        assert (stroke.voltage.magnitude, stroke.voltage.dimension) == (10, VOLTAGE)
        assert stroke.temperature.dimension == TEMPERATURE
        assert stroke.temperature.magnitude == pytest.approx(302.52848223531424)
        assert rest.temperature.magnitude == pytest.approx(300.9301766317393)
        assert (rest.voltage.magnitude, rest.current.magnitude) == (12, 0)
        assert rest.remaining_energy.dimension == ENERGY
        assert rest.remaining_energy.magnitude == stroke.remaining_energy.magnitude == 1800 - 24 * 10
        parts = mounted_part_views(m)
        assert [(p.name, p.frame) for p in parts] == [("jig", "table"), ("adapter", "arm"), ("pen", "arm")]
        assert parts[0].origin[-1].magnitude == pytest.approx(math.pi / 2)
        refs = semantic_structure(m).references
        assert {"commands", "states", "bus", "budget", "source", "base_frame", "joints", "actuators"} <= {
            r.field for r in refs if r.target_path is not None}
    ideal, = power_cycles(build(SOURCE.replace("1ohm", "0ohm")))
    assert ideal.intervals[0].remaining_energy.magnitude == 1600
    assert ideal.intervals[0].temperature.magnitude == 300


@pytest.mark.parametrize("old,new,reason", [
    ("1ohm", "2ohm", "operating point"), ("1ohm", "-1ohm", "bounds"),
    ("1ohm", "1A", "units"), ("5A", "1.9A", "current"),
    ("10V", "11V", "terminal voltage"), ("310K", "302K", "temperature"),
    ("duration: 10s", "duration: 100s", "energy"), ("duration: 10s", "duration: 0s", "duration"),
    ("budget: run", "budget: other", "power_budget"), ("10J/K", "10J", "units"),
    ("0.5;", "0.001;", "energy"), ("[setpoint]", "[encoder_a]", "command_interface"),
    ("[encoder_a]", "[encoder_a, encoder_a]", "duplicate"), ("50Hz; lifecycle", "51Hz; lifecycle", "rate"),
    ("inactive", "running", "inactive"), ("bus: fieldbus", "bus: missing", "unknown bus"),
    ("frame: arm", "frame: missing", "frame"), ("[motor_a]", "[missing]", "actuator"),
    ("base: fixed", "base: magic", "base"), ("budget: run", "budget: [run]", "budget"),
    ("[manual, supervised]", "[sentient]", "autonomy"), ("[single, multi-robot]", "[team]", "coordination"),
    ("[rigid]", "[rigid, rigid]", "duplicate"), ("[electric]", '["electric"]', "identifiers"),
    ("[position]", "[]", "nonempty"), ("[rigid]", "[unknown]", "structure"),
])
def test_invalid_operating_point_is_located(old, new, reason):
    assert old in SOURCE
    with pytest.raises(RSSModelError, match=reason) as caught:
        build(SOURCE.replace(old, new, 1))
    assert caught.value.span.source_name == "input.rss"


def test_command_ownership_and_semantic_tampering():
    duplicate = """controller_mapping second {
        commands: [setpoint]; states: [encoder_a]; lifecycle: active; sample_rate: 1Hz;
    }"""
    with pytest.raises(RSSModelError, match="already owned"):
        build(SOURCE.rstrip()[:-1] + duplicate + "}")
    record = build(SOURCE).to_dict()
    record["elements"][-1]["children"][0]["properties"]["duration"]["magnitude"] = 90
    with pytest.raises(RSSModelError, match="energy"):
        RobotModel.from_dict(record)


@pytest.mark.parametrize("orphan", [
    "wheel stray { bogus: 42; }", "propulsor stray {}", "motor abc {}", "noise {}",
    "materials { camera lens { frame: base; } }", "deformable_node a {}",
    "assembly_mount x {}", "power_interval x {}", "mode_shape x {}", "tendon_pulley x {}",
    "rotor legacy {}", "visual { shape: sphere; radius: 1mm; }",
    "style { link unwanted { mass: 1kg; } }",
    "link other { visual { radius: 9m; geometry { shape: sphere; radius: 1m; } } }",
])
def test_no_inert_or_misplaced_declarations(orphan):
    result = check_source(HEADER + "robot x { link base {}\n" + orphan + "\n}", file="test.rss")
    assert not result["ok"]
    error, = result["diagnostics"]
    assert (error["file"], error["line"], error["source_line"]) == ("test.rss", 3, orphan)
    assert error["col"] > 0


def test_local_modal_labels_and_duplicate_within_scope():
    source = (ROOT / "rss_phase2_contract_numerics/combined.rss").read_text()
    start = source.index("reduced_mode ")
    end = source.index("\n        }", start) + 10
    mode = source[start:end]
    second = "reduced_mode transverse " + mode[mode.index("{"):].replace("[1, 0, 0]", "[0, 1, 0]")
    model = build(source[:end] + "\n        " + second + source[end:])
    assert RobotModel.from_dict(model.to_dict()).to_dict() == model.to_dict()
    with pytest.raises(RSSModelError, match="uniquely named"):
        build(source.replace("mode_displacement b", "mode_displacement a"))


def test_embedded_siblings_version_boundaries_and_host_locations():
    host = 'x <<<RSS>>>robot a {}<<</RSS>>> y <<<RSS>>>rss_version: "2.0"; robot b {}<<</RSS>>>'
    assert len(extract_rss_blocks(host)) == 2
    error, = check_source(host, file="host.cc")["diagnostics"]
    assert (error["code"], error["line"], error["col"]) == ("RSS-VERSION", 1, host.index('"2.0"') + 1)
    same = host.replace('rss_version: "2.0"; ', "")
    assert check_source(same, file="host.cc", robot_name="b")["model"]["name"] == "b"


def test_legacy_escapes_and_strict_names():
    text = r'robot x { note: "a\qb"; link b {} }'
    assert build(text).properties["note"] == "aqb"
    assert build(HEADER + text.replace("\\", "\\\\")).properties["note"] == r"a\qb"
    for source in (text, 'robot "" { link b {} }', 'component " " {} robot a { link b {} }'):
        error, = check_source(HEADER + source)["diagnostics"]
        assert error["code"] == "RSS-SYNTAX" and error["line"] == 2


def test_reload_rejects_forged_unit_and_selector_context():
    record = build(SOURCE).to_dict()
    link = next(e for e in record["elements"] if e["kind"] == "link")
    for unit in ("bogus", "mm"):
        link["properties"]["mass"]["source_unit"] = unit
        with pytest.raises(RSSModelError, match="source unit"):
            RobotModel.from_dict(record)
    link["properties"]["mass"]["source_unit"] = "kg"
    link["selector"] = {"element": "link", "id": None, "classes": [], "attr": None}
    with pytest.raises(RSSModelError, match="selectors"):
        RobotModel.from_dict(record)


def test_syntax_recovery_does_not_return_a_partial_model():
    source = HEADER + 'robot x {\n note: ";}";\n base: ;\n link b { mass: ; }\n}'
    result = check_source(source, file="bad.rss")
    assert "model" not in result
    assert [(d["code"], d["line"], d["col"]) for d in result["diagnostics"]] == [
        ("RSS-SYNTAX", 4, 8), ("RSS-SYNTAX", 5, 17)]
    assert len(syntax_errors("robot x {" + "broken: ;" * 50 + "}")) == 16
    assert len(syntax_errors("robot x { a: @; b: ; }")) == 1


def test_imported_contract_locations_and_scope(tmp_path):
    library = tmp_path / "library.rss"
    library.write_text(HEADER + "component part {\n wheel stray {}\n}")
    src = HEADER + 'component alias { use "library.rss:part"; } robot unit { use alias; }'
    issue, = check_source(src, file=str(tmp_path / "main.rss"))["diagnostics"]
    assert (Path(issue["file"]).name, issue["line"]) == ("library.rss", 3)
    library.write_text(HEADER + "component part { --w: 2mm; link foot { visual { shape: sphere; radius: calc(var(--w)-1mm); } } }")
    model = build_model(parse(src), search_paths=[tmp_path])
    assert model.links[0].children[0].properties["radius"].magnitude == 0.001


def test_expression_categories_and_string_array_locations():
    src = 'robot x { q: ["hello", word, var(--w), calc(2mm-1mm+3mm*4/2), [1, "two"]]; }'
    block = parse(src).robots[0].block
    values = block.properties["q"]
    assert type(values[0]) is str and isinstance(values[1], IdentifierValue) and isinstance(values[2], VarRef)
    assert [src[s.start_col-1:s.end_col-1] for s in values.item_spans] == [
        '"hello"', "word", "var(--w)", "calc(2mm-1mm+3mm*4/2)", '[1, "two"]']
    op = values[3]
    assert isinstance(op, Expression) and (op.operator, op.left.operator, op.right.operator, op.right.left.operator) == (
        "+", "-", "/", "*")
    assert not check_source(HEADER + "robot x { link b { mass: 1e308MPa; } }")["ok"]


def test_grouped_unary_operations_and_symbols_survive_formatting():
    from stacc.rss.tooling import format_source
    src = 'robot r { --step: 3mm; length: calc(-(var(--step)+1mm) + +(7mm-2mm)); }'
    for text in (src, format_source(src)):
        doc = parse(text)
        expression = doc.robots[0].block.properties["length"]
        assert (expression.operator, expression.left.operator, expression.right.operator) == ("+", "neg", "-")
        assert expression.left.left.left.name == "--step"
        assert build_model(doc).properties["length"].magnitude == pytest.approx(.001)


@pytest.mark.parametrize("call,expected", [
    ("abs(-4)", 4), ("sqrt(9)", 3), ("sin(30deg)", .5), ("cos(60deg)", .5),
    ("tan(45deg)", 1), ("asin(1)", math.pi/2), ("acos(0)", math.pi/2), ("atan(1)", math.pi/4),
    ("atan2(1, 1)", math.pi/4), ("min(2,3)", 2), ("max(2,3)", 3),
])
def test_calculation_calls(call, expected):
    src = 'robot x { q: calc(' + call + '); }'
    fn = parse(src).robots[0].block.properties["q"]
    assert isinstance(fn, FunctionCall) and fn.name == call.split("(")[0]
    assert len(fn.arguments) == 1 + call.count(",")
    assert build(src).properties["q"].magnitude == pytest.approx(expected)
