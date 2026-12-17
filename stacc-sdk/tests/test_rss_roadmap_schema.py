"""The printable field registry is the one applied to nested RSS declarations."""
import json
import subprocess
import sys

import pytest

from stacc.rss import RSSModelError, RobotModel, language_catalog, validate_source
from stacc.rss.extension_schema_io import parse_extension_schemas


def test_legacy_catalog_covers_runtime_groups_and_preserves_opaque_fields():
    legacy = language_catalog()["legacy"]
    assert legacy["root_shorthand"] == ["body", "chassis"]
    assert legacy["limb_shorthand"] == ["arm", "gripper", "head", "leg", "rotor", "wheel"]
    assert legacy["explicit_tree"] == ["actuator", "frame", "joint", "link"]
    assert legacy["containers"] == ["actuators", "appearance", "sensors", "style"]
    for kind in legacy["root_shorthand"] + legacy["limb_shorthand"] + legacy["containers"]:
        source = 'robot old { ' + kind + ' { mass: 3; vendor_tag: "unmapped"; } }'
        model = validate_source(source)
        item, = RobotModel.from_dict(model.to_dict()).elements
        assert item.properties["vendor_tag"] == "unmapped"
        assert item.properties["mass"].magnitude == 3
        with pytest.raises(RSSModelError, match="incompatible physical units"):
            validate_source(source.replace("3;", "3m;"))


@pytest.mark.parametrize("kind,effort,damping,limits,dim", [
    ("prismatic", "5N", "3Ns/m", "2cm", [1, 1, -2, 0, 0, 0]),
    ("revolute", "5Nm", "3Nms/rad", "90deg", [2, 1, -2, 0, 0, -1]),
])
@pytest.mark.parametrize("version", ["1.0", "2.0"])
def test_joint_context_and_legacy_units(kind, effort, damping, limits, dim, version):
    data = json.loads(json.dumps(language_catalog()))["element_rules"]
    assert data["joint_overrides"][kind]["effort"] == dim
    assert data["vectors"]["origin"] == [[1, 0, 0, 0, 0, 0]] * 3 + [[0, 0, 0, 0, 0, 1]] * 3
    source = f'''rss_version: "{version}"; robot arm {{
        link base {{}} link tip {{}}
        joint j {{ type: {kind}; parent: base; child: tip; axis: [0,0,1];
                  effort: {effort}; damping: {damping}; limits: [-{limits}, {limits}]; }}
    }}'''
    robot = validate_source(source)
    assert list(robot.joints[0].properties["effort"].dimension) == dim
    with pytest.raises(RSSModelError, match="incompatible physical units"):
        validate_source(source.replace(effort, "5J"))
    record = robot.to_dict()
    record["elements"][2]["properties"]["effort"].update(dimension=[2, 1, -2, 0, 0, 0], source_unit="J")
    with pytest.raises(RSSModelError, match="incompatible physical units"):
        RobotModel.from_dict(record)
    unitless = source.replace(effort, "5")
    if version == "1.0":
        assert data["versions"][version]["allow_unitless"] is True
        assert validate_source(unitless).rss_version == "1.0"
    else:
        assert data["versions"][version]["allow_unitless"] is False
        with pytest.raises(RSSModelError):
            validate_source(unitless)


def test_catalog_cannot_change_the_process_validation_rules():
    rules = language_catalog()["element_rules"]
    rules["joint_overrides"]["prismatic"]["effort"] = None
    rules["field_dimensions"]["mass"] = None
    rules["references"]["drive"].clear()
    fresh = language_catalog()["element_rules"]
    assert fresh["field_dimensions"]["mass"] == (0, 1, 0, 0, 0, 0)
    assert fresh["joint_overrides"]["prismatic"]["effort"] == (1, 1, -2, 0, 0, 0)
    assert fresh["references"]["drive"]["joints"] == "joint"


def test_cli_schema_uses_validated_declarations_and_does_not_grant_trust(tmp_path):
    path = tmp_path / "device.json"
    declaration = {
        "schema_id": "lab.gauge", "version": "1", "block_kind": "lab::gauge",
        "fields": {"mass": {"kind": "number", "dimension": [1, 0, 0, 0, 0, 0], "required": True}},
    }
    path.write_text(json.dumps(declaration))
    cmd = [sys.executable, "-m", "stacc.cli", "rss", "schema", "--schema", str(path)]
    data = json.loads(subprocess.check_output(cmd))
    assert len(data["extension_schemas"]) == 1
    assert "package_provenance" not in data["extension_schemas"][0]
    schemas = parse_extension_schemas(data["extension_schemas"])
    for header in ("", 'rss_version: "2.0";'):
        text = header + 'robot r { link base {} lab::gauge g { mass: 2mm; } }'
        m = validate_source(text, extension_schemas=schemas)
        assert RobotModel.from_dict(m.to_dict(), extension_schemas=schemas).to_dict() == m.to_dict()
        with pytest.raises(RSSModelError):
            validate_source(text.replace("2mm", "2kg"), extension_schemas=schemas)
    path.write_text(json.dumps(dict(declaration, package_provenance={"publisher": "spoof"})))
    result = subprocess.run(cmd, capture_output=True)
    assert result.returncode == 1 and json.loads(result.stdout)["ok"] is False
