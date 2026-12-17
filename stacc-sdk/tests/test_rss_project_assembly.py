"""Workspace-scoped component, asset and multi-robot assembly acceptance."""
import hashlib
import json

import pytest

from stacc.rss.assets import asset_dependency_record, verify_asset_dependency_record
from stacc.rss.dependencies import DependencyResolver, verify_dependency_record
from stacc.rss.errors import RSSCompileError, RSSModelError, RSSVersionError
from stacc.rss.model import RobotModel, build_model
from stacc.rss.parser import parse
from stacc.rss.project_assembly import ProjectAssembly, load_project


PARTS = '''rss_version: "2.0";
component segment {
    --length: 100mm;
    link base {
        mass: 1kg;
        visual { shape: box; dimensions: [var(--length), 10mm, 10mm]; }
    }
}
'''
ARM = '''rss_version: "2.0";
robot arm {
    --length: 100mm;
    use "parts.rss:segment";
    frame flange { parent: base; origin: [0m, 0m, 10mm, 0deg, 0deg, 0deg]; }
    asset shell { path: "shell.obj"; }
    material coating { texture: shell; }
}
robot tool {
    link body { mass: 1kg; }
    frame tip { parent: body; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
}
'''
PROJECT = '''rss_version: "2.0";
robot cell {
    project_assembly station {
        robot_instance arm_a { robot: "arm.rss:arm"; --length: 200mm; }
        robot_instance arm_b { robot: "arm.rss:arm"; --length: 300mm; }
        robot_instance gripper { robot: "arm.rss:tool"; }
        shared_frame table { parent: world; origin: [0m, 0m, 1m, 0deg, 0deg, 0deg]; }
        attachment_point a_base { instance: arm_a; frame: base; }
        attachment_point a_flange { instance: arm_a; frame: flange; }
        attachment_point b_base { instance: arm_b; frame: base; }
        attachment_point tool_tip { instance: gripper; frame: tip; }
        assembly_connection a_mount { parent: table; child: a_base; origin: [0m, 0m, 0m, 0deg, 0deg, 0deg]; }
        assembly_connection b_mount { parent: table; child: b_base; origin: [1m, 0m, 0m, 0deg, 0deg, 0deg]; }
        assembly_connection tool_mount { parent: a_flange; child: tool_tip; origin: [0m, 0m, 20mm, 0deg, 0deg, 0deg]; }
    }
}
'''


@pytest.fixture
def workspace(tmp_path):
    (tmp_path / "parts.rss").write_text(PARTS)
    (tmp_path / "arm.rss").write_text(ARM)
    (tmp_path / "cell.rss").write_text(PROJECT)
    (tmp_path / "shell.obj").write_text("v 0 0 0\n")
    return tmp_path


def test_project_round_trip_and_scoped_parameters(workspace):
    project = load_project("cell.rss", workspace)
    assert [i.name for i in project.instances] == ["arm_a", "arm_b", "gripper"]
    for instance, length in zip(project.instances, (0.2, 0.3)):
        visual = instance.model.links[0].children[0]
        assert visual.properties["dimensions"][0].magnitude == pytest.approx(length)
        assert instance.assets["assets"][0]["sha256"] == hashlib.sha256(b"v 0 0 0\n").hexdigest()
    record = json.loads(json.dumps(project.to_dict()))
    assert ProjectAssembly.from_dict(record).to_dict() == record
    assert [f["path"] for f in record["dependencies"]["files"]] == ["arm.rss", "cell.rss", "parts.rss"]
    verify_dependency_record(workspace, record["dependencies"])
    assert load_project("cell.rss", workspace).to_dict() == record


def test_asset_missing_tampered_and_workspace_escape(workspace):
    project = load_project("cell.rss", workspace)
    model = project.instances[0].model
    inventory = asset_dependency_record(model, workspace)
    (workspace / "shell.obj").write_text("changed")
    with pytest.raises(RSSModelError, match="does not match"):
        verify_asset_dependency_record(model, workspace, inventory)
    (workspace / "shell.obj").unlink()
    with pytest.raises(RSSModelError, match="cannot be resolved"):
        load_project("cell.rss", workspace)
    outside = workspace.parent / "outside-rss-asset.obj"
    outside.write_text("outside")
    try:
        (workspace / "shell.obj").symlink_to(outside)
        with pytest.raises(RSSModelError, match="outside"):
            load_project("cell.rss", workspace)
    finally:
        outside.unlink()


def test_declared_digest_and_package_roots(workspace):
    digest = hashlib.sha256((workspace / "shell.obj").read_bytes()).hexdigest()
    (workspace / "arm.rss").write_text(ARM.replace('path: "shell.obj";', f'path: "shell.obj"; sha256: "{digest}";'))
    load_project("cell.rss", workspace)
    (workspace / "shell.obj").write_text("tampered")
    with pytest.raises(RSSModelError, match="SHA-256 mismatch"):
        load_project("cell.rss", workspace)
    (workspace / "arm.rss").write_text(ARM.replace('"shell.obj"', '"package://meshes/shell.obj"'))
    meshes = workspace / "meshes"
    meshes.mkdir()
    (meshes / "shell.obj").write_text("mesh")
    model = load_project("cell.rss", workspace).instances[0].model
    from stacc.rss.assets import resolve_model_assets
    with pytest.raises(RSSModelError, match="inside"):
        resolve_model_assets(model, workspace, package_roots={"meshes": workspace.parent})


def test_nested_imports_cycles_versions_and_conflicts(workspace):
    (workspace / "parts.rss").write_text('rss_version: "2.0"; component segment { use "nested.rss:piece"; }')
    (workspace / "nested.rss").write_text(PARTS.replace("component segment", "component piece"))
    project = load_project("cell.rss", workspace)
    assert "nested.rss" in [f["path"] for f in project.dependencies["files"]]
    (workspace / "nested.rss").write_text('rss_version: "2.0"; component piece { use "parts.rss:segment"; }')
    with pytest.raises(RSSModelError, match="cyclic"):
        load_project("cell.rss", workspace)
    (workspace / "nested.rss").write_text(PARTS.replace('"2.0"', '"1.0"').replace("component segment", "component piece"))
    with pytest.raises(RSSVersionError, match="does not match"):
        load_project("cell.rss", workspace)
    source = '''rss_version: "2.0";
    component a { --length: 10mm; }
    component b { --length: 20mm; }
    robot r { use a; use b; link base { mass: 1kg; } }'''
    with pytest.raises(RSSModelError, match="supplied by both"):
        build_model(parse(source), dependency_resolver=DependencyResolver(workspace))
    source = source.replace("use a; use b;", "use a; use b; --length: 30mm;")
    build_model(parse(source), dependency_resolver=DependencyResolver(workspace))


@pytest.mark.parametrize(("old", "new", "message"), [
    ("parent: a_flange", "parent: tool_tip", "cycle"),
    ("frame: flange", "frame: missing", "unknown local"),
    ("child: tool_tip", "child: a_base", "multiple incoming"),
    ("parent: world", "parent: table", "cycle"),
    ("--length: 200mm", "--missing: 200mm", "unknown robot parameters"),
    ('"arm.rss:arm"', '"../escape.rss:arm"', "inside"),
])
def test_project_rejects_invalid_references(workspace, old, new, message):
    (workspace / "cell.rss").write_text(PROJECT.replace(old, new))
    with pytest.raises((RSSModelError, RSSCompileError), match=message):
        load_project("cell.rss", workspace)


def test_dependency_lock_detects_changed_library(workspace):
    project = load_project("cell.rss", workspace)
    (workspace / "parts.rss").write_text(PARTS + "// changed\n")
    with pytest.raises(RSSCompileError, match="has changed"):
        verify_dependency_record(workspace, project.dependencies)


def test_record_rejects_corrupted_graph(workspace):
    record = load_project("cell.rss", workspace).to_dict()
    record["connections"][0]["parent"] = "missing"
    with pytest.raises(RSSModelError, match="unknown parent"):
        ProjectAssembly.from_dict(record)


def test_standalone_workspace_model_and_tamper(workspace):
    from stacc.rss.workspace import load_workspace_model

    loaded = load_workspace_model("arm.rss", workspace, robot_name="arm")
    loaded.verify(workspace)
    assert [f["path"] for f in loaded.model.dependency_records["files"]] == ["arm.rss", "parts.rss"]
    restored = RobotModel.from_dict(json.loads(json.dumps(loaded.model.to_dict())))
    assert restored.dependency_records == loaded.model.dependency_records
    (workspace / "shell.obj").write_text("changed")
    with pytest.raises(RSSModelError, match="does not match"):
        loaded.verify(workspace)


def test_same_component_name_in_different_libraries_is_not_a_cycle(workspace):
    (workspace / "parts.rss").write_text('rss_version: "2.0"; component segment { use "nested.rss:segment"; }')
    (workspace / "nested.rss").write_text(PARTS)
    assert load_project("cell.rss", workspace).instances[0].model.links[0].name == "base"


def test_import_and_asset_symlink_escape(workspace, tmp_path_factory):
    outside = tmp_path_factory.mktemp("outside-rss") / "parts.rss"
    outside.write_text(PARTS)
    (workspace / "parts.rss").unlink()
    (workspace / "parts.rss").symlink_to(outside)
    with pytest.raises((RSSCompileError, RSSModelError), match="inside"):
        load_project("cell.rss", workspace)


@pytest.mark.parametrize(("requirement", "version", "valid"), [
    ("1.2.3", "1.2.3", True),
    ("^1.2.0", "1.9.0", True),
    ("^1.2.0", "2.0.0", False),
    ("^0.2.0", "0.3.0", False),
    ("~1.2.0", "1.2.9", True),
    ("~1.2.0", "1.3.0", False),
    ("1.2.3", "", False),
    ("^1.2", "1.2.3", False),
])
def test_component_release_constraints(workspace, requirement, version, valid):
    declaration = f'component segment {{ component_version: "{version}"; link base {{ mass: 1kg; }} }}'
    if not version:
        declaration = 'component segment { link base { mass: 1kg; } }'
    (workspace / "parts.rss").write_text('rss_version: "2.0"; ' + declaration)
    source = f'rss_version: "2.0"; robot arm {{ use "parts.rss:segment@{requirement}"; }}'
    resolver = DependencyResolver(workspace)
    doc = parse(source, source_name=str(workspace / "arm.rss"))
    if not valid:
        with pytest.raises(RSSModelError, match="component"):
            build_model(doc, search_paths=[workspace], dependency_resolver=resolver)
    else:
        model = build_model(doc, search_paths=[workspace], dependency_resolver=resolver)
        use = model.dependency_records["uses"][0]
        assert use["version"] == version and use["requirement"] == requirement
        assert "component_version" not in model.properties
        assert RobotModel.from_dict(model.to_dict()).dependency_records == model.dependency_records


def test_project_service_and_asset_lock(workspace):
    from stacc.rss.project_service import check_project_request

    request = {"workspace": str(workspace), "path": "cell.rss"}
    result = check_project_request(request)
    assert result["ok"] and result["execution"] == "not_evaluated"
    project = ProjectAssembly.from_dict(result["project"])
    project.verify(workspace)
    (workspace / "shell.obj").write_text("tampered")
    with pytest.raises(RSSModelError, match="does not match"):
        project.verify(workspace)
    assert not check_project_request({"workspace": ".", "path": "cell.rss"})["ok"]
    assert not check_project_request({"workspace": str(workspace), "path": "../outside.rss"})["ok"]


def test_mesh_source_conflicts_are_rejected(workspace):
    source = '''rss_version: "2.0";
    robot r {
        link base { mass: 1kg; visual { shape: mesh; asset: shell; path: "other.obj"; } }
        asset shell { path: "shell.obj"; }
    }'''
    # Conflicting mesh sources are rejected during RSS validation, before resolution.
    with pytest.raises(RSSModelError, match="exactly one asset or file source") as error:
        build_model(parse(source, source_name=str(workspace / "robot.rss")))
    assert error.value.code == "RSS-ASSET"


def test_nested_scopes_do_not_leak_between_siblings(workspace):
    source = '''rss_version: "2.0";
    component segment {
        --length: 100mm;
        visual { shape: box; dimensions: [var(--length), 10mm, 10mm]; }
    }
    robot r {
        --length: 500mm;
        link first { use segment; --length: 200mm; mass: 1kg; }
        link second { use segment; --length: 300mm; mass: 1kg; }
    }'''
    model = build_model(parse(source), dependency_resolver=DependencyResolver(workspace))
    assert [link.children[0].properties["dimensions"][0].magnitude for link in model.links] == pytest.approx([0.2, 0.3])
