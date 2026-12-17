"""Independent boundaries for native scene imports and target evidence."""
from copy import deepcopy
import hashlib
from pathlib import Path

import pytest

from stacc.backends.acceptance import run_offline_acceptance, verify_acceptance_record
from stacc.backends.evidence import verify_acceptance_artifacts
from stacc.converters.rss_compat import ConversionError, import_exchange, export_model
from stacc.converters.rss_inertia import valid_rigid_inertia
from stacc.rss import build_model, parse

FIX = Path(__file__).parent / "fixtures"


@pytest.mark.parametrize("tensor,expected", [
    ((2, 3, 4, 0, 0, 0), True),
    ((3, 3, 2, 1, 0, 0), True),  # rotated principal moments 2, 2, 4
    ((1, 1, 3, 0, 0, 0), False),  # positive definite, impossible moments
    ((1, 1, 1, 2, 0, 0), False),
    ((0, 0, 0, 0, 0, 0), False),
    ((1, 1, float("nan"), 0, 0, 0), False),
])
def test_rigid_inertia_physical_moments(tensor, expected):
    assert valid_rigid_inertia(tensor) is expected
    assert valid_rigid_inertia(tuple(v * 1e-9 for v in tensor)) is expected


def test_mjcf_rejects_impossible_inertia_before_native_load():
    source = (FIX / "rss_external_scenes/pendulum.xml").read_text()
    assert 'diaginertia="0.2 0.2 0.2"' in source
    source = source.replace('diaginertia="0.2 0.2 0.2"', 'diaginertia="1 1 3"', 1)
    with pytest.raises(ConversionError, match="physical principal moments"):
        import_exchange(source, "mjcf")


@pytest.mark.parametrize("old,new,reason", [
    ("float3 physics:diagonalInertia = (0.2, 0.2, 0.2)", "", "Explicit physics:diagonalInertia"),
    ("float3 physics:diagonalInertia = (0.2, 0.2, 0.2)",
     "float3 physics:diagonalInertia = (1, 1, 3)", "physical principal moments"),
    ("double size = 1", "", "Explicit size"),
    ("double radius = 0.04", "double radius = 0", "finite and positive"),
])
def test_usd_does_not_infer_mass_or_geometry(old, new, reason):
    pytest.importorskip("pxr.Usd")
    source = (FIX / "rss_external_scenes/pendulum.usda").read_text()
    assert old in source
    with pytest.raises(ConversionError, match=reason):
        import_exchange(source.replace(old, new, 1), "usd")


def test_mujoco_evidence_replay_rejects_rehashed_artifact():
    source = (FIX / "rss_backend/rigid.rss").read_text()
    model = build_model(parse(source))
    record = run_offline_acceptance(model, "mujoco-model-load-offline")
    if record["status"] == "unverified":
        pytest.skip("Pinned MuJoCo runtime unavailable")
    assert record["status"] == "passed"
    xml, _ = export_model(model, "mjcf", allow_lossy=True)
    assert verify_acceptance_artifacts(model, record, {"description.xml": xml})
    altered = xml.replace("<worldbody>", "<worldbody><!-- altered -->", 1)
    assert altered != xml
    forged = deepcopy(record)
    forged["artifacts_sha256"]["description.xml"] = hashlib.sha256(altered.encode()).hexdigest()
    with pytest.raises(ValueError, match="differs"):
        verify_acceptance_record(model, forged)
    with pytest.raises(ValueError):
        verify_acceptance_artifacts(model, forged, {"description.xml": altered})


@pytest.mark.parametrize("element,attribute,value,reason", [
    (".//body[@name='upper_arm']/inertial", "mass", "3", "mass"),
    (".//body[@name='upper_arm']", "pos", "0 0 0.08", "position"),
    (".//joint[@name='shoulder']", "axis", "1 0 0", "axis"),
    (".//geom[@name='base_link__visual']", "size", "0.2 0.1 0.02", "box size"),
])
def test_compiled_mujoco_fields_are_checked_against_source(element, attribute, value, reason):
    mujoco = pytest.importorskip("mujoco")
    import xml.etree.ElementTree as ET
    from stacc.backends.mujoco_validation import validate_mujoco_model
    from stacc.converters.rss_compat import project_model
    model = build_model(parse((FIX / "rss_compat/fixed_arm.rss").read_text()))
    projected, _ = project_model(model, "mjcf", allow_lossy=True)
    xml, _ = export_model(model, "mjcf", allow_lossy=True)
    assert validate_mujoco_model(mujoco.MjModel.from_xml_string(xml), projected)
    tree = ET.fromstring(xml)
    node = tree.find(element)
    assert node is not None
    node.set(attribute, value)
    changed = mujoco.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
    with pytest.raises(ValueError, match=reason):
        validate_mujoco_model(changed, projected)


@pytest.mark.parametrize("path,attribute,value,reason", [
    ("/Robot/Bodies/upper_arm", "physics:mass", 3., "mass"),
    ("/Robot/Bodies/base_link/base_link__visual", "size", 2., "cube size"),
    ("/Robot/Bodies/tool/tool__visual", "radius", 0.05, "radius"),
    ("/Robot/Joints/shoulder", "physics:upperLimit", 20., "limits"),
])
def test_openusd_fields_are_checked_against_source(path, attribute, value, reason):
    pytest.importorskip("pxr.Usd")
    from pxr import Sdf, Usd
    from stacc.backends.usd_validation import validate_usd_stage
    from stacc.converters.rss_compat import project_model
    model = build_model(parse((FIX / "rss_compat/fixed_arm.rss").read_text()))
    projected, _ = project_model(model, "usd", allow_lossy=True)
    xml, _ = export_model(model, "usd", allow_lossy=True)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(xml)
    stage = Usd.Stage.Open(layer)
    assert validate_usd_stage(stage, projected)
    attr = stage.GetPrimAtPath(path).GetAttribute(attribute)
    assert attr and attr.Set(value)
    with pytest.raises(ValueError, match=reason):
        validate_usd_stage(stage, projected)


def test_openusd_mesh_topology_is_checked_against_verified_asset(tmp_path):
    pytest.importorskip("pxr.Usd")
    from pxr import Sdf, Usd, UsdGeom
    from stacc.backends.usd_validation import validate_usd_stage
    from stacc.converters.rss_compat import project_model
    mesh = tmp_path / "triangle.obj"
    mesh.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    digest = hashlib.sha256(mesh.read_bytes()).hexdigest()
    source = f'''rss_version: "2.0"; robot mesh_robot {{ base: fixed;
      asset triangle {{ path: "triangle.obj"; sha256: "{digest}"; }}
      link base_link {{ mass: 1kg; inertia {{ ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; }}
        visual {{ shape: mesh; asset: triangle; mesh_scale: [2, 1, 1]; }} }}
    }}'''
    model = build_model(parse(source, source_name=str(tmp_path / "robot.rss")))
    projected, _ = project_model(model, "usd", workspace=tmp_path, allow_lossy=True)
    xml, _ = export_model(model, "usd", workspace=tmp_path, allow_lossy=True)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(xml)
    stage = Usd.Stage.Open(layer)
    assert validate_usd_stage(stage, projected)
    native_mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/Robot/Bodies/base_link/base_link__visual"))
    assert native_mesh.GetFaceVertexIndicesAttr().Set([0, 2, 1])
    with pytest.raises(ValueError, match="mesh topology"):
        validate_usd_stage(stage, projected)


def test_mujoco_compiled_mesh_identity_and_collision_roles(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    from stacc.backends.mujoco_validation import validate_mujoco_model
    from stacc.converters.rss_compat import project_model
    mesh = tmp_path / "tetra.obj"
    mesh.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n")
    digest = hashlib.sha256(mesh.read_bytes()).hexdigest()
    source = f'''rss_version: "2.0"; robot mesh_robot {{ base: fixed;
      asset tetra {{ path: "tetra.obj"; sha256: "{digest}"; }}
      link base_link {{ mass: 1kg; inertia {{ ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; }}
        visual {{ shape: mesh; asset: tetra; mesh_scale: [2, 1, 1]; }}
        collision {{ shape: convex_mesh; asset: tetra; }} }}
    }}'''
    model = build_model(parse(source, source_name=str(tmp_path / "robot.rss")))
    projected, _ = project_model(model, "mjcf", workspace=tmp_path, allow_lossy=True)
    xml, _ = export_model(model, "mjcf", workspace=tmp_path, allow_lossy=True)
    assert validate_mujoco_model(mujoco.MjModel.from_xml_string(xml), projected)


@pytest.mark.parametrize("kind", ["reduced_order_model", "reduced_deformable"])
@pytest.mark.parametrize("target", ["urdf", "sdf", "mjcf", "usd", "ros2"])
def test_reduced_models_are_never_silently_projected(kind, target):
    from stacc.backends.capabilities import assess_backend
    source = (FIX / "rss_phase2_contract_numerics/combined.rss").read_text()
    deformable = source[source.index("    material rubber"):source.index("    reduced_order_model")]
    order = source[source.index("    reduced_order_model"):source.index("    reduced_deformable")]
    reduced = source[source.index("    reduced_deformable"):source.index("    tendon_route")]
    model = build_model(parse('''rss_version: "2.0"; robot test_robot { base: fixed;
        link base { mass: 1kg; inertia { ixx: 1kgm2; iyy: 1kgm2; izz: 1kgm2; } }
    ''' + deformable + (order if kind == "reduced_order_model" else reduced) + "}"))
    report = assess_backend(model, target)
    assert report["status"] == "unsupported"
    assert any(d["path"].startswith(kind + ".") for d in report["diagnostics"])
    features = {f["feature"]: f for f in report["observed_features"]}
    assert features["soft_bodies"]["verification"] in {"unsupported", "out_of_scope"}


@pytest.mark.parametrize("target", ["urdf", "sdf", "mjcf", "usd", "ros2"])
def test_unknown_physical_link_fields_are_rejected(target):
    from dataclasses import replace
    from stacc.backends.capabilities import assess_backend
    model = build_model(parse((FIX / "rss_backend/rigid.rss").read_text()))
    link = model.links[0]
    altered = replace(link, properties={**link.properties, "unmapped_physics": link.properties["mass"]})
    model = replace(model, elements=tuple(altered if e is link else e for e in model.elements))
    report = assess_backend(model, target)
    assert report["status"] == "unsupported"
    assert any("unmapped_physics" in d["path"] for d in report["diagnostics"])


def test_openusd_frames_materials_and_motor_metadata_are_checked():
    pytest.importorskip("pxr.Usd")
    from pxr import Sdf, Usd
    from stacc.backends.usd_validation import validate_usd_stage
    from stacc.converters.rss_compat import project_model
    source = (FIX / "rss_compat/fixed_arm.rss").read_text().replace(
        "color: [0.3, 0.4, 0.5, 1];", "material: blue;")
    source = source.removesuffix("}\n") + '''
        material blue { color: [0.1, 0.2, 0.8, 0.7]; metallic: 0.4; roughness: 0.3; }
        frame tcp { parent: tool; origin: [10mm, 0mm, 0mm, 0deg, 0deg, 90deg]; }
        actuator drive { joint: shoulder; type: motor; interface: effort; }
    }'''
    model = build_model(parse(source))
    projected, _ = project_model(model, "usd", allow_lossy=True)
    xml, _ = export_model(model, "usd", allow_lossy=True)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(xml)
    stage = Usd.Stage.Open(layer)
    assert validate_usd_stage(stage, projected)
    motor = stage.GetPrimAtPath("/Robot/Motors/drive")
    motor.GetAttribute("rss:interface").Set("velocity")
    with pytest.raises(ValueError, match="motor metadata"):
        validate_usd_stage(stage, projected)
