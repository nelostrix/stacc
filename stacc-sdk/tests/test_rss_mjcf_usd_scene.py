"""Native and fail-closed acceptance for the RSS MJCF and OpenUSD scene profile."""
import hashlib
import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

from stacc.rss import build_model, parse
from stacc.converters.rss_compat import (
    ConversionError, assess_features, assess_model, export_model, import_exchange, project_model, read_exported,
)

FIXTURE = Path(__file__).parent / "fixtures/rss_compat/fixed_arm.rss"
OBJ = """v 0 0 0
v 0.1 0 0
v 0 0.1 0
v 0 0 0.1
f 1 3 2
f 1 2 4
f 2 3 4
f 3 1 4
"""


def scene_model(tmp_path):
    mesh = tmp_path / "shell.obj"
    mesh.write_text(OBJ)
    digest = hashlib.sha256(mesh.read_bytes()).hexdigest()
    source = FIXTURE.read_text().replace(
        "visual { shape: cylinder; radius: 30mm; length: 240mm; origin:",
        "visual { shape: mesh; asset: shell; mesh_scale: [1, 2, 1]; material: blue; origin:",
    ).replace(
        "collision { shape: cylinder; radius: 28mm; length: 235mm; origin:",
        "collision { shape: convex_mesh; asset: shell; origin:",
    ).replace(
        "0mm, 0mm, 120mm, 0deg, 0deg, 0deg",
        "0mm, 0mm, 120mm, 20deg, 0deg, 0deg",
    ).replace("\n}", '''
        asset shell { path: "shell.obj"; sha256: "''' + digest + '''"; }
        material blue { color: [0.1, 0.2, 0.8, 0.7]; metallic: 0.4; roughness: 0.3; }
        frame wrist { parent: tool; origin: [10mm, 0mm, 0mm, 0deg, 0deg, 90deg]; }
        frame tcp { parent: wrist; origin: [20mm, 0mm, 0mm, 0deg, 0deg, 0deg]; }
        actuator drive { joint: shoulder; type: motor; interface: effort; }
    }
''')
    return build_model(parse(source, source_name=str(tmp_path / "robot.rss")))


@pytest.mark.parametrize("fmt", ["mjcf", "usd"])
def test_mesh_integrity_and_checked_roundtrip(tmp_path, fmt):
    if fmt == "usd": pytest.importorskip("pxr.Usd")
    model = scene_model(tmp_path)
    assert not assess_model(model, fmt).allowed(allow_lossy=True)
    projected, report = project_model(model, fmt, workspace=tmp_path, allow_lossy=True)
    assert report.diagnostics and not report.allowed()
    with pytest.raises(ConversionError):
        export_model(model, fmt, workspace=tmp_path)
    output, _ = export_model(model, fmt, workspace=tmp_path, allow_lossy=True)
    assert read_exported(output, fmt, workspace=tmp_path) == projected
    with pytest.raises(ValueError, match="workspace"):
        read_exported(output, fmt)
    other = tmp_path / "other"
    other.mkdir()
    with pytest.raises(ValueError, match="workspace"):
        read_exported(output, fmt, workspace=other)
    (tmp_path / "shell.obj").write_text(OBJ + "# changed\n")
    assert not assess_model(model, fmt, workspace=tmp_path).allowed(allow_lossy=True)
    with pytest.raises(ValueError, match="changed"):
        read_exported(output, fmt, workspace=tmp_path)
    (tmp_path / "shell.obj").unlink()
    assert not assess_model(model, fmt, workspace=tmp_path).allowed(allow_lossy=True)


@pytest.mark.parametrize("fmt", ["mjcf", "usd"])
def test_rejects_unmapped_native_edits(tmp_path, fmt):
    if fmt == "usd": pytest.importorskip("pxr.Usd")
    model = scene_model(tmp_path)
    output, _ = export_model(model, fmt, workspace=tmp_path, allow_lossy=True)
    if fmt == "mjcf":
        root = ET.fromstring(output)
        ET.SubElement(root, "unexpected")
        output = ET.tostring(root, encoding="unicode")
    else:
        output = output.replace('defaultPrim = "Robot"', 'defaultPrim = "Other"')
    with pytest.raises(ValueError, match="noncanonical"):
        read_exported(output, fmt, workspace=tmp_path)


@pytest.mark.parametrize("fmt", ["mjcf", "usd"])
def test_checked_import_rebuilds_valid_rss(tmp_path, fmt):
    if fmt == "usd": pytest.importorskip("pxr.Usd")
    model = scene_model(tmp_path)
    output, _ = export_model(model, fmt, workspace=tmp_path, allow_lossy=True)
    rebuilt = import_exchange(output, fmt, workspace=tmp_path)
    original, _ = project_model(model, fmt, workspace=tmp_path, allow_lossy=True)
    restored, _ = project_model(rebuilt, fmt, workspace=tmp_path, allow_lossy=True)
    assert restored == original
    with pytest.raises(ValueError, match="workspace"):
        import_exchange(output, fmt)


def test_import_basic_mjcf_to_rss():
    model = build_model(parse(FIXTURE.read_text()))
    output, _ = export_model(model, "mjcf", allow_lossy=True)
    restored = import_exchange(output, "mjcf")
    assert len(restored.links) == len(model.links)
    assert len(restored.joints) == len(model.joints)
    assert assess_model(restored, "mjcf").allowed(allow_lossy=True)


def test_native_mujoco_scene(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    import numpy as np
    model = scene_model(tmp_path)
    output, report = export_model(model, "mjcf", workspace=tmp_path, allow_lossy=True)
    native = mujoco.MjModel.from_xml_string(output)
    assert native.nmesh == 2 and native.nu == 1
    assert {d.code for d in report.diagnostics} == {"RSS-ADAPTER-VELOCITY"}
    data = mujoco.MjData(native)
    mujoco.mj_forward(native, data)
    site = mujoco.mj_name2id(native, mujoco.mjtObj.mjOBJ_SITE, "rss_frame_tcp")
    wrist = mujoco.mj_name2id(native, mujoco.mjtObj.mjOBJ_SITE, "rss_frame_wrist")
    assert data.site_xpos[site] == pytest.approx(data.site_xpos[wrist] + data.site_xmat[wrist].reshape(3, 3) @ [0.02, 0, 0])
    upper = mujoco.mj_name2id(native, mujoco.mjtObj.mjOBJ_BODY, "upper_arm")
    mat = np.empty(9)
    mujoco.mju_quat2Mat(mat, native.body_iquat[upper])
    rot = mat.reshape(3, 3)
    tensor = rot @ np.diag(native.body_inertia[upper]) @ rot.T
    from stacc.converters.rss_scene import _rotated_inertia
    a,b,c,x,y,z = _rotated_inertia((0.018, 0.019, 0.008, 0.001, 0, 0), (math.radians(20), 0, 0))
    assert tensor == pytest.approx(np.array(((a,x,y),(x,b,z),(y,z,c))), abs=1e-10)


def test_native_usd_scene_and_checker(tmp_path):
    pytest.importorskip("pxr.Usd")
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
    model = scene_model(tmp_path)
    output, report = export_model(model, "usd", workspace=tmp_path, allow_lossy=True)
    path = tmp_path / "robot.usda"
    path.write_text(output)
    stage = Usd.Stage.Open(str(path))
    assert stage.GetDefaultPrim().GetPath().pathString == "/Robot"
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1
    assert UsdGeom.GetStageUpAxis(stage) == "Z"
    body = stage.GetPrimAtPath("/Robot/Bodies/upper_arm")
    assert body.HasAPI(UsdPhysics.RigidBodyAPI)
    assert UsdPhysics.MassAPI(body).GetMassAttr().Get() == pytest.approx(2)
    visual = stage.GetPrimAtPath("/Robot/Bodies/upper_arm/upper_arm__visual")
    collision = stage.GetPrimAtPath("/Robot/Bodies/upper_arm/upper_arm__collision")
    assert visual.IsA(UsdGeom.Mesh) and collision.HasAPI(UsdPhysics.CollisionAPI)
    assert UsdPhysics.MeshCollisionAPI(collision).GetApproximationAttr().Get() == "convexHull"
    material, _ = UsdShade.MaterialBindingAPI(visual).ComputeBoundMaterial()
    assert material.GetPrim().GetPath().pathString == "/Robot/Materials/named_blue"
    joint = UsdPhysics.RevoluteJoint.Get(stage, "/Robot/Joints/shoulder")
    assert joint.GetLowerLimitAttr().Get() == pytest.approx(-90)
    assert joint.GetBody1Rel().GetTargets()[0].pathString == "/Robot/Bodies/upper_arm"
    cache = UsdGeom.XformCache()
    wrist = cache.GetLocalToWorldTransform(stage.GetPrimAtPath("/Robot/Bodies/tool/rssFrame_wrist"))
    tcp = cache.GetLocalToWorldTransform(stage.GetPrimAtPath("/Robot/Bodies/tool/rssFrame_tcp"))
    assert tuple(tcp.Transform((0, 0, 0))) == pytest.approx(tuple(wrist.Transform((0.02, 0, 0))))
    assert any(d.code == "RSS-ADAPTER-USD-MOTOR" for d in report.diagnostics)
    parsed = {str(k): v for k, v in UsdPhysics.UsdPhysicsLoadStageFromPrimRange(stage, [Sdf.Path("/Robot")]).items()}
    assert len(parsed["RigidBody"][1]) == 4
    assert len(parsed["RevoluteJoint"][1]) == 1
    assert len(parsed["PrismaticJoint"][1]) == 1
    assert all(desc.isValid for _, descriptors in parsed.values() for desc in descriptors)
    checker = shutil.which("usdchecker")
    if checker:
        result = subprocess.run([checker, "--strict", str(path)], text=True, capture_output=True)
        assert result.returncode == 0, result.stdout + result.stderr


def test_feature_report_identifies_metadata_losses(tmp_path):
    pytest.importorskip("pxr.Usd")
    features, report = assess_features(scene_model(tmp_path), "usd", workspace=tmp_path)
    by_name = {f.feature: f for f in features}
    assert by_name["mesh_geometry"].capability == "conditional"
    assert by_name["effort_motor"].capability == "metadata_only"
    assert by_name["effort_motor"].diagnostics[0].code == "RSS-ADAPTER-USD-MOTOR"
    assert by_name["velocity_limits"].diagnostics
    assert not report.allowed() and report.allowed(allow_lossy=True)


def test_missing_usd_bindings_is_an_explicit_error(monkeypatch):
    import sys
    model = build_model(parse(FIXTURE.read_text()))
    monkeypatch.setitem(sys.modules, "pxr", None)
    report = assess_model(model, "usd")
    assert any(d.code == "RSS-ADAPTER-DEPENDENCY" for d in report.diagnostics)
    with pytest.raises(ConversionError):
        export_model(model, "usd", allow_lossy=True)


def test_obj_features_and_workspace_escape_are_rejected(tmp_path):
    model = scene_model(tmp_path)
    mesh = tmp_path / "shell.obj"
    mesh.write_text(OBJ + "vn 0 0 1\n")
    digest = hashlib.sha256(mesh.read_bytes()).hexdigest()
    source = FIXTURE.read_text().replace("shape: cylinder; radius: 30mm; length: 240mm;",
                                         "shape: mesh; asset: shell;")
    source = source.replace("\n}", '\n asset shell { path: "shell.obj"; sha256: "' + digest + '"; }\n}')
    model = build_model(parse(source, source_name=str(tmp_path / "robot.rss")))
    report = assess_model(model, "mjcf", workspace=tmp_path)
    assert any("OBJ statement" in d.message for d in report.diagnostics)
    outside = tmp_path / "workspace"
    outside.mkdir()
    assert not assess_model(model, "mjcf", workspace=outside).allowed(allow_lossy=True)


@pytest.mark.parametrize("fmt", ["mjcf", "usd"])
def test_degenerate_inertia_is_rejected_by_adapter(fmt):
    source = FIXTURE.read_text().replace("ixx: 0.08kgm2; iyy: 0.10kgm2; izz: 0.12kgm2;",
                                         "ixx: 0kgm2; iyy: 0kgm2; izz: 0kgm2;")
    model = build_model(parse(source))
    report = assess_model(model, fmt)
    assert any(d.code == "RSS-ADAPTER-INERTIA" and "Positive definite" in d.message for d in report.diagnostics)
    with pytest.raises(ConversionError):
        export_model(model, fmt, allow_lossy=True)


@pytest.mark.parametrize("pitch", [math.pi / 2, -math.pi / 2, math.pi / 2 - 1e-8])
def test_composed_frames_preserve_rotation_at_gimbal_lock(pitch):
    import numpy as np
    from stacc.converters.rss_compat import _quat
    from stacc.converters.rss_scene import _compose, _mul, _rotation
    a = (0.1, 0.2, 0.3, 0., 0., 0.)
    b = (0.4, 0.5, 0.6, 0.3, pitch, 0.8)
    result = _compose(a, b)
    assert result[:3] == pytest.approx((0.5, 0.7, 0.9))
    assert np.array(_rotation(_quat(result[3:]))) == pytest.approx(
        np.array(_rotation(_mul(_quat(a[3:]), _quat(b[3:])))), abs=1e-8)
