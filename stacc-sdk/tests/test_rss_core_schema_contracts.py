"""Closed core fields, geometry roles and local asset integrity contracts."""
import copy
import hashlib

import pytest

from stacc.rss import check_source, validate_source
from stacc.rss.assets import (
    asset_dependency_record, resolve_model_assets, verify_asset_dependency_record,
)
from stacc.rss.errors import RSSModelError
from stacc.rss.validation import validation_diagnostic


def source(body):
    return 'rss_version: "2.0";\nrobot design {\n' + body + '\nlink anchor {}\n}'


@pytest.mark.parametrize("body,rule", [
    ("link base { mas: 1kg; }", "RSS-UNKNOWN-FIELD"),
    ("joint j { type: fixed; parnt: base; }", "RSS-UNKNOWN-FIELD"),
    ("frame f { parnt: world; }", "RSS-UNKNOWN-FIELD"),
    ("mystery { value: 1; }", "RSS-UNKNOWN-BLOCK"),
    ("link base { visual { shape: sphere; radius: 1m; length: 2m; } }", "RSS-GEOMETRY"),
    ("link base { visual { shape: box; dimensions: [1m, 1m, 1m]; color: [1, 0, 2, 1]; } }", "RSS-BOUNDS"),
    ("link base { geometry { shape: sphere; radius: 1m; } }", "RSS-CHILD"),
    ('asset a { path: "a.stl"; uri: "b.stl"; }', "RSS-ASSET"),
    ('link base { visual { shape: mesh; path: "a.stl"; uri: "b.stl"; } }', "RSS-ASSET"),
    ("link base { visual { shape: sphere; radius: 1m; opacity: 1.5; } }", "RSS-BOUNDS"),
    ("link base { collision { shape: sphere; radius: 1m; collision_mask: -1; } }", "RSS-BOUNDS"),
])
def test_closed_core_diagnostics(body, rule):
    result = check_source(source(body), file="design.rss")
    assert not result["ok"]
    diagnostic = result["diagnostics"][0]
    assert diagnostic["file"] == "design.rss"
    assert diagnostic["line"] == 3 and diagnostic["col"] > 0
    assert diagnostic.get("rule") == rule, diagnostic


def test_nested_geometry_and_color():
    model = validate_source(source("""
      link base {
        visual { geometry { shape: sphere; radius: 2cm; color: [1, 0, 0, 0.5]; } }
        collision { shape: box; dimensions: [1m, 2m, 3m]; }
      }
    """))
    assert len(model.links[0].children) == 2


def test_coordinate_convention_is_explicit():
    good = 'rss_version: "2.0"; robot r { coordinate_system: right_handed_z_up; link anchor {} }'
    assert check_source(good)["ok"]
    result = check_source(good.replace("right_handed_z_up", "left_handed_y_up"), file="r.rss")
    assert not result["ok"]
    assert result["diagnostics"][0]["rule"] == "RSS-COORDINATES"


def test_asset_integrity_inventory_and_tamper(tmp_path):
    data = b"mesh bytes"
    (tmp_path / "mesh.stl").write_bytes(data)
    digest = hashlib.sha256(data).hexdigest()
    model = validate_source(source(f'asset mesh {{ path: "mesh.stl"; sha256: "{digest}"; size_bytes: {len(data)}; }}'),
                            file=str(tmp_path / "design.rss"))
    record = asset_dependency_record(model, tmp_path)
    verify_asset_dependency_record(model, tmp_path, record)
    changed = copy.deepcopy(record)
    changed["assets"][0]["size_bytes"] = True
    with pytest.raises(RSSModelError):
        verify_asset_dependency_record(model, tmp_path, changed)
    (tmp_path / "mesh.stl").write_bytes(b"changed")
    with pytest.raises(RSSModelError, match="SHA-256 mismatch") as caught:
        resolve_model_assets(model, tmp_path)
    assert validation_diagnostic(caught.value)["rule"] == "RSS-ASSET-INTEGRITY"


@pytest.mark.parametrize("reference", ["../outside.stl", "https://example.test/mesh", "file://remote/mesh",
                                        "bad%00path", "http://[invalid", "mesh.stl?query"])
def test_asset_paths_fail_with_source_location(tmp_path, reference):
    root = tmp_path / "workspace"
    root.mkdir()
    (tmp_path / "outside.stl").write_bytes(b"outside")
    model = validate_source(source(f'asset mesh {{ path: "{reference}"; }}'), file=str(root / "design.rss"))
    with pytest.raises(RSSModelError) as caught:
        resolve_model_assets(model, root)
    diagnostic = validation_diagnostic(caught.value)
    assert diagnostic["file"] == str(root / "design.rss")
    assert diagnostic["line"] == 3 and diagnostic["col"] > 0


def test_asset_symlink_cannot_escape_workspace(tmp_path):
    root = tmp_path / "workspace"
    root.mkdir()
    outside = tmp_path / "outside.stl"
    outside.write_bytes(b"outside")
    (root / "link.stl").symlink_to(outside)
    model = validate_source(source('asset mesh { path: "link.stl"; }'), file=str(root / "design.rss"))
    with pytest.raises(RSSModelError, match="outside"):
        resolve_model_assets(model, root)
