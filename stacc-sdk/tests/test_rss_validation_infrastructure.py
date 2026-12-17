"""Independent Phase 3 trust, lock, resolution and diagnostic contracts."""
from copy import deepcopy
import hashlib
import hmac
import json

import pytest

from stacc.rss import validate_source
from stacc.rss.ast_nodes import SourceSpan
from stacc.rss.dependencies import (
    DependencyResolver, is_workspace_record_path, read_workspace_bytes,
    validate_dependency_record, verify_dependency_record,
)
from stacc.rss.errors import RSSCompileError, RSSModelError
from stacc.rss.extension_packages import (
    MAX_PACKAGE_JSON_BYTES, PublisherTrust, load_extension_package, load_trust_store, read_strict_json,
)
from stacc.rss.extension_provenance import validate_package_provenance
from stacc.rss.extension_schema_io import load_extension_schemas
from stacc.rss.validation import diagnostic_catalog, diagnostic_location, validation_diagnostic
from stacc.rss.workspace import load_locked_workspace_model, load_workspace_model, validate_workspace_lock, workspace_lock


def test_catalog_and_origin_policy_are_stable():
    catalog = diagnostic_catalog()
    assert catalog["schema"] == "rss-diagnostic-catalog/1"
    assert catalog["codes"]["RSS-BACKEND-UNSUPPORTED"]["category"] == "backend_unsupported"
    assert "RSS-EXTENSION-TRUST" in catalog["model_rules"]
    catalog["model_rules"].clear()
    assert "RSS-EXTENSION-TRUST" in diagnostic_catalog()["model_rules"]
    span = SourceSpan(7, 4, 7, 12, "library.rss")
    assert diagnostic_location(span) == {"line": 7, "col": 4, "file": "library.rss"}
    assert diagnostic_location() == {"line": None, "col": None, "file": None}
    result = validation_diagnostic(RSSModelError("bad ref", span=span, code="RSS-REFERENCE"))
    assert result == {"severity": "error", "code": "RSS-MODEL", "category": "invalid_rss",
                      "message": "bad ref", "line": 7, "col": 4, "file": "library.rss", "rule": "RSS-REFERENCE"}
    assert validation_diagnostic(RuntimeError("broken"))["category"] == "tooling"


@pytest.mark.parametrize("path", ["../x", "a/../b", "/tmp/a", "a//b", "./a", "a/./b", "C:/x",
                                  "a\\b", "a\x00b", ".", "<memory>", "", None, []])
def test_lock_paths_have_one_portable_spelling(path):
    assert not is_workspace_record_path(path)


def test_safe_reads_confine_symlinks_and_bound_size(tmp_path):
    root = tmp_path / "workspace"
    root.mkdir()
    (root / "data").write_bytes(b"abc")
    (root / "alias").symlink_to(root / "data")
    outside = tmp_path / "outside"
    outside.write_bytes(b"secret")
    (root / "escape").symlink_to(outside)
    assert read_workspace_bytes("alias", root, max_bytes=3) == b"abc"
    with pytest.raises(RSSCompileError, match="size limit"):
        read_workspace_bytes("data", root, max_bytes=2)
    with pytest.raises(RSSCompileError, match="workspace"):
        read_workspace_bytes("escape", root)
    with pytest.raises(RSSCompileError, match="regular file"):
        read_workspace_bytes(root, root)


def test_safe_read_rejects_a_symlink_substituted_after_resolution(tmp_path, monkeypatch):
    import stacc.rss.dependencies as deps

    target = tmp_path / "data"
    target.write_bytes(b"allowed")
    outside = tmp_path.parent / (tmp_path.name + "-outside")
    outside.write_bytes(b"secret")
    original = deps.workspace_path

    def swap(path, workspace, **kwargs):
        resolved = original(path, workspace, **kwargs)
        target.unlink()
        target.symlink_to(outside)
        return resolved

    monkeypatch.setattr(deps, "workspace_path", swap)
    with pytest.raises(RSSCompileError, match="safely read"):
        read_workspace_bytes(target, tmp_path)
    outside.unlink()


def test_safe_read_enforces_narrow_roots_after_symlink_resolution(tmp_path):
    allowed = tmp_path / "allowed"
    allowed.mkdir()
    secret = tmp_path / "secret"
    secret.write_bytes(b"private")
    (allowed / "link").symlink_to(secret)
    with pytest.raises(RSSCompileError, match="allowed RSS dependency roots"):
        read_workspace_bytes(allowed / "link", tmp_path, allowed_roots=(allowed,))


def test_dependency_resolution_precedence_ambiguity_and_location(tmp_path):
    for name in ("local", "first", "second"):
        directory = tmp_path / name
        directory.mkdir()
        (directory / "parts.rss").write_text('rss_version: "2.0"; component part { link base {} }')
    span = SourceSpan(3, 5, 3, 25, str(tmp_path / "local" / "robot.rss"))
    resolver = DependencyResolver(tmp_path)
    result = resolver.resolve("parts.rss:part", {}, [tmp_path / "first", tmp_path / "second"],
                              source=span.source_name, span=span, expected_version="2.0")
    assert result[3] == "local/parts.rss::part"
    with pytest.raises(RSSCompileError, match="ambiguous") as caught:
        resolver.resolve("parts.rss:part", {}, [tmp_path / "first", tmp_path / "second"],
                         source=None, span=span, expected_version="2.0")
    assert caught.value.span == span
    with pytest.raises(RSSCompileError) as caught:
        resolver.resolve("../../outside.rss:part", {}, [], source=span.source_name, span=span, expected_version="2.0")
    assert caught.value.span == span


def test_dependency_graph_rejects_inconsistent_versions_and_missing_sources(tmp_path):
    (tmp_path / "parts.rss").write_text(
        'rss_version: "2.0"; component part { component_version: "1.2.3"; link base {} }')
    source = tmp_path / "robot.rss"
    source.write_text('rss_version: "2.0"; robot r { use "parts.rss:part@^1.0.0"; }')
    record = load_workspace_model(source, tmp_path).model.dependency_records
    verify_dependency_record(tmp_path, record)
    bad = deepcopy(record)
    duplicate = deepcopy(bad["uses"][0])
    duplicate["line"] += 1
    duplicate["version"] = "1.3.0"
    bad["uses"].append(duplicate)
    with pytest.raises(ValueError, match="conflicting"):
        validate_dependency_record(bad)
    bad = deepcopy(record)
    bad["uses"][0]["source"] = "missing.rss"
    with pytest.raises(RSSCompileError, match="unrecorded"):
        verify_dependency_record(tmp_path, bad)
    bad = deepcopy(record)
    bad["files"][0]["rss_version"] = "1.0"
    with pytest.raises(RSSCompileError, match="incompatible"):
        verify_dependency_record(tmp_path, bad)
    bad = deepcopy(record)
    bad["uses"][0]["version"] = "1.9.0"
    with pytest.raises(RSSCompileError, match="different version"):
        verify_dependency_record(tmp_path, bad)
    bad = deepcopy(record)
    bad["uses"][0]["component"] = "missing"
    with pytest.raises(RSSCompileError, match="missing"):
        verify_dependency_record(tmp_path, bad)
    (tmp_path / "parts.rss").write_text('rss_version: "2.0"; component part {}')
    with pytest.raises(RSSCompileError, match="has changed"):
        verify_dependency_record(tmp_path, record)


def test_lock_rejects_malformed_inventory_before_io(tmp_path, monkeypatch):
    source = tmp_path / "robot.rss"
    source.write_text('rss_version: "2.0"; robot r { link base {} }')
    snapshot = load_workspace_model(source, tmp_path)
    lock = workspace_lock(snapshot, source, tmp_path)
    validate_workspace_lock(lock)
    assert load_locked_workspace_model(source, tmp_path, lock).model.name == "r"
    import stacc.rss.workspace as workspace
    monkeypatch.setattr(workspace, "verify_dependency_record", lambda *a: pytest.fail("unexpected filesystem access"))
    for mutate in (
        lambda x: x.update(source="../robot.rss"),
        lambda x: x["assets"]["assets"].append({"name": "x", "path": "../x", "sha256": "a" * 64, "size_bytes": 1}),
        lambda x: x["extensions"].append({"schema_id": "x"}),
        lambda x: x["dependencies"].update(schema=[]),
    ):
        bad = deepcopy(lock)
        mutate(bad)
        with pytest.raises(RSSModelError) as error:
            load_locked_workspace_model(source, tmp_path, bad)
        assert error.value.code == "RSS-DEPENDENCY-LOCK"


def signed_package(root):
    key = bytes(range(32))
    schema = {"schema_id": "acme.range", "version": "1", "block_kind": "acme::range",
              "fields": {"enabled": {"kind": "boolean"}}}
    data = json.dumps(schema).encode()
    (root / "schema.json").write_bytes(data)
    manifest = {"schema": "rss-extension-package/1", "package_id": "acme", "version": "1.0.0",
                "publisher": "acme", "schemas": [{"path": "schema.json", "sha256": hashlib.sha256(data).hexdigest()}]}

    def write():
        encoded = json.dumps(manifest, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()
        (root / "manifest.json").write_text(json.dumps({**manifest, "signature": hmac.new(key, encoded, hashlib.sha256).hexdigest()}))

    write()
    return manifest, write, {"acme": PublisherTrust(key, ("acme",))}


def test_authenticated_package_rejects_duplicate_targets_and_bad_trust(tmp_path):
    manifest, write, trust = signed_package(tmp_path)
    assert load_extension_package(tmp_path / "manifest.json", trust)[0].package_provenance["publisher"] == "acme"
    (tmp_path / "alias.json").symlink_to(tmp_path / "schema.json")
    manifest["schemas"].append({**manifest["schemas"][0], "path": "alias.json"})
    write()
    with pytest.raises(RSSModelError, match="duplicate extension schema file target"):
        load_extension_package(tmp_path / "manifest.json", trust)
    with pytest.raises(RSSModelError, match="untrusted"):
        load_extension_package(tmp_path / "manifest.json", {"acme": PublisherTrust(b"x", ("acme",))})


@pytest.mark.parametrize("data", [b'{"x":1e999}', b'{"x":"\\ud800"}', b'{"x":1,"x":2}', b'\xff',
                                  ("[" * 70 + "0" + "]" * 70).encode()])
def test_strict_json_rejects_nonportable_or_ambiguous_inputs(data):
    with pytest.raises(RSSModelError):
        read_strict_json(data)


def test_schema_file_and_provenance_limits(tmp_path):
    path = tmp_path / "huge.json"
    path.write_bytes(b" " * (MAX_PACKAGE_JSON_BYTES + 1))
    with pytest.raises(ValueError, match="size limit"):
        load_extension_schemas([path])
    with pytest.raises(RSSModelError, match="size limit"):
        load_trust_store(path)
    with pytest.raises(RSSModelError, match="provenance"):
        validate_package_provenance({"publisher": "acme", "package_id": "p", "version": "1",
                                     "manifest_sha256": "not-a-digest"})


def test_ordinary_validation_confines_imports_and_preserves_legacy_metadata(tmp_path):
    root = tmp_path / "design"
    root.mkdir()
    outside = tmp_path / "outside.rss"
    outside.write_text('rss_version: "2.0"; component part { link base {} }')
    (root / "alias.rss").symlink_to(outside)
    source = 'rss_version: "2.0"; robot r { use "alias.rss:part"; }'
    with pytest.raises(RSSModelError, match="workspace|allowed RSS dependency roots"):
        validate_source(source, file=str(root / "robot.rss"))
    model = validate_source(source, file=str(root / "robot.rss"), search_paths=[tmp_path])
    # The explicit root permits the resolved target, including a symlink to it.
    assert model.links[0].name == "base"
    assert model.dependency_records is None
    (root / "legacy.rss").write_text(
        'component part { component_version: "historical"; link base {} }')
    legacy = validate_source('robot r { use "legacy.rss:part"; }', file=str(root / "robot.rss"))
    assert legacy.properties["component_version"] == "historical"


def test_import_failure_points_to_use_site(tmp_path):
    from stacc.rss import check_source

    source = 'rss_version: "2.0";\nrobot r {\n  use "../outside.rss:part";\n}'
    result = check_source(source, file=str(tmp_path / "inside" / "robot.rss"))
    assert not result["ok"]
    diagnostic = result["diagnostics"][0]
    assert diagnostic["file"] == str(tmp_path / "inside" / "robot.rss")
    assert diagnostic["line"] == 3 and diagnostic["col"] == 3
