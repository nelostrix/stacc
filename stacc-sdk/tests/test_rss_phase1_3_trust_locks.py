"""Independent authentication, lock integrity and consumer conformance checks."""
import hashlib
import hmac
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
from types import ModuleType

import pytest

from stacc.rss import RobotModel, RSSModelError, validate_source
from stacc.rss.errors import RSSError
from stacc.rss.extension_packages import load_extension_package, load_trust_store
from stacc.rss.schema_config import load_configured_schemas
from stacc.rss.workspace import load_locked_workspace_model, load_workspace_model, workspace_lock

SDK = Path(__file__).resolve().parents[1]
KEY = bytes(range(32))
SCHEMA = {"schema_id": "acme.distance", "version": "1.0", "block_kind": "acme::distance",
          "fields": {"range": {"kind": "number", "dimension": [1, 0, 0, 0, 0, 0], "required": True}}}
SOURCE = 'rss_version: "2.0"; robot r { link base {} acme::distance lidar { range: 20mm; } }'


def sign(manifest):
    unsigned = {k: v for k, v in manifest.items() if k != "signature"}
    message = json.dumps(unsigned, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()
    return {**unsigned, "signature": hmac.new(KEY, message, hashlib.sha256).hexdigest()}


@pytest.fixture
def package(tmp_path):
    schema = tmp_path / "schema.json"
    schema.write_text(json.dumps(SCHEMA))
    trust = tmp_path / "trust.json"
    trust.write_text(json.dumps({"schema": "rss-extension-trust/1", "publishers": {
        "acme": {"key_hex": KEY.hex(), "namespaces": ["acme"]}}}))
    manifest = tmp_path / "package.json"
    manifest.write_text(json.dumps(sign({"schema": "rss-extension-package/1", "package_id": "acme",
        "version": "1.0.0", "publisher": "acme",
        "schemas": [{"path": "schema.json", "sha256": hashlib.sha256(schema.read_bytes()).hexdigest()}]})))
    return manifest, trust, schema


def test_signed_schema_round_trip_and_provenance(package):
    manifest, trust, _ = package
    schemas = load_extension_package(manifest, load_trust_store(trust))
    model = validate_source(SOURCE, extension_schemas=schemas)
    record = json.loads(json.dumps(model.to_dict()))
    assert record["extension_manifest"][0]["package_provenance"]["publisher"] == "acme"
    assert len(record["extension_manifest"][0]["package_provenance"]["manifest_sha256"]) == 64
    assert RobotModel.from_dict(record, extension_schemas=schemas).to_dict() == record
    record["extension_manifest"][0]["package_provenance"]["publisher"] = "other"
    with pytest.raises(RSSModelError, match="manifest"):
        RobotModel.from_dict(record, extension_schemas=schemas)


@pytest.mark.parametrize("change,match", [
    ("publisher", "untrusted"), ("signature", "signature"), ("schema", "digest"),
    ("namespace", "namespace"), ("traversal", "package-relative"), ("symlink", "workspace"),
    ("injected", "extension schema"), ("duplicate", "duplicate JSON"), ("nan", "invalid JSON number"),
])
def test_package_rejects_untrusted_or_modified_inputs(package, change, match):
    manifest, trust, schema = package
    data = json.loads(manifest.read_text())
    if change == "publisher":
        data["publisher"] = "unknown"
    elif change == "signature":
        data["signature"] = "0" * 64
    elif change == "schema":
        schema.write_text("{}")
    elif change == "namespace":
        altered = {**SCHEMA, "block_kind": "other::distance"}
        schema.write_text(json.dumps(altered))
        data["schemas"][0]["sha256"] = hashlib.sha256(schema.read_bytes()).hexdigest()
        data = sign(data)
    elif change == "traversal":
        data["schemas"][0]["path"] = "../schema.json"
        data = sign(data)
    elif change == "symlink":
        outside = manifest.parent.parent / (manifest.parent.name + "-outside.json")
        outside.write_bytes(schema.read_bytes())
        schema.unlink()
        schema.symlink_to(outside)
    elif change == "injected":
        schema.write_text(json.dumps({**SCHEMA, "package_provenance": {"publisher": "forged"}}))
        data["schemas"][0]["sha256"] = hashlib.sha256(schema.read_bytes()).hexdigest()
        data = sign(data)
    manifest.write_text(json.dumps(data))
    if change == "duplicate":
        manifest.write_text('{"schema":"a","schema":"b"}')
    elif change == "nan":
        manifest.write_text('{"x":NaN}')
    with pytest.raises((RSSError, ValueError), match=match):
        load_extension_package(manifest, load_trust_store(trust))


def test_configured_package_cli_and_daemon_agree(package, monkeypatch, tmp_path):
    manifest, trust, _ = package
    monkeypatch.setenv("STACC_RSS_EXTENSION_PACKAGES", str(manifest))
    monkeypatch.setenv("STACC_RSS_TRUST_STORE", str(trust))
    monkeypatch.delenv("STACC_RSS_SCHEMAS", raising=False)
    monkeypatch.setitem(sys.modules, "stacc.server", ModuleType("stacc.server"))
    spec = importlib.util.spec_from_file_location("phase13_daemon", SDK.parent / "stacc_server.py")
    daemon = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(daemon)
    path = tmp_path / "robot.rss"
    path.write_text(SOURCE)
    from stacc.rss.model_check import check_source
    expected = check_source(SOURCE, file=str(path), extension_schemas=load_configured_schemas())
    assert expected["ok"]
    response = daemon.rss_model_check({"source": SOURCE, "file": str(path)})
    response.pop("execution")
    assert response == expected
    run = subprocess.run([sys.executable, "-m", "stacc.cli", "rss", "validate", str(path), "--json"],
                         env={**os.environ, "PYTHONPATH": str(SDK)}, capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    assert json.loads(run.stdout) == expected


def test_lock_detects_source_asset_and_extension_changes(package, tmp_path):
    manifest, trust, _ = package
    schemas = load_extension_package(manifest, load_trust_store(trust))
    (tmp_path / "parts.rss").write_text(
        'rss_version: "2.0"; component base_part { component_version: "1.0.0"; link base {} }')
    asset = tmp_path / "shell.stl"
    asset.write_bytes(b"original")
    source = tmp_path / "robot.rss"
    source.write_text('rss_version: "2.0"; robot r { use "parts.rss:base_part@^1.0.0"; '
                      'asset shell { path: "shell.stl"; } acme::distance lidar { range: 20mm; } }')
    snapshot = load_workspace_model(source, tmp_path, extension_schemas=schemas)
    lock = json.loads(json.dumps(workspace_lock(snapshot, source, tmp_path)))
    assert {f["path"] for f in lock["dependencies"]["files"]} == {"robot.rss", "parts.rss"}
    assert lock["extensions"][0]["package_provenance"]["publisher"] == "acme"
    restored = load_locked_workspace_model(source, tmp_path, lock, extension_schemas=schemas)
    assert restored.model.to_dict() == snapshot.model.to_dict()
    asset.write_bytes(b"modified")
    with pytest.raises(RSSModelError, match="does not match"):
        load_locked_workspace_model(source, tmp_path, lock, extension_schemas=schemas)
    asset.write_bytes(b"original")
    with pytest.raises(RSSError):
        load_locked_workspace_model(source, tmp_path, lock, extension_schemas=())
    (tmp_path / "parts.rss").write_text('rss_version: "2.0"; component base_part { link base {} }')
    with pytest.raises(RSSModelError, match="dependency lock"):
        load_locked_workspace_model(source, tmp_path, lock, extension_schemas=schemas)


def test_lock_cli_creates_exclusively_and_rejects_wrong_source(tmp_path):
    source = tmp_path / "robot.rss"
    source.write_text('rss_version: "2.0"; robot r { link base {} }')
    lock = tmp_path / "robot.lock"
    base = [sys.executable, "-m", "stacc.cli", "rss", "model-check", str(source), "--workspace", str(tmp_path)]
    def run(*args):
        return subprocess.run([*base, *map(str, args)], env={**os.environ, "PYTHONPATH": str(SDK)},
                              capture_output=True, text=True, timeout=30)
    assert run("--write-lock", lock).returncode == 0
    original = lock.read_bytes()
    assert run("--write-lock", lock).returncode != 0
    assert lock.read_bytes() == original
    assert run("--lock", lock).returncode == 0
    data = json.loads(original)
    data["source"] = "other.rss"
    lock.write_text(json.dumps(data))
    assert run("--lock", lock).returncode != 0


def test_component_conflicts_are_consistent_in_both_resolvers(tmp_path):
    (tmp_path / "parts.rss").write_text('rss_version: "2.0"; '
        'component a { component_version: "1.0.0"; mass: 1kg; } '
        'component b { mass: 2kg; }')
    path = tmp_path / "robot.rss"
    source = 'rss_version: "2.0"; robot r { link base { use "parts.rss:a"; use "parts.rss:b"; } }'
    path.write_text(source)
    for load in (lambda: validate_source(path.read_text(), file=str(path)),
                 lambda: load_workspace_model(path, tmp_path)):
        with pytest.raises(RSSModelError, match="supplied by both"):
            load()
    path.write_text(source.replace('use "parts.rss:b";', 'use "parts.rss:b"; mass: 3kg;'))
    assert validate_source(path.read_text(), file=str(path)).links[0].properties["mass"].magnitude == 3
    assert load_workspace_model(path, tmp_path).model.links[0].properties["mass"].magnitude == 3
    path.write_text(source.replace('use "parts.rss:a"; use "parts.rss:b";',
                                  'use "parts.rss:a@^1.0.0"; use "parts.rss:a@^2.0.0";'))
    for load in (lambda: validate_source(path.read_text(), file=str(path)),
                 lambda: load_workspace_model(path, tmp_path)):
        with pytest.raises(RSSModelError, match="does not satisfy"):
            load()
