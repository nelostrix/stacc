"""Reproducible offline acceptance records for named adapter targets."""
from __future__ import annotations

from dataclasses import asdict
import hashlib
import math

from stacc.backends.capabilities import PROFILE_VERSION, assess_backend, model_digest
from stacc.backends.ros2_interfaces import generate_ros2_interfaces
from stacc.backends.ros2_validation import validate_ros2_package, _configure_generated_cmake
from stacc.converters.rss_compat import (
    export_exchange, export_model, import_exchange, project_model, read_exported, ros2_description,
)

# Names and versions identify these offline contracts only.
TARGETS = {
    "ros2-interfaces-offline": ("1.1.0", "ros2-interfaces"),
    "ros2-description-offline": ("1.1.0", "ros2"),
    "urdf-exchange-offline": ("1.1.0", "urdf"),
    "sdf-exchange-offline": ("1.1.0", "sdf"),
    "mjcf-fixed-tree-offline": ("1.1.0", "mjcf"),
    "usd-scene-offline": ("1.1.0", "usd"),
    "mujoco-model-load-offline": ("4.1.0", "mjcf"),
    "ros2-interfaces-cmake-offline": ("1.0.0", "ros2-interfaces"),
    "ros2-description-cmake-offline": ("1.0.0", "ros2"),
}

# These entries are descriptive only. No runtime or hardware is opened.
UNAVAILABLE_TARGETS = {
    "ros2-humble-runtime": ("humble", "ros2", "runtime", "unverified",
                            "ROS 2 Humble runtime acceptance has not been run"),
    "ros2-control-hardware": ("unspecified", "ros2", "hardware", "unsupported",
                               "No hardware plugin or device acceptance is provided"),
}


class TargetUnavailable(Exception):
    """A required offline tool or pinned version is unavailable."""


def offline_targets():
    """List the versioned offline acceptance contracts."""
    return [{"target": name, "target_version": version, "adapter": adapter,
             "adapter_version": PROFILE_VERSION,
             "scope": ("pinned-model-load" if name == "mujoco-model-load-offline" else
                       "offline-cmake-stub" if "cmake" in name else "offline-exchange"),
             "verification": "requires_evidence",
             "hardware_acceptance": "unverified"}
            for name, (version, adapter) in TARGETS.items()]


def acceptance_targets():
    """List executable offline contracts and explicitly unavailable targets."""
    return offline_targets() + [
        {"target": name, "target_version": version, "adapter": adapter,
         "adapter_version": PROFILE_VERSION, "scope": scope, "verification": status,
         "reason": reason, "hardware_acceptance": "unverified"}
        for name, (version, adapter, scope, status, reason) in UNAVAILABLE_TARGETS.items()]


def _same(a, b):
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same(a[k], b[k]) for k in a)
    if isinstance(a, (tuple, list)) and isinstance(b, (tuple, list)):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    if isinstance(a, float) and isinstance(b, (float, int)):
        return math.isclose(a, b, rel_tol=1e-10, abs_tol=1e-12)
    return a == b


def run_offline_acceptance(model, target, *, target_version=None, workspace=None, allow_lossy=False):
    """Run the named target's offline checks and return a JSON-ready record.

    A passing record covers only this model, adapter version and offline target.
    """
    if type(allow_lossy) is not bool:
        raise ValueError("allow_lossy must be a boolean")
    if target in UNAVAILABLE_TARGETS:
        version, adapter, scope, status, reason = UNAVAILABLE_TARGETS[target]
        if target_version is not None and target_version != version:
            raise ValueError(f"unknown offline target/version {target!r} {target_version!r}")
        return {"schema": "rss-target-acceptance/2.0", "target": target, "target_version": version,
                "adapter": adapter, "adapter_version": PROFILE_VERSION, "model_sha256": model_digest(model),
                "scope": scope, "status": status, "verification": status, "checks": [],
                "diagnostics": [{"code": "RSS-TARGET-UNAVAILABLE", "severity": "error", "path": target,
                                 "message": reason, "file": None, "line": None, "col": None}],
                "runtime": {}, "artifacts_sha256": {}, "hardware_acceptance": "unverified"}
    if target not in TARGETS or target_version is not None and TARGETS[target][0] != target_version:
        raise ValueError(f"unknown offline target/version {target!r} {target_version!r}")
    target_version = TARGETS[target][0]
    adapter = TARGETS[target][1]
    report = assess_backend(model, adapter, workspace=workspace)
    checks, artifacts, runtime, extra_diagnostics = [], {}, {}, []
    unavailable = []

    def check(name, fn):
        try:
            value = fn()
            if value is False:
                raise ValueError("check returned false")
            checks.append({"name": name, "passed": True})
            return value
        except (ImportError, FileNotFoundError, TargetUnavailable) as exc:
            unavailable.append(str(exc))
            checks.append({"name": name, "passed": False, "detail": str(exc)})
            return None
        except Exception as exc:
            checks.append({"name": name, "passed": False, "detail": str(exc)})
            return None

    def verify_ros2(files, kind):
        validation = validate_ros2_package(files, model, kind=kind)
        extra_diagnostics.extend(validation["diagnostics"])
        return validation["status"] == "passed"

    check("adapter_assessment", lambda: report["status"] != "unsupported")
    # ROS message schemas make no model projection. Their warnings describe
    # the lack of runtime execution within an explicitly schema-only contract.
    projection = report["status"] == "conditional" and adapter != "ros2-interfaces"
    if projection:
        check("explicit_loss_approval", lambda: allow_lossy)
        if not allow_lossy:
            extra_diagnostics.append({
                "code": "RSS-LOSS-APPROVAL", "severity": "error", "path": target,
                "message": "Review the listed losses before approving a projection with --allow-lossy",
                "file": None, "line": None, "col": None,
            })
    if all(c["passed"] for c in checks):
        if adapter == "ros2-interfaces":
            files = check("generate_interface_package", lambda: generate_ros2_interfaces(
                model, package_name="offline_interfaces", maintainer="Offline acceptance",
                email="offline@example.com", license_id="Apache-2.0"))
            if files:
                files, diagnostics = files
                artifacts.update(files)
                check("verify_interface_contract", lambda: verify_ros2(files, "interfaces"))
                if "cmake" in target:
                    check("configure_with_ament_rosidl_stubs", lambda: runtime.update(cmake=_configure_generated_cmake(files)))
        elif target == "mujoco-model-load-offline":
            def load_mujoco():
                import mujoco
                if mujoco.__version__ != target_version:
                    raise TargetUnavailable(f"MuJoCo {target_version} required, found {mujoco.__version__}")
                runtime["mujoco"] = mujoco.__version__
                xml, _ = export_model(model, "mjcf", workspace=workspace, allow_lossy=allow_lossy)
                loaded = mujoco.MjModel.from_xml_string(xml)
                if loaded.nbody < 2:
                    raise ValueError("MuJoCo model contains no robot body")
                artifacts["description.xml"] = xml
                return loaded
            loaded = check("load_pinned_mujoco_model", load_mujoco)
            if loaded is not None:
                def verify_mujoco_fields():
                    from stacc.backends.mujoco_validation import validate_mujoco_model
                    projected, _ = project_model(model, "mjcf", workspace=workspace, allow_lossy=allow_lossy)
                    return validate_mujoco_model(loaded, projected)
                check("verify_compiled_mujoco_fields", verify_mujoco_fields)
        elif adapter == "ros2":
            result = check("generate_description_package", lambda: ros2_description(
                model, package_name="offline_description", maintainer="Offline acceptance",
                email="offline@example.com", license_id="Apache-2.0", allow_lossy=allow_lossy))
            if result:
                artifacts.update(result[0])
                check("verify_description_and_launch", lambda: verify_ros2(result[0], "description"))
                if "cmake" in target:
                    check("configure_with_ament_stubs", lambda: runtime.update(cmake=_configure_generated_cmake(result[0])))
        elif adapter in {"urdf", "sdf"}:
            result = check("export_description", lambda: export_exchange(model, adapter))
            if result:
                xml, _ = result
                artifacts["description.xml"] = xml
                def exchange_round_trip():
                    restored = import_exchange(xml, adapter)
                    exported, _ = export_exchange(restored, adapter)
                    return xml == exported
                check("exchange_round_trip", exchange_round_trip)
        else:
            result = check("export_description", lambda: export_model(model, adapter, workspace=workspace, allow_lossy=allow_lossy))
            if result:
                xml, _ = result
                artifacts["description.xml"] = xml
                def round_trip():
                    projected, _ = project_model(model, adapter, workspace=workspace, allow_lossy=allow_lossy)
                    restored = read_exported(xml, adapter, workspace=workspace)
                    return _same(asdict(projected), asdict(restored))
                check("exchange_round_trip", round_trip)
                if target == "usd-scene-offline":
                    def openusd_version():
                        from pxr import Sdf, Usd, UsdPhysics
                        runtime["openusd"] = ".".join(map(str, Usd.GetVersion()))
                        if runtime["openusd"] != "0.26.11":
                            raise TargetUnavailable(f"OpenUSD 0.26.11 required, found {runtime['openusd']}")
                        layer = Sdf.Layer.CreateAnonymous(".usda")
                        if not layer.ImportFromString(xml):
                            raise ValueError("invalid USD layer")
                        stage = Usd.Stage.Open(layer)
                        parsed = UsdPhysics.UsdPhysicsLoadStageFromPrimRange(stage, [Sdf.Path("/Robot")])
                        if not parsed or not all(d.isValid for _, descs in parsed.values() for d in descs):
                            raise ValueError("invalid USD physics descriptors")
                        return stage
                    stage = check("identify_openusd_bindings", openusd_version)
                    if stage is not None:
                        def verify_usd_fields():
                            from stacc.backends.usd_validation import validate_usd_stage
                            projected, _ = project_model(model, "usd", workspace=workspace, allow_lossy=allow_lossy)
                            return validate_usd_stage(stage, projected)
                        check("verify_authored_usd_fields", verify_usd_fields)
    return {
        "schema": "rss-target-acceptance/2.0", "target": target, "target_version": target_version,
        "adapter": adapter, "adapter_version": PROFILE_VERSION,
        "model_sha256": model_digest(model), "scope": "offline-projection" if projection else "offline",
        **({"loss_approved": allow_lossy, "full_model_verification": "unverified"} if projection else {}),
        "status": ("unsupported" if report["status"] == "unsupported" and not any(
            d["code"] == "RSS-ADAPTER-DEPENDENCY" for d in report["diagnostics"]) else
            "unverified" if unavailable or any(d["code"] == "RSS-ADAPTER-DEPENDENCY" for d in report["diagnostics"]) else
            "passed" if checks and all(c["passed"] for c in checks) else "failed"),
        "verification": ("verified" if checks and all(c["passed"] for c in checks) else
                         "unsupported" if report["status"] == "unsupported" and not any(
                             d["code"] == "RSS-ADAPTER-DEPENDENCY" for d in report["diagnostics"]) else "unverified"),
        "checks": checks, "diagnostics": report["diagnostics"] + extra_diagnostics, "runtime": runtime,
        "artifacts_sha256": {name: hashlib.sha256(content.encode()).hexdigest()
                             for name, content in sorted(artifacts.items())},
        "hardware_acceptance": "unverified",
    }


def verify_acceptance_record(model, record, *, workspace=None, allow_lossy=False):
    """Replay a record against this model and toolchain before trusting its claims."""
    if not isinstance(record, dict) or record.get("schema") != "rss-target-acceptance/2.0":
        raise ValueError("unsupported acceptance record schema")
    if record.get("target") not in TARGETS or record.get("verification") != "verified":
        raise ValueError("only verified offline records can be replayed")
    if record.get("model_sha256") != model_digest(model):
        raise ValueError("acceptance record belongs to a different model")
    from stacc.rss.extension_packages import canonical_json
    replay = run_offline_acceptance(model, record["target"], target_version=record.get("target_version"),
                                    workspace=workspace, allow_lossy=allow_lossy)
    if canonical_json(replay) != canonical_json(record) or replay["status"] != "passed":
        raise ValueError("acceptance record differs from current offline evidence")
    return True
