"""Assess declared backend profiles without loading a simulator or hardware."""

from pathlib import Path
import hashlib

from stacc.rss.errors import RSSError
from stacc.rss.validation import source_diagnostics, validate_source


DESCRIPTION_FORMATS = ("urdf", "sdf", "mjcf", "usd")


def _review_digest(report):
    from stacc.rss.extension_packages import canonical_json
    return hashlib.sha256(canonical_json(report)).hexdigest()


def export_source(source, target, *, file=None, robot_name=None, extension_schemas=(),
                  allow_lossy=False, reviewed=None):
    """Return a single strict description in memory. Never writes files or loads a runtime."""
    from stacc.backends.capabilities import assess_backend
    from stacc.converters.rss_compat import ConversionError, export_exchange, export_model

    def blocked(code, message, diagnostics=()):
        return {"ok": False, "execution": "not_evaluated",
                "diagnostics": [*diagnostics, {"severity": "error", "code": code, "message": message}]}

    if (target not in DESCRIPTION_FORMATS or not isinstance(source, str) or not source.strip()
            or type(allow_lossy) is not bool or any(
                v is not None and not isinstance(v, str) for v in (file, robot_name, reviewed))):
        return blocked("RSS-INPUT", "Provide source, a description format and a boolean loss decision")
    try:
        model = validate_source(source, file=file, robot_name=robot_name, extension_schemas=extension_schemas)
    except (RSSError, ValueError, OSError) as error:
        return {"ok": False, "execution": "not_evaluated", "diagnostics": source_diagnostics(error, source, file)}
    try:
        workspace = Path(file).resolve().parent if file else None
        report = assess_backend(model, target, workspace=workspace)
        if reviewed is not None and _review_digest(report) != reviewed:
            return blocked("RSS-STALE-REVIEW", "Source or adapter assessment changed. Review compatibility again.")
        if report["status"] == "unsupported":
            return {"ok": False, "execution": "not_evaluated", "diagnostics": report["diagnostics"]}
        if report["status"] == "conditional" and not allow_lossy:
            return blocked("RSS-LOSS-APPROVAL", "Review the limitations before approving this projection",
                           report["diagnostics"])
        if target in {"urdf", "sdf"}:
            text, _ = export_exchange(model, target)
        else:
            text, _ = export_model(model, target, workspace=workspace, allow_lossy=allow_lossy)
        return {"ok": True, "execution": "not_evaluated", "format": target, "text": text,
                "sha256": hashlib.sha256(text.encode("utf-8")).hexdigest(),
                "review": _review_digest(report), "verification": "unverified",
                "projection": report["status"] == "conditional", "diagnostics": report["diagnostics"]}
    except (ConversionError, ImportError, OSError, RSSError, ValueError) as exc:
        return blocked("RSS-BACKEND-UNSUPPORTED", str(exc))


def compatibility_source(source, *, file=None, robot_name=None, search_paths=(), extension_schemas=(), workspace=None):
    """Validate once, then assess exchange profiles independently of execution."""
    try:
        if not isinstance(source, str) or not source.strip():
            from stacc.rss.model_check import check_source
            return check_source(source)
        model = validate_source(source, file=file, robot_name=robot_name, search_paths=search_paths,
                                extension_schemas=extension_schemas)
    except (RSSError, ValueError, OSError) as error:
        return {"ok": False, "diagnostics": source_diagnostics(error, source, file)}

    from stacc.backends.capabilities import FORMATS, ROS_INTERFACES, assess_backend

    # Restrict local asset verification to the source directory unless the
    # caller explicitly supplies a workspace.
    if workspace is None and file:
        workspace = Path(file).resolve().parent
    backends = []
    for name in (*FORMATS, ROS_INTERFACES):
        try:
            report = assess_backend(model, name, workspace=workspace)
            diagnostics = []
            for item in report["diagnostics"]:
                d = dict(item)
                d["category"] = "backend_unsupported" if d["severity"] == "error" else "backend_limitation"
                d["backend"] = name
                diagnostics.append(d)
            status = {"unsupported": "unsupported", "conditional": "limited",
                      "compatible": "profile_compatible"}[report["status"]]
            if any(d["code"] == "RSS-ADAPTER-DEPENDENCY" for d in diagnostics):
                status = "unavailable"
            backends.append({"name": name, "status": status, "diagnostics": diagnostics,
                             "review": _review_digest(report),
                             "adapter_version": report["adapter_version"], "scope": report["scope"],
                             "verification": report["verification"]})
        except (ImportError, ValueError, TypeError) as error:
            backends.append({"name": name, "status": "unavailable", "diagnostics": [{
                "severity": "error", "code": "RSS-BACKEND-ASSESSMENT",
                "category": "backend_unavailable", "backend": name, "message": str(error),
            }]})
    legacy = model.rss_version == "1.0"
    backends.append({"name": "stacc-runtime", "status": "unchecked" if legacy else "unsupported",
                     "diagnostics": [] if legacy else [{
                         "severity": "error", "code": "RSS-BACKEND-UNSUPPORTED",
                         "category": "backend_unsupported", "backend": "stacc-runtime",
                         "message": "The legacy runtime compiler accepts RSS 1.0 only.",
                     }]})
    backends.append({"name": "hardware", "status": "unverified", "diagnostics": []})
    return {"ok": True, "rss_version": model.rss_version, "robot": model.name,
            "diagnostics": [], "backends": backends, "execution": "not_evaluated"}
