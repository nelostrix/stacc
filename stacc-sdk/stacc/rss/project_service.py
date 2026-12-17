"""JSON boundary for workspace-scoped RSS project validation."""

from pathlib import Path

from stacc.rss.project_assembly import load_project, load_locked_project, project_lock
from stacc.rss.schema_config import load_configured_schemas
from stacc.rss.errors import RSSError
from stacc.rss.validation import validation_diagnostic


def check_project_request(request):
    """Validate a project on disk without selecting or loading a runtime."""
    if (not isinstance(request, dict)
            or not isinstance(request.get("workspace"), str) or not request["workspace"].strip()
            or not isinstance(request.get("path"), str) or not request["path"].strip()
            or (request.get("project") is not None and not isinstance(request["project"], str))):
        return {"ok": False, "diagnostics": [{
            "severity": "error", "code": "RSS-INPUT",
            "message": "workspace and path are required, and project must be text when supplied",
        }], "execution": "not_evaluated"}
    if not Path(request["workspace"]).is_absolute():
        return {"ok": False, "diagnostics": [{
            "severity": "error", "code": "RSS-INPUT", "message": "workspace must be an absolute path",
        }], "execution": "not_evaluated"}
    try:
        schemas = load_configured_schemas()
    except (ValueError, OSError, RSSError) as exc:
        return {"ok": False, "kind": "configuration", "diagnostics": [{
            "severity": "error", "code": "RSS-SCHEMA-CONFIG", "category": "tooling",
            "message": f"RSS schema configuration failed: {exc}",
        }], "execution": "not_evaluated"}
    try:
        path, workspace = request["path"], request["workspace"]
        options = {"project_name": request.get("project"), "extension_schemas": schemas}
        if "lock" in request:
            project = load_locked_project(path, workspace, request["lock"], **options)
        else:
            project = load_project(path, workspace, **options)
        return {"ok": True, "project": project.to_dict(), "diagnostics": [], "execution": "not_evaluated",
                "lock": project_lock(project, path, workspace), "lock_verified": "lock" in request}
    except Exception as exc:
        diagnostic = validation_diagnostic(exc)
        return {"ok": False, "diagnostics": [diagnostic], "execution": "not_evaluated"}
