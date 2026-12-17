"""JSON-ready RSS validation results for tooling and services."""

from pathlib import Path
from typing import Any, Dict, Optional, Sequence, Union

from stacc.rss.errors import RSSError
from stacc.rss.model import ExtensionSchema
from stacc.rss.validation import source_diagnostics, validate_source


def check_source(
    source: str,
    *,
    file: Optional[str] = None,
    robot_name: Optional[str] = None,
    search_paths: Sequence[Union[str, Path]] = (),
    extension_schemas: Sequence[ExtensionSchema] = (),
) -> Dict[str, Any]:
    """Validate source without compiling a runtime robot or selecting a backend.

    Successful results contain the complete serialized semantic model.
    Embedded source positions refer to the host file.
    """
    if not isinstance(source, str) or not source.strip():
        return {"ok": False, "diagnostics": [{
            "severity": "error", "code": "RSS-INPUT", "message": "RSS source is required",
        }]}
    try:
        model = validate_source(
            source, file=file, robot_name=robot_name, search_paths=search_paths,
            extension_schemas=extension_schemas,
        )
        return {"ok": True, "model": model.to_dict(), "diagnostics": []}
    except (RSSError, ValueError, OSError) as error:
        return {"ok": False, "diagnostics": source_diagnostics(error, source, file)}
