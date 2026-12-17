"""CLI handlers for read-only RSS previews and explicitly requested writes."""

import json
import os
from pathlib import Path
import stat
import tempfile

from stacc.rss.errors import RSSError
from stacc.rss.model_check import check_source
from stacc.rss.tooling import format_source, preview_migration
from stacc.rss.validation import validation_diagnostic


def _read(path):
    # Preserve newline spelling for source offsets and diffs.
    with path.open("r", encoding="utf-8", newline="") as stream:
        return stream.read()


def _replace_with_backup(path, original, candidate):
    if path.is_symlink() or not path.is_file():
        raise ValueError("in-place writes require a regular non-symlink file")
    if _read(path) != original:
        raise ValueError("source changed during review; no files were changed")
    backup = path.with_name(path.name + ".bak")
    # Backups may contain private design data. Create them exclusively with
    # owner-only permissions, regardless of the process umask.
    fd = os.open(backup, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8", newline="") as stream:
        stream.write(original)
        stream.flush()
        os.fsync(stream.fileno())
    if _read(path) != original:
        raise ValueError("source changed during review; backup retained")
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", newline="",
                                         dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(candidate)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.chmod(stat.S_IMODE(path.stat().st_mode))
        if _read(path) != original:
            raise ValueError("source changed during review; backup retained")
        os.replace(temporary, path)
    finally:
        if temporary and temporary.exists():
            temporary.unlink()
    return backup


def run_tooling(args):
    """Return a process exit code. Preview is the default for migration."""
    try:
        path = Path(args.file)
        source = _read(path)
        from stacc.rss.schema_config import load_configured_schemas
        try:
            schemas = load_configured_schemas(getattr(args, "schema", None) or ())
        except (RSSError, ValueError, OSError) as error:
            result = {"ok": False, "kind": "configuration", "diagnostics": [{
                "severity": "error", "code": "RSS-SCHEMA-CONFIG", "category": "tooling",
                "message": f"RSS schema configuration failed: {error}",
            }]}
            print(json.dumps(result))
            return 1
        if args.rss_action == "compatibility":
            from stacc.rss.compatibility import compatibility_source
            result = compatibility_source(source, file=str(path.resolve()), robot_name=args.robot,
                                          search_paths=args.rss_path or (), extension_schemas=schemas)
            if args.json:
                print(json.dumps(result, allow_nan=False))
            elif not result["ok"]:
                for diagnostic in result["diagnostics"]:
                    print(json.dumps(diagnostic))
            else:
                for backend in result["backends"]:
                    print(f"{backend['name']}: {backend['status']}")
                    for diagnostic in backend["diagnostics"]:
                        print(f"  {diagnostic['message']}")
            return 0 if result["ok"] else 1
        if args.rss_action == "validate":
            result = check_source(source, file=str(path.resolve()), robot_name=args.robot,
                                  search_paths=args.rss_path or (), extension_schemas=schemas)
            if args.json:
                print(json.dumps(result, allow_nan=False))
            elif result["ok"]:
                print(f"RSS {result['model']['rss_version']} model valid: {result['model']['name']}")
            else:
                for diagnostic in result["diagnostics"]:
                    print(json.dumps(diagnostic))
            return 0 if result["ok"] else 1
        if args.rss_action == "format":
            formatted = format_source(source, file=str(path.resolve()))
            if args.check:
                return 0 if formatted == source else 1
            if args.write:
                if formatted != source:
                    _replace_with_backup(path, source, formatted)
            else:
                print(formatted, end="")
            return 0
        units = {}
        for item in args.unit or []:
            field, separator, unit = item.partition("=")
            if not separator or not field or field in units:
                raise ValueError("--unit requires a unique FIELD=UNIT")
            units[field] = unit
        preview = preview_migration(source, file=str(path.resolve()), units=units, extension_schemas=schemas,
                                    search_paths=getattr(args, "rss_path", None) or ())
        # Apply before emitting output so --json always produces one JSON
        # document, including when a backup or source-change check fails.
        backup = None
        if args.apply and preview.ready:
            backup = _replace_with_backup(path, source, preview.candidate)
        if args.json:
            result = preview.to_dict(str(path))
            if backup is not None:
                result.update(applied=True, backup=str(backup))
            print(json.dumps(result, allow_nan=False))
        else:
            print(preview.diff(str(path)), end="")
            if backup is not None:
                print(f"Applied migration. Original saved to {backup}")
            for note in preview.notes:
                print(f"Note: {note}")
            for diagnostic in preview.diagnostics:
                print(json.dumps(diagnostic))
        return 0 if preview.ready else 1
    except (RSSError, OSError, ValueError) as error:
        print(json.dumps(validation_diagnostic(error)))
        return 1
