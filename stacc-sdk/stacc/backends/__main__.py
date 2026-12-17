"""Inspect or generate offline RSS backend contracts."""
import argparse
import json
from pathlib import Path

from stacc.backends import (
    assess_backend, backend_manifest, backend_manifests, generate_ros2_interfaces, run_offline_acceptance,
    run_ros2_humble_acceptance, verify_acceptance_artifacts, verify_backend_registry, verify_ros2_runtime_acceptance,
)
from stacc.backends.acceptance import TARGETS, UNAVAILABLE_TARGETS, acceptance_targets
from stacc.backends.capabilities import FORMATS, ROS_INTERFACES
from stacc.rss import build_model, parse
from stacc.rss.errors import RSSError
from stacc.rss.extension_packages import read_strict_json
from stacc.converters.rss_compat import ros2_description


def _main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    targets = (*FORMATS, ROS_INTERFACES)
    manifest = commands.add_parser("manifest")
    manifest.add_argument("target", nargs="?", choices=targets)
    commands.add_parser("targets")
    assess = commands.add_parser("assess")
    assess.add_argument("target", choices=targets)
    assess.add_argument("file", type=Path)
    assess.add_argument("--robot")
    assess.add_argument("--workspace", type=Path)
    accept = commands.add_parser("accept")
    accept.add_argument("target", choices=(*TARGETS, *UNAVAILABLE_TARGETS))
    accept.add_argument("file", type=Path)
    accept.add_argument("--robot")
    accept.add_argument("--workspace", type=Path)
    accept.add_argument("--allow-lossy", action="store_true", help="approve only the reported projection")
    for name in ("ros2-interfaces", "ros2-description"):
        generate = commands.add_parser(name)
        generate.add_argument("file", type=Path)
        generate.add_argument("output", type=Path, help="new package directory")
        generate.add_argument("--robot")
        generate.add_argument("--package", required=True)
        generate.add_argument("--maintainer", required=True)
        generate.add_argument("--email", required=True)
        generate.add_argument("--license", required=True)
    registry = commands.add_parser("verify-registry")
    registry.add_argument("file", type=Path)
    runtime = commands.add_parser("accept-runtime", help="opt in to a local ROS 2 Humble build and launch")
    runtime.add_argument("file", type=Path)
    runtime.add_argument("--robot")
    runtime.add_argument("--timeout", type=float, default=120)
    for name in ("verify", "verify-runtime"):
        verify = commands.add_parser(name, help="verify offline evidence" if name == "verify" else
                                    "re-run the opt-in Humble launch before trusting runtime evidence")
        verify.add_argument("file", type=Path)
        verify.add_argument("record", type=Path)
        verify.add_argument("artifacts", type=Path)
        verify.add_argument("--robot")
        verify.add_argument("--workspace", type=Path)
        if name == "verify-runtime":
            verify.add_argument("--timeout", type=float, default=120)
        else:
            verify.add_argument("--allow-lossy", action="store_true", help="approve replay of a lossy projection")
    args = parser.parse_args()
    if args.command == "targets":
        result = acceptance_targets()
    elif args.command == "manifest":
        result = backend_manifest(args.target) if args.target else backend_manifests()
    elif args.command == "verify-registry":
        verify_backend_registry(read_strict_json(args.file.read_bytes()))
        result = {"status": "passed"}
    else:
        model = build_model(parse(args.file.read_text(), source_name=str(args.file)), robot_name=args.robot,
                            search_paths=[args.file.parent])
        if args.command == "assess":
            result = assess_backend(model, args.target, workspace=args.workspace or args.file.parent)
        elif args.command == "accept":
            result = run_offline_acceptance(model, args.target, workspace=args.workspace or args.file.parent,
                                            allow_lossy=args.allow_lossy)
        elif args.command == "accept-runtime":
            result = run_ros2_humble_acceptance(model, timeout=args.timeout)
        elif args.command in ("verify", "verify-runtime"):
            record = read_strict_json(args.record.read_bytes())
            if args.command == "verify":
                verify_acceptance_artifacts(model, record, args.artifacts, workspace=args.workspace or args.file.parent,
                                            allow_lossy=args.allow_lossy)
            else:
                verify_ros2_runtime_acceptance(model, record, args.artifacts, timeout=args.timeout)
            result = {"status": "passed"}
        else:
            options = dict(package_name=args.package, maintainer=args.maintainer,
                           email=args.email, license_id=args.license)
            if args.command == "ros2-interfaces":
                files, diagnostics = generate_ros2_interfaces(model, **options)
            else:
                files, report = ros2_description(model, **options)
                from dataclasses import asdict
                diagnostics = [asdict(d) for d in report.diagnostics]
            args.output.mkdir(parents=True, exist_ok=False)
            for name, content in files.items():
                path = args.output / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(content)
            result = {"output": str(args.output), "diagnostics": diagnostics}
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))
    if isinstance(result, dict) and result.get("status") in {"failed", "unsupported", "unverified"}:
        return 1
    return 0


def main():
    try:
        return _main()
    except (ValueError, OSError, KeyError, RSSError) as exc:
        print(json.dumps({"status": "failed", "error": str(exc)}, sort_keys=True))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
