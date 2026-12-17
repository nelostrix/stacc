"""Versioned, offline RSS backend contracts. No hardware drivers are loaded."""
from stacc.backends.capabilities import assess_backend, backend_manifest, backend_manifests
from stacc.backends.ros2_interfaces import generate_ros2_interfaces
from stacc.backends.acceptance import acceptance_targets, offline_targets, run_offline_acceptance, verify_acceptance_record
from stacc.backends.ros2_validation import validate_ros2_package
from stacc.backends.evidence import (
    verify_acceptance_artifacts, verify_artifact_digests, verify_backend_manifest, verify_backend_registry,
)
from stacc.backends.ros2_runtime import run_ros2_humble_acceptance, verify_ros2_runtime_acceptance

__all__ = ["assess_backend", "backend_manifest", "backend_manifests",
           "generate_ros2_interfaces", "offline_targets", "acceptance_targets", "run_offline_acceptance",
           "validate_ros2_package", "verify_acceptance_record", "verify_acceptance_artifacts",
           "verify_artifact_digests", "verify_backend_manifest", "verify_backend_registry",
           "run_ros2_humble_acceptance", "verify_ros2_runtime_acceptance"]
