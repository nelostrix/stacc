"""Version policy shared by RSS consumers. Parsing remains version neutral."""

from stacc.rss.errors import RSSRuntimeVersionError, RSSVersionError

LEGACY_VERSION = "1.0"
MODEL_VERSION = "2.0"
MODEL_VERSIONS = frozenset((LEGACY_VERSION, MODEL_VERSION))
RUNTIME_VERSION = LEGACY_VERSION


def effective_version(version):
    """Unversioned documents retain RSS 1.0 semantics."""
    return LEGACY_VERSION if version is None else version


def require_model_version(version, span=None):
    resolved = effective_version(version)
    if resolved not in MODEL_VERSIONS:
        raise RSSVersionError(
            f"unsupported RSS version '{resolved}'; supported model versions: 1.0, 2.0", span=span
        )
    return resolved


def require_runtime_version(version, span=None):
    resolved = effective_version(version)
    if resolved not in MODEL_VERSIONS:
        require_model_version(version, span)
    if resolved != RUNTIME_VERSION:
        raise RSSRuntimeVersionError(
            f"unsupported RSS version '{resolved}' for runtime compilation; supported version: {RUNTIME_VERSION}",
            backend="stacc-runtime", span=span,
        )
    return resolved


def require_matching_version(version, expected, *, span=None, context="imported component"):
    resolved = effective_version(version)
    if resolved != expected:
        raise RSSVersionError(
            f"RSS version '{resolved}' in {context} does not match the importing document's version '{expected}'",
            span=span,
        )
    return resolved
