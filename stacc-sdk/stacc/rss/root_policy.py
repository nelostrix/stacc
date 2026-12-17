"""Minimum structural-root policy for RSS 2.0 models."""

from stacc.rss.errors import RSSModelError


def validate_structural_root(model):
    """Require a named physical structure or an explicit assembly member.

    General kinematic graphs may have multiple roots or cycles. This check
    establishes a structural anchor without imposing a rooted-tree backend.
    """
    if model.rss_version != "2.0":
        return
    if any(item.name for item in (*model.links, *model.soft_bodies)):
        return
    for assembly in model.assemblies:
        if assembly.kind in {"assembly", "robot_assembly"} and assembly.name and any(
            c.kind == "assembly_member" and c.name for c in assembly.children
        ):
            return
    raise RSSModelError(
        f"robot {model.name!r} requires a named link, soft body, or assembly member",
        code="RSS-ROOT", span=model.source_span,
    )
