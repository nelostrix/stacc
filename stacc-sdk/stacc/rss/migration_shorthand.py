"""Lossless migration of the explicit-link primitive shorthand.

Only self-contained, fully dimensioned primitives are rewritten. Other legacy
constructs remain for the migration validator to flag for manual review.
"""

import math

from stacc.core.link import Inertia
from stacc.rss.ast_nodes import NumberValue
from stacc.rss.parser import parse
from stacc.rss.units import LENGTH, MASS, quantity


def expand_link_primitives(source, *, file=None):
    """Expand self-contained primitives, returning candidate, count and migrated roots."""
    document = parse(source, source_name=file)
    lines = source.splitlines(keepends=True)

    def offset(line, col):
        return sum(map(len, lines[:line - 1])) + col - 1

    def scalar(value, dimension):
        if not isinstance(value, NumberValue) or not value.unit:
            raise ValueError("explicit units required")
        q = quantity(value.value, value.unit)
        if q.dimension != dimension or not math.isfinite(q.magnitude) or q.magnitude <= 0:
            raise ValueError("positive dimensioned value required")
        return q.magnitude

    edits = []
    count = 0

    def visit(block, root_candidate=False):
        nonlocal count
        p = block.properties
        eligible = ((block.name == "link" and block.label) or
                    (root_candidate and block.name in {"body", "chassis"} and not block.label and not block.children))
        if (eligible and not block.uses and not block.var_decls
                and not block.selector and all(c.name == "inertia" for c in block.children)
                and set(p) <= {"mass", "shape", "dimensions", "radius", "length"}
                and {"mass", "shape"} <= set(p)):
            shape = p["shape"]
            try:
                fields = {"box": ("dimensions",), "sphere": ("radius",), "cylinder": ("radius", "length")}.get(shape)
                if not fields or set(p) != {"mass", "shape", *fields}:
                    raise ValueError("unsupported shorthand")
                mass = scalar(p["mass"], MASS)
                if shape == "box":
                    dimensions = p["dimensions"]
                    if not isinstance(dimensions, list) or len(dimensions) != 3:
                        raise ValueError("three dimensions required")
                    inertia = Inertia.from_box(mass, *(scalar(v, LENGTH) for v in dimensions))
                elif shape == "sphere":
                    inertia = Inertia.from_sphere(mass, scalar(p["radius"], LENGTH))
                else:
                    inertia = Inertia.from_cylinder(mass, scalar(p["radius"], LENGTH), scalar(p["length"], LENGTH))
                fragments = []
                ranges = []
                for key in ("shape", *fields):
                    span = block.property_spans[key]
                    start, end = offset(span.start_line, span.start_col), offset(span.end_line, span.end_col)
                    text = source[start:end]
                    if "//" in text or "\n" in text:
                        raise ValueError("multiline or commented property")
                    fragments.append(text)
                    ranges.append((start, end))
                geometry = " ".join(fragments)
                additions = f" visual {{ {geometry} }} collision {{ {geometry} }}"
                if not block.children:
                    tensor = " ".join(f"{k}: {v:.17g}kgm2;" for k, v in inertia.to_dict().items())
                    additions += f" inertia {{ {tensor} }}"
                span = block.span
                closing = offset(span.end_line, span.end_col) - 1
                if source[closing:closing + 1] != "}":
                    raise ValueError("missing closing brace")
                edits.extend((start, end, "") for start, end in ranges)
                edits.append((closing, closing, additions + " "))
                if root_candidate:
                    start = offset(span.start_line, span.start_col)
                    edits.append((start, start + len(block.name), "link base"))
                count += 1
                return True
            except (ValueError, KeyError, TypeError, OverflowError):
                pass
        for child in block.children:
            visit(child)
        return False

    for definition in document.components.values():
        visit(definition.block)
    roots = set()
    for robot in document.robots:
        block = robot.block
        # A single stationary primitive has no limb mounts, styles or inherited
        # defaults to reinterpret. More complex chassis remain manual.
        if (not block.properties and not block.uses and not block.var_decls and len(block.children) == 1
                and block.children[0].name in {"body", "chassis"}):
            if visit(block.children[0], root_candidate=True):
                closing = offset(block.span.end_line, block.span.end_col) - 1
                edits.append((closing, closing, " base: fixed; "))
                roots.add(robot.name)
                continue
        visit(block)
    for start, end, replacement in sorted(edits, reverse=True):
        source = source[:start] + replacement + source[end:]
    return source, count, roots
