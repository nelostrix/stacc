"""Topological checks for explicitly declared RSS joint loops.

These checks establish graph connectivity only. They do not solve geometric
closure or establish dynamic or execution feasibility.
"""
from __future__ import annotations

from collections import Counter, defaultdict
from typing import Iterable, Tuple


def closed_joint_cycle_error(edges: Iterable[Tuple[str, str, str]]) -> str | None:
    """Return an error unless the named edges form one undirected cycle.

    Edge direction and declaration order do not affect connectivity. Two
    distinct joints between the same two links form a valid multigraph cycle.
    References must already have been resolved by the caller.
    """
    edges = list(edges)
    if len(edges) < 2:
        return "requires at least two joints"
    names = [name for name, _, _ in edges]
    if len(set(names)) != len(names):
        return "cannot repeat a joint"
    if any(parent == child for _, parent, child in edges):
        return "a joint cannot connect a link to itself"
    degree = Counter()
    neighbors = defaultdict(set)
    for _, parent, child in edges:
        degree[parent] += 1
        degree[child] += 1
        neighbors[parent].add(child)
        neighbors[child].add(parent)
    if any(count != 2 for count in degree.values()):
        return "joints must form a closed cycle with degree two at each link"
    visited = set()
    pending = [next(iter(degree))]
    while pending:
        link = pending.pop()
        if link in visited:
            continue
        visited.add(link)
        pending.extend(neighbors[link] - visited)
    if len(visited) != len(degree):
        return "joints must form one connected cycle"
    return None
