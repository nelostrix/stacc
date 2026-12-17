"""Optional, static RSS 2.0 environments and task descriptions.

Goals describe poses in the environment frame. They do not command a robot.
"""
from __future__ import annotations

from dataclasses import dataclass

from stacc.rss.domain_fields import fail, fields, number, reference, text, vector
from stacc.rss.errors import RSSModelError
from stacc.rss.units import ANGLE, LENGTH, TIME, Quantity


@dataclass(frozen=True)
class WorkspaceBounds:
    minimum: tuple
    maximum: tuple


@dataclass(frozen=True)
class Obstacle:
    name: str
    shape: str
    origin: tuple
    dimensions: tuple


@dataclass(frozen=True)
class Environment:
    name: str
    frame: str
    workspace: WorkspaceBounds | None
    obstacles: tuple[Obstacle, ...]


@dataclass(frozen=True)
class InitialJointState:
    name: str
    joint: str
    position: Quantity | tuple[Quantity, ...]


@dataclass(frozen=True)
class FrameGoal:
    name: str
    frame: str
    origin: tuple
    position_tolerance: Quantity
    angle_tolerance: Quantity


@dataclass(frozen=True)
class Task:
    name: str
    environment: str
    timeout: Quantity | None
    initial_states: tuple[InitialJointState, ...]
    goals: tuple[FrameGoal, ...]


def _pose(element, key="origin"):
    values = element.properties.get(key)
    if not isinstance(values, tuple) or len(values) != 6 or any(
        not isinstance(v, Quantity) or v.dimension != (LENGTH if i < 3 else ANGLE)
        for i, v in enumerate(values)
    ):
        fail(element, f"{element.kind} {key} requires three lengths and three angles", key)
    return values


def scenario_views(model) -> tuple[tuple[Environment, ...], tuple[Task, ...]]:
    try:
        return _scenario_views(model)
    except RSSModelError as error:
        if error.code != "RSS-MODEL":
            raise
        raise RSSModelError(error.message, span=error.span, code="RSS-SCENARIO") from error


def _scenario_views(model):
    if model.rss_version != "2.0":
        return (), ()
    from stacc.rss.model import _symbol_or_text

    frames = {"world"} | {f.name for f in model.frames} | {l.name for l in model.links}
    joints = {j.name: j for j in model.kinematics.joints} if any(e.kind == "task" for e in model.elements) else {}
    environments, tasks = [], []
    env_names, task_names = set(), set()
    for element in model.elements:
        if element.kind != "environment":
            continue
        if not element.name or element.name in env_names:
            fail(element, "environment requires a unique name")
        env_names.add(element.name)
        fields(element, {"frame", "description"})
        frame = reference(element, "frame", frames)
        bounds, obstacles, names = None, [], set()
        for child in element.children:
            if child.children:
                fail(child, f"{child.kind} cannot contain child blocks")
            if child.kind == "workspace":
                if bounds is not None:
                    fail(child, "environment permits one workspace")
                fields(child, {"minimum", "maximum"})
                lo, hi = vector(child, "minimum", LENGTH, 3), vector(child, "maximum", LENGTH, 3)
                if any(a.magnitude >= b.magnitude for a, b in zip(lo, hi)):
                    fail(child, "workspace minimum must be below maximum", "maximum")
                bounds = WorkspaceBounds(lo, hi)
            elif child.kind == "obstacle":
                if not child.name or child.name in names:
                    fail(child, "obstacle requires a unique name")
                names.add(child.name)
                shape = text(child, "shape", ("box", "sphere"))
                fields(child, {"shape", "origin", "dimensions"} if shape == "box" else
                       {"shape", "origin", "radius"})
                if shape == "box":
                    dims = vector(child, "dimensions", LENGTH, 3)
                    if any(v.magnitude <= 0 for v in dims):
                        fail(child, "obstacle dimensions must be positive", "dimensions")
                else:
                    dims = (number(child, "radius", LENGTH, positive=True),)
                obstacles.append(Obstacle(child.name, shape, _pose(child), dims))
            else:
                fail(child, f"unexpected {child.kind} in environment")
        environments.append(Environment(element.name, frame, bounds, tuple(obstacles)))

    for element in model.elements:
        if element.kind != "task":
            continue
        if not element.name or element.name in task_names:
            fail(element, "task requires a unique name")
        task_names.add(element.name)
        fields(element, {"environment", "timeout", "description"})
        environment = reference(element, "environment", env_names)
        timeout = number(element, "timeout", TIME, positive=True) if "timeout" in element.properties else None
        initial, goals, names, initialized = [], [], set(), set()
        for child in element.children:
            if not child.name or child.name in names or child.children:
                fail(child, "task entries require unique names and no children")
            names.add(child.name)
            if child.kind == "initial_joint_state":
                fields(child, {"joint", "position"})
                joint = reference(child, "joint", joints)
                view = joints[joint]
                if not view.coordinates:
                    fail(child, "initial_joint_state requires a joint with known motion", "joint")
                if joint in initialized:
                    fail(child, "duplicate initial joint state", "joint")
                initialized.add(joint)
                if len(view.coordinates) == 1:
                    position = number(child, "position", view.coordinates[0].dimension)
                    values = (position,)
                else:
                    values = position = child.properties.get("position")
                    if not isinstance(values, tuple) or len(values) != len(view.coordinates) or any(
                        not isinstance(q, Quantity) or q.dimension != spec.dimension
                        for q, spec in zip(values, view.coordinates)
                    ):
                        fail(child, "initial position must match joint coordinate count and units", "position")
                if not view.within_limits(values):
                    fail(child, "initial joint position is outside joint limits", "position")
                initial.append(InitialJointState(child.name, joint, position))
            elif child.kind == "frame_goal":
                fields(child, {"frame", "origin", "position_tolerance", "angle_tolerance"})
                goal_frame = reference(child, "frame", frames - {"world"})
                origin = _pose(child)
                workspace = next(e.workspace for e in environments if e.name == environment)
                if workspace and any(not lo.magnitude <= p.magnitude <= hi.magnitude
                                     for lo, p, hi in zip(workspace.minimum, origin[:3], workspace.maximum)):
                    fail(child, "frame_goal origin is outside environment workspace", "origin")
                goals.append(FrameGoal(child.name, goal_frame, origin,
                                       number(child, "position_tolerance", LENGTH, positive=True),
                                       number(child, "angle_tolerance", ANGLE, positive=True)))
            else:
                fail(child, f"unexpected {child.kind} in task")
        if not goals:
            fail(element, "task requires at least one frame_goal")
        tasks.append(Task(element.name, environment, timeout, tuple(initial), tuple(goals)))
    return tuple(environments), tuple(tasks)
