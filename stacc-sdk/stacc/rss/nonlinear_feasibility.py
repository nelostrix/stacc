"""Bounded, local numerical feasibility for supported RSS geometric constraints.

A successful result is a checked witness. Failure to converge is never a
proof of global infeasibility.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Optional, Tuple, TYPE_CHECKING

import numpy as np

from stacc.rss.geometric_constraints import (
    DEFAULT_TOLERANCE, ConstraintResidual, GeometryTolerance, evaluate_geometric_constraints,
)
from stacc.rss.units import ANGLE, LENGTH, Quantity

if TYPE_CHECKING:
    from stacc.rss.model import RobotModel


@dataclass(frozen=True)
class FeasibilityOptions:
    tolerance: GeometryTolerance = DEFAULT_TOLERANCE
    max_variables: int = 32
    max_iterations: int = 100
    starts: int = 4
    difference_step: float = 1e-6
    step_tolerance: float = 1e-12
    relative_cost_tolerance: float = 1e-14
    length_scale: float = 1.0  # metres per scaled variable and residual
    angle_scale: float = 1.0   # radians per scaled variable and residual

    def __post_init__(self):
        if any(type(v) is not int or v < 1 for v in (self.max_variables, self.max_iterations, self.starts)):
            raise ValueError("solver budgets must be positive integers")
        if any(not math.isfinite(v) or v <= 0 for v in (
            self.difference_step, self.step_tolerance, self.relative_cost_tolerance,
            self.length_scale, self.angle_scale,
        )):
            raise ValueError("solver scales and tolerances must be finite and positive")


@dataclass(frozen=True)
class FeasibilityResult:
    status: str  # feasible, infeasible (fully fixed), or indeterminate
    coordinates: Mapping[str, tuple]
    residuals: Tuple[ConstraintResidual, ...]
    iterations: int
    reason: str
    jacobian_rank: Optional[int] = None


def solve_constraint_feasibility(model: "RobotModel", initial=None, locked=None, world_poses=None,
                                 options=FeasibilityOptions()) -> FeasibilityResult:
    """Search for a witness using bounded, damped least squares.

    Initial coordinates are guesses. Locked coordinates define the restricted
    problem and are never changed. All coordinates are dimensioned quantities.
    Nonconvergence, missing geometry, unsupported constraints and budget
    exhaustion yield indeterminate results. Infeasible is reserved for a
    fully locked problem with a known violated residual.
    """
    if model.rss_version != "2.0":
        return FeasibilityResult("indeterminate", {}, (), 0, "RSS 2.0 is required")
    from stacc.rss.kinematic_equations import analyze_kinematics
    analysis = analyze_kinematics(model)
    joints = {j.name: j for j in model.kinematics.joints}
    initial, locked = dict(initial or {}), dict(locked or {})
    if set(initial) & set(locked):
        raise ValueError("a joint cannot be both initial and locked")
    if (set(initial) | set(locked)) - set(joints):
        raise ValueError("coordinates reference unknown joints")
    for name, values in {**initial, **locked}.items():
        joint = joints[name]
        if not isinstance(values, (tuple, list)) or len(values) != len(joint.coordinates) or any(
            not isinstance(v, Quantity) or v.dimension != spec.dimension or not math.isfinite(v.magnitude)
            for v, spec in zip(values, joint.coordinates)
        ):
            raise ValueError(f"joint {name!r}: coordinates must match declared dimensions and count")
        if name in locked and not joint.within_limits(values):
            raise ValueError(f"locked joint {name!r}: coordinate outside limits")

    def scale(dimension):
        if dimension == LENGTH:
            return options.length_scale
        if dimension == ANGLE:
            return options.angle_scale
        raise ValueError("unsupported coordinate dimension")

    slots, lower, upper, seed = [], [], [], []
    fixed = {name: tuple(values) for name, values in locked.items()}
    for name, joint in joints.items():
        if name in locked:
            continue
        if not joint.coordinates:
            fixed[name] = ()
            continue
        for i, spec in enumerate(joint.coordinates):
            unit_scale = scale(spec.dimension)
            lo, hi = -math.inf, math.inf
            if joint.bounds:
                lo, hi = (q.magnitude / unit_scale for q in joint.bounds[i])
            guess = initial[name][i].magnitude / unit_scale if name in initial else 0.
            slots.append((name, i, spec.dimension, unit_scale))
            lower.append(lo)
            upper.append(hi)
            seed.append(max(lo, min(hi, guess)))
    if len(slots) > options.max_variables:
        return FeasibilityResult("indeterminate", fixed, (), 0, "variable budget exceeded")

    lo, hi, seed = np.array(lower), np.array(upper), np.array(seed)
    cycle_rank = sum(c.cycle_rank for c in analysis.components)

    def unpack(x):
        values = {name: list(q) for name, q in fixed.items()}
        for value, (name, i, dimension, unit_scale) in zip(x, slots):
            magnitude = float(value * unit_scale)
            # Undo scaling without nudging a boundary witness outside its interval.
            if joints[name].bounds:
                a, b = joints[name].bounds[i]
                magnitude = min(b.magnitude, max(a.magnitude, magnitude))
            values.setdefault(name, []).append(Quantity(magnitude, dimension))
        return {name: tuple(q) for name, q in values.items()}

    def evaluate(x):
        coordinates = unpack(x)
        vectors = []
        residuals = list(evaluate_geometric_constraints(
            model, coordinates, options.tolerance, world_poses=world_poses, _vectors=vectors, _analysis=analysis,
        ))
        missing = [r for r in residuals if r.kind == "joint_transform"]
        residuals = [r for r in residuals if r.kind != "joint_transform"]
        if world_poses and missing:
            residuals.extend(missing)
        known_cycles = sum(r.kind == "joint_loop" for r in residuals)
        if known_cycles < cycle_rank:
            residuals.append(ConstraintResidual("joint graph", "joint_loop", "indeterminate",
                                                reason="one or more cycle transforms unavailable"))
        vector = np.array([v/options.length_scale for p, _ in vectors for v in p] +
                          [v/options.angle_scale for _, r in vectors for v in r], dtype=float)
        return coordinates, tuple(residuals), vector

    def complete(residuals):
        return all(r.status == "satisfied" for r in residuals)

    def norm_cost(v):
        return float(np.dot(v, v) / 2)

    best = None
    iterations = 0
    rank = None
    for attempt in range(options.starts if len(slots) else 1):
        if attempt == 0:
            x = seed.copy()
        else:
            # Deterministic perturbations help escape symmetric singular seeds.
            perturbation = np.array([0.35 * math.sin((i+1)*(attempt+1)*1.61803398875)
                                     for i in range(len(slots))])
            x = np.clip(seed + perturbation, lo, hi)
        damping = 1e-3
        coordinates, residuals, vector = evaluate(x)
        cost = norm_cost(vector)
        for _ in range(options.max_iterations + 1):
            if best is None or cost < best[0] or (complete(residuals) and not complete(best[2])):
                best = (cost, coordinates, residuals, rank)
            if complete(residuals):
                return FeasibilityResult("feasible", coordinates, residuals, iterations,
                                        "all supported residuals within tolerance", rank)
            if not len(slots) or _ == options.max_iterations or not len(vector):
                break
            iterations += 1
            jacobian = np.zeros((len(vector), len(slots)))
            valid = True
            for i in range(len(slots)):
                h = options.difference_step * max(1., abs(x[i]))
                plus, minus = x.copy(), x.copy()
                plus[i], minus[i] = min(hi[i], x[i]+h), max(lo[i], x[i]-h)
                if plus[i] == minus[i]:
                    continue
                _, _, vp = evaluate(plus)
                _, _, vm = evaluate(minus)
                if len(vp) != len(vector) or len(vm) != len(vector):
                    valid = False
                    break
                jacobian[:, i] = (vp-vm) / (plus[i]-minus[i])
            if not valid or not np.all(np.isfinite(jacobian)):
                break
            rank = int(np.linalg.matrix_rank(jacobian, tol=1e-10))
            diagonal = np.maximum(np.linalg.norm(jacobian, axis=0), 1.)
            augmented = np.vstack((jacobian, math.sqrt(damping)*np.diag(diagonal)))
            rhs = np.concatenate((-vector, np.zeros(len(slots))))
            try:
                step = np.linalg.lstsq(augmented, rhs, rcond=1e-12)[0]
            except np.linalg.LinAlgError:
                break
            candidate = np.clip(x + step, lo, hi)
            actual_step = float(np.linalg.norm(candidate-x))
            if actual_step <= options.step_tolerance * (1 + float(np.linalg.norm(x))):
                break
            next_coordinates, next_residuals, next_vector = evaluate(candidate)
            if len(next_vector) != len(vector):
                damping *= 10
                if damping > 1e12:
                    break
                continue
            next_cost = norm_cost(next_vector)
            if next_cost < cost:
                improvement = cost - next_cost
                x, coordinates, residuals, vector, cost = candidate, next_coordinates, next_residuals, next_vector, next_cost
                damping = max(1e-12, damping / 3)
                if improvement <= options.relative_cost_tolerance * max(cost, 1e-30):
                    if best is None or cost < best[0]:
                        best = (cost, coordinates, residuals, rank)
                    break
            else:
                damping *= 10
                if damping > 1e12:
                    break
    _, coordinates, residuals, rank = best
    if not len(slots) and all(r.status != "indeterminate" for r in residuals):
        return FeasibilityResult("infeasible", coordinates, residuals, iterations,
                                 "fully fixed coordinates violate constraints", rank)
    unknown = any(r.status == "indeterminate" for r in residuals)
    reason = "unsupported or unavailable geometry" if unknown else "local search did not converge"
    return FeasibilityResult("indeterminate", coordinates, residuals, iterations, reason, rank)
