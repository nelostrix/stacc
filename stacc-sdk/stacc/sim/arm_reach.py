"""Position-only reach for one fixed RSS arm. No device or active runtime writes."""
from __future__ import annotations

import hashlib
import math
import time

import numpy as np

SITE = "rss_flange"
TOLERANCE_M = 0.005
DURATION_S = 2.0
RAMP_S = 1.0
HOLD_S = 0.1
PROFILES = {"pd": (120.0, 25.0), "bias_pd": (120.0, 25.0)}


def target_xyz(raw):
    if (not isinstance(raw, list) or len(raw) != 3
            or any(type(v) not in (int, float) or not -1e6 <= v <= 1e6 for v in raw)):
        raise ValueError("Expected three finite world coordinates in metres")
    return np.array(raw, dtype=float)


def solve(model, target, initial):
    """Return joint positions in MuJoCo order. Use scratch state for all iterations."""
    import mujoco as mj

    if (model.njnt != model.nq or model.nq != model.nv or not 1 <= model.nq <= 16
            or not np.all(model.jnt_type == mj.mjtJoint.mjJNT_HINGE)
            or not np.all(model.jnt_limited) or not np.isfinite(model.jnt_range).all()):
        raise ValueError("Reach requires a fixed RSS arm with up to 16 bounded revolute joints")
    data = mj.MjData(model)
    site = data.site(SITE)
    jac = np.empty((3, model.nv))
    low, high = model.jnt_range.T
    best = (math.inf, None)
    iterations = 0
    # Straight arms can start at a singularity. A second, bent seed gives
    # vertical targets a usable gradient. Leave unrelated joint axes alone.
    seeds = [np.array(initial, dtype=float)]
    axes = set()
    body = model.site_bodyid[site.id]
    while body:
        if model.body_jntnum[body]:
            axes.add(int(model.body_jntadr[body]))
        body = model.body_parentid[body]
    if len(axes) >= 3:
        bent = seeds[0].copy()
        bent[sorted(axes)[1:3]] += [-0.4, 0.8]
        seeds.append(bent)
    for seed in seeds:
        data.qpos[:] = np.clip(seed, low, high)
        for _ in range(100):
            iterations += 1
            mj.mj_fwdPosition(model, data)
            delta = target - site.xpos
            error = float(np.linalg.norm(delta))
            if error < best[0]:
                best = error, data.qpos.copy()
            if error <= 0.0001:
                return best[1], error, iterations
            mj.mj_jacSite(model, data, jac, None, site.id)
            step = jac.T @ np.linalg.solve(jac @ jac.T + 0.02**2 * np.eye(3), delta)
            if np.linalg.norm(step) < 1e-10:
                break
            data.qpos[:] = np.clip(data.qpos + np.clip(step, -0.25, 0.25), low, high)
    return best[1], best[0], iterations


def _trial(model, target, q, velocity_limits, profile):
    import mujoco as mj

    kp, kd = PROFILES[profile]
    dt = float(model.opt.timestep)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    # The exporter emits one joint actuator per hinge in tree order.
    if model.nu != model.nq or not np.array_equal(model.actuator_trnid[:, 0], np.arange(model.nq)):
        raise ValueError("Unsupported actuator mapping")
    model.actuator_gainprm[:, 0] = kp
    model.actuator_biasprm[:, :3] = [0, -kp, -kd]
    site = data.site(SITE)
    settled_since = None
    violations = set()
    peak_speed = peak_effort = 0.0
    samples = []
    low, high = model.jnt_range.T
    for i in range(1, round(DURATION_S / dt) + 1):
        u = min(1.0, i * dt / RAMP_S)
        data.ctrl[:] = q * (u * u * (3 - 2 * u))
        if profile == "bias_pd":
            # Add bias torque through the same force-limited actuators.
            data.ctrl[:] += data.qfrc_bias / kp
        mj.mj_step(model, data)
        if (not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all()
                or np.any(data.warning.number) or abs(data.time - i * dt) > 1e-7):
            raise RuntimeError("MuJoCo reported unstable integration")
        peak_speed = max(peak_speed, float(np.max(np.abs(data.qvel))))
        peak_effort = max(peak_effort, float(np.max(np.abs(data.actuator_force))))
        if np.any(data.qpos < low) or np.any(data.qpos > high):
            violations.add("position")
        if np.any(np.abs(data.qvel) > velocity_limits):
            violations.add("velocity")
        # The fixed base and first link share a plane. Roundoff at that
        # interface (~1e-17 m) is not penetration.
        if data.ncon and np.any(data.contact.dist < -1e-9):
            violations.add("penetration")
        if i % 10 == 0:
            # mj_step integrates qpos after updating site_xpos.
            mj.mj_fwdPosition(model, data)
            error = float(np.linalg.norm(site.xpos - target))
            if error > TOLERANCE_M:
                settled_since = None
            elif settled_since is None:
                settled_since = i * dt
            if i % 100 == 0:
                samples.append([i * dt, *site.xpos.tolist()])
    held = settled_since is not None and settled_since <= DURATION_S - HOLD_S + 1e-9
    return {
        "profile": profile, "kp": kp, "kd": kd, "achieved_m": site.xpos.tolist(),
        "error_m": error, "settled_s": settled_since if held else None,
        "peak_speed_rad_s": peak_speed, "peak_effort_nm": peak_effort,
        "violations": sorted(violations), "trace_txyz": samples,
    }


def evaluate(xml, limits, target):
    """Simulate both candidates from rest. Neither changes the live model."""
    import mujoco as mj

    start = time.perf_counter()
    model = mj.MjModel.from_xml_string(xml)
    if abs(model.opt.timestep - 0.001) > 1e-10:
        raise ValueError("Arm evaluation requires a 1 ms simulation step")
    speeds = np.array([limits[model.joint(i).name] for i in range(model.njnt)])
    if not np.isfinite(speeds).all() or np.any(speeds <= 0):
        raise ValueError("Arm evaluation requires positive finite joint speed limits")
    q, residual, iterations = solve(model, target, model.qpos0)
    solved = q is not None and residual <= 0.001
    trials = [_trial(model, target, q, speeds, profile) for profile in PROFILES] if solved else []
    return {
        "schema": "stacc.reach.v1", "mode": "simulation", "engine": "mujoco",
        "engine_version": mj.__version__, "mjcf_sha256": hashlib.sha256(xml.encode()).hexdigest(),
        "target_m": target.tolist(), "frame": "world", "site": SITE,
        "tolerance_m": TOLERANCE_M, "hold_s": HOLD_S, "duration_s": DURATION_S,
        "ramp_s": RAMP_S, "step_s": model.opt.timestep, "ik_solved": solved,
        "ik_error_m": residual, "iterations": iterations, "trials": trials,
        "elapsed_ms": round(1000 * (time.perf_counter() - start), 2),
    }
