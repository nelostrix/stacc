"""One-shot comparison of an offline NIL estimate with private MuJoCo trials.

Only the original caller supplies the target. A response contains no command.
"""
import hashlib
import json
import math
import re
import time
import uuid

from stacc.core.rir import rir_from_dict
from stacc.rss.arm_exchange import export_experiment
from stacc.sim.arm_reach import evaluate, target_xyz


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _error_mm(value):
    return type(value) in (float, int) and math.isfinite(value) and 0 <= value <= 10000


def check_target(source, data, target, active, request, *, cancelled=lambda: False, clock=time.monotonic):
    """Bind an estimate to one local review revision, new target and experiment.

    request(observation, timeout_s) must enforce the provided transport timeout.
    No external MJCF or code is loaded from the evidence directory.
    """
    import mujoco

    xyz = target_xyz(target)
    run = json.loads(data)
    first = run["rows"][0]
    if (run["schema"] != "nelo.arm-pilot.v2" or run["plan"]["schema"] != "nelo.arm-plan.v1"
            or run["passed"] is not True or run["rss_sha256"] != _sha(source.encode())
            or first["engine_version"] != mujoco.__version__ or first["mode"] != "simulation"
            or first["engine"] != "mujoco" or "conditions" in run["plan"]):
        raise ValueError("Expected an unchanged, unloaded MuJoCo experiment")
    if any(math.dist(xyz, row["target_m"]) < 1e-6 for row in run["rows"]):
        raise ValueError("Use a new target outside the training and evaluation rows")
    pair = export_experiment(source)
    xml = pair["mjcf"]
    if _sha(xml.encode()) != first["mjcf_sha256"]:
        raise ValueError("The physics model changed")
    robot = rir_from_dict(json.loads(pair["rir"]))
    if (type(active.get("version")) is not int or active["version"] < 1
            or type(active.get("revision")) is not int or active["revision"] < 1
            or not re.fullmatch("[a-f0-9]{64}", str(active.get("digest")))):
        raise ValueError("Select a reviewed model first")
    started = clock()
    task = dict(schema="stacc.arm-observation.v1", task_id=uuid.uuid4().hex,
                capability="estimate_pd_error", scope="offline-simulation", frame="world",
                target_m=xyz.tolist(), profile="pd", model_id=run["model_id"], engine_version=mujoco.__version__,
                mjcf_sha256=first["mjcf_sha256"], dataset_sha256=_sha(data), artifact_sha256=active["digest"],
                version=active["version"], revision=active["revision"], timeout_ms=5000)
    record = {"schema": "stacc.arm-check.v1", "observation": task, "started_utc_s": time.time(),
              "rss_sha256": run["rss_sha256"]}

    def finish(reason, **fields):
        return {**record, "status": reason, "elapsed_ms": round((clock() - started) * 1000, 2), **fields}

    if cancelled():
        return finish("cancelled")
    try:
        reply = request(dict(task, target_m=list(task["target_m"])), task["timeout_ms"] / 1000)
    except TimeoutError:
        return finish("timeout")
    except (OSError, RuntimeError):
        return finish("advisor_unavailable")
    if cancelled():
        return finish("cancelled")
    if (clock() - started) * 1000 >= task["timeout_ms"]:
        return finish("timeout")
    expected = {**task, "schema": "nil.arm-estimate.v1"}
    measurements = {"estimated_error_mm", "held_out_mae_mm"}
    if (type(reply) is not dict or set(reply) != set(expected) | measurements
            or any(type(reply[k]) is not type(v) or reply[k] != v for k, v in expected.items())
            or any(type(x) not in (int, float) for x in reply["target_m"])
            or not all(_error_mm(reply[key]) for key in measurements)):
        return finish("invalid_estimate")

    record["estimate"] = reply
    result = evaluate(xml, {joint.name: joint.max_velocity for joint in robot.joints}, xyz)
    if cancelled():
        return finish("cancelled")
    if not result["ik_solved"]:
        return finish("no_solution", simulation=result)
    actual = result["trials"][0]["error_m"] * 1000
    return finish("compared", simulation=result, observed_error_mm=actual,
                  absolute_difference_mm=abs(actual - reply["estimated_error_mm"]))
