import hashlib
import json
from pathlib import Path

import pytest

from stacc.rss.arm_exchange import export_experiment
from stacc.sim import arm_check

ARM = (Path(__file__).parents[1] / "examples/arm_6dof.rss").read_text()
ACTIVE = {"version": 1, "revision": 2, "digest": "f" * 64}
TARGET = [.30, 0, .60]


def digest(value):
    return hashlib.sha256(value.encode()).hexdigest()


@pytest.fixture
def data():
    mj = pytest.importorskip("mujoco")
    row = {"engine": "mujoco", "engine_version": mj.__version__, "mode": "simulation",
           "mjcf_sha256": digest(export_experiment(ARM)["mjcf"]), "target_m": [.4, 0, .55]}
    return json.dumps({"schema": "nelo.arm-pilot.v2", "plan": {"schema": "nelo.arm-plan.v1"},
                       "passed": True, "model_id": "b" * 64, "rss_sha256": digest(ARM), "rows": [row]}).encode()


def estimate(task, timeout):
    assert timeout == 5
    return dict(task, schema="nil.arm-estimate.v1", estimated_error_mm=86, held_out_mae_mm=1)


def test_checks_against_fresh_private_trials(data):
    result = arm_check.check_target(ARM, data, TARGET, ACTIVE, estimate)
    assert result["status"] == "compared"
    assert result["simulation"]["target_m"] == TARGET
    assert result["observed_error_mm"] == result["simulation"]["trials"][0]["error_m"] * 1000
    assert result["absolute_difference_mm"] == abs(86 - result["observed_error_mm"])
    for source, target in [(ARM, [.4, 0, .55]), (ARM + " ", TARGET)]:
        with pytest.raises(ValueError):
            arm_check.check_target(source, data, target, ACTIVE, estimate)


@pytest.fixture
def no_trials(monkeypatch):
    monkeypatch.setattr(arm_check, "evaluate", lambda *a: pytest.fail("Unexpected simulation"))


@pytest.mark.parametrize("changes", [
    {"scope": "hardware"}, {"frame": "tool"}, {"profile": "bias_pd"}, {"task_id": "stale"},
    {"model_id": "c" * 64}, {"revision": 1}, {"artifact_sha256": "c" * 64},
    {"dataset_sha256": "d" * 64}, {"mjcf_sha256": "e" * 64}, {"version": True},
    {"target_m": [0.2, 0, 0.5]}, {"target_m": [0.3, False, 0.6]},
    {"estimated_error_mm": float("nan")}, {"estimated_error_mm": -1},
    {"held_out_mae_mm": 10001}, {"command": "ignored"},
])
def test_bad_responses_never_start_trials(data, no_trials, changes):
    def malformed(task, timeout):
        return {**estimate(task, timeout), **changes}

    assert arm_check.check_target(ARM, data, TARGET, ACTIVE, malformed)["status"] == "invalid_estimate"


def test_crash_timeout_replay_and_cancellation(data, no_trials):
    def fail(task, timeout):
        raise ConnectionError

    def timeout(task, timeout):
        raise TimeoutError

    run = lambda request, **kw: arm_check.check_target(ARM, data, TARGET, ACTIVE, request, **kw)
    assert run(fail)["status"] == "advisor_unavailable"
    assert run(timeout)["status"] == "timeout"
    assert run(estimate, cancelled=lambda: True)["status"] == "cancelled"
    clock = iter([0, 5, 5])
    assert run(estimate, clock=lambda: next(clock))["status"] == "timeout"
    cancel = iter([False, True])
    results = []

    def capture(task, timeout):
        results.append(estimate(task, timeout))
        return results[0]

    assert run(capture, cancelled=lambda: next(cancel))["status"] == "cancelled"
    assert run(capture)["status"] == "invalid_estimate"
