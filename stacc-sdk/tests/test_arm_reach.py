"""Independent checks of the RSS flange, solver and measured servo tracking."""
from pathlib import Path

import numpy as np
import pytest

from stacc.rss import compile_document, parse
from stacc.server import StaccRuntime
from stacc.sim.arm_reach import evaluate, solve, target_xyz
from stacc.sim.mjcf_builder import robot_to_mjcf

ARM = (Path(__file__).parents[1] / "examples/arm_6dof.rss").read_text()


@pytest.mark.parametrize("target", [[True, 0, 0], [0, float("nan"), 0], [1, 2], ["0", 0, 0], None])
def test_invalid_coordinates(target):
    with pytest.raises(ValueError):
        target_xyz(target)


def test_no_ambiguous_automatic_site():
    for text in (
        "robot both { arm left {} arm right {} }",
        "robot rover { chassis {shape: differential-drive;} arm main {} }",
        "robot empty { body {} }",
    ):
        assert not hasattr(compile_document(parse(text)), "rss_arm_tip")


@pytest.mark.parametrize("reach", [600, 900])
def test_rss_flange_follows_arm_geometry_and_leaves_gripper_alone(reach):
    pytest.importorskip("mujoco")
    robot = compile_document(parse(ARM.replace("900mm", f"{reach}mm")))
    runtime = StaccRuntime(robot)
    try:
        runtime.step_once()
        assert runtime.end_effector_pose()["z"] == pytest.approx(0.1 + reach / 1000)
        backend = runtime.engine._physics_backend
        initial = backend.data.qpos.copy()
        initial[-1] = 0.2
        solution, error, _ = solve(backend.model, np.array([0.2, 0.1, 0.5]), initial)
        assert error < 0.001
        assert solution[-1] == pytest.approx(initial[-1])
        assert runtime.engine.state.step == 1
    finally:
        runtime.stop()


def test_simulated_error_is_measured_and_limit_violation_recorded():
    pytest.importorskip("mujoco")
    robot = compile_document(parse(ARM))
    xml = robot_to_mjcf(robot, StaccRuntime(robot).config)
    limits = {joint.name: 0.001 for joint in robot.joints}
    report = evaluate(xml, limits, np.array([0.35, 0.15, 0.7]))
    assert report["ik_solved"]
    for trial in report["trials"]:
        assert "velocity" in trial["violations"]
        assert trial["trace_txyz"][-1][1:] == trial["achieved_m"]
        assert trial["error_m"] == pytest.approx(
            np.linalg.norm(np.array(trial["achieved_m"]) - report["target_m"])
        )
    assert report["trials"][0]["error_m"] > report["tolerance_m"]
    assert report["trials"][1]["error_m"] < report["tolerance_m"]
