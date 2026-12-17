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


def test_rir_round_trip_keeps_the_flange_and_the_base():
    import json
    from stacc.core.rir import robot_to_rir, rir_from_dict

    robot = compile_document(parse(ARM))
    model = json.loads(json.dumps(robot_to_rir(robot)))
    restored = rir_from_dict(model)
    assert restored.rss_arm_tip == robot.rss_arm_tip
    assert restored.spawn_height == robot.spawn_height == pytest.approx(0.05)
    assert robot_to_mjcf(restored, StaccRuntime(restored).config) == robot_to_mjcf(robot, StaccRuntime(robot).config)
    for invalid in ({"spawn_height_m": -1}, {"rss_flange": {"link": "missing", "offset_z_m": 0.2}}):
        with pytest.raises(ValueError):
            rir_from_dict({**model, **invalid})


def test_simulated_load_and_collision_leave_source_model_unchanged():
    pytest.importorskip("mujoco")
    robot = compile_document(parse(ARM))
    xml = robot_to_mjcf(robot, StaccRuntime(robot).config)
    limits = {joint.name: joint.max_velocity for joint in robot.joints}
    target = np.array([0.35, 0.15, 0.7])
    empty = evaluate(xml, limits, target)
    loaded = evaluate(xml, limits, target, {"payload_kg": 0.5})
    blocked = evaluate(xml, limits, target, {"payload_kg": 0, "obstacle": {
        "center_m": target.tolist(), "size_m": [0.1] * 3,
    }})
    assert "conditions" not in empty
    assert len({r["mjcf_sha256"] for r in [empty, loaded, blocked]}) == 3
    assert loaded["trials"][0]["error_m"] > empty["trials"][0]["error_m"]
    assert all("obstacle" in t["violations"] for t in blocked["trials"])
    assert evaluate(xml, limits, target)["trials"] == empty["trials"]


@pytest.mark.parametrize("conditions", [
    {}, {"payload_kg": True}, {"payload_kg": 0}, {"payload_kg": 101},
    {"payload_kg": float("nan")}, {"payload_kg": 1, "other": 2},
    {"payload_kg": 0, "obstacle": {"center_m": [0] * 3, "size_m": [0, 1, 1]}},
])
def test_rejects_malformed_conditions(conditions):
    from stacc.sim.arm_reach import apply_conditions
    with pytest.raises(ValueError):
        apply_conditions("<mujoco/>", conditions)


def test_review_poses_reproduce_world_samples_in_mujoco():
    mj = pytest.importorskip("mujoco")
    robot = compile_document(parse(ARM))
    xml = robot_to_mjcf(robot, StaccRuntime(robot).config)
    limits = {joint.name: joint.max_velocity for joint in robot.joints}
    target = np.array([0.35, 0.15, 0.7])
    report = evaluate(xml, limits, target, include_motion=True)
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    motion = report["motion"]
    assert motion["joints"] == [model.joint(i).name for i in range(model.njnt)]
    for trial in report["trials"]:
        poses = motion[trial["profile"]]
        assert len(poses) == 21 and poses[0] == model.qpos0.tolist()
        for pose, sample in zip(poses[1:], trial["trace_txyz"]):
            data.qpos[:] = pose
            mj.mj_fwdPosition(model, data)
            assert data.site("rss_flange").xpos.tolist() == pytest.approx(sample[1:])
    assert "motion" not in evaluate(xml, limits, target)
    assert "motion" not in evaluate(xml, limits, np.array([3, 0, 0]), include_motion=True)
