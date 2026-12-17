from pathlib import Path

import pytest

from stacc.converters.urdf_mjcf_usd import ModelTranspiler
from stacc.core.rir import rir_from_dict
from stacc.core.urdf_parser import load_urdf_string
from stacc.rss.arm_exchange import exchange

SOURCE = (Path(__file__).parents[1] / "examples/arm_6dof.rss").read_text()


def test_arm_project_keeps_offsets_and_metadata():
    pair = exchange(SOURCE)
    model = load_urdf_string(pair["urdf"])
    assert model.get_connection_offset("base", "arm_main_1") == [0, 0, 0.05]
    assert model.get_connection_offset("arm_main_1", "arm_main_2") == [0, 0, 0.15]
    assert pair["rir"]["rss_flange"] == {"link": "arm_main_6", "offset_z_m": 0.15}
    assert pair["rir"]["spawn_height_m"] == 0.05
    assert exchange(SOURCE.replace("900mm", "1.2m"))["rir"]["rss_flange"]["offset_z_m"] == pytest.approx(0.2)


def test_urdf_link_poses_survive_interchange():
    rir = exchange(SOURCE)["rir"]
    link = rir["links"]["base"]
    link["origin"] = [0, 0, 0.1, 0.2, 0.3, 0.4]
    link["visual"]["origin"] = [0.04, 0, 0.05, 1, 2, 3]
    link["collision"]["origin"] = [0.05, 0, 0.04, 3, 2, 1]
    robot = load_urdf_string(ModelTranspiler.robot_to_urdf(rir_from_dict(rir)))
    base = next(item for item in robot.links if item.name == "base")
    assert base.origin == link["origin"]
    assert base.visual.origin == link["visual"]["origin"]
    assert base.collision.origin == link["collision"]["origin"]


def test_bad_export_fails_independent_parse(monkeypatch):
    original = ModelTranspiler.robot_to_urdf
    monkeypatch.setattr(ModelTranspiler, "robot_to_urdf",
                        lambda robot: original(robot).replace("0.0 0.0 0.05", "0.0 0.0 0.0"))
    with pytest.raises(ValueError, match="URDF round trip"):
        exchange(SOURCE)


@pytest.mark.parametrize("original, replacement", [
    ("900mm", "0mm"), ("900mm", "900kg"), ("900mm", "900"),
    ("joints: 6", "joints: 6.5"), ("joints: 6", "joints: 16"),
    ("shape: box", "shape: mesh"), ("body {", 'body { use "other.rss:thing";'),
    ("arm main", "wheel main"), ("actuator: servo", "actutor: servo"),
])
def test_refuse_incomplete_or_unsupported_arms(original, replacement):
    with pytest.raises(ValueError):
        exchange(SOURCE.replace(original, replacement))
