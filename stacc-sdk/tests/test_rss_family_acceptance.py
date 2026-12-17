"""Representative RSS 2.0 language fixtures, independent of execution backends.

These fixtures cover selected features of each family. They do not establish
complete family ontology coverage or simulation/hardware support.
"""

import json
from pathlib import Path

import re
import unittest
from unittest.mock import patch

from stacc.rss import RSSModelError, RobotModel, build_model, parse

FIXTURES = Path(__file__).parent / "fixtures" / "rss_family_acceptance"
# Each expectation checks a first-class semantic category in addition to the
# complete serialized record. Names refer to the fixture's declared elements.
EXPECTATIONS = {
    "industrial": {"actuators": ("motor",)},
    "humanoid": {"mobility_systems": ("gait",), "sensors": ("torso_imu",)},
    "wheeled": {"mobility_systems": ("drive",)},
    "tracked": {"mobility_systems": ("drive",)},
    "legged": {"mobility_systems": ("drive",)},
    "aerial": {"mobility_systems": ("drive",)},
    "underwater": {"mobility_systems": ("drive",), "sensors": ("rangefinder",)},
    "surface_marine": {"mobility_systems": ("drive",), "sensors": ("navigation",)},
    "space": {"sensors": ("inspection",)},
    "collaborative": {"sensors": ("wrist",)},
    "medical": {"frames": ("tip",)},
    "service": {"mobility_systems": ("drive",), "sensors": ("head_camera",)},
    "agricultural": {"mobility_systems": ("drive",), "sensors": ("canopy",)},
    "autonomous_vehicle": {"mobility_systems": ("drive",), "sensors": ("forward_radar",)},
    "soft": {"soft_bodies": ("segment_body",), "materials": ("elastomer",)},
    "swarm": {"frames": ("peer_marker",), "sensors": ("local_camera",)},
    "modular": {"assemblies": ("cell",)},
    "micro_nano": {"soft_bodies": ("segment_body",), "materials": ("elastomer",)},
    "wearable": {"sensors": ("cuff_contact",)},
    "hybrid": {"mobility_systems": ("gait", "lift")},
}



class FamilyAcceptanceTests(unittest.TestCase):
    def test_family_model_round_trips_without_runtime_projection(self):
        def forbidden_projection(*args, **kwargs):
            self.fail("language validation attempted runtime projection")

        with patch("stacc.rss.compiler.compile_document", forbidden_projection), patch(
            "stacc.rss.compiler.compile_robot", forbidden_projection
        ):
            for family, expected in EXPECTATIONS.items():
                with self.subTest(family=family):
                    source = (FIXTURES / f"{family}.rss").read_text()
                    model = build_model(parse(source, source_name=f"{family}.rss"))
                    self.assertEqual(model.rss_version, "2.0")
                    self.assertTrue(model.links)
                    for category, names in expected.items():
                        self.assertEqual(tuple(element.name for element in getattr(model, category)), names)
                    record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
                    restored = RobotModel.from_dict(record)
                    self.assertEqual(restored.to_dict(), record)
                    self.assertEqual(restored.joints, model.joints)

    def test_family_rejects_dimensionally_invalid_mass(self):
        for family in EXPECTATIONS:
            with self.subTest(family=family):
                source = (FIXTURES / f"{family}.rss").read_text()
                invalid, count = re.subn(r"mass: [0-9]+(?:kg|mg)", "mass: 1s", source, count=1)
                self.assertEqual(count, 1)
                with self.assertRaisesRegex(RSSModelError, "incompatible physical units") as error:
                    build_model(parse(invalid, source_name=f"{family}.rss"))
                self.assertIsNotNone(error.exception.span)
                self.assertEqual(error.exception.span.source_name, f"{family}.rss")

    def test_family_rejects_broken_references_at_the_declaration(self):
        cases = (
            ("wheeled", "wheel_joints: [joint_1, joint_2]", "wheel_joints: [joint_1, missing]"),
            ("collaborative", "frame: tool;", "frame: missing;"),
            ("soft", "material: elastomer;", "material: missing;"),
            ("modular", "child: end_tool;", "child: missing;"),
        )
        for family, before, after in cases:
            with self.subTest(family=family):
                source = (FIXTURES / f"{family}.rss").read_text()
                self.assertIn(before, source)
                with self.assertRaises(RSSModelError) as error:
                    build_model(parse(source.replace(before, after), source_name=f"{family}.rss"))
                self.assertIn("missing", str(error.exception))
                self.assertIsNotNone(error.exception.span)
                self.assertEqual(error.exception.span.source_name, f"{family}.rss")

    def test_micro_scale_and_assembly_placement_survive_serialization(self):
        from stacc.rss.assembly_model import assembly_views
        from stacc.rss.soft_model import soft_body_views

        def restored(family):
            model = build_model(parse((FIXTURES / f"{family}.rss").read_text()))
            return RobotModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))

        body = soft_body_views(restored("micro_nano"))[0]
        self.assertAlmostEqual(body.segments[0].length.magnitude, 20e-6)
        self.assertAlmostEqual(body.segments[1].radius.magnitude, 3e-6)
        assembly = assembly_views(restored("modular"))[0]
        self.assertEqual(assembly.root, "carrier")
        self.assertEqual(assembly.mounts[0].child, "end_tool")
        self.assertAlmostEqual(assembly.mounts[0].origin[2].magnitude, 0.08)

    def test_fixture_inventory_matches_declared_families(self):
        self.assertEqual({path.stem for path in FIXTURES.glob("*.rss")}, set(EXPECTATIONS))


if __name__ == "__main__":
    unittest.main()
