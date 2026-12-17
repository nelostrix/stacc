"""Language-level acceptance for a closed four-bar graph.

This checks graph preservation and declared references. It does not establish
geometric closure, dynamics, simulator support, or hardware support.
"""
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from stacc.rss import RobotModel, RSSCompileError, RSSModelError, build_model, compile_document, parse


FIXTURE = Path(__file__).parent / "fixtures" / "rss_closed_four_bar.rss"


class ClosedFourBarAcceptance(unittest.TestCase):
    def setUp(self):
        self.source = FIXTURE.read_text(encoding="utf-8")

    def test_closed_graph_round_trip_without_runtime_projection(self):
        with patch("stacc.rss.compiler.compile_document", side_effect=AssertionError("runtime projection")):
            model = build_model(parse(self.source, source_name=str(FIXTURE)))
            record = json.loads(json.dumps(model.to_dict(), allow_nan=False))
            restored = RobotModel.from_dict(record)
        self.assertEqual(restored.to_dict(), record)
        self.assertEqual(restored.rss_version, "2.0")
        self.assertEqual(
            [(joint.parent, joint.child) for joint in restored.joints],
            [("ground", "crank"), ("crank", "coupler"),
             ("coupler", "rocker"), ("rocker", "ground")],
        )
        loop = next(element for element in restored.elements if element.kind == "loop_constraint")
        self.assertEqual(loop.name, "four_bar_loop")
        self.assertEqual(len(loop.properties["joints"]), 4)
        self.assertEqual(loop.span.source_name, str(FIXTURE))

    def test_invalid_closure_reference_is_rejected_at_source(self):
        source = self.source.replace("output, closure]", "output, missing_joint]")
        with self.assertRaises(RSSModelError) as caught:
            build_model(parse(source, source_name=str(FIXTURE)))
        self.assertIn("missing_joint", str(caught.exception))
        self.assertEqual(caught.exception.span.source_name, str(FIXTURE))
        self.assertGreater(caught.exception.span.start_line, 1)

    def test_loop_requires_distinct_connected_closed_edges(self):
        cases = (
            ("input, elbow]", "degree two"),
            ("input, input]", "duplicates|repeat a joint"),
        )
        for refs, message in cases:
            with self.subTest(refs=refs):
                source = self.source.replace("input, elbow, output, closure]", refs)
                with self.assertRaisesRegex(RSSModelError, message):
                    build_model(parse(source, source_name=str(FIXTURE)))

        source = self.source.replace(
            "    loop_constraint four_bar_loop",
            """    link extra_a { mass: 1kg; }
    link extra_b { mass: 1kg; }
    joint extra_one { parent: extra_a; child: extra_b; type: fixed; }
    joint extra_two { parent: extra_b; child: extra_a; type: fixed; }
    loop_constraint four_bar_loop""",
        ).replace("output, closure]", "output, closure, extra_one, extra_two]")
        with self.assertRaisesRegex(RSSModelError, "one connected cycle"):
            build_model(parse(source))

    def test_deserialization_revalidates_loop_topology(self):
        record = build_model(parse(self.source)).to_dict()
        loop = next(element for element in record["elements"] if element["kind"] == "loop_constraint")
        loop["properties"]["joints"].pop()
        with self.assertRaisesRegex(RSSModelError, "degree two"):
            RobotModel.from_dict(record)

    def test_loop_order_and_direction_do_not_affect_topology(self):
        source = self.source.replace("input, elbow, output, closure]", "closure, output, input, elbow]")
        source = source.replace("parent: ground;\n        child: crank;", "parent: crank;\n        child: ground;")
        model = build_model(parse(source))
        self.assertEqual(len(model.joints), 4)

    def test_legacy_loop_validation_remains_compatible(self):
        source = self.source.replace('"2.0"', '"1.0"').replace("input, elbow, output, closure]", "input, elbow]")
        self.assertEqual(build_model(parse(source)).rss_version, "1.0")

    def test_runtime_projection_is_not_claimed(self):
        with self.assertRaises(RSSCompileError):
            compile_document(parse(self.source))


if __name__ == "__main__":
    unittest.main()
