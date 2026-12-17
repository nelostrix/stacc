"""Contract tests for backend-independent RSS validation."""

import json
import tempfile
import unittest
from pathlib import Path

from stacc.rss import RobotModel, RSSCompileError, check_source, compile_document, parse


class ModelCheckTests(unittest.TestCase):
    def test_valid_model_without_runtime_projection(self):
        source = '''rss_version: "2.0";
robot rover {
  link base { mass: 2kg; }
  link wheel { mass: 1kg; }
  joint axle { parent: base; child: wheel; type: continuous; }
}'''
        result = check_source(source, file="rover.rss")
        self.assertTrue(result["ok"])
        self.assertEqual(result["diagnostics"], [])
        record = json.loads(json.dumps(result["model"]))
        self.assertEqual(RobotModel.from_dict(record).to_dict(), record)
        with self.assertRaises(RSSCompileError):
            compile_document(parse(source))

    def test_model_errors_have_source_locations(self):
        result = check_source('rss_version: "2.0";\nrobot r {\n link base { mass: 2; }\n}', file="r.rss")
        self.assertFalse(result["ok"])
        diagnostic = result["diagnostics"][0]
        self.assertEqual(diagnostic["code"], "RSS-MODEL")
        self.assertEqual(diagnostic["file"], "r.rss")
        self.assertEqual(diagnostic["line"], 3)
        self.assertGreater(diagnostic["col"], 0)

    def test_embedded_positions_and_syntax(self):
        source = '# host\n# <<<RSS>>>\n# robot r { mass: ; }\n# <<</RSS>>>'
        result = check_source(source, file="controller.py")
        self.assertFalse(result["ok"])
        self.assertEqual(result["diagnostics"][0]["code"], "RSS-SYNTAX")
        self.assertEqual(result["diagnostics"][0]["line"], 3)
        self.assertEqual(result["diagnostics"][0]["file"], "controller.py")

    def test_selection_and_invalid_input(self):
        source = 'robot a {} robot b {}'
        self.assertFalse(check_source(source)["ok"])
        self.assertEqual(check_source(source, robot_name="b")["model"]["name"], "b")
        self.assertEqual(check_source("")["diagnostics"][0]["code"], "RSS-INPUT")

    def test_component_resolution_relative_to_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "parts.rss").write_text('rss_version: "2.0"; component base { link chassis { mass: 2kg; } }')
            result = check_source('rss_version: "2.0"; robot r { use "parts.rss:base"; }',
                                  file=str(root / "robot.rss"))
            self.assertTrue(result["ok"], result)
            self.assertEqual(result["model"]["elements"][0]["name"], "chassis")


if __name__ == "__main__":
    unittest.main()
