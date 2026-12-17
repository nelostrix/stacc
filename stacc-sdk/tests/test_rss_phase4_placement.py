"""Core declarations must occur in a context that gives them meaning."""
import pytest

from stacc.rss import check_source


@pytest.mark.parametrize("body,rule", [
    ("materials { link fake {} }", "RSS-CHILD"),
    ("constraints { link fake {} }", "RSS-CHILD"),
    ('asset mesh { path: "mesh.stl"; link fake {} }', "RSS-CHILD"),
    ("style { link fake {} }", "RSS-CHILD"),
    ("link base {} robot_instance node { robot: missing; }", "RSS-PROJECT-CONTEXT"),
    ("link base {} project_assembly project { robot_instance node { robot: missing; } }",
     "RSS-PROJECT-CONTEXT"),
])
def test_misplaced_declarations_fail_with_source_location(body, rule):
    result = check_source('rss_version: "2.0";\nrobot r {\n' + body + '\n}', file="placement.rss")
    assert not result["ok"]
    diagnostic = result["diagnostics"][0]
    assert diagnostic["rule"] == rule
    assert diagnostic["file"] == "placement.rss"
    assert diagnostic["line"] == 3
    assert diagnostic["col"] > 0


def test_supported_structural_placement():
    result = check_source('''rss_version: "2.0";
robot r {
  link base { visual { geometry { shape: sphere; radius: 1m; } } }
  materials { material steel { density: 7800kg/m3; } }
  frame mount { parent: base; }
}''')
    assert result["ok"], result
