"""Version policy, import boundaries and source-preserving parser contracts."""

import pytest

from stacc.rss import build_model, check_source, compile_document, module, parse
from stacc.rss.ast_nodes import ArrayValue
from stacc.rss.embed import parse_embedded
from stacc.rss.errors import RSSSyntaxError, RSSVersionError
from stacc.rss.lexer import tokenize


def test_exact_token_and_value_spans_preserve_spelling():
    source = 'rss_version: "2.0";\nrobot "R\\\"1" {\n  link "base one" { mass: 001.20e+1kg; }\n  tags: ["a\\nb", [2mm]];\n}'
    doc = parse(source, source_name="design.rss")
    assert doc.source_text == source
    assert doc.version_span.start_col == 14
    assert doc.robots[0].name == 'R"1'
    block = doc.robots[0].block
    assert [(item.kind, item.key) for item in block.items] == [("child", 0), ("property", "tags")]
    assert block.children[0].label == "base one"
    assert block.children[0].label_span.start_col == 8
    literal = block.children[0].properties["mass"]
    assert literal.value == 12
    assert literal.span.end_col - literal.span.start_col == len("001.20e+1kg")
    assert isinstance(block.properties["tags"], ArrayValue)
    assert block.properties["tags"][1].span.source_name == "design.rss"
    tokens = tokenize('"a\\nb" 0001mm 1e-3m')
    assert [(t.raw, t.end_col - t.col) for t in tokens[:-1]] == [
        ('"a\\nb"', 6), ("0001mm", 6), ("1e-3m", 5),
    ]


def test_multiline_string_and_embedded_locations():
    host = '# title\n# <<<RSS>>>\n# rss_version: "2.0";\n# robot r { note: "a\n# b"; }\n# <<</RSS>>>'
    doc, _ = parse_embedded(host, file="host.py")
    assert doc.source_text == host
    token = next(t for t in doc.tokens if t.kind == "STRING" and t.value == "a\nb")
    assert (token.line, token.col, token.end_line, token.end_col) == (4, 19, 5, 5)
    assert doc.version_span.source_name == "host.py"
    assert doc.version_span.start_line == 3


@pytest.mark.parametrize("bad", ['robot r { x: ; }', 'robot r { x: @; }'])
def test_embedded_lexer_and_parser_errors_map_once(bad):
    host = '# pre\n# <<<RSS>>>\n# ' + bad + '\n# <<</RSS>>>'
    with pytest.raises(RSSSyntaxError) as error:
        parse_embedded(host, file="host.py")
    assert error.value.line == 3
    assert error.value.col == len('# ') + bad.index(';' if '@' not in bad else '@') + 1
    assert error.value.source_name == "host.py"
    assert error.value.source_line == '# ' + bad


def test_legacy_and_runtime_versions(tmp_path):
    legacy = 'robot old { body { shape: box; } }'
    assert parse(legacy).format_version is None
    assert compile_document(parse(legacy)).name == "old"
    assert compile_document(parse('rss_version: "1.0"; ' + legacy)).name == "old"
    future = 'rss_version: "2.0"; robot future { link base {} }'
    assert build_model(parse(future)).rss_version == "2.0"
    with pytest.raises(RSSVersionError) as error:
        compile_document(parse(future, source_name="future.rss"))
    assert error.value.span.start_col == 14
    assert "runtime compilation" in str(error.value)
    from stacc.rss import validation_diagnostic
    diagnostic = validation_diagnostic(error.value)
    assert diagnostic["category"] == "backend_unsupported"
    assert diagnostic["backend"] == "stacc-runtime"
    path = tmp_path / "future.rss"
    path.write_text(future)
    with pytest.raises(RSSVersionError):
        module(path)
    path.write_text('rss_version: "2.0"; component only {}')
    with pytest.raises(RSSVersionError):
        module(path)


@pytest.mark.parametrize("first,second", [(None, "2.0"), ("2.0", None), ("1.0", "2.0")])
def test_embedded_mixed_versions_fail_at_second_block(first, second):
    def block(version, name):
        header = f'rss_version: "{version}";\n' if version else ''
        return '<<<RSS>>>\n' + header + f'component {name} {{}}\n<<</RSS>>>'
    host = block(first, "a") + '\n' + block(second, "b")
    with pytest.raises(RSSVersionError, match="different format versions") as error:
        parse_embedded(host, file="host.py")
    assert error.value.span.source_name == "host.py"
    assert error.value.span.start_line > 3


def test_import_versions_and_diagnostic_locations(tmp_path):
    parts = tmp_path / "parts.rss"
    parts.write_text('component motor {}')
    source = 'rss_version: "2.0";\nrobot r { use "parts.rss:motor"; }'
    result = check_source(source, file=str(tmp_path / "robot.rss"))
    assert not result["ok"]
    diagnostic = result["diagnostics"][0]
    assert diagnostic["code"] == "RSS-VERSION"
    assert diagnostic["file"] == str(parts)
    assert "'1.0'" in diagnostic["message"] and "'2.0'" in diagnostic["message"]
    parts.write_text('rss_version: "2.0"; component motor {}')
    source = source.replace('use "parts.rss:motor";', 'link base {} use "parts.rss:motor";')
    assert check_source(source, file=str(tmp_path / "robot.rss"))["ok"]
    unknown = check_source('rss_version: "9.0"; robot r {}', file="future.rss")
    assert unknown["diagnostics"][0]["code"] == "RSS-VERSION"
    assert unknown["diagnostics"][0]["col"] == 14


def test_inline_version_error_points_to_host_file(tmp_path):
    import runpy

    host = tmp_path / "inline.py"
    host.write_text('from stacc.rss import rss\nvalue = rss(\'\'\'rss_version: "2.0"; robot r { link base {} }\'\'\')\n')
    with pytest.raises(RSSVersionError) as error:
        runpy.run_path(str(host))
    span = error.value.span
    assert span.source_name == str(host)
    assert span.start_line == 2
    assert span.start_col == host.read_text().splitlines()[1].index('"2.0"') + 1
    assert error.value.backend == "stacc-runtime"


def test_imported_syntax_error_points_to_library(tmp_path):
    from stacc.rss import validate_source

    library = tmp_path / "parts.rss"
    library.write_text('rss_version: "2.0";\ncomponent motor { mass: @; }')
    source = 'rss_version: "2.0"; robot r { use "parts.rss:motor"; }'
    with pytest.raises(RSSSyntaxError) as error:
        validate_source(source, file=str(tmp_path / "robot.rss"))
    assert error.value.source_name == str(library)
    assert error.value.line == 2
    assert error.value.col == library.read_text().splitlines()[1].index('@') + 1
