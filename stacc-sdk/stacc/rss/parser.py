"""Recursive-descent parser for RSS.

Grammar (informal):

    document      := ['rss_version' ':' STRING ';'] statement*
    statement     := component_def | robot_def
    component_def := 'component' name '{' block_body '}'
    robot_def     := 'robot' name '{' block_body '}'
    name          := STRING | IDENT

    block_body    := block_item*
    block_item    := use_directive | var_decl | property | nested_block
    use_directive := 'use' name ';'
    var_decl      := CUSTOM_PROP ':' value ';'
    property      := IDENT ':' value ';'
    nested_block  := IDENT [name] '{' block_body '}'
    value         := STRING | NUMBER | IDENT | var_ref | calc_expr | array
    var_ref       := 'var' '(' CUSTOM_PROP ')'
    calc_expr     := 'calc' '(' expression ')'
    expression    := term (('+' | '-') term)*
    term          := unary (('*' | '/') unary)*
    unary         := ('+' | '-') unary | NUMBER | var_ref | function_call | '(' expression ')'
    function_call := IDENT '(' expression (',' expression)* ')'
    array         := '[' (value (',' value)*)? ']'

A block_item starting with IDENT is disambiguated by lookahead: `:` means a
property, `{` or `IDENT {` means a nested block.
"""

from __future__ import annotations

from dataclasses import replace
import re
from typing import Callable, List, Optional, Tuple

from stacc.rss.ast_nodes import (
    ArrayValue, Block, ComponentDef, Document, Expression, FunctionCall, IdentifierValue, NumberValue, RobotDef,
    Selector, SourceSpan, SyntaxItem, Value, VarRef,
)
from stacc.rss.errors import RSSSyntaxError
from stacc.rss.lexer import Token, tokenize


class Parser:
    # Keep this whitelist deterministic and side-effect free. Expressions are
    # design-time scalar math, never arbitrary host-language evaluation.
    _CALC_FUNCTIONS = {"abs", "sqrt", "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "min", "max"}

    def __init__(
        self,
        source: str,
        source_name: str | None = None,
        source_map: Optional[Callable[[int, int], Tuple[int, int]]] = None,
    ):
        self.source = source
        self.source_name = source_name
        self.source_map = source_map
        self.tokens: List[Token] = tokenize(source, source_name=source_name)
        self.pos = 0

    @staticmethod
    def _token_end(token: Token) -> tuple[int, int]:
        if token.end_line is not None and token.end_col is not None:
            return token.end_line, token.end_col
        if token.kind == "EOF":
            return token.line, token.col
        if token.kind == "STRING":
            width = len(str(token.value)) + 2
        elif token.kind == "NUMBER":
            width = len(str(token.value)) + len(token.unit or "")
        else:
            width = len(str(token.value)) if token.value is not None else 1
        return token.line, token.col + width

    def _span(self, start: Token, end: Token) -> SourceSpan:
        end_line, end_col = self._token_end(end)
        start_line, start_col = start.line, start.col
        if self.source_map is not None:
            start_line, start_col = self.source_map(start_line, start_col)
            end_line, end_col = self.source_map(end_line, end_col)
        return SourceSpan(start_line, start_col, end_line, end_col, self.source_name)

    # ── token stream helpers ──

    def _peek(self, offset: int = 0) -> Token:
        idx = min(self.pos + offset, len(self.tokens) - 1)
        return self.tokens[idx]

    def _advance(self) -> Token:
        tok = self.tokens[self.pos]
        if self.pos < len(self.tokens) - 1:
            self.pos += 1
        return tok

    def _error(self, message: str, tok: "Token | None" = None) -> RSSSyntaxError:
        if tok is None:
            tok = self._peek()
        lines = self.source.splitlines() or [""]
        source_line = lines[tok.line - 1] if tok.line - 1 < len(lines) else ""
        return RSSSyntaxError(message, tok.line, tok.col, source_line, source_name=self.source_name)

    def _expect(self, kind: str) -> Token:
        tok = self._peek()
        if tok.kind != kind:
            raise self._error(f"expected {kind}, got {tok.kind} {tok.value!r}")
        return self._advance()

    def _at(self, kind: str, offset: int = 0) -> bool:
        return self._peek(offset).kind == kind

    def _at_keyword(self, keyword: str, offset: int = 0) -> bool:
        tok = self._peek(offset)
        return tok.kind == "IDENT" and tok.value == keyword

    # ── entry point ──

    def parse(self) -> Document:
        doc = Document(source_name=self.source_name, source_text=self.source)
        first_token = self._peek()
        while not self._at("EOF"):
            if self._at_keyword("rss_version"):
                tok = self._advance()
                if doc.format_version is not None:
                    raise self._error("'rss_version' may only be declared once", tok)
                if doc.components or doc.robots:
                    raise self._error("'rss_version' must appear before component and robot definitions", tok)
                self._expect("COLON")
                version = self._expect("STRING")
                end = self._expect("SEMICOLON")
                doc.format_version = str(version.value)
                if doc.format_version == "2.0":
                    # The legacy reader historically drops an unknown escape's
                    # backslash. In 2.0 that can silently change a dependency path.
                    for token in self.tokens:
                        if token.kind == "STRING" and any(
                            esc[1] not in {'"', "\\", "n", "t"}
                            for esc in re.finditer(r"\\(.)", token.raw, re.DOTALL)
                        ):
                            raise self._error("unknown string escape in RSS 2.0", token)
                doc.version_span = self._span(version, version)
                doc.items.append(SyntaxItem("version", "rss_version", self._span(tok, end)))
            elif self._at_keyword("component"):
                start = self._peek()
                comp = self._parse_component_def()
                if doc.format_version == "2.0" and not comp.name.strip():
                    raise self._error("component requires a nonempty name", start)
                if comp.name in doc.components:
                    raise self._error(f"duplicate component definition {comp.name!r}", start)
                doc.components[comp.name] = comp
                doc.items.append(SyntaxItem("component", comp.name, comp.span))
            elif self._at_keyword("robot"):
                start = self._peek()
                robot = self._parse_robot_def()
                if doc.format_version == "2.0" and not robot.name.strip():
                    raise self._error("robot requires a nonempty name", start)
                if any(existing.name == robot.name for existing in doc.robots):
                    raise self._error(f"duplicate robot definition {robot.name!r}", start)
                doc.robots.append(robot)
                doc.items.append(SyntaxItem("robot", robot.name, robot.span))
            else:
                raise self._error(
                    f"expected 'component' or 'robot' at top level, got "
                    f"{self._peek().kind} {self._peek().value!r}"
                )
        doc.span = self._span(first_token, self._peek())
        if self.source_map:
            for token in self.tokens:
                line, col = self.source_map(token.line, token.col)
                end_line, end_col = self.source_map(*self._token_end(token))
                doc.tokens.append(replace(token, line=line, col=col, end_line=end_line, end_col=end_col))
        else:
            doc.tokens = list(self.tokens)
        return doc

    # ── top-level statements ──

    def _parse_name(self) -> str:
        if self._at("STRING"):
            return str(self._advance().value)
        if self._at("IDENT"):
            return str(self._advance().value)
        raise self._error(f"expected a name (string or identifier), got {self._peek().kind}")

    def _parse_component_def(self) -> ComponentDef:
        start = self._advance()  # 'component'
        name_tok = self._peek()
        name = self._parse_name()
        self._expect("LBRACE")
        block = self._parse_block_body("component", None)
        end = self._expect("RBRACE")
        block.span = self._span(start, end)
        return ComponentDef(name=name, block=block, span=block.span, name_span=self._span(name_tok, name_tok))

    def _parse_robot_def(self) -> RobotDef:
        start = self._advance()  # 'robot'
        name_tok = self._peek()
        name = self._parse_name()
        self._expect("LBRACE")
        block = self._parse_block_body("robot", None)
        end = self._expect("RBRACE")
        block.span = self._span(start, end)
        return RobotDef(name=name, block=block, span=block.span, name_span=self._span(name_tok, name_tok))

    # ── block bodies ──

    def _parse_block_body(self, name: str, label: "str | None") -> Block:
        block = Block(name=name, label=label)
        def record(kind, key, start, end):
            block.items.append(SyntaxItem(kind, key, self._span(start, end)))

        while not self._at("RBRACE"):
            if self._at("EOF"):
                raise self._error("unexpected end of file inside block")

            if self._at_keyword("use"):
                use_token = self._advance()
                block.uses.append(self._parse_name())
                end = self._expect("SEMICOLON")
                block.use_spans.append(self._span(use_token, end))
                record("use", len(block.uses) - 1, use_token, end)
                continue

            # --name: value;  — a CSS-style custom property declaration.
            if self._at("CUSTOM_PROP"):
                name_tok = self._advance()
                if str(name_tok.value) in block.var_decls:
                    raise self._error(f"duplicate variable declaration {name_tok.value!r}", name_tok)
                self._expect("COLON")
                value = self._parse_value()
                end = self._expect("SEMICOLON")
                block.var_decls[str(name_tok.value)] = value
                block.var_spans[str(name_tok.value)] = self._span(name_tok, end)
                record("variable", str(name_tok.value), name_tok, end)
                continue

            # #id { ... }  — id-selector style rule.
            if self._at("HASH"):
                selector_start = self._advance()
                id_name = str(self._expect("IDENT").value)
                self._expect("LBRACE")
                child = self._parse_block_body(f"#{id_name}", None)
                child.selector = Selector(id=id_name)
                end = self._expect("RBRACE")
                child.span = self._span(selector_start, end)
                block.children.append(child)
                record("child", len(block.children) - 1, selector_start, end)
                continue

            # .class { ... }  — class-selector style rule.
            if self._at("DOT"):
                selector_start = self._advance()
                class_name = str(self._expect("IDENT").value)
                self._expect("LBRACE")
                child = self._parse_block_body(f".{class_name}", None)
                child.selector = Selector(classes=[class_name])
                end = self._expect("RBRACE")
                child.span = self._span(selector_start, end)
                block.children.append(child)
                record("child", len(block.children) - 1, selector_start, end)
                continue

            if not self._at("IDENT"):
                raise self._error(
                    f"expected a property or nested block, got {self._peek().kind} "
                    f"{self._peek().value!r}"
                )

            key_tok = self._advance()
            key = str(key_tok.value)

            if self._at("COLON"):
                if key in block.properties:
                    raise self._error(f"duplicate property {key!r}", key_tok)
                self._advance()
                value_start = self._peek()
                value = self._parse_value()
                value_end = self.tokens[self.pos - 1]
                end = self._expect("SEMICOLON")
                block.properties[key] = value
                block.property_spans[key] = self._span(key_tok, end)
                block.value_spans[key] = self._span(value_start, value_end)
                record("property", key, key_tok, end)
                continue

            # elem[attr="value"] { ... }  — attribute-selector style rule.
            # `IDENT [` is otherwise never valid at block-item position (an
            # array literal only ever appears after a ':'), so this is
            # unambiguous with no lookahead beyond what we already have.
            if self._at("LBRACKET"):
                self._advance()
                attr_name = str(self._expect("IDENT").value)
                self._expect("EQUALS")
                attr_value = str(self._expect("STRING").value)
                self._expect("RBRACKET")
                self._expect("LBRACE")
                child = self._parse_block_body(f"{key}[{attr_name}]", None)
                child.selector = Selector(element=key, attr=(attr_name, attr_value))
                end = self._expect("RBRACE")
                child.span = self._span(key_tok, end)
                block.children.append(child)
                record("child", len(block.children) - 1, key_tok, end)
                continue

            if self._at("LBRACE"):
                self._advance()
                child = self._parse_block_body(key, None)
                end = self._expect("RBRACE")
                child.span = self._span(key_tok, end)
                block.children.append(child)
                record("child", len(block.children) - 1, key_tok, end)
                continue

            if (self._at("IDENT") or self._at("STRING")) and self._at("LBRACE", 1):
                label_tok = self._advance()
                self._advance()  # LBRACE
                child = self._parse_block_body(key, str(label_tok.value))
                end = self._expect("RBRACE")
                child.span = self._span(key_tok, end)
                child.label_span = self._span(label_tok, label_tok)
                block.children.append(child)
                record("child", len(block.children) - 1, key_tok, end)
                continue

            raise self._error(
                f"expected ':' (property) or '{{' (nested block) after "
                f"'{key}', got {self._peek().kind} {self._peek().value!r}"
            )

        return block

    def _parse_value(self) -> Value:
        tok = self._peek()
        if tok.kind == "STRING":
            self._advance()
            return str(tok.value)
        if tok.kind == "IDENT" and tok.value == "calc" and self._at("LPAREN", 1):
            start = self._advance()
            self._expect("LPAREN")
            value = self._parse_calc_addition()
            end = self._expect("RPAREN")
            if isinstance(value, (Expression, FunctionCall)):
                value.span = self._span(start, end)
            return value
        if tok.kind == "IDENT" and tok.value == "var" and self._at("LPAREN", 1):
            return self._parse_var_ref()
        if tok.kind == "IDENT":
            self._advance()
            return IdentifierValue(str(tok.value), span=self._span(tok, tok))
        if tok.kind == "NUMBER":
            self._advance()
            return NumberValue(value=float(tok.value), unit=tok.unit, span=self._span(tok, tok))
        if tok.kind == "LBRACKET":
            return self._parse_array()
        raise self._error(f"expected a value, got {tok.kind} {tok.value!r}")

    def _parse_var_ref(self) -> VarRef:
        start = self._advance()  # 'var'
        self._expect("LPAREN")
        name_tok = self._expect("CUSTOM_PROP")
        end = self._expect("RPAREN")
        return VarRef(name=str(name_tok.value), span=self._span(start, end))

    def _parse_calc_addition(self) -> Value:
        start = self._peek()
        value = self._parse_calc_product()
        while self._at("PLUS") or self._at("MINUS"):
            operator = self._advance()
            right = self._parse_calc_product()
            value = Expression(str(operator.value), value, right, self._span(start, self.tokens[self.pos - 1]))
        return value

    def _parse_calc_product(self) -> Value:
        start = self._peek()
        value = self._parse_calc_primary()
        while self._at("STAR") or self._at("SLASH"):
            operator = self._advance()
            right = self._parse_calc_primary()
            value = Expression(str(operator.value), value, right, self._span(start, self.tokens[self.pos - 1]))
        return value

    def _parse_calc_primary(self) -> Value:
        if self._at("MINUS") or self._at("PLUS"):
            operator = self._advance()
            value = self._parse_calc_primary()
            return value if operator.kind == "PLUS" else Expression(
                "neg", value, span=self._span(operator, self.tokens[self.pos - 1]))
        if self._at("LPAREN"):
            self._advance()
            value = self._parse_calc_addition()
            self._expect("RPAREN")
            return value
        if self._at("IDENT") and self._peek().value == "var" and self._at("LPAREN", 1):
            return self._parse_var_ref()
        if self._at("IDENT") and self._at("LPAREN", 1):
            start = self._advance()
            name = str(start.value)
            if name not in self._CALC_FUNCTIONS:
                raise self._error(f"unsupported calc() function {name!r}", start)
            self._expect("LPAREN")
            arguments: List[Value] = []
            if not self._at("RPAREN"):
                arguments.append(self._parse_calc_addition())
                while self._at("COMMA"):
                    self._advance()
                    arguments.append(self._parse_calc_addition())
            end = self._expect("RPAREN")
            return FunctionCall(name=name, arguments=arguments, span=self._span(start, end))
        if self._at("NUMBER"):
            token = self._advance()
            return NumberValue(float(token.value), token.unit, self._span(token, token))
        raise self._error(
            f"expected a number, var() or parenthesized expression, got {self._peek().kind}"
        )

    def _parse_array(self) -> List[Value]:
        start = self._expect("LBRACKET")
        items: List[Value] = []
        spans = []
        if not self._at("RBRACKET"):
            while True:
                first = self._peek()
                items.append(self._parse_value())
                spans.append(self._span(first, self.tokens[self.pos - 1]))
                if not self._at("COMMA"):
                    break
                self._advance()
        end = self._expect("RBRACKET")
        return ArrayValue(items, self._span(start, end), spans)


def syntax_errors(source: str, source_name: str | None = None) -> tuple[RSSSyntaxError, ...]:
    """Collect up to 16 syntax errors without ever returning a repaired AST.

    Synchronize only at complete semicolon-terminated items. Original token
    coordinates remain valid even for strings containing braces or semicolons.
    An ambiguous boundary or a lexical error terminates recovery.
    """
    try:
        parser = Parser(source, source_name)
    except RSSSyntaxError as error:
        return (error,)
    errors = []
    for _ in range(16):
        parser.pos = 0
        try:
            parser.parse()
            break
        except RSSSyntaxError as error:
            errors.append(error)
            tokens = parser.tokens
            index = next((i for i, token in enumerate(tokens)
                          if (token.line, token.col) == (error.line, error.col)), None)
            if index is None or tokens[index].kind in {"LBRACE", "RBRACE", "EOF"}:
                break
            boundaries = {"SEMICOLON", "LBRACE", "RBRACE", "EOF"}
            start = index
            while start and tokens[start - 1].kind not in boundaries:
                start -= 1
            end = index
            while tokens[end].kind not in boundaries:
                end += 1
            if tokens[end].kind != "SEMICOLON":
                break
            del tokens[start:end + 1]
    return tuple(errors)


def parse(
    source: str,
    source_name: str | None = None,
    source_map: Optional[Callable[[int, int], Tuple[int, int]]] = None,
) -> Document:
    try:
        return Parser(source, source_name=source_name, source_map=source_map).parse()
    except RSSSyntaxError as error:
        if source_map is None:
            raise
        line, col = source_map(error.line, error.col)
        raise RSSSyntaxError(error.message, line, col, error.source_line, source_name) from None
