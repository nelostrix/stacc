"""Hand-written tokenizer for RSS.

Zero dependencies (stdlib only), matching the rest of stacc's core.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional

from stacc.rss.errors import RSSSyntaxError
from stacc.rss.units import UNIT_SUFFIXES

# Unit suffixes recognized directly after a number. The shared dimensional
# registry is the single source for both tokenization and semantic checks.
_UNITS = UNIT_SUFFIXES

_PUNCTUATION = {
    "{": "LBRACE",
    "}": "RBRACE",
    "[": "LBRACKET",
    "]": "RBRACKET",
    ":": "COLON",
    ";": "SEMICOLON",
    ",": "COMMA",
    "#": "HASH",       # id selector, e.g. #left_arm { ... }
    ".": "DOT",        # class selector, e.g. .warning { ... }
    "(": "LPAREN",     # var(...)
    ")": "RPAREN",
    "=": "EQUALS",     # attribute selector, e.g. sensor[type="camera"]
    "+": "PLUS",
    "-": "MINUS",
    "*": "STAR",
    "/": "SLASH",
}


@dataclass
class Token:
    kind: str  # IDENT, STRING, NUMBER, CUSTOM_PROP, LBRACE, RBRACE, LBRACKET, RBRACKET,
               # COLON, SEMICOLON, COMMA, HASH, DOT, LPAREN, RPAREN, EQUALS, PLUS, MINUS,
               # STAR, SLASH, EOF
    value: object
    unit: Optional[str]
    line: int
    col: int
    end_line: Optional[int] = None
    end_col: Optional[int] = None
    raw: Optional[str] = None


def _is_ident_start(ch: str) -> bool:
    return ch.isalpha() or ch == "_"


def _is_ident_char(ch: str) -> bool:
    return bool(ch) and (ch.isalnum() or ch in "_-")


class Lexer:
    def __init__(self, source: str, source_name: Optional[str] = None):
        self.source = source
        self.source_name = source_name
        self.lines = source.splitlines() or [""]
        self.pos = 0
        self.line = 1
        self.col = 1

    def _peek(self, offset: int = 0) -> str:
        idx = self.pos + offset
        return self.source[idx] if idx < len(self.source) else ""

    def _advance(self) -> str:
        ch = self.source[self.pos]
        self.pos += 1
        if ch == "\n":
            self.line += 1
            self.col = 1
        else:
            self.col += 1
        return ch

    def _error(self, message: str) -> RSSSyntaxError:
        source_line = self.lines[self.line - 1] if self.line - 1 < len(self.lines) else ""
        return RSSSyntaxError(message, self.line, self.col, source_line, source_name=self.source_name)

    def _skip_whitespace_and_comments(self) -> None:
        while self.pos < len(self.source):
            ch = self._peek()
            if ch in " \t\r\n":
                self._advance()
            elif ch == "/" and self._peek(1) == "/":
                while self.pos < len(self.source) and self._peek() != "\n":
                    self._advance()
            else:
                break

    def _read_string(self) -> Token:
        start_line, start_col = self.line, self.col
        self._advance()  # opening quote
        chars: List[str] = []
        while True:
            if self.pos >= len(self.source):
                raise self._error("unterminated string literal")
            ch = self._advance()
            if ch == '"':
                break
            if ch == "\\" and self.pos < len(self.source):
                esc = self._advance()
                chars.append({"n": "\n", "t": "\t", '"': '"', "\\": "\\"}.get(esc, esc))
            else:
                chars.append(ch)
        return Token("STRING", "".join(chars), None, start_line, start_col)

    def _read_number(self) -> Token:
        start_line, start_col = self.line, self.col
        chars: List[str] = []
        if self._peek() == "-":  # negative literal, e.g. limits: [-90deg, 45deg]
            chars.append(self._advance())
        while self._peek().isdigit():
            chars.append(self._advance())
        if self._peek() == "." and self._peek(1).isdigit():
            chars.append(self._advance())
            while self._peek().isdigit():
                chars.append(self._advance())
        if self._peek() in ("e", "E") and (
            self._peek(1).isdigit() or
            (self._peek(1) in ("+", "-") and self._peek(2).isdigit())
        ):
            chars.append(self._advance())
            if self._peek() in ("+", "-"):
                chars.append(self._advance())
            while self._peek().isdigit():
                chars.append(self._advance())
        value = float("".join(chars))
        if not math.isfinite(value):
            line = self.lines[start_line - 1] if start_line <= len(self.lines) else ""
            raise RSSSyntaxError("numeric literal must be finite", start_line, start_col, line, self.source_name)

        unit = None
        for candidate in _UNITS:
            if self.source[self.pos:self.pos + len(candidate)] == candidate:
                after = self.pos + len(candidate)
                after_ch = self.source[after] if after < len(self.source) else ""
                # A suffix can be followed immediately by binary subtraction.
                if not _is_ident_char(after_ch) or after_ch == "-":
                    for _ in candidate:
                        self._advance()
                    unit = candidate
                    break

        return Token("NUMBER", value, unit, start_line, start_col)

    def _read_ident(self) -> Token:
        start_line, start_col = self.line, self.col
        chars = [self._advance()]
        while True:
            while _is_ident_char(self._peek()):
                chars.append(self._advance())
            if self._peek() == ":" and self._peek(1) == ":":
                chars.extend((self._advance(), self._advance()))
                if not _is_ident_start(self._peek()):
                    raise self._error("expected a name after '::' in a qualified identifier")
                chars.append(self._advance())
                continue
            break
        return Token("IDENT", "".join(chars), None, start_line, start_col)

    def _read_custom_property(self) -> Token:
        """A CSS-style custom property name: `--primary`, `--accent-2`."""
        start_line, start_col = self.line, self.col
        self._advance()  # first '-'
        self._advance()  # second '-'
        chars: List[str] = []
        while _is_ident_char(self._peek()):
            chars.append(self._advance())
        if not chars:
            raise self._error("expected a name after '--'")
        return Token("CUSTOM_PROP", f"--{''.join(chars)}", None, start_line, start_col)

    def tokenize(self) -> List[Token]:
        tokens: List[Token] = []
        while True:
            self._skip_whitespace_and_comments()
            if self.pos >= len(self.source):
                tokens.append(Token("EOF", None, None, self.line, self.col,
                                    end_line=self.line, end_col=self.col, raw=""))
                break

            ch = self._peek()
            line, col = self.line, self.col
            start = self.pos

            if ch == '"':
                tokens.append(self._read_string())
            elif ch.isdigit():
                tokens.append(self._read_number())
            elif ch == "-" and self._peek(1).isdigit():
                previous = tokens[-1].kind if tokens else None
                if previous in {"NUMBER", "IDENT", "STRING", "RPAREN", "RBRACKET"}:
                    self._advance()
                    tokens.append(Token("MINUS", "-", None, line, col))
                else:
                    tokens.append(self._read_number())
            elif ch == "-" and self._peek(1) == "-":
                tokens.append(self._read_custom_property())
            elif _is_ident_start(ch):
                tokens.append(self._read_ident())
            elif ch in _PUNCTUATION:
                self._advance()
                tokens.append(Token(_PUNCTUATION[ch], ch, None, line, col))
            else:
                raise self._error(f"unexpected character {ch!r}")

            # Source ranges must use the original spelling, including escapes,
            # leading zeroes, exponents and multi-line string contents.
            token = tokens[-1]
            token.end_line, token.end_col = self.line, self.col
            token.raw = self.source[start:self.pos]

        return tokens


def tokenize(source: str, source_name: Optional[str] = None) -> List[Token]:
    return Lexer(source, source_name=source_name).tokenize()
