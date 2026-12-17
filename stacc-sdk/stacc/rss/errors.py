"""Errors for the RSS (declarative robot description) language."""

from __future__ import annotations


class RSSError(Exception):
    """Base class for all RSS-related errors."""


class RSSSyntaxError(RSSError):
    """A lexing or parsing error, with a line/column pointer into the source."""

    def __init__(
        self,
        message: str,
        line: int,
        col: int,
        source_line: str = "",
        source_name: str | None = None,
    ):
        self.message = message
        self.line = line
        self.col = col
        self.source_line = source_line
        self.source_name = source_name
        super().__init__(str(self))

    def __str__(self) -> str:
        location = (
            f"{self.source_name}:{self.line}:{self.col}"
            if self.source_name else f"line {self.line}, col {self.col}"
        )
        header = f"RSS syntax error at {location}: {self.message}"
        if not self.source_line:
            return header
        pointer = " " * max(self.col - 1, 0) + "^"
        return f"{header}\n  {self.source_line}\n  {pointer}"


class RSSCompileError(RSSError):
    """An error resolving/compiling a parsed RSS document into a Robot."""

    def __init__(self, message: str, *, span=None):
        self.message = message
        self.span = span
        if span is not None:
            location = f"{span.source_name or '<rss>'}:{span.start_line}:{span.start_col}"
            message = f"{location}: {message}"
        super().__init__(message)


class RSSVersionError(RSSCompileError):
    """A version is unsupported for an operation or incompatible with an import."""


class RSSBackendUnsupportedError(RSSCompileError):
    """A named backend cannot represent an otherwise valid model feature."""

    def __init__(self, message: str, *, backend: str, span=None):
        self.backend = backend
        super().__init__(message, span=span)


class RSSRuntimeVersionError(RSSVersionError, RSSBackendUnsupportedError):
    """A known model version is unavailable in the runtime projection."""


class RSSModelError(RSSError):
    """A language-level semantic error in a robot model, before adapters."""

    def __init__(self, message: str, *, span=None, code: str = "RSS-MODEL"):
        self.message = message
        self.span = span
        self.code = code
        if span is not None:
            location = f"line {span.start_line}, col {span.start_col}"
            if getattr(span, "source_name", None):
                location = f"{span.source_name}:{span.start_line}:{span.start_col}"
            message = f"RSS model error at {location}: {message}"
        super().__init__(message)
