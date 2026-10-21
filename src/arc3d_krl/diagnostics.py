"""Diagnostics shared by every stage. Errors always carry a reason and, where
possible, the G-code source line they came from."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class Severity(str, Enum):
    ERROR = "error"
    WARNING = "warning"
    INFO = "info"


@dataclass(frozen=True)
class SourceRef:
    """Where something came from in the input G-code (1-based line number)."""

    line: int
    text: str

    def short(self) -> str:
        return f"L{self.line}"


@dataclass(frozen=True)
class Diagnostic:
    severity: Severity
    code: str
    message: str
    source: SourceRef | None = None

    def format(self, filename: str = "<gcode>") -> str:
        where = f"{filename}:{self.source.line}" if self.source else filename
        text = f"  | {self.source.text.strip()}" if self.source else ""
        return f"{where}: {self.severity.value} [{self.code}] {self.message}{text}"

    def to_dict(self) -> dict:
        return {
            "severity": self.severity.value,
            "code": self.code,
            "message": self.message,
            "line": self.source.line if self.source else None,
            "text": self.source.text if self.source else None,
        }


class Diagnostics:
    """Collects diagnostics so one run can report every problem, not just the first."""

    def __init__(self) -> None:
        self.items: list[Diagnostic] = []

    def error(self, code: str, message: str, source: SourceRef | None = None) -> None:
        self.items.append(Diagnostic(Severity.ERROR, code, message, source))

    def warning(self, code: str, message: str, source: SourceRef | None = None) -> None:
        self.items.append(Diagnostic(Severity.WARNING, code, message, source))

    def info(self, code: str, message: str, source: SourceRef | None = None) -> None:
        self.items.append(Diagnostic(Severity.INFO, code, message, source))

    @property
    def errors(self) -> list[Diagnostic]:
        return [d for d in self.items if d.severity is Severity.ERROR]

    @property
    def warnings(self) -> list[Diagnostic]:
        return [d for d in self.items if d.severity is Severity.WARNING]

    def raise_if_errors(self, stage: str) -> None:
        if self.errors:
            raise ConversionError(stage, self.items)


class ConversionError(Exception):
    """Raised when a stage finds one or more errors. Carries all diagnostics."""

    def __init__(self, stage: str, diagnostics: list[Diagnostic]):
        self.stage = stage
        self.diagnostics = list(diagnostics)
        errors = [d for d in self.diagnostics if d.severity is Severity.ERROR]
        super().__init__(f"{stage}: {len(errors)} error(s)")

    @property
    def errors(self) -> list[Diagnostic]:
        return [d for d in self.diagnostics if d.severity is Severity.ERROR]
