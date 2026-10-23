"""G-code lexer: text -> blocks of (letter, value) words.

Deliberately strict. Anything it cannot tokenise unambiguously is an error,
because a misread word could change motion or weld state. Meaning is assigned
later by the interpreter (toolpath.py); this module only splits text.
"""

from __future__ import annotations

import re
from collections.abc import Iterator
from dataclasses import dataclass, field

from .diagnostics import Diagnostics, SourceRef

# Soo's tool-orientation words TX TY TZ TR (orientation.py) are the only two-letter words. A "T"
# straight after another letter was a lexing error before they existed, so no file that read
# before changes meaning; a lone T (tool change) is still a one-letter word, refused later.
ORIENTATION_WORDS = ("TX", "TY", "TZ", "TR")
_WORD = re.compile(r"([Tt][XYZRxyzr]|[A-Za-z])[ \t]*([+-]?(?:\d+\.?\d*|\.\d+))", re.ASCII)
# No G-code word has a meaningful value this large (1000 km in mm). A longer digit string
# would overflow to inf, which no later stage can handle, so it is an error here.
MAX_WORD_ABS = 1e9
# "X1e3": the lexer reads X1 then E3. Exponent notation is not G-code, so say that.
_EXPONENT = re.compile(r"[0-9.][eE][+-]?\d", re.ASCII)
# Lines end at CR LF, CR or LF only. str.splitlines() would also split on FF, VT,
# NEL, U+2028 etc., which shifts every line number after it.
_NEWLINE = re.compile(r"\r\n|\r|\n")
# Control characters (tab excepted) and Unicode line/paragraph separators inside a line.
_CONTROL = re.compile(r"[\x00-\x08\x0b-\x1f\x7f-\x9f\u2028\u2029]")


def split_lines(text: str) -> list[str]:
    """The file's lines as an editor numbers them (a trailing newline adds no line)."""
    lines = _NEWLINE.split(text)
    if lines and lines[-1] == "":
        lines.pop()
    return lines


@dataclass(frozen=True)
class Word:
    letter: str
    value: float
    raw: str


@dataclass
class Block:
    source: SourceRef
    words: list[Word] = field(default_factory=list)
    comment: str = ""

    def letters(self) -> list[str]:
        return [w.letter for w in self.words]

    def get(self, letter: str) -> Word | None:
        for w in self.words:
            if w.letter == letter:
                return w
        return None

    def all(self, letter: str) -> list[Word]:
        return [w for w in self.words if w.letter == letter]


def _strip_comments(text: str, src: SourceRef, diags: Diagnostics) -> tuple[str, str] | None:
    """Remove ';' and '( )' comments. Returns (code, comment) or None on error."""
    if ";" not in text and "(" not in text and ")" not in text:
        return text, ""  # fast path: most lines have no comment
    code_chars: list[str] = []
    comments: list[str] = []
    i = 0
    while i < len(text):
        ch = text[i]
        if ch == ";":
            comments.append(text[i + 1 :].strip())
            break
        if ch == "(":
            end = text.find(")", i + 1)
            if end < 0:
                diags.error("LEX_UNCLOSED_COMMENT", "unclosed '(' comment", src)
                return None
            inner = text[i + 1 : end]
            if "(" in inner:
                diags.error("LEX_NESTED_COMMENT", "nested '(' comments are not supported", src)
                return None
            comments.append(inner.strip())
            i = end + 1
            continue
        if ch == ")":
            diags.error("LEX_STRAY_PAREN", "')' without matching '('", src)
            return None
        code_chars.append(ch)
        i += 1
    return "".join(code_chars), " ".join(c for c in comments if c)


def lex_line(text: str, line_no: int, diags: Diagnostics) -> Block | None:
    """Tokenise one line. Returns None for lines with no content or on error."""
    src = SourceRef(line_no, text.rstrip("\r\n"))
    bad = _CONTROL.search(src.text)
    if bad:
        diags.error("LEX_CONTROL_CHAR", f"control character U+{ord(bad.group()):04X} in the line", src)
        return None
    stripped = _strip_comments(src.text, src, diags)
    if stripped is None:
        return None
    code, comment = stripped
    code = code.strip(" \t")

    if code == "%":  # program start/end delimiter
        return None
    if code.startswith("/"):
        diags.error(
            "LEX_BLOCK_DELETE",
            "block-delete '/' is not supported: whether this line runs would depend on a machine switch",
            src,
        )
        return None
    for bad, why in (("#", "parameters/variables"), ("[", "expressions"), ("=", "assignments")):
        if bad in code:
            diags.error("LEX_UNSUPPORTED_SYNTAX", f"{why} ('{bad}') are not supported", src)
            return None

    block = Block(source=src, comment=comment)
    pos = 0
    while pos < len(code):
        if code[pos] in " \t":
            pos += 1
            continue
        m = _WORD.match(code, pos)
        if not m:
            snippet = code[pos : pos + 12]
            diags.error("LEX_BAD_TOKEN", f"cannot read '{snippet}' as a G-code word", src)
            return None
        letter = m.group(1).upper()
        value = float(m.group(2))
        if not abs(value) < MAX_WORD_ABS:
            shown = m.group(0) if len(m.group(0)) <= 20 else m.group(0)[:17] + "..."
            diags.error("LEX_NUMBER_RANGE", f"'{shown}': the number is out of range (|value| must be < {MAX_WORD_ABS:g})", src)
            return None
        if letter == "E" and pos > 0 and _EXPONENT.match(code, pos - 1):
            diags.error(
                "LEX_EXPONENT",
                f"'{code[pos - 1 : m.end()]}' looks like exponent notation, which G-code does not have; "
                "write the number out in full (e.g. 1000, not 1e3)",
                src,
            )
            return None
        block.words.append(Word(letter, value, m.group(0)))
        pos = m.end()

    if not block.words and not comment:
        return None
    return block


def iter_blocks(text: str, diags: Diagnostics) -> Iterator[Block]:
    """Blocks one at a time, so a reader that stops early (too many moves) stops lexing too."""
    if text.startswith("\ufeff"):  # UTF-8 byte order mark, not content
        text = text[1:]
    for i, line in enumerate(split_lines(text), start=1):
        block = lex_line(line, i, diags)
        if block is not None and block.words:
            yield block


def lex(text: str, diags: Diagnostics) -> list[Block]:
    return list(iter_blocks(text, diags))
