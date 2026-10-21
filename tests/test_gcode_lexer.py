from arc3d_krl.diagnostics import Diagnostics
from arc3d_krl.gcode import lex, lex_line


def _codes(d: Diagnostics) -> list[str]:
    return [x.code for x in d.errors]


def test_words_and_comments():
    d = Diagnostics()
    b = lex_line("n10 g1 x-1.5 Y.25 (paren) z+3 ; tail", 7, d)
    assert not d.items
    assert [(w.letter, w.value) for w in b.words] == [("N", 10), ("G", 1), ("X", -1.5), ("Y", 0.25), ("Z", 3)]
    assert b.comment == "paren tail"
    assert b.source.line == 7


def test_comment_only_and_percent_lines_are_skipped():
    d = Diagnostics()
    assert lex("%\n; just a comment\n(hello)\n\nG21\n", d)[0].source.line == 5
    assert not d.items


def test_bad_token_reports_line():
    d = Diagnostics()
    lex("G21\nG1 X10 @5\n", d)
    assert _codes(d) == ["LEX_BAD_TOKEN"]
    assert d.errors[0].source.line == 2


def test_unclosed_comment():
    d = Diagnostics()
    lex("G1 X1 (oops\n", d)
    assert _codes(d) == ["LEX_UNCLOSED_COMMENT"]


def test_parameters_and_block_delete_are_errors():
    d = Diagnostics()
    lex("#1=5\n/G1 X1\nG1 X[1+2]\n", d)
    assert _codes(d) == ["LEX_UNSUPPORTED_SYNTAX", "LEX_BLOCK_DELETE", "LEX_UNSUPPORTED_SYNTAX"]
