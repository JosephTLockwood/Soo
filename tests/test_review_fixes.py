"""Regression tests for the independent review's findings (one section per item)."""

import json

import pytest

from arc3d_krl import analysis
from arc3d_krl.analysis import analyze
from arc3d_krl.config import parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.export import convert, convert_text
from arc3d_krl.gcode import split_lines
from arc3d_krl.krl import KrlGuardError, _check_lines, krl_comment
from arc3d_krl.toolpath import MoveKind, build_toolpath

from conftest import ARCS, HEADER, MARKERS, MOCK_CONFIG, SQUARE

BASE_TEXT = MOCK_CONFIG.read_text(encoding="utf-8")
ARC_HEADER = HEADER + "G17\n"


def _cfg(*replacements):
    text = BASE_TEXT
    for old, new in replacements:
        assert old in text, old
        text = text.replace(old, new)
    return text


def _config_errors(text):
    with pytest.raises(ConversionError) as e:
        parse_config(text)
    return [d.code for d in e.value.errors]


def _codes(v, severity="error"):
    return [d["code"] for d in v["diagnostics"] if d["severity"] == severity]


# --- 1. KRL injection ----------------------------------------------------------------


def test_krl_comment_strips_line_breaks_and_caps_length():
    assert krl_comment("a\r\nb\x0bc\x0cd\x85e f g\x00h") == "a  b c d e f g h"
    assert len(krl_comment("x" * 500)) == 100 and krl_comment("x" * 500).endswith("...")


def test_free_text_cannot_create_krl_lines(tmp_path):
    cfg = parse_config(
        _cfg(
            (
                '[base]\nstatus = "mock"',
                '[base]\nstatus = "verified"\nverified_by = "Bob\\r\\n$OUT[7]=TRUE"\nverified_on = 2026-01-02',
            )
        )
    )
    # verified_on must be a date: text after it is refused before it gets anywhere near the KRL
    bad_date = '[base]\nstatus = "verified"\nverified_by = "Bob"\nverified_on = "2026-01-02\\n$OUT[9]=TRUE"'
    assert _config_errors(_cfg(('[base]\nstatus = "mock"', bad_date))) == ["CFG_VALUE"]
    r = convert_text(SQUARE.read_text(encoding="utf-8"), "sq.gcode\r\n$OUT[8]=TRUE", cfg, tmp_path, name="A3D_SQ")
    for module in r.krl.modules:
        for text in (module.src, module.dat):
            lines = text.split("\r\n")[:-1]
            assert not any("\n" in l or "\r" in l for l in lines)
            assert not any("$OUT" in l.split(";")[0] for l in lines)
    src = r.krl.main.src
    assert "; Source : sq.gcode  $OUT[8]=TRUE" in src
    assert "; verified by Bob  $OUT[7]=TRUE on 2026-01-02" in src


@pytest.mark.parametrize(
    "line",
    ["$OUT[8]=TRUE", "LIN {X nan,Y 0.000,Z 0.000,A 0.000,B 0.000,C 0.000}", "HALT\r", "; ok $OUT[1]=TRUE", "WAIT FOR $IN[1]"],
)
def test_line_guard_refuses_unknown_statements(line):
    with pytest.raises(KrlGuardError):
        _check_lines("A3D_X", ["&ACCESS RVP", line])


def test_line_guard_accepts_every_generated_module(tmp_path):
    cfg = parse_config(_cfg(("max_motions_per_module = 5000", "max_motions_per_module = 50")))
    r = convert_text(ARCS.read_text(encoding="utf-8"), "two_layer_arcs.gcode", cfg, tmp_path)
    for m in r.krl.modules:  # text() ran the guard; check again explicitly
        _check_lines(m.name, m.src.split("\r\n")[:-1])
        _check_lines(m.name, m.dat.split("\r\n")[:-1])


# --- 2. NaN / inf in config ---------------------------------------------------------------


@pytest.mark.parametrize(
    "old, new",
    [
        ("travel_max_m_s = 0.250", "travel_max_m_s = nan"),
        ("weld_min_m_s = 0.002", "weld_min_m_s = -inf"),
        ("x = 874.8", "x = nan"),  # base frame
        ("x = 107.0", "x = inf"),  # tool frame
        ("a = 0.0\nb = 90.0", "a = nan\nb = 90.0"),  # orientation
        ("work_volume_max = [304.8, 457.2, 600.0]", "work_volume_max = [304.8, inf, 600.0]"),
        ("arc_chord_tolerance_mm = 0.05", "arc_chord_tolerance_mm = nan"),
        ('[home]\nstatus = "unknown"', '[home]\nstatus = "mock"\naxes = { a1 = nan }'),
        (
            '[load]\nstatus = "unknown"',
            '[load]\nstatus = "mock"\nmass_kg = 5.0\ncog = { x = 0.0, y = nan, z = 0.0 }\ninertia = { x = 0.0, y = 0.0, z = 0.0 }',
        ),
        (
            '[load]\nstatus = "unknown"',
            '[load]\nstatus = "mock"\nmass_kg = inf\ncog = { x = 0.0, y = 0.0, z = 0.0 }\ninertia = { x = 0.0, y = 0.0, z = 0.0 }',
        ),
    ],
)
def test_non_finite_numbers_are_rejected(old, new):
    assert "CFG_VALUE" in _config_errors(_cfg((old, new)))


# --- 3. type checks; analyze never raises ------------------------------------------------------


@pytest.mark.parametrize(
    "old, new",
    [
        ("a = 0.0\nb = 90.0", 'a = "foo"\nb = 90.0'),
        ("x = 874.8", 'x = "874.8"'),
        ("x = 874.8", "x = true"),
        ("travel_m_s = 0.050", 'travel_m_s = "fast"'),
        ("work_volume_min = [-304.8, -457.2, 0.0]", 'work_volume_min = [-304.8, "0", 0.0]'),
        ('[home]\nstatus = "unknown"', '[home]\nstatus = "mock"\naxes = { a9 = 0.0 }'),
    ],
)
def test_section_value_types_are_checked(old, new):
    assert set(_config_errors(_cfg((old, new)))) <= {"CFG_VALUE", "CFG_FRAME", "CFG_LIMITS"}


@pytest.mark.parametrize("target, stage", [("build_toolpath_for", "gcode"), ("plan", "plan"), ("emit_mock", "plan")])
def test_analyze_turns_unexpected_exceptions_into_diagnostics(monkeypatch, mock_cfg, target, stage):
    def boom(*a, **k):
        raise RuntimeError("boom")

    monkeypatch.setattr(analysis, target, boom)
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_cfg, None, "square.gcode", None)
    json.dumps(v)
    assert v["ok"] is False and v["stage_failed"] == stage and v["krl"] is None
    (d,) = [d for d in v["diagnostics"] if d["code"] == "INTERNAL"]
    assert d["stage"] == stage and "boom" in d["message"]


def test_analyze_survives_a_broken_view(monkeypatch, mock_cfg):
    monkeypatch.setattr(analysis, "_bounds", lambda tp: 1 / 0)
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_cfg, None, "square.gcode", None)
    assert v["ok"] is False and v["krl"] is None and _codes(v) == ["INTERNAL"]
    assert set(v) == {
        "name", "path", "sha256", "text", "line_count", "ok", "stage_failed", "analysis", "diagnostics", "moves", "events",
        "layers", "stats", "bounds", "scene", "krl", "checks", "production_blockers", "robot",
    }  # fmt: skip


# --- 4. chord tolerance range and piece cap ------------------------------------------------------


@pytest.mark.parametrize("tol, ok", [(0.0009, False), (0.001, True), (5, True), (5.1, False), (1e-300, False)])
def test_chord_tolerance_range(tol, ok):
    text = _cfg(("arc_chord_tolerance_mm = 0.05", f"arc_chord_tolerance_mm = {tol}"))
    if ok:
        assert parse_config(text).arc_chord_tolerance_mm == tol
    else:
        assert _config_errors(text) == ["CFG_VALUE"]


def test_arc_piece_cap_is_an_error_not_a_hang():
    with pytest.raises(ConversionError) as e:
        build_toolpath(ARC_HEADER + "G2 X10 Y10 I100000000 J0 F600\n", MARKERS, arc_chord_tolerance_mm=0.001)
    assert e.value.errors[0].code == "GC_ARC_TOO_MANY_PIECES"


# --- 5. markers ------------------------------------------------------------------------------------


@pytest.mark.parametrize("marker", ["F600", "X1", "M3", "M30", "M100.5", "M-100", "100", "M１００"])
def test_markers_must_be_non_standard_integer_m_codes(marker):
    assert "CFG_MARKERS" in _config_errors(_cfg(('deposit_on = "M100"', f'deposit_on = "{marker}"')))


def test_custom_m_marker_is_fine():
    assert parse_config(_cfg(('deposit_on = "M100"', 'deposit_on = "m200"'))).markers().deposit_on == ("M", 200.0)


# --- 6. stale part modules ---------------------------------------------------------------------


def test_reexport_removes_stale_parts_only(tmp_path):
    big = tmp_path / "big.toml"
    big.write_text(_cfg(("max_motions_per_module = 5000", "max_motions_per_module = 50")), encoding="utf-8")
    small = tmp_path / "small.toml"
    small.write_text(BASE_TEXT, encoding="utf-8")
    out = tmp_path / "out"
    first = convert(ARCS, big, out, name="A3D_X")
    parts = [m.name for m in first.krl.modules[1:]]
    assert len(parts) == 4 and first.report["removed_stale_files"] == []
    folder = out / "A3D_X"
    bystanders = ["A3D_X_notes.txt", "OTHER.src", "A3D_X_P01.src.bak", "A3D_XY.src", "A3D_X_P1.src"]
    for f in bystanders:
        (folder / f).write_text("keep me", encoding="utf-8")

    second = convert(ARCS, small, out, name="A3D_X")
    assert len(second.krl.modules) == 1
    stale = sorted(f"{p}.{ext}" for p in parts for ext in ("src", "dat"))
    assert second.report["removed_stale_files"] == stale
    assert not any((folder / f).exists() for f in stale)
    assert all((folder / f).read_text(encoding="utf-8") == "keep me" for f in bystanders)
    assert json.loads(second.files["report_json"].read_text(encoding="utf-8"))["removed_stale_files"] == stale


# --- 7. near-zero arcs and short beads -------------------------------------------------------------


def test_arc_ending_just_off_its_start_is_ambiguous():
    with pytest.raises(ConversionError) as e:
        build_toolpath(ARC_HEADER + "G3 X10 Y9.9996 I10 J0 F600\n", MARKERS)
    assert e.value.errors[0].code == "GC_ARC_AMBIGUOUS_END"
    # Exactly on the start is a full circle; 0.002 mm away is a (nearly full) arc.
    assert len(build_toolpath(ARC_HEADER + "G3 X10 Y10 I10 J0 F600\n", MARKERS).moves) > 4
    def arc_length(g):
        tp = build_toolpath(ARC_HEADER + f"{g} X10 Y9.998 I10 J0 F600\n", MARKERS)
        return sum(m.length for m in tp.moves if m.kind is MoveKind.ARC)

    assert arc_length("G2") > 60  # clockwise: nearly a full circle
    assert arc_length("G3") == pytest.approx(0.002)  # counter-clockwise: the short way


def test_short_bead_warns():
    tp = build_toolpath(HEADER + "M100\nG1 X10.2 F600\nM101\nM100\nG1 X20\nM101\n", MARKERS)
    assert [(d.code, d.source.line) for d in tp.diagnostics] == [("GC_SHORT_BEAD", 4)]


# --- 8. $VEL.CP floor ---------------------------------------------------------------------------


def test_tiny_feed_is_an_error(mock_cfg):
    v = analyze(HEADER + "G1 Z1 F0.001\n", mock_cfg, None, "t.gcode", None)
    assert [(d["code"], d["line"]) for d in v["diagnostics"]] == [("PLAN_SPEED_TOO_LOW", 4)]
    assert v["krl"] is None


# --- 9. line numbers --------------------------------------------------------------------------


def test_only_cr_lf_split_lines():
    assert split_lines("a\r\nb\rc\nd\n") == ["a", "b", "c", "d"]
    assert split_lines("a\x0cb\x0bc\x1cd\x85e f g") == ["a\x0cb\x0bc\x1cd\x85e f g"]


@pytest.mark.parametrize("ch", ["\x0c", "\x0b", "\x1c", "\x1d", "\x1e", "\x85", " ", " ", "\x00"])
def test_other_line_breaks_are_lex_errors_and_keep_numbering(mock_cfg, ch):
    v = analyze(f"G21\nG90{ch}\nG0 X10 Y10 Z5\nG1 Z1 F600000\n", mock_cfg, None, "t.gcode", None)
    assert [(d["code"], d["line"]) for d in v["diagnostics"] if d["code"].startswith("LEX")] == [("LEX_CONTROL_CHAR", 2)]
    assert v["line_count"] == 4


# --- 10. silent acceptance --------------------------------------------------------------------


def test_non_ascii_digits_are_not_numbers():
    with pytest.raises(ConversionError) as e:
        build_toolpath(HEADER + "G1 X２０ F600\n", MARKERS)
    assert e.value.errors[0].code == "LEX_BAD_TOKEN"


@pytest.mark.parametrize("line", ["M30 I5", "G0 M30", "M2 F600", "M30 X1"])
def test_program_end_must_be_alone(line):
    with pytest.raises(ConversionError) as e:
        build_toolpath(ARC_HEADER + "G2 X30 Y10 I10 J0 F600\n" + line + "\n", MARKERS)
    assert e.value.errors[0].code == "GC_END_NOT_ALONE"
    assert len(build_toolpath(HEADER + "N99 M30\n", MARKERS).moves) == 1


def test_feed_must_be_restated_after_units_change():
    with pytest.raises(ConversionError) as e:
        build_toolpath("G21\nG90\nG0 X1 Y1 Z1\nG1 X2 F600\nG20\nG1 X1\n", MARKERS)
    assert [(d.code, d.source.line) for d in e.value.errors] == [("GC_FEED_UNITS_CHANGED", 6)]
    tp = build_toolpath("G21\nG90\nG0 X1 Y1 Z1\nG1 X2 F600\nG20\nG1 X1 F20\nG0 X2\nG21\nG0 X3\n", MARKERS)
    assert tp.moves[2].feed_mm_min == pytest.approx(508.0)  # restated F, in inch/min; rapids need no F
    tp = build_toolpath("G21\nG90\nG0 X1 Y1 Z1\nG1 X2 F600\nG21\nG1 X3\n", MARKERS)  # no actual change
    assert tp.moves[-1].feed_mm_min == 600


def test_convert_accepts_a_utf8_bom(tmp_path):
    g = tmp_path / "bom.gcode"
    g.write_bytes(b"\xef\xbb\xbf" + SQUARE.read_bytes())
    r = convert(g, MOCK_CONFIG, tmp_path / "out")
    assert r.report["stats"]["moves"] == 7
