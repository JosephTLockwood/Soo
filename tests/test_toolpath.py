import pytest

from arc3d_krl.config import Markers
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.toolpath import DepositEvent, EventKind, Move, MoveKind, build_toolpath

from conftest import HEADER, MARKERS


def _sig(tp):
    out = []
    for i in tp.items:
        if isinstance(i, Move):
            out.append((i.kind.value, i.deposit, i.source.line))
        else:
            out.append((i.kind.value, i.source.line))
    return out


def test_brief_square(square_text):
    tp = build_toolpath(square_text, MARKERS)
    # Brief: rapid approach, descent, weld-on, four welded moves, weld-off, retract.
    assert _sig(tp) == [
        ("rapid", False, 3),
        ("linear", False, 4),
        ("deposit_on", 5),
        ("linear", True, 6),
        ("linear", True, 7),
        ("linear", True, 8),
        ("linear", True, 9),
        ("deposit_off", 10),
        ("rapid", False, 11),
    ]
    assert tp.bead_count == 1
    assert tp.weld_length_mm == pytest.approx(160.0)
    assert tp.travel_length_mm == pytest.approx(8.0)  # descent 4 + retract 4
    assert tp.moves[0].start is None  # start of the first move is the unknown robot pose
    assert tp.moves[-1].end == (10.0, 10.0, 5.0)
    assert all(m.feed_mm_min == 600 for m in tp.moves if m.kind is MoveKind.LINEAR)
    assert not tp.diagnostics


def test_modal_g1_and_inch_units():
    tp = build_toolpath("G20\nG90\nG0 X1 Y1 Z1\nG1 X2 F10\nY2\n", MARKERS)
    m = tp.moves
    assert m[1].end == pytest.approx((50.8, 25.4, 25.4))
    assert m[1].feed_mm_min == pytest.approx(254.0)
    assert m[2].kind is MoveKind.LINEAR and m[2].end == pytest.approx((50.8, 50.8, 25.4))


def test_configured_markers_replace_test_markers():
    custom = Markers(("M", 200.0), ("M", 201.0))
    tp = build_toolpath(HEADER + "M200\nG1 X20 F600\nM201\n", custom)
    assert [type(i) for i in tp.items] == [Move, DepositEvent, Move, DepositEvent]
    # With custom markers, M100 is just an unknown M-code.
    with pytest.raises(ConversionError) as e:
        build_toolpath(HEADER + "M100\n", custom)
    assert e.value.errors[0].code == "GC_UNSUPPORTED_M"


def test_program_end():
    tp = build_toolpath(HEADER + "M30\n", MARKERS)
    assert len(tp.moves) == 1
    with pytest.raises(ConversionError) as e:
        build_toolpath(HEADER + "M30\nG0 X0\n", MARKERS)
    assert e.value.errors[0].code == "GC_AFTER_END"


def test_zero_length_move_is_kept_with_warning():
    tp = build_toolpath(HEADER + "G0 X10\n", MARKERS)
    assert len(tp.moves) == 2
    assert [d.code for d in tp.diagnostics] == ["GC_ZERO_LENGTH"]


@pytest.mark.parametrize(
    "body, code, line",
    [
        # weld state rules
        ("M100\nG0 X20\nM101\n", "GC_RAPID_WHILE_DEPOSITING", 5),
        ("M100\nM100\n", "GC_DEPOSIT_ALREADY_ON", 5),
        ("M101\n", "GC_DEPOSIT_NOT_ON", 4),
        ("M100\nG1 X20 F600\n", "GC_DEPOSIT_LEFT_ON", 5),
        ("M100\nM101\n", "GC_EMPTY_BEAD", 5),
        ("G1 X20 F600 M100\n", "GC_MARKER_NOT_ALONE", 4),
        # never infer welding from other words
        ("G1 X20 E1.5 F600\n", "GC_UNSUPPORTED_WORD", 4),
        ("M3 S1000\n", "GC_UNSUPPORTED_WORD", 4),
        ("M3\n", "GC_UNSUPPORTED_M", 4),
        # orientation / modes not implemented yet
        ("G1 X20 A10 F600\n", "GC_UNSUPPORTED_WORD", 4),
        ("G91\n", "GC_UNSUPPORTED_G", 4),
        ("G18\n", "GC_UNSUPPORTED_G", 4),
        ("G19\n", "GC_UNSUPPORTED_G", 4),
        # arcs
        ("G2 X20 Y20 I5 J0 F600\n", "GC_ARC_NO_PLANE", 4),
        ("G17\nG2 X20 Y20 F600\n", "GC_ARC_NO_CENTER", 5),
        ("G17\nG2 X20 Y20 R5 F600\n", "GC_UNSUPPORTED_WORD", 5),
        ("G17\nG2 X20 Y10 I5 K0 F600\n", "GC_UNSUPPORTED_WORD", 5),
        ("G17\nG2 X20 Y10 I3 F600\n", "GC_ARC_RADIUS_MISMATCH", 5),
        ("G17\nG2 X20 Y10 I0 J0 F600\n", "GC_ARC_ZERO_RADIUS", 5),
        ("G17\nG2 X20 Y10 I5\n", "GC_NO_FEED", 5),
        ("G17\nG1 X20 I5 F600\n", "GC_ARC_WORD_WITHOUT_ARC", 5),
        # dwell
        ("G4 P1\n", "GC_DWELL_UNITS", 4),
        ("G4\n", "GC_DWELL_NO_P", 4),
        ("G4 P1 X5\n", "GC_DWELL_NOT_ALONE", 4),
        ("G1 X20 P5 F600\n", "GC_P_WITHOUT_DWELL", 4),
        ("G0 G1 X1\n", "GC_G_CONFLICT", 4),
        ("G1 X1 X2 F600\n", "GC_DUPLICATE_WORD", 4),
        ("M99\n", "GC_UNSUPPORTED_M", 4),
        ("G1 X20\n", "GC_NO_FEED", 4),
    ],
)
def test_errors_point_to_source_line(body, code, line):
    with pytest.raises(ConversionError) as e:
        build_toolpath(HEADER + body, MARKERS)
    first = e.value.errors[0]
    assert first.code == code
    assert first.source is not None and first.source.line == line
    assert first.message  # every error has a reason


@pytest.mark.parametrize(
    "text, code",
    [
        ("G90\nG0 X1 Y1 Z1\n", "GC_NO_UNITS"),
        ("G21\nG0 X1 Y1 Z1\n", "GC_NO_DISTANCE_MODE"),
        ("G21\nG90\nX1 Y1 Z1\n", "GC_NO_MOTION_MODE"),
        ("G21\nG90\nG0 X1 Y1\n", "GC_UNKNOWN_START"),
        ("G21\nG90\nM100\n", "GC_DEPOSIT_NO_POSITION"),
        ("G21\nG90\n", "GC_NO_MOTION"),
    ],
)
def test_missing_state_is_an_error(text, code):
    with pytest.raises(ConversionError) as e:
        build_toolpath(text, MARKERS)
    assert code in [d.code for d in e.value.errors]


def test_assume_mm_is_opt_in_and_warns():
    tp = build_toolpath("G90\nG0 X1 Y1 Z1\n", MARKERS, assume_mm=True)
    assert [d.code for d in tp.diagnostics] == ["GC_ASSUMED_MM"]


def test_all_errors_reported_in_one_run():
    with pytest.raises(ConversionError) as e:
        build_toolpath(HEADER + "G1 X1 E1 F600\nM3\nG91\n", MARKERS)
    assert [d.source.line for d in e.value.errors] == [4, 5, 6]


def test_back_to_back_beads_are_separate():
    tp = build_toolpath(HEADER + "M100\nG1 X20 F600\nM101\nM100\nG1 X30\nM101\n", MARKERS)
    beads = [m.bead for m in tp.moves if m.deposit]
    assert beads == [1, 2]
    assert [e.kind for e in tp.items if isinstance(e, DepositEvent)] == [
        EventKind.DEPOSIT_ON,
        EventKind.DEPOSIT_OFF,
    ] * 2
