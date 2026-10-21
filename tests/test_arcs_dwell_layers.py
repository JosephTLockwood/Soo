import math

import pytest

from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.toolpath import DwellEvent, MoveKind, arc_piece_count, build_toolpath

from conftest import ARCS, ERRORS, HEADER, MARKERS

ARC_HEADER = HEADER + "G17\n"  # torch at X10 Y10 Z5


def _arcs(tp):
    return [m for m in tp.moves if m.kind is MoveKind.ARC]


def _max_chord_error(pieces, centre, r):
    """Largest distance from a chord midpoint to the true circle."""
    worst = 0.0
    for m in pieces:
        mid = ((m.start[0] + m.end[0]) / 2, (m.start[1] + m.end[1]) / 2)
        worst = max(worst, r - math.dist(mid, centre))
    return worst


# --- arcs -----------------------------------------------------------------------


def test_g3_quarter_arc_is_linearised_within_tolerance():
    tp = build_toolpath(ARC_HEADER + "G3 X20 Y20 I0 J10 F600\n", MARKERS, arc_chord_tolerance_mm=0.05)
    pieces = _arcs(tp)
    assert len(pieces) == arc_piece_count(10, math.pi / 2, 0.05) > 1
    assert all(m.source.line == 5 and m.feed_mm_min == 600 for m in pieces)
    assert pieces[0].start == (10, 10, 5) and pieces[-1].end == (20, 20, 5)  # exact end point
    assert all(math.dist(m.end[:2], (10, 20)) == pytest.approx(10) for m in pieces)
    assert all(b.start == a.end for a, b in zip(pieces, pieces[1:]))  # continuous
    assert 0 < _max_chord_error(pieces, (10, 20), 10) <= 0.05
    # Counter-clockwise from below the centre to its right: stays right of X=10.
    assert all(m.end[0] >= 10 for m in pieces)


def test_g2_same_endpoints_goes_the_long_way_round():
    tp = build_toolpath(ARC_HEADER + "G2 X20 Y20 I0 J10 F600\n", MARKERS)
    pieces = _arcs(tp)
    assert min(m.end[0] for m in pieces) == pytest.approx(0, abs=0.05)  # passes the far left side
    assert sum(m.length for m in pieces) == pytest.approx(10 * 3 * math.pi / 2, rel=5e-3)


def test_tighter_tolerance_gives_more_pieces():
    coarse = build_toolpath(ARC_HEADER + "G3 X20 Y20 I0 J10 F600\n", MARKERS, arc_chord_tolerance_mm=0.5)
    fine = build_toolpath(ARC_HEADER + "G3 X20 Y20 I0 J10 F600\n", MARKERS, arc_chord_tolerance_mm=0.01)
    assert len(_arcs(fine)) > len(_arcs(coarse))
    assert _max_chord_error(_arcs(coarse), (10, 20), 10) <= 0.5


def test_full_circle_when_end_equals_start():
    tp = build_toolpath(ARC_HEADER + "G2 I5 J0 F600\nG3 X10 Y10 I5 J0\n", MARKERS)
    by_line = {5: [], 6: []}
    for m in _arcs(tp):
        by_line[m.source.line].append(m)
    for pieces in by_line.values():
        assert sum(m.length for m in pieces) == pytest.approx(2 * math.pi * 5, rel=5e-3)
        assert pieces[-1].end == (10, 10, 5)
    # G2 goes clockwise: from (10,10) around (15,10) the first piece heads up (+Y).
    assert by_line[5][0].end[1] > 10 and by_line[6][0].end[1] < 10


def test_helical_z_is_interpolated():
    pieces = _arcs(build_toolpath(ARC_HEADER + "G3 X20 Y20 Z7 I0 J10 F600\n", MARKERS))
    zs = [m.end[2] for m in pieces]
    assert zs == sorted(zs) and zs[-1] == 7 and zs[0] > 5


def test_small_radius_mismatch_is_tolerated_and_ends_exactly():
    tp = build_toolpath(ARC_HEADER + "G3 X20.005 Y20 I0 J10 F600\n", MARKERS)
    assert _arcs(tp)[-1].end == (20.005, 20, 5)
    with pytest.raises(ConversionError) as e:
        build_toolpath(ARC_HEADER + "G3 X20.02 Y20 I0 J10 F600\n", MARKERS)
    assert e.value.errors[0].code == "GC_ARC_RADIUS_MISMATCH"


def test_inch_arc_centre_is_scaled():
    tp = build_toolpath("G20\nG90\nG17\nG0 X1 Y1 Z1\nG3 X2 Y2 I0 J1 F10\n", MARKERS)
    pieces = _arcs(tp)
    assert pieces[-1].end == pytest.approx((50.8, 50.8, 25.4))
    assert all(math.dist(m.end[:2], (25.4, 50.8)) == pytest.approx(25.4) for m in pieces)


def test_modal_arc_and_deposit_arc():
    tp = build_toolpath(
        ARC_HEADER + "G1 Z1 F600\nM100\nG3 X20 Y20 I0 J10 F480\nX10 Y30 I-10 J0\nM101\nG0 Z5\n", MARKERS
    )
    pieces = _arcs(tp)
    assert {m.source.line for m in pieces} == {7, 8}  # line 8 reuses the modal G3
    assert all(m.deposit and m.bead == 1 and m.feed_mm_min == 480 for m in pieces)
    assert tp.weld_length_mm == pytest.approx(10 * math.pi, rel=5e-3)


def test_rapid_while_depositing_after_an_arc_is_still_an_error():
    with pytest.raises(ConversionError) as e:
        build_toolpath(ARC_HEADER + "M100\nG3 X20 Y20 I0 J10 F480\nG0 X0\nM101\n", MARKERS)
    assert e.value.errors[0].code == "GC_RAPID_WHILE_DEPOSITING"


def test_arc_needs_known_start():
    with pytest.raises(ConversionError) as e:
        build_toolpath("G21\nG90\nG17\nG2 X1 Y1 Z1 I1 J0 F600\n", MARKERS)
    assert "GC_UNKNOWN_START" in [d.code for d in e.value.errors]


# --- dwell ----------------------------------------------------------------------


@pytest.mark.parametrize("units, p, seconds", [("s", "2", 2.0), ("ms", "1500", 1.5), ("s", "0.25", 0.25)])
def test_dwell_units(units, p, seconds):
    tp = build_toolpath(HEADER + f"N10 G4 P{p}\n", MARKERS, dwell_p_units=units)
    (dwell,) = [i for i in tp.items if isinstance(i, DwellEvent)]
    assert dwell.seconds == seconds and dwell.source.line == 4
    assert tp.dwell_s == seconds


def test_dwell_while_depositing_is_an_error():
    with pytest.raises(ConversionError) as e:
        build_toolpath(HEADER + "M100\nG1 X20 F600\nG4 P1\nG1 X30\nM101\n", MARKERS, dwell_p_units="s")
    assert [d.code for d in e.value.errors] == ["GC_DWELL_WHILE_DEPOSITING"]
    assert e.value.errors[0].source.line == 6


def test_dwell_sanity_checks():
    with pytest.raises(ConversionError) as e:
        build_toolpath(HEADER + "G4 P0.5\n", MARKERS, dwell_p_units="ms")  # 0.0005 s
    assert e.value.errors[0].code == "GC_DWELL_BAD_P"
    tp = build_toolpath(HEADER + "G4 P500\n", MARKERS, dwell_p_units="s")  # probably meant ms
    assert [d.code for d in tp.diagnostics] == ["GC_DWELL_LONG"]


# --- partial mode -----------------------------------------------------------------


def test_partial_mode_keeps_good_moves_and_reports_every_error():
    text = ERRORS.read_text(encoding="utf-8")
    with pytest.raises(ConversionError):
        build_toolpath(text, MARKERS)
    tp = build_toolpath(text, MARKERS, partial=True)
    errors = [d for d in tp.diagnostics if d.severity.value == "error"]
    assert [d.source.line for d in errors] == [9, 10, 11, 12, 14, 14, 17, 18]
    assert all(d.message for d in errors)
    assert [m.source.line for m in tp.moves] == [5, 6, 8, 13, 16]
    assert [m.deposit for m in tp.moves] == [False, False, True, True, False]


# --- layers -----------------------------------------------------------------------


def test_two_layer_example_layers():
    tp = build_toolpath(ARCS.read_text(encoding="utf-8"), MARKERS)
    assert not tp.diagnostics
    assert [(l.index, l.z, l.beads) for l in tp.layers] == [(0, 1.0, (1, 2)), (1, 2.5, (3, 4))]
    assert sum(l.move_count for l in tp.layers) == sum(1 for m in tp.moves if m.deposit)
    assert sum(l.weld_length_mm for l in tp.layers) == pytest.approx(tp.weld_length_mm)
    assert all((m.layer is None) == (not m.deposit) for m in tp.moves)
    assert {m.layer for m in tp.moves if m.bead in (3, 4)} == {1}
    assert any(m.kind is MoveKind.ARC for m in tp.moves)


def test_layers_sorted_by_z_and_close_z_merged():
    body = (
        "G1 Z3 F600\nM100\nG1 X20\nM101\n"  # bead 1 at Z3
        "G1 Z1\nM100\nG1 X10\nM101\n"  # bead 2 at Z1
        "G1 Z1.005\nM100\nG1 X20\nM101\n"  # bead 3 within 0.01 of Z1
    )
    tp = build_toolpath(HEADER + body, MARKERS)
    assert [(l.index, l.z, l.beads) for l in tp.layers] == [(0, 1.0, (2, 3)), (1, 3.0, (1,))]


def test_non_planar_bead_warns_and_uses_first_point():
    tp = build_toolpath(HEADER + "G1 Z1 F600\nM100\nG1 X20 Z1.5\nM101\n", MARKERS)
    (w,) = tp.diagnostics
    assert w.code == "GC_NON_PLANAR_BEAD" and "non-planar bead" in w.message and w.source.line == 5
    assert tp.layers[0].z == 1.0
