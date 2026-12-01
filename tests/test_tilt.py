"""Overhang-aware torch tilt in the slicer ([deposition], slicer._orient_layer) on the test parts
from tools/make_test_models.py: ramps at 30 / 45 / 60 deg and a hollow closed cube."""

import math
import subprocess
import sys

import numpy as np
import pytest

from arc3d_krl import slicer
from arc3d_krl.config import Deposition, Status, load_config
from arc3d_krl.toolpath import build_toolpath

from conftest import MARKERS, MOCK_CONFIG, ROOT, api_view
from test_slicer import box_tris, stl_binary, tube_tris

PARTS = ROOT / "examples" / "parts"
# The mock [deposition]: max tilt 45, no lead/lag, overhang flat 20 / horizontal 50 / vertical-up 30 / overhead 0
MOCK = load_config(MOCK_CONFIG).deposition()


def dep(**kw) -> Deposition:
    v = {"max_tilt_deg": MOCK.max_tilt_deg, "lead_lag_deg": MOCK.lead_lag_deg,
         "overhang_limit_deg": dict(MOCK.overhang_limit_deg), "status": Status.MOCK, **kw}
    return Deposition(**v)


def slice_file(name: str, deposition=MOCK, **settings):
    plate = slicer.Plate(slicer.SliceSettings.for_bead(6.0, 2.0).updated(settings) if settings
                         else slicer.SliceSettings.for_bead(6.0, 2.0))
    data = (PARTS / name).read_bytes() if isinstance(name, str) else name
    plate.add("part.stl", data)
    layers, findings, stats = slicer.slice_plate(plate, deposition)
    return plate, layers, findings, stats


def codes(findings, code):
    return [f for f in findings if f.code == code]


def tilt_of(b):
    return np.degrees(np.arccos(np.clip(b.axes[:, 2], -1, 1)))


def test_generator_reproduces_the_committed_models(tmp_path):
    subprocess.run([sys.executable, str(ROOT / "tools" / "make_test_models.py"), str(tmp_path)], check=True,
                   capture_output=True)
    for name in ("hollow_cube_60.stl", "ramp_30.stl", "ramp_45.stl", "ramp_60.stl"):
        assert (tmp_path / name).read_bytes() == (PARTS / name).read_bytes()


@pytest.mark.parametrize("angle", [30, 45])
def test_ramp_within_reach_tilts_along_the_wall_and_passes(angle):
    _, layers, findings, stats = slice_file(f"ramp_{angle}.stl")
    assert not codes(findings, "SLICE_BEAD_OVERHANG") and not codes(findings, "SLICE_NO_SUPPORT")
    assert stats["torch"] == "tilt" and stats["tilted_beads"] == len(layers) - 1  # all but the first layer
    for L in layers[1:]:
        (b,) = L.beads
        t = tilt_of(b)
        mid = len(t) // 2
        assert t[mid] == pytest.approx(max(angle, slicer.FLAT_BELOW_DEG + 1), abs=1.5)  # along the growth direction
        assert b.axes[mid, 0] > 0.4  # towards the lean (+X), the wire pointing back into the wall
        assert (t >= np.nan_to_num(slicer._target_tilt(b.alpha, MOCK)) - 1e-6).all()  # smoothing never undercuts


def test_ramp_60_is_flagged_as_needing_a_positioner():
    _, layers, findings, _ = slice_file("ramp_60.stl")
    flags = codes(findings, "SLICE_BEAD_OVERHANG")
    assert len(flags) == len(layers) - 1  # every bead above the first
    msg = flags[0].message
    assert "60 deg" in msg and "horizontal" in msg and "limit of 50" in msg and "positioner" in msg
    assert max(tilt_of(b).max() for L in layers[1:] for b in L.beads) == pytest.approx(45.0)  # capped at max tilt


def test_hollow_cube_walls_stay_vertical_and_the_roof_closes_inward():
    _, layers, findings, stats = slice_file("hollow_cube_60.stl")
    walls = [L for L in layers if 2 < L.index < 28]
    assert all(b.axes is None for L in walls for b in L.beads)  # vertical walls: vertical torch
    roof = layers[28]  # Z 56-58: the first roof layer over the 52 mm cavity
    rings = [b for b in roof.beads if b.kind == "ring"]
    assert len(rings) >= 4 and all(b.closed for b in rings)
    tilts = [float(np.median(tilt_of(b))) if b.axes is not None else 0.0 for b in roof.beads]
    assert tilts == sorted(tilts)  # each ring further in, tilted more than the last
    # the outer ring sits on the wall; rings beyond it cantilever off the ring before: flagged honestly
    flagged = {id(f.bead) for f in codes(findings, "SLICE_BEAD_OVERHANG")}
    assert flagged and all(id(b) in flagged for b in rings[1:])
    assert not codes(findings, "SLICE_NO_SUPPORT")  # every ring touches the one before it
    assert all(b.axes is None or tilt_of(b).max() < 1 for b in layers[29].beads)  # the top layer sits on the roof


def test_cavity_is_kept_hollow():
    """A closed inner shell facing the void is a cavity: the walls slice as a ring, not a solid."""
    _, layers, _, _ = slice_file("hollow_cube_60.stl", deposition=None)
    (wall,) = layers[15].beads  # the 4 mm wall all round: one closed bead on its centre line
    assert wall.closed and wall.kind == "wall"
    assert np.abs(wall.pts).max(axis=1) == pytest.approx(28.0, abs=0.5)  # half way between 26 (cavity) and 30


def test_prismatic_part_is_sliced_exactly_as_before():
    """A part with straight walls (like the LSSU anchor) gets no tilt and the same G-code."""
    l_part = stl_binary(box_tris(0, 0, 0, 60, 10, 12) + box_tris(0, 10, 0, 10, 50, 12))
    a = slice_file(l_part)[0]
    plate = slicer.Plate(a.settings, a.parts)
    assert slicer.run(plate, MOCK).text == slicer.run(plate, None).text
    assert "TX" not in slicer.run(plate, MOCK).text
    assert slicer.run(plate, MOCK).stats["beads"] == 6  # one L-shaped loop a layer (two touching boxes)


def test_unknown_deposition_keeps_the_vertical_torch_and_says_so():
    plate = slice_file("ramp_45.stl")[0]
    r = slicer.run(plate, None)
    assert "TX" not in r.text
    assert {"SLICE_OVERHANG", "SLICE_TILT_OFF"} <= {d.code for d in r.diagnostics}
    off = slicer.run(slicer.Plate(plate.settings.updated({"tilt_torch": False}), plate.parts), MOCK)
    assert "TX" not in off.text and off.stats["torch"] == "vertical"


def test_tilted_gcode_reads_back_with_the_same_axes_and_bead_lines():
    plate = slice_file("ramp_45.stl")[0]
    r = slicer.run(plate, MOCK)
    tp = build_toolpath(r.text, MARKERS)  # the dialect parses: unit vectors, G0/G1 only
    tilted = [m for m in tp.moves if m.deposit and m.tool is not None]
    assert tilted and max(m.tool.tilt_deg for m in tilted) == pytest.approx(45.0, abs=0.1)
    assert all(m.tool.turn_deg is None for m in tilted)  # the turn about the wire is left free
    flags = [d for d in r.diagnostics if d.code == "SLICE_TILT"]
    assert flags and "MOCK" in flags[0].message


def test_vertical_beads_after_tilted_ones_reset_the_axis():
    plate = slice_file(stl_binary(box_tris(-30, -30, 0, 30, 30, 4) + box_tris(-20, -2, 4, 40, 2, 10)))[0]
    text = slicer.run(plate, MOCK).text
    tp = build_toolpath(text, MARKERS)
    axes = [m.tool for m in tp.moves if m.deposit]
    assert any(a is not None and a.tilt_deg > 10 for a in axes)
    first = next(i for i, a in enumerate(axes) if a is not None)
    assert all(a is not None for a in axes[first:])  # modal from the first axis on
    assert any(a.axis == (0.0, 0.0, 1.0) for a in axes[first:])  # vertical beads say so explicitly


def test_lead_lag_turns_the_torch_along_the_travel():
    _, layers, _, _ = slice_file(stl_binary(box_tris(0, 0, 0, 60, 40, 4)), deposition=dep(lead_lag_deg=10.0),
                                 perimeters=1, infill=False)
    b = layers[1].beads[0]
    assert b.axes is not None  # lead/lag applies on every bead, even a flat one
    seg = np.diff(b.pts, axis=0)
    unit = seg / np.hypot(*seg.T)[:, None]
    lean = math.sin(math.radians(10.0))
    checked = {"side": 0, "corner": 0}
    for k in range(1, len(b.pts) - 1):
        before, after = unit[k - 1], unit[k]
        if before @ after > 0.999:  # inside a straight side: the axis the move ARRIVES with
            # push: the wire leans ahead, so the axis (wire tip up the torch) leans back against the travel
            assert float(b.axes[k, :2] @ before) == pytest.approx(-lean, abs=0.02)
            assert abs(float(b.axes[k, 0] * before[1] - b.axes[k, 1] * before[0])) < 0.02  # and not sideways
            checked["side"] += 1
        elif abs(before @ after) < 0.01:  # a square corner: half way between the two directions
            assert float(b.axes[k, :2] @ before) == pytest.approx(float(b.axes[k, :2] @ after), abs=0.02)
            assert float(b.axes[k, :2] @ (before + after)) / math.sqrt(2) == pytest.approx(-lean, abs=0.02)
            checked["corner"] += 1
    assert checked["side"] >= 4 and checked["corner"] >= 3


def test_max_tilt_below_the_horizontal_posture_keeps_the_flat_limit():
    _, layers, findings, _ = slice_file("ramp_30.stl", deposition=dep(max_tilt_deg=20.0))
    assert max(tilt_of(b).max() for L in layers for b in L.beads if b.axes is not None) <= 20.0 + 1e-6
    flags = codes(findings, "SLICE_BEAD_OVERHANG")
    assert flags and "flat position" in flags[0].message and "limit of 20" in flags[0].message


@pytest.mark.parametrize("tilt, slope, pos", [(0, 0, "flat"), (29.9, 0, "flat"), (30, 0, "horizontal"),
                                              (100, 0, "horizontal"), (100.1, 0, "overhead"), (10, 60, "vertical_up")])
def test_weld_position_classification(tilt, slope, pos):
    assert slicer.weld_position(tilt, slope) == pos


def test_session_uses_the_config_deposition_and_reslices_when_it_changes():
    from fastapi.testclient import TestClient

    from arc3d_krl.app.server import create_app
    from arc3d_krl.app.session import Session

    client = TestClient(create_app(Session(settings_path=None), "t"))
    h = {"X-Arc3d-Token": "t"}
    s = client.post("/api/model/import?name=r.stl&mode=replace", content=(PARTS / "ramp_45.stl").read_bytes(),
                    headers={**h, "content-type": "application/octet-stream"}).json()
    assert s["plate"]["stats"]["torch"] == "tilt" and s["plate"]["stats"]["flagged_beads"] == 0
    sec = next(x for x in s["config"]["sections"] if x["name"] == "deposition")
    values = {**sec["values"], "overhang_limit_deg": {**sec["values"]["overhang_limit_deg"], "horizontal": 40.0}}
    r = client.put("/api/config/sections/deposition", json={"status": "mock", "values": values, "note": sec["note"],
                                                           "verified_by": None, "verified_on": None}, headers=h)
    assert r.status_code == 200, r.text
    s = client.get("/api/session", headers=h).json()
    assert s["plate"]["stats"]["flagged_beads"] > 0  # 45 deg is now beyond the horizontal limit
    assert any(d["code"] == "SLICE_BEAD_OVERHANG" and d["text"] == "M100" for d in s["program"]["diagnostics"])


def test_viewer_data_tool_axis_per_move_and_overhang_per_line():
    from fastapi.testclient import TestClient

    from arc3d_krl.app.server import create_app
    from arc3d_krl.app.session import Session

    client = TestClient(create_app(Session(settings_path=None), "t"))
    h = {"X-Arc3d-Token": "t"}
    s = api_view(client, client.post("/api/model/import?name=r.stl&mode=replace", content=(PARTS / "ramp_60.stl").read_bytes(),
                                     headers={**h, "content-type": "application/octet-stream"}), h)
    moves = s["program"]["moves"]
    tilted = [m for m in moves if m["deposit"] and m["tool_axis"]]
    assert tilted and all(abs(sum(c * c for c in m["tool_axis"]) - 1) < 1e-3 for m in tilted)
    assert all(m["turn_deg"] is not None for m in tilted)  # the turn the KRL uses
    over = s["plate"]["overhang"]
    welded = {m["line"] for m in moves if m["deposit"]}
    assert set(over["lines"]) == welded  # one entry per welded G-code line
    beyond = [a for a, lim in zip(over["alpha_deg"], over["limit_deg"]) if a is not None and lim is not None and a > lim]
    assert beyond and max(beyond) == pytest.approx(60, abs=1.5)  # the 60 deg ramp, past the 50 deg limit
    assert s["program"]["robot"]["model"]["wrist_singularity_deg"] == 1.0


def test_overhang_is_measured_without_deposition_too():
    plate = slice_file("ramp_45.stl")[0]
    r = slicer.run(plate, None)
    assert r.overhang["lines"] and max(a for a in r.overhang["alpha_deg"] if a is not None) == pytest.approx(45, abs=1.5)
    assert set(r.overhang["limit_deg"]) == {None}  # no limits without [deposition]


def _signed_area(pts):
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * float((x * np.roll(y, -1) - np.roll(x, -1) * y).sum())


def test_loops_alternate_direction_when_the_torch_tilts():
    """A torch tilted outward all round a loop turns once about the vertical per lap: laps all one
    way wind the wrist up a turn per loop. Tilted closed loops go back and forth (each keeps its
    start); loops the torch welds vertical (the cone's first layer, every loop without [deposition])
    stay counter-clockwise: nothing winds there."""
    cone = stl_binary(tube_tris(20, 15, 40, n=96, r_out_top=20 + 40 * math.tan(math.radians(30)),
                                r_in_top=15 + 40 * math.tan(math.radians(30))))
    _, layers, _, stats = slice_file(cone)
    assert stats["tilted_beads"]
    tilted = [b for L in layers for b in L.beads if b.closed and b.axes is not None]
    signs = [np.sign(_signed_area(b.pts)) for b in tilted]
    assert len(signs) > 4 and all(a == -b for a, b in zip(signs, signs[1:]))
    assert all(_signed_area(b.pts) > 0 for L in layers for b in L.beads if b.closed and b.axes is None)
    _, flat, _, _ = slice_file(cone, deposition=None)
    assert all(_signed_area(b.pts) > 0 for L in flat for b in L.beads if b.closed)


def test_tilted_cone_does_not_wind_the_wrist_up():
    """The 30 deg cone with the mock cell: no move without a workable pose and no A4/A6 run past its
    limits (before loops alternated, A6 ran out after two layers)."""
    from arc3d_krl.analysis import analyze

    cfg = load_config(MOCK_CONFIG)
    cone = stl_binary(tube_tris(20, 15, 40, n=96, r_out_top=20 + 40 * math.tan(math.radians(30)),
                                r_in_top=15 + 40 * math.tan(math.radians(30))))
    plate, _, _, _ = slice_file(cone)
    v = analyze(slicer.run(plate, cfg.deposition()).text, cfg, None, "cone.gcode", None)
    codes_ = {d["code"] for d in v["diagnostics"] if d["severity"] == "error"}
    assert not codes_ & {"ROBOT_POSE_INFEASIBLE", "ROBOT_JOINT_LIMIT"}


@pytest.mark.parametrize("lead", [0.0, 10.0])
def test_only_walls_tilt_infill_stays_vertical(lead):
    """Infill rows are welded onto the layer below: they keep the vertical torch (only lead/lag
    leans them along the travel), while the wall beads lean out over the overhang. The infill's
    overhang is still measured."""
    # a solid square cup, 20 mm across at the bottom and 80 at the top, 12 high: a 68 deg overhang,
    # wider per layer than the perimeter, so the infill reaches out over it too
    c = np.array([[x * w / 2, y * w / 2, z] for z, w in ((0.0, 20.0), (12.0, 80.0)) for y in (-1, 1) for x in (-1, 1)])
    quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    cup = stl_binary([t for a, b, cc, d in quads for t in ((c[a], c[b], c[cc]), (c[a], c[cc], c[d]))])
    _, layers, _, _ = slice_file(cup, dep(lead_lag_deg=lead), infill=True)
    infill = [b for L in layers for b in L.beads if b.kind == "infill"]
    walls = [b for L in layers for b in L.beads if b.kind != "infill" and b.axes is not None]
    assert infill and walls
    assert any(np.nanmax(np.nan_to_num(b.alpha, nan=90.0)) > 10 for b in infill)  # the infill does overhang
    assert max(tilt_of(b).max() for b in walls) > 30
    for b in infill:
        assert b.alpha is not None
        if b.axes is not None:
            assert tilt_of(b).max() <= lead + 0.5


@pytest.mark.parametrize("flat_limit, tilts", [(40.0, False), (20.0, True)])
def test_vertical_first_tilt_only_past_the_flat_limit(flat_limit, tilts):
    """A cone shell flaring out at 35 deg (both walls). Up to the [deposition] flat limit the
    vertical torch welds the overhang as it is; past it, the walls tilt."""
    t = math.tan(math.radians(35.0))
    cone = stl_binary(tube_tris(20, 15, 40, n=96, r_out_top=20 + 40 * t, r_in_top=15 + 40 * t))
    limits = {**MOCK.overhang_limit_deg, "flat": flat_limit}
    _, layers, _, stats = slice_file(cone, dep(overhang_limit_deg=limits))
    alpha = np.concatenate([np.nan_to_num(b.alpha, nan=90.0) for L in layers[2:] for b in L.beads])
    assert np.median(alpha) == pytest.approx(35.0, abs=1.0)  # the overhang is measured either way
    max_tilt = max((tilt_of(b).max() for L in layers for b in L.beads if b.axes is not None), default=0.0)
    if tilts:
        assert stats["tilted_beads"] and max_tilt > flat_limit
    else:
        assert max_tilt < slicer.TILT_MIN_DEG + 1e-9 and not stats["tilted_beads"]


@pytest.mark.parametrize("lean", [30.0, 40.0])
def test_a_thin_wall_that_leans_tilts_the_torch_over_the_overhang_all_round(lean):
    """A 5 mm tube leaning towards +X, welded as one bead through the wall: every layer sits further
    towards +X, so the bead overhangs on the outside of the tube on its +X half and on the inside on
    its -X half, on its left along one and on its right along the other. Every tilted point leans
    towards +X. Before, one side was chosen for the whole bead and half the loop leaned the torch
    into the wall (about as many points with TX < 0 as with TX > 0)."""
    shear = math.tan(math.radians(lean))
    tris = [tuple(p + np.array([shear * p[2], 0.0, 0.0]) for p in t) for t in tube_tris(30, 25, 40, n=96)]
    plate, layers, findings, stats = slice_file(stl_binary(tris))
    towards = away = 0
    for layer in layers:
        for bead in layer.beads:
            if bead.axes is None:
                continue
            tilted = bead.axes[:, 2] < 0.999
            towards += int((bead.axes[tilted, 0] > 0).sum())
            away += int((bead.axes[tilted, 0] <= 0).sum())
    assert towards > 100 and away == 0, (towards, away)


def half_flared_tube(r=40.0, t=4.0, h=24.0, n=120):
    """A thin-walled tube whose wall flares out over half its circumference (up to 45 deg at the
    middle of that half, less towards its ends) and stands vertical over the other half: along
    each layer's bead the overhang grows past the flat limit, where the torch has to start
    tilting (0 to 31 deg at once), and falls below it again."""
    def ring(z, inner):
        out = []
        for k in range(n):
            a = 2 * math.pi * k / n
            flare = z * max(0.0, math.sin(a))  # 45 deg at its middle: out by as much as up
            rad = r + flare - (t if inner else 0.0)
            out.append(np.array([rad * math.cos(a), rad * math.sin(a), z]))
        return out

    tris = []
    levels = np.linspace(0.0, h, 13)
    for z0, z1 in zip(levels[:-1], levels[1:]):
        o0, o1, i0, i1 = ring(z0, False), ring(z1, False), ring(z0, True), ring(z1, True)
        for k in range(n):
            j = (k + 1) % n
            tris += [(o0[k], o0[j], o1[j]), (o0[k], o1[j], o1[k]), (i0[k], i1[j], i0[j]), (i0[k], i1[k], i1[j])]
    ob, ib, ot, it = ring(0.0, False), ring(0.0, True), ring(h, False), ring(h, True)
    for k in range(n):
        j = (k + 1) % n
        tris += [(ob[k], ib[j], ob[j]), (ob[k], ib[k], ib[j]), (ot[k], ot[j], it[j]), (ot[k], it[j], it[k])]
    return stl_binary(tris)


def test_the_torch_turns_into_an_overhang_without_a_step():
    """Where an overhang starts part way along a bead, the torch is at the full tilt there and
    has turned in evenly over the two bead widths before it. Before, it ramped up to half the
    tilt and then stepped to the full one at the edge of the overhang: 20 deg and more between
    two points 2 mm apart, hundreds of times on a corpus part."""
    _, layers, _, _ = slice_file(half_flared_tube())
    beads = [b for L in layers[3:] for b in L.beads if b.axes is not None]
    assert beads
    worst = 0.0
    for b in beads:
        tilt = tilt_of(b)
        assert tilt.max() > 40 and tilt.min() < 1  # the flared half leans, the far side of the vertical half does not
        step = np.degrees(np.arccos(np.clip((b.axes[:-1] * b.axes[1:]).sum(axis=1), -1, 1)))
        worst = max(worst, float(step.max()))
    assert worst < 15.0, worst


def test_the_torch_passes_through_vertical_where_the_open_side_changes():
    """A straight wall bead whose support below lies to its right along the first half and to its
    left along the second (a thin wall whose contour crosses the one below, as on a vase lying on
    its side). It leans out one way, then the other; at the change it must be vertical. Before, it
    was at the full tilt on both sides of the change: 90 deg between two points 2 mm apart."""
    st = slicer.SliceSettings.for_bead(6.0, 2.0)
    bead = slicer.Bead(np.array([[0.0, 0.0], [80.0, 0.0]]), False, "wall")

    def box(x0, y0, x1, y1):
        return slicer._to_int(np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]))

    below = [box(-10, -7, 40, -1), box(40, 1, 90, 7)]  # the bead runs 1 mm outside the edge of each
    zone = [box(-20, -20, 100, 20)]
    slicer._orient_layer([bead], below, zone, 5, st, MOCK, [])
    assert bead.axes is not None
    x, tilt = bead.pts[:, 0], tilt_of(bead)
    lean_y = bead.axes[:, 1]
    assert tilt[x < 20].min() > 40 and tilt[x > 60].min() > 40  # the full tilt away from the change
    assert lean_y[x < 20].min() > 0.6 and lean_y[x > 60].max() < -0.6  # away from the support: to opposite sides
    assert tilt[np.abs(x - 40) < 1.5].max() < 8  # vertical where the side changes
    step = np.degrees(np.arccos(np.clip((bead.axes[:-1] * bead.axes[1:]).sum(axis=1), -1, 1)))
    assert step.max() < 15, step.max()
