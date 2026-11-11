"""As-built collision check: the part deposited so far is an obstacle ([process])."""

import numpy as np
import pytest

from arc3d_krl.analysis import analyze
from arc3d_krl.config import parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.export import convert_text
from arc3d_krl.robot import BeadGrid, band_points

from conftest import ARCS, SQUARE

START = "G21\nG90\nG0 X100 Y100 Z30\n"  # lines 1-3
BEAD = "G1 Z1 F600\nM100\nG1 X150 F480\nM101\n"  # lines 4-7: bead 1 along X at Y100, top Z1


def _issues(v):
    return [i for i in v["robot"]["issues"] if i["kind"] == "collision"]


def _run(cfg, body):
    return analyze(START + body, cfg, None, "t.gcode", None)


def test_examples_pass(mock_cfg):
    for path in (SQUARE, ARCS):
        v = analyze(path.read_text(encoding="utf-8"), mock_cfg, None, path.name, None)
        assert v["ok"], v["diagnostics"]
        assert v["robot"]["summary"]["as_built"] == "checked"
        assert v["checks"]["as_built_collisions"] == "passed (nominal model, NOT VERIFIED; bead geometry NOT VERIFIED; bead 6 x 2 mm)"


def test_travel_dragged_across_a_bead(mock_cfg, tmp_path):
    body = BEAD + "G0 Z10\nG0 X125 Y80\nG1 Z1 F600\nG1 Y120\nG0 Z10\n"  # line 11 crosses bead 1 at its top
    v = _run(mock_cfg, body)
    (issue,) = _issues(v)
    assert issue["line"] == 11 and issue["severity"] == "error"
    assert "travel TCP passes 0.0 mm from bead 1 (layer 0, deposited at G-code L6)" in issue["message"]
    assert v["stage_failed"] == "robot" and v["krl"] is None
    assert v["checks"]["as_built_collisions"].startswith("FAILED")
    assert v["checks"]["collisions"].startswith("passed")  # the cell boxes are fine
    bad = [s for s in v["robot"]["samples"] if not s["ok"]]
    assert [s["move"] for s in bad] == [issue["move"]]
    with pytest.raises(ConversionError) as e:
        convert_text(START + body, "t.gcode", mock_cfg, tmp_path / "out")
    assert e.value.stage == "robot"


@pytest.mark.parametrize("z, ok", [(1.5, False), (2.4, False), (2.6, True), (6, True)])
def test_clearance_above_the_bead_top(mock_cfg, z, ok):
    # clearance 1 mm + 0.5 mm sampling allowance above the top at Z1
    body = BEAD + f"G0 Z10\nG0 X125 Y80\nG1 Z{z} F600\nG1 Y120\nG0 Z10\n"
    assert (not _issues(_run(mock_cfg, body))) is ok


def test_travel_next_to_a_bead_end_or_start_is_allowed(mock_cfg):
    # Leaving the bead end without lifting: the first 10 mm are exempt...
    assert not _issues(_run(mock_cfg, BEAD + "G1 X158 F600\nG0 Z10\n"))
    # ...but going back over the bead is not (and the lift then starts on the bead top).
    (issue,) = _issues(_run(mock_cfg, BEAD + "G1 X100 F600\nG0 Z10\n"))  # one run: lines 8-9
    assert (issue["line"], issue["last_line"], issue["bead"]) == (8, 9, 1)
    assert "on 2 consecutive moves (L8–L9)" in issue["message"]
    # Arriving at a new bead's start low over the old one: the last 10 mm are exempt.
    body = BEAD + "G0 Z10\nG0 X150 Y106\nG1 Z1 F600\nM100\nG1 X100 F480\nM101\nG0 Z10\n"
    assert not _issues(_run(mock_cfg, body))  # bead 2 overlaps bead 1 (normal), descent at 6 mm


def test_torch_hits_an_earlier_wall_when_tilted(centreline_cfg):
    mock_cfg = centreline_cfg  # the torch as its centre line (flange -> TCP)
    tilted = parse_config(mock_cfg.raw_text.replace("a = 0.0\nb = 90.0\nc = 0.0", "a = 0.0\nb = 45.0\nc = 0.0"))
    body = (
        "G1 Z10 F600\nM100\nG1 Y200 F480\nM101\nG0 Z40\n"  # a tall bead (wall) at X100, top Z10 (lines 4-8)
        "G0 X110 Y100\nG1 Z1 F600\nM100\nG1 Y200 F480\nM101\nG0 Z40\n"  # bead 2 at X110 (lines 9-14)
    )
    assert not _issues(_run(mock_cfg, body))  # vertical torch: clear
    v = _run(tilted, body)
    hits = _issues(v)
    assert hits and all(
        "as-built collision: torch comes within" in i["message"] or "as-built collision: robot too close to" in i["message"]
        for i in hits
    )
    assert all("bead 1 (layer 1, deposited at G-code L6)" in i["message"] for i in hits)
    # while welding bead 2 (L12), as part of one run of consecutive moves
    assert any(i["line"] <= 12 <= i.get("last_line", i["line"]) for i in hits)


def test_process_unknown_is_not_checked(mock_cfg):
    cfg = parse_config(mock_cfg.raw_text.replace('[process]\nstatus = "mock"', '[process]\nstatus = "unknown"'))
    v = _run(cfg, BEAD + "G0 Z10\nG0 X125 Y80\nG1 Z1 F600\nG1 Y120\nG0 Z10\n")
    assert v["ok"] and v["robot"]["summary"]["as_built"] == "not_checked"
    assert v["checks"]["as_built_collisions"] == "NOT CHECKED ([process] is unknown)"
    assert any(d["code"] == "ROBOT_AS_BUILT_NOT_CHECKED" for d in v["diagnostics"])


def test_not_checked_summary_when_robot_not_checked(mock_cfg):
    cfg = parse_config(mock_cfg.raw_text.replace('[robot]\nstatus = "mock"', '[robot]\nstatus = "unknown"'))
    v = analyze(SQUARE.read_text(encoding="utf-8"), cfg, None, "square.gcode", None)
    assert v["robot"]["summary"]["as_built"] == "not_checked"
    assert v["checks"]["as_built_collisions"].startswith("NOT CHECKED")


@pytest.mark.parametrize(
    "change",
    [
        ("bead_width_mm = 6.0", "bead_width_mm = 1.0"),  # narrower than tall
        ("bead_height_mm = 2.0", "bead_height_mm = nan"),
        ("bead_height_mm = 2.0", "bead_height_mm = 0"),
        ("\nclearance_mm = 1.0\n", "\nclearance_mm = -1\n"),
        ("\nclearance_mm = 1.0\n", "\nclearence_mm = 1.0\n"),
    ],
)
def test_process_validation(mock_cfg, change):
    with pytest.raises(ConversionError) as e:
        parse_config(mock_cfg.raw_text.replace(*change))
    assert e.value.errors[0].code in ("CFG_VALUE", "CFG_UNKNOWN_KEY", "CFG_MISSING")


def test_bead_slab_geometry():
    # One bead along X, top at z=0: width 6, height 2. Reach 10 keeps it one grid piece, so
    # segment index 0 is the whole bead (shorter cells split it: test_qa_hardening).
    g = BeadGrid(np.array([[0.0, 0, 0]]), np.array([[10.0, 0, 0]]), np.array([0]), 6.0, 2.0, reach=10.0)
    seg = np.zeros(5, dtype=int)
    pts = np.array([[5, 0, 1.0], [5, 4, -1.0], [5, 3, 0.0], [12, 0, -1.0], [5, 0, -1.0]])
    assert g.distance(pts, seg) == pytest.approx([1.0, 1.0, np.sqrt(2) - 1, 1.0, -1.0])
    # Only segments deposited before the query position count.
    pi, si, d = g.nearest_hits(pts[:1], np.array([1]), np.array([1.5]))
    assert pi.tolist() == [0] and d == pytest.approx([1.0])
    assert g.nearest_hits(pts[:1], np.array([0]), np.array([1.5]))[0].size == 0


def test_band_points_cover_only_the_low_part():
    a, b = np.array([[0.0, 0, 0]]), np.array([[0.0, 0, 100]])
    p, k, t = band_points(a, b, np.array([10.0]), 2.0)
    assert p[:, 2].max() == pytest.approx(10.0) and p[:, 2].min() == 0 and np.diff(p[:, 2]).max() <= 2.0 + 1e-9
    assert band_points(a + 50, b + 50, np.array([10.0]), 2.0)[0].size == 0


def test_as_built_issues_name_the_bead_and_layer(centreline_cfg):
    mock_cfg = centreline_cfg  # the torch as its centre line (flange -> TCP)
    v = _run(mock_cfg, BEAD + "G0 Z10\nG0 X125 Y80\nG1 Z1 F600\nG1 Y120\nG0 Z10\n")
    (issue,) = _issues(v)
    assert issue["bead"] == 1 and issue["layer"] == 0
    assert "bead 1 (layer 0, deposited at G-code L6)" in issue["message"]  # message unchanged
    tilted = parse_config(mock_cfg.raw_text.replace("a = 0.0\nb = 90.0\nc = 0.0", "a = 0.0\nb = 45.0\nc = 0.0"))
    wall = "G1 Z10 F600\nM100\nG1 Y200 F480\nM101\nG0 Z40\nG0 X110 Y100\nG1 Z1 F600\nM100\nG1 Y200 F480\nM101\nG0 Z40\n"
    hits = _issues(_run(tilted, wall))
    assert hits and all((i["bead"], i["layer"]) == (1, 1) for i in hits)


def test_other_issue_kinds_have_no_bead_fields(mock_cfg):
    far = parse_config(mock_cfg.raw_text.replace("work_volume_max = [304.8, 457.2, 600.0]", "work_volume_max = [5000.0, 5000.0, 4000.0]"))
    v = analyze("G21\nG90\nG0 X10 Y10 Z5\nG1 X4000 Y4000 Z300 F600\n", far, None, "far.gcode", None)
    assert v["robot"]["issues"] and all("bead" not in i and "layer" not in i for i in v["robot"]["issues"])


def test_runs_split_when_a_different_bead_is_hit(mock_cfg):
    # Two beads side by side; one long travel at bead height crosses both: move by move the
    # bead hit changes, so the issues stay separate (one per bead), not one run.
    body = (
        BEAD  # bead 1 at Y100 (lines 4-7)
        + "G0 Z10\nG0 X100 Y140\nG1 Z1 F600\nM100\nG1 X150 F480\nM101\nG0 Z10\n"  # bead 2 at Y140 (lines 8-14)
        + "G0 X125 Y80\nG1 Z1 F600\nG1 Y120\nG1 Y160\nG0 Z10\n"  # lines 15-19: L17 crosses bead 1, L18 bead 2
    )
    hits = _issues(_run(mock_cfg, body))
    assert [(i["line"], i["bead"], "last_line" in i) for i in hits] == [(17, 1, False), (18, 2, False)]


@pytest.mark.parametrize("b", [1.0, 12.0, 45.0])
def test_torch_lying_in_the_part_is_rejected_fast(b):
    """A torch tilted almost sideways drags through the part on every move. The check must stay
    fast (it took minutes when one grid was sized for the forearm) and still fail loudly."""
    import re
    import time

    from conftest import MOCK_CONFIG, ROOT

    text = re.sub(r"(?m)^(\[orientation\][\s\S]*?^)b = [-0-9.]+", lambda m: m.group(1) + f"b = {b}", MOCK_CONFIG.read_text(encoding="utf-8"), count=1)
    t0 = time.perf_counter()
    v = analyze((ROOT / "examples" / "round_tube.gcode").read_text(encoding="utf-8"), parse_config(text), None, "rt", None)
    assert time.perf_counter() - t0 < 10.0
    assert not v["ok"] and v["stage_failed"] == "robot"
    assert "ROBOT_COLLISION" in {d["code"] for d in v["diagnostics"]}


def test_a_short_travel_through_an_earlier_bead_to_a_start_is_a_collision(mock_cfg):
    """A travel move that ends at a bead start is exempt from the clearance over its last 10 mm (the
    wire tip is next to material there). It was exempt from everything: a tip dragged through an
    earlier bead, half a mm under its top, on its way to the start passed. Now the tip may be next
    to material there, not inside it."""
    # bead 1 runs along X at Y100, top at Z1; come down beside it at Y106, 0.5 mm under its top,
    # then travel 10 mm across it to Y96 and start bead 2 there
    body = BEAD + "G0 Z10\nG0 X125 Y106\nG1 Z0.5 F600\nG1 Y96\nM100\nG1 X150 F480\nM101\nG0 Z10\n"
    issues = _issues(_run(mock_cfg, body))
    assert issues and all(i["severity"] == "error" for i in issues)
    assert any("travel TCP goes 0.5 mm into bead 1" in i["message"] for i in issues), [i["message"] for i in issues]


def test_the_coarse_first_look_never_loses_a_hit(mock_cfg):
    """A fat link is first compared with a few spheres that hold every bead piece, and only the
    points near one go on to the pieces themselves. Every point with a bead within the limit must
    be among them, and only beads deposited before the point count, as in the exact test."""
    from arc3d_krl import robot
    from arc3d_krl.toolpath import build_toolpath_for
    from test_slicer import sliced, stl_binary, tube_tris

    text = sliced(stl_binary(tube_tris(60, 48, 30))).text  # a ring of beads 120 mm across, 15 layers
    moves = build_toolpath_for(text, mock_cfg).moves
    ends = np.array([m.end for m in moves], dtype=float)
    starts = np.array([m.start if m.start is not None else m.end for m in moves], dtype=float)
    built = robot.AsBuilt(moves, starts, ends, mock_cfg.process())
    rng = np.random.default_rng(11)
    p = rng.uniform([-320, -320, -60], [320, 320, 320], (6000, 3))
    order = rng.integers(0, len(moves), 6000)
    used = 0
    for limit in (15.3, 62.0, 170.0, 235.0):
        fine_p, _, _ = built.grid_for(limit).nearest_hits(p, order, np.full(len(p), limit))
        coarse = built.coarse_for(limit)
        if coarse is None:  # a thin link: as many spheres as pieces, nothing to gain
            continue
        used += 1
        near, _, _ = coarse.nearest_hits(p, order, np.full(len(p), limit))
        assert set(fine_p.tolist()) <= set(near.tolist()), limit
        assert fine_p.size and near.size < len(p), limit  # some hits, and the look does leave points out
        assert coarse.a.shape[0] * 2 <= built.grid_for(limit).a.shape[0]
    assert used >= 2
