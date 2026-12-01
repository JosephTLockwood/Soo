"""The Rust kernel (rust/arc3d_kernel, arc3d_krl/kernel.py) against the numpy reference.

Two kinds of statement, as in docs/ARCHITECTURE.md ("The Rust kernel"):

- The same to the bit, given the same numbers: the box test, the bead queries (as-built), the
  dynamic programme. They use only + - * / sqrt in the reference's order.
- The same within rounding: the forward kinematics and the capsule ends (numpy multiplies
  matrices in OpenBLAS, whose order of operations depends on the CPU). Bound here: 1e-9 mm, over a
  thousand times what was measured (7e-13 mm at most over 1.06 million capsule ends up to 1.5 m
  from ROBROOT, three steps of a double there), and a million times less than the 0.001 mm the
  G-code is written to.

And the planner's decisions, the check and the KRL of whole programs are the same with and without
the kernel. The broad corpus is compared by tools/corpus/time_gcode.py (not in the test run: the
parts are not committed and the reference takes minutes).

Without the kernel installed only the first test runs: the rest is the reference alone, which the
other test files cover."""

import json
import re

import numpy as np
import pytest

from arc3d_krl import kernel, planner, robot
from arc3d_krl.analysis import analyze
from arc3d_krl.config import CellBox, load_config, parse_config
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath_for

from conftest import MOCK_CONFIG, ROOT, legacy_tool, without_torch
from test_planner import square, wound

needs_kernel = pytest.mark.skipif(not kernel.AVAILABLE, reason=f"the Rust kernel is not used: {kernel.REASON}")
ROUNDING_MM = 1e-9
VASE = ROOT / "tests" / "data" / "vase_layers_1-3.gcode"
LEANING = "TX0.5 TY0 TZ0.866"


def wall(layers=6, side=40.0) -> str:
    """A rail at Z 20, then a square wall next to it, torch leaning 30 deg towards the rail with
    the turn free: the torch, turned the wrong way, is in the wall already built, and on the side
    next to the rail it reaches the rail from some layer on whatever its turn."""
    h = side / 2
    out = ["G21", "G90", f"G0 X{h + 5} Y{-h} Z30", "G1 Z20 F1200", "M100", f"G1 Y{h} F480", "M101", "G0 Z30"]
    for k in range(layers):
        z = 2.0 * (k + 1)
        out += [f"G0 X{-h} Y{-h} Z{z + 10} {LEANING}", f"G1 Z{z} F1200", "M100", f"G1 X{h} F480", f"G1 Y{h}", f"G1 X{-h}",
                f"G1 Y{-h}", "M101", f"G0 Z{z + 20}"]
    return "\n".join(out) + "\n"


def configs() -> dict:
    mock = MOCK_CONFIG.read_text(encoding="utf-8")
    one_forearm = re.sub(r"\nforearm_capsules = \[.*?\n\]\n", "\n", mock, flags=re.S).replace(
        "\nclearance_mm = 1.0\n", "\nclearance_mm = 2.0\n")
    return {"mock": load_config(MOCK_CONFIG), "one forearm capsule": parse_config(one_forearm),
            "torch as a line": parse_config(without_torch(legacy_tool(mock)))}


@pytest.fixture(scope="module", params=["mock", "one forearm capsule", "torch as a line"])
def case(request):
    """A scene with the kernel and the postures the planner would test in it: every candidate turn
    of every move of a leaning wall, in two arm configurations."""
    cfg = configs()[request.param]
    tp = build_toolpath_for(wall(), cfg)
    p = planner._Planner(tp, plan(tp, cfg), cfg)
    p._candidates()
    q, mv = [], []
    for branch in (0, 2):
        qb, reach = robot.inverse(p.m.dims, p.c_flange_rot, p.c_flange, branch)
        q.append(qb[reach])
        mv.append(p.c_move[reach])
    return p.scene, np.vstack(q), np.concatenate(mv)


def reference_collide(scene, q, move_of, built=True):
    k, scene.kernel = scene.kernel, None
    try:
        return scene.collide(q, move_of, built=built)
    finally:
        scene.kernel = k


def by_posture(segments, labels):
    """The reference's segments (one entry per link, arrays over postures) as the kernel's test
    entries take them: flat arrays ordered by posture, links in the reference's order."""
    n = len(segments[0][1])
    pose = np.tile(np.arange(n), len(segments))
    slot = np.repeat([labels.index(s[0]) for s in segments], n)
    a, b = np.concatenate([s[1] for s in segments]), np.concatenate([s[2] for s in segments])
    r = np.repeat([float(s[3]) for s in segments], n)
    ok = np.concatenate([s[4] for s in segments])
    o = np.argsort(pose, kind="stable")
    c = np.ascontiguousarray
    return c(pose[o]), c(slot[o]), c(a[o]), c(b[o]), c(r[o]), c(ok[o])


def test_without_the_kernel_the_reference_runs(monkeypatch):
    """ARC3D_NO_KERNEL, or no arc3d_kernel installed: scenes have no kernel and planning works."""
    monkeypatch.setattr(kernel, "ACTIVE", False)
    cfg = load_config(MOCK_CONFIG)
    tp = build_toolpath_for(square(LEANING), cfg)
    p = planner._Planner(tp, plan(tp, cfg), cfg)
    assert p.scene.kernel is None
    _, check = p.run()
    assert check.checked and not check.errors


@needs_kernel
@pytest.mark.parametrize("built", [False, True])
def test_links_and_torch_are_where_the_reference_puts_them(case, built):
    """Forward kinematics, forearm and torch capsules, the nozzle's rim: the same links in the same
    order with the same radii, usable for the same postures, their ends within rounding."""
    scene, q, _ = case
    k = scene.kernel
    fk = robot.forward(scene.m.dims, q)
    tcp = scene.tcp_of(fk)
    if built:
        ref = scene.built.link_segments(fk, tcp, scene.to_work, scene.capsules, scene.m)
    else:
        ref = robot.robot_segments(fk, tcp, scene.capsules, scene.m)
    pose, slot, a, b, r, ok = k.scene.segments(np.ascontiguousarray(q), built)
    # the reference lists a rim for every posture once one posture has it (not usable elsewhere)
    want = [(i, label, sa[i], sb[i], float(sr), bool(use[i])) for i in range(len(q)) for label, sa, sb, sr, use in ref
            if use[i] or not label.endswith(" rim")]
    assert len(want) == len(pose)
    assert [w[0] for w in want] == pose.tolist()
    assert [w[1] for w in want] == [k.labels[s] for s in slot]
    assert [w[4] for w in want] == r.tolist()
    assert [w[5] for w in want] == ok.tolist()
    worst = max(float(np.abs(np.array([w[2] for w in want]) - a).max()), float(np.abs(np.array([w[3] for w in want]) - b).max()))
    assert worst < ROUNDING_MM
    assert any(label.endswith(" rim") for _, label, *_ in want) == bool(scene.capsules)


@needs_kernel
def test_box_test_is_the_reference_to_the_bit():
    """segment_box_within on segments around a box, many of them within a hair of the limit."""
    rng = np.random.default_rng(7)
    lo, hi = np.array([-100.0, -50.0, 0.0]), np.array([200.0, 80.0, 30.0])
    n = 20000
    a = rng.uniform(-400, 500, (n, 3))
    b = a + rng.normal(0, 150, (n, 3))
    b[:500] = a[:500]  # points
    limit = 60.0
    ref = robot.segment_box_within(a, b, lo, hi, limit)
    # move each segment so that its distance is the limit give or take 1e-9 .. 1 mm
    d = robot.segment_box_distance(a, b, lo, hi)
    away = (np.clip(a, lo, hi) - a)
    away /= np.maximum(np.linalg.norm(away, axis=1), 1e-9)[:, None]
    shift = (d - limit + rng.choice([-1, 1], n) * 10.0 ** rng.uniform(-9, 0, n))[:, None] * away
    a2, b2 = a + shift, b + shift
    ref2 = robot.segment_box_within(a2, b2, lo, hi, limit)
    assert 0.02 < ref.mean() < 0.98 and 0.2 < ref2.mean() < 0.8
    for x, y, want in ((a, b, ref), (a2, b2, ref2)):
        got = kernel._k.segment_box_within(np.ascontiguousarray(x), np.ascontiguousarray(y), lo.tolist(), hi.tolist(), limit, 40)
        assert np.array_equal(got, want)


@needs_kernel
def test_cell_test_is_the_reference_to_the_bit(case):
    """The [cell] boxes against the reference's own segments: the same postures stopped, by the same
    link at the same box (elbow down, the arm is in the table)."""
    scene, q, _ = case
    fk = robot.forward(scene.m.dims, q)
    segs = robot.robot_segments(fk, scene.tcp_of(fk), scene.capsules, scene.m)
    flat = by_posture(segs, scene.kernel.labels)
    hit, what = robot.cell_hits(scene.boxes, scene.m, segs, np.ones(len(q), dtype=bool))
    assert 0.02 < hit.mean() < 0.98
    got, slot, box, _, _ = scene.kernel.scene.cell_hits_given(len(q), *flat)
    assert np.array_equal(got, hit)
    assert [f"{scene.kernel.labels[s]} vs {scene.boxes[k].name}" for s, k in zip(slot[got], box[got])] == what[hit].tolist()


@needs_kernel
def test_cell_test_with_boxes_in_the_way_is_the_reference_to_the_bit(case):
    """... and with two more boxes next to the wrist and above it, the whole posture test too."""
    scene, q, _ = case
    wrist = robot.forward(scene.m.dims, q).points[:, 3]
    mid = np.median(wrist, axis=0)
    near = robot.RobotScene(scene.cfg, scene.moves)
    near.boxes = list(scene.boxes) + [
        CellBox(f"block {i}", tuple(c - 40.0), tuple(c + 40.0))
        for i, c in enumerate((mid + [0, 250, 0], mid + [0, 0, 300]))]
    near.kernel = kernel.scene(near)
    fk = robot.forward(near.m.dims, q)
    segs = robot.robot_segments(fk, near.tcp_of(fk), near.capsules, near.m)
    hit, what = robot.cell_hits(near.boxes, near.m, segs, np.ones(len(q), dtype=bool))
    assert len(set(what[hit])) >= 2  # more than one link and box stop postures
    got, slot, box, _, _ = near.kernel.scene.cell_hits_given(len(q), *by_posture(segs, near.kernel.labels))
    assert np.array_equal(got, hit)
    assert [f"{near.kernel.labels[s]} vs {near.boxes[k].name}" for s, k in zip(slot[got], box[got])] == what[hit].tolist()
    # and the whole posture test, kinematics included
    khit, kwhy = near.collide(q, np.zeros(len(q), dtype=int), built=False)
    rhit, rwhy = reference_collide(near, q, np.zeros(len(q), dtype=int), built=False)
    assert np.array_equal(khit, rhit) and kwhy.tolist() == rwhy.tolist()


@needs_kernel
def test_as_built_test_is_the_reference_to_the_bit(case):
    """The part as built against the reference's own segments: the same postures stopped, by the
    same link, the same distance from the same bead."""
    scene, q, move_of = case
    fk = robot.forward(scene.m.dims, q)
    segs = scene.built.link_segments(fk, scene.tcp_of(fk), scene.to_work, scene.capsules, scene.m)
    hit, info, *_ = scene.built.link_hits(segs, move_of, np.ones(len(q), dtype=bool))
    assert 0.02 < hit.mean() < 0.98  # the wall is in the way of some turns, not of all
    out = scene.kernel.scene.built_hits_given(np.ascontiguousarray(move_of, dtype=np.int64), *by_posture(segs, scene.kernel.labels))
    assert np.array_equal(out[0], hit)
    why = scene.kernel._why(*out)
    assert [why[i] for i in np.flatnonzero(hit)] == [f"as-built collision: {info[int(i)]}" for i in np.flatnonzero(hit)]


@needs_kernel
def test_posture_test_decides_as_the_reference(case):
    """RobotScene.collide and built_hits, kinematics included: the same postures stopped, for the
    same reason in the same words."""
    scene, q, move_of = case
    for built in (False, True):
        khit, kwhy = scene.collide(q, move_of, built=built)
        rhit, rwhy = reference_collide(scene, q, move_of, built=built)
        assert np.array_equal(khit, rhit)
        assert kwhy.tolist() == rwhy.tolist()
    khit, kwhy = scene.built_hits(q, move_of)
    k, scene.kernel = scene.kernel, None
    try:
        rhit, rwhy = scene.built_hits(q, move_of)
    finally:
        scene.kernel = k
    assert rhit.any() and np.array_equal(khit, rhit) and kwhy.tolist() == rwhy.tolist()


def solutions(text, cfg, monkeypatch, mode):
    """Every chain solution of planning `text`: mode "reference", "dp" (only the dynamic programme
    in Rust) or "kernel"."""
    found, tables = [], []
    solve, dp = planner._Planner._solve, kernel.chain_dp

    def recording_solve(self, *args):
        s = solve(self, *args)
        found.append(s)
        return s

    def recording_dp(*args):
        tables.append(len(args[14]))
        return dp(*args)

    with monkeypatch.context() as mp:
        mp.setattr(kernel, "ACTIVE", mode != "reference")
        if mode == "dp":
            mp.setattr(kernel, "scene", lambda scene: None)
        mp.setattr(planner._Planner, "_solve", recording_solve)
        mp.setattr(kernel, "chain_dp", recording_dp)
        tp = build_toolpath_for(text, cfg)
        new_plan, check = planner.plan_and_check(tp, plan(tp, cfg), cfg)
    return found, tables, new_plan, check


PROGRAMS = {
    "leaning wall": (wall(), "mock"),
    "leaning wall, tight cell": (wall(), "one forearm capsule"),
    "leaning wall, torch as a line": (wall(4), "torch as a line"),
    "wound wrist (regrips)": (wound(8), "mock"),
    "corner turns": (square("TX0 TY0.5 TZ0.866"), "one forearm capsule"),
    "vase, three layers": (VASE.read_text(), "mock"),
}


@needs_kernel
@pytest.mark.parametrize("name", list(PROGRAMS))
def test_search_is_the_reference_to_the_bit(name, monkeypatch):
    """Planning with only the dynamic programme in Rust: every chain's solution is the reference's,
    costs and joints to the bit. With the whole kernel: still the same solutions."""
    text, cfg_name = PROGRAMS[name]
    cfg = configs()[cfg_name]
    ref, _, ref_plan, ref_check = solutions(text, cfg, monkeypatch, "reference")
    assert ref
    for mode in ("dp", "kernel"):
        got, tables, got_plan, got_check = solutions(text, cfg, monkeypatch, mode)
        assert len(got) == len(ref) and tables
        for g, r in zip(got, ref):
            assert (g.branch, g.prim, g.sec, g.searches, g.why) == (r.branch, r.prim, r.sec, r.searches, r.why)
            for field in ("cand", "q", "node_bad", "edge_bad", "weld_turn"):
                assert np.array_equal(getattr(g, field), getattr(r, field)), field
        assert got_plan == ref_plan
        assert np.array_equal(got_check.move_joints, ref_check.move_joints, equal_nan=True)
        strip = lambda v: {k: x for k, x in v.items() if k != "implementation"}  # noqa: E731 (which one planned)
        assert strip(got_check.view) == strip(ref_check.view)
        assert got_check.view["implementation"]["posture_search"].startswith("rust" if mode == "kernel" else "numpy") or mode == "dp"
        assert [(d.severity, d.code, d.message) for d in got_check.diagnostics] == [
            (d.severity, d.code, d.message) for d in ref_check.diagnostics]


@needs_kernel
def test_the_followed_pair_tables_reach_the_kernel(monkeypatch):
    """Some program here must make the search follow every pair of a move (a table per such move),
    or the kernel's use of those tables is not tested by the test above."""
    seen = 0
    for name, (text, cfg_name) in PROGRAMS.items():
        seen += sum(solutions(text, configs()[cfg_name], monkeypatch, "dp")[1])
        if seen:
            break
    assert seen


def view(text, cfg, name):
    v = analyze(text, cfg, name=name)
    v["robot"].pop("implementation", None)  # says which implementation planned: the one thing that differs
    return json.loads(re.sub(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\+00:00", "<generated_at>", json.dumps(v, default=str)))


@needs_kernel
@pytest.mark.parametrize("path", sorted((ROOT / "examples").glob("*.gcode")) + [VASE], ids=lambda p: p.stem)
def test_whole_programs_give_the_same_view_and_krl(path, monkeypatch):
    """The ProgramView (moves, poses, robot check, diagnostics, the KRL preview) of every example and
    of three layers of the vase: the same with and without the kernel, the time in the KRL header
    aside."""
    cfg = load_config(MOCK_CONFIG)
    text = path.read_text()
    with monkeypatch.context() as mp:
        mp.setattr(kernel, "ACTIVE", False)
        ref = view(text, cfg, path.name)
    assert view(text, cfg, path.name) == ref
