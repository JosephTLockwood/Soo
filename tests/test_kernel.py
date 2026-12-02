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
import shutil
import sys
import types

import numpy as np
import pytest

from arc3d_krl import kernel, planner, robot
from arc3d_krl.analysis import analyze
from arc3d_krl.config import CellBox, load_config, parse_config
from arc3d_krl.export import _implementation_md, convert
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath_for

from conftest import MOCK_CONFIG, ROOT, SQUARE, legacy_tool, without_torch
from test_home import _config as home_config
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


# --- the dynamic programme on random chains -----------------------------------------------------
# The programs above reach the kernel's chain_dp with the planner's own numbers; these reach it with
# shapes and ties the planner rarely makes: one column, one state, single candidates, many equal
# costs, followed-pair tables on any column, joints across the limits.

def dp_consts(rng):
    """The planner's constants (as _Planner._solve passes them), the torch turn per sample drawn:
    chain_dp_numpy asserts SAMPLE_MM is lin_sample_count's own."""
    return (planner.HARD, planner.WARN, planner.MAX_LIN_TURN_DEG, planner.MAX_WELD_TURN_DEG, planner.ARRIVE_DEG,
            robot.SAMPLE_MM, robot.JOINT_FLIP_DEG, float(rng.choice([2.0, 5.0, 18.0])), planner.W_MOTION)


def random_chain(rng, coarse: bool):
    """Arguments of chain_dp for a random chain. coarse: costs and joints on a coarse grid, so that
    many paths cost the same and the tie-breaking (first minimum, then lexsort) decides."""
    def val(lo, hi, size):
        x = rng.uniform(lo, hi, size)
        return np.round(x / 30.0) * 30.0 if coarse else x

    n_cols = int(rng.choice([1, 2, 3, 7, 15]))
    sizes = rng.integers(1, 5, n_cols)
    states = [int(rng.integers(1, 7)) for _ in range(n_cols)]
    s_bounds = np.r_[0, np.cumsum(states)].astype(np.int64)
    total = int(s_bounds[-1])
    s_q = val(-200.0, 200.0, (total, 6))
    s_cl = np.concatenate([rng.integers(0, sizes[k], states[k]) for k in range(n_cols)]).astype(np.int64)
    s_hard = rng.random(total) < 0.2
    s_sec = rng.choice([0.0, 1.0], total) if coarse else val(0.0, 3.0, total)
    prim0 = rng.choice([0.0, planner.WARN, planner.HARD], states[0])
    sec0 = np.zeros(states[0]) if coarse else val(0.0, 3.0, states[0])
    turns = [np.zeros(0)] + [val(0.0, 180.0, (sizes[k - 1], sizes[k])) for k in range(1, n_cols)]
    length = rng.choice([0.0, 0.5, 4.0, 60.0], n_cols)
    in_bead = rng.random(n_cols) < 0.5
    vmax = rng.uniform(100.0, 400.0, 6)
    lo, hi = -rng.uniform(150.0, 360.0, 6), rng.uniform(150.0, 360.0, 6)
    tables = {}
    for k in range(1, n_cols):
        if rng.random() < 0.4:
            sa, sb = sizes[k - 1], sizes[k]
            tables[k] = (rng.random((sa, sb)) < 0.7, val(-60.0, 60.0, (sa, sb, 6)),
                         -rng.uniform(0.0, 80.0, (sa, sb, 6)), rng.uniform(0.0, 80.0, (sa, sb, 6)))
    return [s_bounds, s_q, s_cl, s_hard, s_sec, prim0, sec0, sizes.astype(np.int64), turns, length, in_bead, vmax, lo,
            hi, tables, dp_consts(rng)]


def same_dp(got, want):
    path, edge_bad, weld_turn, prim, sec = got
    assert np.array_equal(path, want[0]) and np.array_equal(edge_bad, want[1])
    assert np.array_equal(weld_turn, want[2]) and prim == want[3] and sec == want[4]


@needs_kernel
@pytest.mark.parametrize("coarse", [False, True], ids=["fine", "ties"])
def test_dynamic_programme_on_random_chains_is_the_reference_to_the_bit(coarse):
    rng = np.random.default_rng(20261201 + coarse)
    with_tables = 0
    for _ in range(400):
        args = random_chain(rng, coarse)
        same_dp(kernel.chain_dp(*args), planner.chain_dp_numpy(*args))
        with_tables += bool(args[14])
    assert with_tables > 50  # the followed-pair tables were exercised


@needs_kernel
def test_dynamic_programme_edge_cases():
    """One column of one state; every state hard; every pair refused by its table."""
    rng = np.random.default_rng(3)
    one = random_chain(rng, False)
    one[0], one[1], one[2] = np.array([0, 1], dtype=np.int64), one[1][:1], np.array([0], dtype=np.int64)
    one[3], one[4], one[5], one[6] = np.array([True]), np.array([0.5]), np.array([0.0]), np.array([0.25])
    one[7], one[8], one[9], one[10], one[14] = np.array([1], dtype=np.int64), [np.zeros(0)], np.array([3.0]), np.array([False]), {}
    same_dp(kernel.chain_dp(*one), planner.chain_dp_numpy(*one))
    for _ in range(50):
        args = random_chain(rng, False)
        args[3] = np.ones_like(args[3])
        args[14] = {k: (np.zeros_like(f), d, b, a) for k, (f, d, b, a) in args[14].items()}
        same_dp(kernel.chain_dp(*args), planner.chain_dp_numpy(*args))


@needs_kernel
@pytest.mark.parametrize("where", ["s_q", "s_sec", "prim0", "turns", "length", "vmax", "delta"])
@pytest.mark.parametrize("bad", [np.nan, np.inf], ids=["nan", "inf"])
def test_dynamic_programme_refuses_non_finite_numbers(where, bad):
    rng = np.random.default_rng(11)
    while True:
        args = random_chain(rng, False)
        if len(args[7]) > 1 and args[14]:
            break
    slot = {"s_q": 1, "s_sec": 4, "prim0": 5, "length": 9, "vmax": 11}
    if where == "turns":
        args[8][1] = args[8][1].copy()
        args[8][1].flat[0] = bad
    elif where == "delta":
        k = next(iter(args[14]))
        f, d, b, a = args[14][k]
        d = d.copy()
        d.flat[0] = bad
        args[14][k] = (f, d, b, a)
    else:
        a = np.array(args[slot[where]], dtype=float)
        a.flat[0] = bad
        args[slot[where]] = a
    with pytest.raises(ValueError):
        kernel.chain_dp(*args)


@needs_kernel
def test_posture_test_refuses_non_finite_postures_and_takes_none(case):
    scene, q, move_of = case
    empty_hit, empty_why = scene.collide(q[:0], move_of[:0])
    assert empty_hit.shape == (0,) and empty_why.shape == (0,)
    for bad in (np.nan, np.inf, -np.inf):
        qq = q[:5].copy()
        qq[2, 3] = bad
        with pytest.raises(ValueError):
            scene.kernel.collide(qq, move_of[:5])
    with pytest.raises(ValueError):
        scene.kernel.collide(q[:5], move_of[:4])


@needs_kernel
def test_posture_test_in_batches_is_one_call(case, monkeypatch):
    """COLLIDE_BATCH splits the postures with a cancel check between batches: the same answers."""
    scene, q, move_of = case
    whole = scene.collide(q, move_of)
    monkeypatch.setattr(kernel, "COLLIDE_BATCH", 7)
    split = scene.collide(q, move_of)
    assert np.array_equal(whole[0], split[0]) and whole[1].tolist() == split[1].tolist()


# --- a panic in the kernel, the version gate, the source hash -------------------------------------

def test_a_panic_in_the_kernel_is_a_kernel_error():
    """pyo3's PanicException is a BaseException: `except Exception` would let it through the
    analysis. _call turns it into KernelError and lets everything else through as it is."""
    PanicException = type("PanicException", (BaseException,), {})

    def panics():
        raise PanicException("index out of bounds")

    with pytest.raises(kernel.KernelError, match="index out of bounds") as exc:
        kernel._call(panics)
    assert isinstance(exc.value, Exception) and "ARC3D_NO_KERNEL=1" in str(exc.value)

    def refuses():
        raise ValueError("not finite")

    with pytest.raises(ValueError):
        kernel._call(refuses)
    assert kernel._call(lambda a, b: a + b, 2, 3) == 5


def test_version_gate():
    source = "ab" * 32
    good = types.SimpleNamespace(API_VERSION=kernel.API_VERSION, SOURCE_HASH=source)
    assert kernel.check_module(good, source) == ""
    assert kernel.check_module(good, None) == ""  # an installed app has no source tree to compare with
    old = types.SimpleNamespace(API_VERSION=kernel.API_VERSION - 1, SOURCE_HASH=source)
    assert "API version" in kernel.check_module(old, source) and "rebuild" in kernel.check_module(old, source)
    assert "API version None" in kernel.check_module(types.SimpleNamespace(), None)
    stale = types.SimpleNamespace(API_VERSION=kernel.API_VERSION, SOURCE_HASH="cd" * 32)
    assert "other source" in kernel.check_module(stale, source)
    assert "other source" in kernel.check_module(types.SimpleNamespace(API_VERSION=kernel.API_VERSION), source)


def test_the_kernel_is_not_loaded_when_switched_off_or_missing(monkeypatch):
    monkeypatch.setenv("ARC3D_NO_KERNEL", "1")
    assert kernel._load() == (None, "ARC3D_NO_KERNEL is set", False)
    monkeypatch.setenv("ARC3D_NO_KERNEL", "0")
    monkeypatch.setitem(sys.modules, "arc3d_kernel", None)  # the import fails
    mod, why, _ = kernel._load()
    assert mod is None and why.startswith("arc3d_kernel is not installed")


def test_source_hash_follows_the_source_and_not_line_ends(tmp_path):
    """build.rs and kernel.source_hash hash the same files the same way: a change to any of them is a
    stale build; a checkout with CRLF line ends is not."""
    src = ROOT / "rust" / "arc3d_kernel"
    root = tmp_path / "k"
    root.mkdir()
    for f in ("Cargo.toml", "Cargo.lock", "build.rs", "pyproject.toml"):
        shutil.copy(src / f, root / f)
    shutil.copytree(src / "src", root / "src")
    first = kernel.source_hash(root)
    assert first == kernel.source_hash(src) and re.fullmatch(r"[0-9a-f]{64}", first)
    lib = root / "src" / "lib.rs"
    original = lib.read_bytes()
    lib.write_bytes(original.replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
    assert kernel.source_hash(root) == first
    lib.write_bytes(original + b"// a change\n")
    assert kernel.source_hash(root) != first
    lib.write_bytes(original)
    (root / "src" / "extra.rs").write_text("// a new file\n")
    assert kernel.source_hash(root) not in (None, first)
    (root / "build.rs").unlink()
    assert kernel.source_hash(root) is None


@needs_kernel
def test_the_installed_kernel_was_built_from_this_source():
    """The gate the app relies on: the module in use carries this checkout's source hash."""
    assert kernel.SOURCE_CHECKED and kernel._k.SOURCE_HASH == kernel.source_hash()
    assert kernel._k.API_VERSION == kernel.API_VERSION


# --- the robot check never uses the kernel --------------------------------------------------------

def test_the_robot_check_and_the_moves_to_home_never_use_the_kernel(monkeypatch):
    """The search may use the kernel; robot.check_path (its regrips included) and robot.home_moves
    test the result with the numpy reference. A scene that asks for the kernel inside them fails.
    Runs without the Rust module too: kernel.scene is only asked where the kernel would be used."""
    asked = {"search": 0, "check": 0}
    inside = []

    def spy_scene(robot_scene):
        asked["check" if inside else "search"] += 1
        return None  # the reference answers: the test is about who asks, not about the answers

    def within(fn):
        def wrapped(*a, **kw):
            inside.append(fn.__name__)
            try:
                return fn(*a, **kw)
            finally:
                inside.pop()
        return wrapped

    monkeypatch.setattr(kernel, "ACTIVE", True)
    monkeypatch.setattr(kernel, "scene", spy_scene)
    monkeypatch.setattr(kernel, "chain_dp", planner.chain_dp_numpy)  # no Rust needed for the search either
    monkeypatch.setattr(robot, "check_path", within(robot.check_path))
    monkeypatch.setattr(robot, "home_moves", within(robot.home_moves))
    cfg = home_config()
    tp = build_toolpath_for(wound(8), cfg)
    new_plan, check = planner.plan_and_check(tp, plan(tp, cfg), cfg)
    assert any(p.regrip is not None for p in new_plan.moves)  # the check followed regrips
    assert new_plan.home_start is not None and new_plan.home_end is not None  # and the moves to HOME
    assert asked["search"] > 0 and asked["check"] == 0


# --- the report says which implementation planned -------------------------------------------------

def report_line(gcode, out):
    r = convert(gcode, MOCK_CONFIG, out, generated_at="2000-01-01T00:00:00+00:00")
    impl = r.report["robot"]["implementation"]
    md = r.files["report_md"].read_text(encoding="utf-8")
    line = next(l for l in md.splitlines() if l.startswith("- Posture search: "))
    assert line == _implementation_md(impl)[0]
    return impl, line


def test_the_report_says_which_implementation_planned(tmp_path):
    impl, _ = report_line(SQUARE, tmp_path / "plain")  # no tool axes: nothing to search
    assert impl["posture_search"] == "not run (the robot check alone)"
    leaning = tmp_path / "leaning.gcode"
    leaning.write_text(square(LEANING), encoding="utf-8")
    impl, line = report_line(leaning, tmp_path / "leaning")
    if kernel.AVAILABLE:
        assert impl["posture_search"].startswith("rust kernel") and kernel._k.SOURCE_HASH[:12] in line
    else:
        assert impl["posture_search"] == "numpy" and f"(Rust kernel not used: {kernel.REASON})" in line


def test_implementation_lines():
    assert _implementation_md(None) == []
    assert _implementation_md({"posture_search": "not run (the robot check alone)"}) == [
        "- Posture search: not run (the robot check alone)"]
    assert _implementation_md({"posture_search": "rust kernel (numpy reference for the robot check)",
                               "kernel": "arc3d_kernel API 2, source 0123456789ab"}) == [
        "- Posture search: rust kernel (numpy reference for the robot check); arc3d_kernel API 2, source 0123456789ab"]
    assert _implementation_md({"posture_search": "numpy", "kernel_not_used": "ARC3D_NO_KERNEL is set"}) == [
        "- Posture search: numpy (Rust kernel not used: ARC3D_NO_KERNEL is set)"]
