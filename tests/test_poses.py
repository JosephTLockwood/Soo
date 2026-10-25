"""Robot pose optimisation: the turn about the wire per move (poses.py), on synthetic paths with the
mock cell (KR 6 R1840-2 arc HW nominal model, cell boxes, as-built check)."""

import math
import re

import numpy as np
import pytest
from fastapi.testclient import TestClient

from arc3d_krl import poses, robot
from arc3d_krl.analysis import analyze
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session
from arc3d_krl.config import load_config, parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.export import convert_text
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath_for

from conftest import MOCK_CONFIG, ROOT, SQUARE

S30, C30 = math.sin(math.radians(30)), math.cos(math.radians(30))


@pytest.fixture(scope="module")
def cfg():
    return load_config(MOCK_CONFIG)


@pytest.fixture(scope="module")
def tight_cfg(cfg):
    """The mock cell as it was before the forearm got its measured capsules and the clearance went
    to 1 mm: one 275 mm forearm capsule and 2 mm from the beads, tight enough to leave moves with
    no workable pose and turns the search cannot keep small."""
    text = re.sub(r"\nforearm_capsules = \[.*?\n\]\n", "\n", cfg.raw_text, flags=re.S)
    text = text.replace("\nclearance_mm = 1.0\n", "\nclearance_mm = 2.0\n")
    assert "forearm_capsules" not in text and "clearance_mm = 2.0" in text
    return parse_config(text)


def square(axis_words: str, z=1.0, side=40.0) -> str:
    """A welded square at the table centre with one tool axis on every move."""
    h = side / 2
    return (f"G21\nG90\nG0 X{-h} Y{-h} Z{z + 10} {axis_words}\nG1 Z{z} F1200\nM100\nG1 X{h} F480\nG1 Y{h}\n"
            f"G1 X{-h}\nG1 Y{-h}\nM101\nG0 Z{z + 20}\n")


def run(text, cfg):
    tp = build_toolpath_for(text, cfg)
    return tp, *poses.optimise_and_check(tp, plan(tp, cfg), cfg)


def errors(check):
    return [d for d in check.diagnostics if d.severity.value == "error"]


def test_free_turn_keeps_the_wrist_away_from_its_singularity(cfg):
    """Vertical torch, turn free: the configured turn (A0) bends the wrist only ~15 deg; the search
    turns the torch until |A5| is comfortable, and the full check agrees."""
    tp, pl, check = run(square("TX0 TY0 TZ1"), cfg)
    assert not errors(check)
    view = check.view["optimiser"]
    assert view["status"] == "optimised" and view["free_moves"] == len(tp.moves)
    assert view["configured_turn_min_abs_a5_deg"] < 20
    assert check.view["summary"]["min_abs_a5_deg"] >= 25 > view["configured_turn_min_abs_a5_deg"]
    assert view["min_abs_a5_deg"] == pytest.approx(check.view["summary"]["min_abs_a5_deg"], abs=1.0)
    assert any(d.code == "ROBOT_POSE_OPTIMISED" for d in check.diagnostics)
    assert view["tradeoffs"]  # says what it traded


def test_the_search_and_the_check_count_the_same_turns(cfg):
    """Every chosen pose's joints are the ones the path check computes along the real path."""
    tp, pl, check = run(square(f"TX{S30:.6f} TY0 TZ{C30:.6f}"), cfg)
    assert not errors(check)
    lim = np.array(cfg.robot().joint_limits_deg)
    used = np.array(check.view["summary"]["joint_ranges_used_deg"])
    assert (used[:, 0] >= lim[:, 0]).all() and (used[:, 1] <= lim[:, 1]).all()


def test_turn_does_not_spin_while_welding(cfg):
    tp, pl, check = run(square("TX0 TY0 TZ1"), cfg)
    weld = [p for p in pl.moves if p.move.deposit]
    for a, b in zip(weld, weld[1:]):
        ra = np.array(robot.Frame(0, 0, 0, a.pose.a, a.pose.b, a.pose.c).rotation)
        rb_ = np.array(robot.Frame(0, 0, 0, b.pose.a, b.pose.b, b.pose.c).rotation)
        angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(ra.T @ rb_) - 1) / 2))))
        assert angle <= poses.MAX_WELD_TURN_DEG + 1e-6


def test_a_given_turn_is_kept(cfg):
    tp, pl, check = run(square("TX0 TY0 TZ1 TR0"), cfg)
    assert all(p.turn_deg == 0.0 for p in pl.moves)
    assert "optimiser" not in check.view  # nothing was free


def test_no_pose_is_an_error_at_its_line_and_blocks_export(cfg, tmp_path):
    """A torch pointing up from under the table: every turn puts it through the table top."""
    text = "G21\nG90\nG0 X0 Y0 Z30 TX0 TY0 TZ1\nG0 X0 Y0 Z30 TX0 TY0 TZ-1\nG0 X0 Y0 Z30 TX0 TY0 TZ1\n"
    tp, pl, check = run(text, cfg)
    bad = [d for d in errors(check) if d.code == "ROBOT_POSE_INFEASIBLE"]
    assert bad and bad[0].source.line == 4 and "nothing was bent" in bad[0].message
    assert check.view["optimiser"]["no_pose"][0]["line"] == 4
    with pytest.raises(ConversionError):
        convert_text(text, "up.gcode", cfg, tmp_path)


def test_files_without_free_turns_are_checked_exactly_as_before(cfg):
    text = SQUARE.read_text()
    tp = build_toolpath_for(text, cfg)
    pl = plan(tp, cfg)
    new_plan, check = poses.optimise_and_check(tp, pl, cfg)
    assert new_plan is pl
    assert check.view == robot.check_path(tp, pl, cfg).view


def test_unknown_robot_leaves_the_turn_as_configured(cfg):
    text = MOCK_CONFIG.read_text(encoding="utf-8")
    start = text.index("[robot]")
    end = text.index("\n[", start + 1)
    no_robot = parse_config(text[:start] + '[robot]\nstatus = "unknown"\n' + text[end:])
    tp, pl, check = run(square("TX0 TY0 TZ1"), no_robot)
    assert check.view["optimiser"]["status"] == "not_run"
    assert any(d.code == "ROBOT_POSE_NOT_OPTIMISED" for d in check.diagnostics)


def test_sliced_ramp_passes_end_to_end_through_the_api():
    client = TestClient(create_app(Session(settings_path=None), "t"))
    h = {"X-Arc3d-Token": "t"}
    s = client.post("/api/model/import?name=r.stl&mode=replace", content=(ROOT / "examples" / "parts" / "ramp_45.stl").read_bytes(),
                    headers={**h, "content-type": "application/octet-stream"}).json()
    prog = s["program"]
    assert prog["ok"], [d for d in prog["diagnostics"] if d["severity"] == "error"][:3]
    assert prog["robot"]["status"] == "checked" and prog["robot"]["optimiser"]["status"] == "optimised"
    lins = [ln for ln in prog["krl"]["modules"][0]["src"].splitlines() if ln.startswith("LIN")]
    abc = {ln.split(",A ")[1].split("}")[0] for ln in lins}
    assert len(abc) > 3  # the orientation changes along the path


def test_analyze_and_export_agree(cfg, tmp_path):
    """The preview and the export choose the same poses (the search is deterministic)."""
    text = square("TX0 TY0 TZ1")
    v = analyze(text, cfg, None, "sq.gcode")
    r = convert_text(text, "sq.gcode", cfg, tmp_path)
    lins = lambda src: [ln for ln in src.splitlines() if ln.startswith("LIN")]  # noqa: E731
    assert v["ok"] and lins(v["krl"]["modules"][0]["src"]) == lins(r.krl.main.src)
    assert r.report["robot"]["optimiser"]["status"] == "optimised"


def test_errors_that_follow_from_a_move_without_a_pose_say_so(tight_cfg, monkeypatch):
    """The hollow cube's roof with its rings all one way (as before loops alternated): the wrist
    winds up until at one move no pair of poses joins the move before, so the check counts A6
    whole turns away from the plan and every later move is "outside its limits". That run stays
    an error, but says where it comes from, and the move itself is reported."""
    from arc3d_krl import slicer

    monkeypatch.setattr(slicer, "ALTERNATE_TILTED_LOOPS", False)
    plate = slicer.Plate(slicer.SliceSettings.for_bead(6.0, 2.0))
    plate.add("cube.stl", (ROOT / "examples" / "parts" / "hollow_cube_60.stl").read_bytes())
    cfg = tight_cfg
    v = analyze(slicer.run(plate, cfg.deposition()).text, cfg, None, "cube.gcode", None)
    issues = v["robot"]["issues"]
    marked = [i for i in issues if "consequence_of" in i]
    assert marked and all(i["kind"] == "joint_limit" and i["severity"] == "error" for i in marked)
    cause = marked[0]["consequence_of"]["line"]
    diags = [d for d in v["diagnostics"] if d.get("stage") == "robot"]
    assert any(d["code"] == "ROBOT_POSE_INFEASIBLE" and d["line"] == cause and d["severity"] == "error" for d in diags)
    assert any(d["code"] == "ROBOT_JOINT_LIMIT" and "follow" in d["message"] and d["severity"] == "error" for d in diags)
    assert "turn(s)" in marked[0]["message"] and f"L{cause}" in marked[0]["message"]
    assert v["robot"]["optimiser"]["consequence_errors"] == len(marked)
    assert v["checks"]["reachability"].startswith("FAILED")  # nothing hidden: the check still fails


def test_a_big_turn_inside_a_bead_is_a_weld_warning_not_a_robot_error(tight_cfg):
    """tilted_square.gcode turns the torch on the spot at its corners; with the fat forearm capsule
    no turn at L12 keeps the turn about the wire under MAX_WELD_TURN_DEG. The arm can do it (the
    check passes), so it is a warning about the bead, and the program still exports."""
    v = analyze((ROOT / "examples" / "tilted_square.gcode").read_text(), tight_cfg, None, "t.gcode", None)
    turn = [d for d in v["diagnostics"] if d["code"] == "ROBOT_WELD_TURN"]
    assert turn and all(d["severity"] == "warning" for d in turn) and turn[0]["line"] == 12
    assert v["ok"] and not v["robot"]["optimiser"]["no_pose"]


def test_lazy_as_built_test_finds_the_same_path_as_testing_every_pose(cfg, monkeypatch):
    """The as-built test runs only on the poses the search picks (and their neighbourhood). The
    result must be the path the search finds with every candidate tested up front."""
    from arc3d_krl import slicer

    plate = slicer.Plate(slicer.SliceSettings.for_bead(6.0, 2.0))
    plate.add("cube.stl", (ROOT / "examples" / "parts" / "hollow_cube_60.stl").read_bytes())
    text = slicer.run(plate, cfg.deposition()).text

    def turns_and_issues():
        v = analyze(text, cfg, None, "cube.gcode", None)
        r = v["robot"]
        return ([s["joints"] for s in r["samples"]], [(i["kind"], i["line"], i["message"]) for i in r["issues"]],
                {k: r["optimiser"][k] for k in ("moved_from_configured_turn", "configured_turn_infeasible_moves",
                                                 "no_pose", "min_abs_a5_deg")})

    lazy = turns_and_issues()
    feasibility = poses._Optimiser._feasibility

    def eager(self):
        feasibility(self)
        self._test_built(np.arange(len(self.c_move)))

    monkeypatch.setattr(poses._Optimiser, "_feasibility", eager)
    assert turns_and_issues() == lazy


def test_vectorised_tool_rotations_match_the_scalar_ones():
    from arc3d_krl.orientation import tool_rotation
    from arc3d_krl.poses import _tool_rotations

    rng = np.random.default_rng(7)
    axes = rng.normal(size=(200, 3))
    axes[:3] = [(1, 0, 0), (-1, 0, 0), (0, 0, 1)]  # ref(axis) falls back to Y for an axis along X
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    turns = rng.uniform(-360, 360, 200)
    for torch_axis in ("+X", "-Z", "+Y"):
        got = _tool_rotations(axes, turns, torch_axis)
        want = np.array([tool_rotation(tuple(a), t, torch_axis) for a, t in zip(axes, turns)])
        assert np.allclose(got, want, atol=1e-12)


def test_a_resumed_search_finds_the_path_of_a_fresh_one(cfg):
    """Later passes redo only the moves from the first changed one: same path, same cost, same
    moves without a pose, as a search from scratch."""
    from arc3d_krl import slicer

    plate = slicer.Plate(slicer.SliceSettings.for_bead(6.0, 2.0))
    plate.add("ramp.stl", (ROOT / "examples" / "parts" / "ramp_45.stl").read_bytes())
    tp = build_toolpath_for(slicer.run(plate, cfg.deposition()).text, cfg)
    o = poses._Optimiser(tp, plan(tp, cfg), cfg)
    for step in (o._candidates, o._branch, o._states, o._feasibility):
        step()
    first = o._search()
    rng = np.random.default_rng(3)
    for frac in (0.8, 0.4, 0.1):  # ban the chosen state of a few moves from late, then early, on
        moves = rng.choice(np.arange(int(len(o.moves) * frac), len(o.moves)), size=5, replace=False)
        o.banned[first[moves]] = True
        resumed = o._search()
        state = (resumed.copy(), o.total_cost, list(o.no_pose), list(o.no_edge))
        del o._memo
        fresh = o._search()
        assert np.array_equal(state[0], fresh) and state[1:] == (o.total_cost, o.no_pose, o.no_edge)
        first = fresh


@pytest.mark.parametrize("part", ["ramp_45.stl", "ramp_60.stl", "hollow_cube_60.stl"])
def test_the_two_level_search_on_tilted_parts(cfg, monkeypatch, part):
    """Long programs are searched over key moves first, then in full near that answer. On the test
    parts (forced to use it) it must pass the robot check wherever the full search does, at a
    similar cost."""
    from arc3d_krl import slicer

    plate = slicer.Plate(slicer.SliceSettings.for_bead(6.0, 2.0))
    plate.add(part, (ROOT / "examples" / "parts" / part).read_bytes())
    tp = build_toolpath_for(slicer.run(plate, cfg.deposition()).text, cfg)

    def solve():
        o = poses._Optimiser(tp, plan(tp, cfg), cfg)
        _, check = o.run()
        return o, check

    full, full_check = solve()
    assert full.keys is None
    monkeypatch.setattr(poses, "COARSE_ABOVE_MOVES", 0)
    two, two_check = solve()
    assert two.keys is not None and 0 < len(two.keys) < len(two.moves)
    assert len(errors(two_check)) <= len(errors(full_check))
    assert two.total_cost <= full.total_cost * 1.25 + 1.0


def test_a_failed_stretch_of_a_long_program_searches_every_turn(cfg, monkeypatch):
    """The upright vase's layer 2 leans the torch 45 deg at table level. The turn must leave the
    coarse pass's answer several moves before the table blocks it (the forearm would hit it while
    the turn swings). The full search finds that way; the two-level search's window hid it (2
    collisions left after every repair round) until a failed stretch opens to every turn."""
    text = (ROOT / "tests" / "data" / "vase_layers_1-3.gcode").read_text(encoding="utf-8")
    full = analyze(text, cfg, name="vase.gcode")["robot"]
    assert full["optimiser"]["free_moves"] < poses.COARSE_ABOVE_MOVES  # searched in full, every turn
    assert not [i for i in full["issues"] if i["severity"] == "error"]
    monkeypatch.setattr(poses, "COARSE_ABOVE_MOVES", 100)  # the same program as a long one
    windowed = analyze(text, cfg, name="vase.gcode")["robot"]
    assert not [i for i in windowed["issues"] if i["severity"] == "error"]


def test_a_resumed_search_finds_the_path_a_full_pass_finds(cfg, monkeypatch):
    """Repair passes reuse the previous pass wherever its totals are the old ones plus a constant
    (_dp). That must not change a single choice: the vase's first layers, searched as a long program
    over several repair rounds, give the same turns with the reuse switched off."""
    text = (ROOT / "tests" / "data" / "vase_layers_1-3.gcode").read_text(encoding="utf-8")
    monkeypatch.setattr(poses, "COARSE_ABOVE_MOVES", 100)
    toolpath = build_toolpath_for(text, cfg)
    planned = plan(toolpath, cfg)
    reused, check = poses._Optimiser(toolpath, planned, cfg).run()
    assert check.view["optimiser"]["rounds"] > 1  # the reuse was exercised
    monkeypatch.setattr(poses, "SAME_COST_REL", -1.0)  # never "the same": every pass from its first change on
    full, _ = poses._Optimiser(toolpath, planned, cfg).run()
    assert [p.turn_deg for p in reused.moves] == [p.turn_deg for p in full.moves]


def test_a_pair_the_arm_does_not_follow_is_left_and_the_resumed_search_matches_a_fresh_one(cfg):
    """_follow_path: a chosen pair the arm would not follow as planned (A4/A6 a turn away along the
    move) is excluded and the search runs again. The resumed search (which redoes only the moves
    whose edges changed) must avoid it and find the path a search from scratch finds."""
    from arc3d_krl import slicer

    plate = slicer.Plate(slicer.SliceSettings.for_bead(6.0, 2.0))
    plate.add("ramp.stl", (ROOT / "examples" / "parts" / "ramp_45.stl").read_bytes())
    tp = build_toolpath_for(slicer.run(plate, cfg.deposition()).text, cfg)
    o = poses._Optimiser(tp, plan(tp, cfg), cfg)
    for step in (o._candidates, o._branch, o._states, o._feasibility):
        step()
    first = o._search()
    rot = o.c_flange_rot[o.s_cand[first]]
    turn = np.degrees(np.arccos(np.clip((np.einsum("kij,kij->k", rot[:-1], rot[1:]) - 1) / 2, -1, 1)))
    i = int(np.flatnonzero(turn > poses.MIDPOINT_ABOVE_DEG)[0]) + 1
    pair = (int(first[i - 1]), int(first[i]))
    o._unfollowed[i] = {pair}  # as _follow_path records a failed pair
    o._edge_cache.pop(i, None)
    o._regraded.add(i)
    resumed = o._search()
    assert (int(resumed[i - 1]), int(resumed[i])) != pair
    state = (resumed.copy(), o.total_cost, list(o.no_pose), list(o.no_edge))
    for memo in ("_memo", "_memo_keys"):
        if hasattr(o, memo):
            delattr(o, memo)
    fresh = o._search()
    assert np.array_equal(state[0], fresh) and state[1:] == (o.total_cost, o.no_pose, o.no_edge)
