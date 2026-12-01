"""Robot pose optimisation: the turn about the wire per move (poses.py), on synthetic paths with the
mock cell (KR 6 R1840-2 arc HW nominal model, cell boxes, as-built check)."""

import math
import re

import numpy as np
import pytest
from fastapi.testclient import TestClient

from arc3d_krl import planner as poses, robot
from arc3d_krl.analysis import analyze
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session
from arc3d_krl.config import load_config, parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.export import convert_text
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath_for

from conftest import MOCK_CONFIG, ROOT, SQUARE, api_view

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
    return tp, *poses.plan_and_check(tp, plan(tp, cfg), cfg)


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
    assert "optimiser" not in check.view  # nothing was free, and the program passes as it is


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
    new_plan, check = poses.plan_and_check(tp, pl, cfg)
    # the same plan, plus the joints the check found at the first point
    assert new_plan.moves is pl.moves and not new_plan.chains
    assert np.allclose(new_plan.start_joints, check.move_joints[0])
    assert {k: v for k, v in check.view.items() if k != "implementation"} == robot.check_path(tp, pl, cfg).view
    assert check.view["implementation"]["posture_search"].startswith("not run")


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
    r = client.post("/api/model/import?name=r.stl&mode=replace", content=(ROOT / "examples" / "parts" / "ramp_45.stl").read_bytes(),
                    headers={**h, "content-type": "application/octet-stream"})
    prog = api_view(client, r, h)["program"]
    assert prog["ok"], [d for d in prog["diagnostics"] if d["severity"] == "error"][:3]
    assert prog["robot"]["status"] == "checked" and prog["robot"]["optimiser"]["status"] == "optimised"
    lins = [ln for ln in prog["krl"]["modules"][0]["src"].splitlines() if ln.startswith("LIN")]
    abc = {ln.split(",A ")[1].split("}")[0] for ln in lins}
    # the first layer vertical, the leaning wall above it at 45 deg (one straight bead a layer, on
    # the wall's centre line: the same orientation from end to end)
    assert len(abc) >= 2 and any("B 45.000" in x for x in abc)


def test_analyze_and_export_agree(cfg, tmp_path):
    """The preview and the export choose the same poses (the search is deterministic)."""
    text = square("TX0 TY0 TZ1")
    v = analyze(text, cfg, None, "sq.gcode")
    r = convert_text(text, "sq.gcode", cfg, tmp_path)
    lins = lambda src: [ln for ln in src.splitlines() if ln.startswith("LIN")]  # noqa: E731
    assert v["ok"] and lins(v["krl"]["modules"][0]["src"]) == lins(r.krl.main.src)
    assert r.report["robot"]["optimiser"]["status"] == "optimised"


def test_a_big_turn_inside_a_bead_is_a_weld_warning_not_a_robot_error(tight_cfg):
    """tilted_square.gcode turns the torch on the spot at its corners; with the fat forearm capsule
    no turn at L12 keeps the turn about the wire under MAX_WELD_TURN_DEG. The arm can do it (the
    check passes), so it is a warning about the bead, and the program still exports."""
    v = analyze((ROOT / "examples" / "tilted_square.gcode").read_text(), tight_cfg, None, "t.gcode", None)
    turn = [d for d in v["diagnostics"] if d["code"] == "ROBOT_WELD_TURN"]
    assert turn and all(d["severity"] == "warning" for d in turn) and turn[0]["line"] == 12
    assert v["ok"] and not v["robot"]["optimiser"]["no_pose"]


def test_vectorised_tool_rotations_match_the_scalar_ones():
    from arc3d_krl.orientation import tool_rotation
    from arc3d_krl.planner import _tool_rotations

    rng = np.random.default_rng(7)
    axes = rng.normal(size=(200, 3))
    axes[:3] = [(1, 0, 0), (-1, 0, 0), (0, 0, 1)]  # ref(axis) falls back to Y for an axis along X
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    turns = rng.uniform(-360, 360, 200)
    for torch_axis in ("+X", "-Z", "+Y"):
        got = _tool_rotations(axes, turns, torch_axis)
        want = np.array([tool_rotation(tuple(a), t, torch_axis) for a, t in zip(axes, turns)])
        assert np.allclose(got, want, atol=1e-12)


def wound(n: int, step: int = 120) -> str:
    """n short beads side by side, torch leaning 30 deg, each with a given turn (TR) `step` deg
    further round than the one before: a LIN turns the shortest way, so A6 winds up bead by bead."""
    out = ["G21", "G90", "G17"]
    for k in range(n):
        tr = (k * step + 180) % 360 - 180
        out += [f"G0 X0 Y{20.0 * k:.1f} Z8 TX0.5 TY0 TZ0.866 TR{tr}", "G1 Z2 F1200", "M100", "G1 X40 F480", "M101", "G0 Z8"]
    return "\n".join(out + ["M30"]) + "\n"


def test_a_wrist_that_winds_up_over_the_beads_is_unwound_between_them(cfg):
    """Fixed turns that keep winding A6 the same way: as LINs alone the program runs A6 past its
    limit (before: a joint-limit error from the fourth bead on). Now the arm regrips between two
    beads: a joint move at the top of the travel hop, followed sample by sample against the limits,
    the cell and the part. The KRL carries it, and the independent reader finds it where the plan
    has it."""
    import krl_check

    text = wound(8)
    tp, pl, check = run(text, cfg)
    assert not errors(check)
    grips = [(i, p.regrip) for i, p in enumerate(pl.moves) if p.regrip is not None]
    assert grips and check.view["optimiser"]["regrips"] == len(grips)
    lim = np.array(cfg.robot().joint_limits_deg)
    for i, g in grips:
        assert not tp.moves[i].deposit and not tp.moves[i + 1].deposit  # between beads, never next to an arc
        assert all(lo <= v <= hi for v, (lo, hi) in zip(g.joints_top, lim))
    # the check followed every chain from the posture the plan starts it in: A6 stays inside
    assert np.nanmax(np.abs(check.move_joints[:, 5])) <= 350.0
    assert any(s.get("regrip") == "ptp" for s in check.view["samples"])  # the joint move is in the 3D view
    v = analyze(text, cfg, None, "wound.gcode")
    assert v["ok"], [d for d in v["diagnostics"] if d["severity"] == "error"][:3]
    src = v["krl"]["modules"][0]["src"]
    assert src.count("PTP {A1 ") == len(grips) + 1 and "BAS(#VEL_PTP,10)" in src  # + the first point's posture
    sim = krl_check.simulate(v["krl"]["modules"])
    krl_check.assert_matches_program(sim, tp, pl, v["krl"]["trace"])
    assert len(sim["regrips"]) == len(grips)


def test_a_regrip_needs_its_axis_speed(cfg):
    """Without [speeds] regrip_axis_percent a program that needs a regrip is an error, not a joint
    move at whatever speed the controller last had."""
    bare = parse_config(cfg.raw_text.replace("regrip_axis_percent = 10", "# regrip_axis_percent = 10"))
    _, _, check = run(wound(8), bare)
    assert any(d.code == "ROBOT_REGRIP_SPEED" for d in check.errors)


def test_the_first_motion_puts_the_arm_in_the_checked_posture(cfg):
    """A LIN from an unknown pose keeps the configuration and wrist turns the arm happens to have;
    the check followed the path from one posture. The program's first motion is a joint move to
    the joints the check found at the first point. Without a speed for joint moves it is left
    out, and the program says so."""
    text = SQUARE.read_text()
    v = analyze(text, cfg, None, "square.gcode")
    src = v["krl"]["modules"][0]["src"].split("\r\n")
    ptp = [l for l in src if l.startswith("PTP {A1 ")]
    assert len(ptp) == 1 and src.index(ptp[0]) < next(i for i, l in enumerate(src) if l.startswith("LIN "))
    want = v["robot"]["samples"][0]["joints"]
    got = [float(x) for x in re.findall(r"A\d (-?\d+\.\d+)", ptp[0])]
    assert all(abs(a - b) <= 0.0006 for a, b in zip(got, want))
    assert any(t["what"] == "START_PTP" for t in v["krl"]["trace"])

    bare = parse_config(cfg.raw_text.replace("regrip_axis_percent = 10", "# regrip_axis_percent = 10"))
    v = analyze(text, bare, None, "square.gcode")
    src = v["krl"]["modules"][0]["src"]
    assert v["ok"] and "PTP {A1 " not in src and "BAS(#VEL_PTP" not in src
    assert "posture at the first point is NOT set: [speeds] regrip_axis_percent" in src


def test_export_writes_the_plan_the_preview_showed_without_planning_again(cfg, tmp_path, monkeypatch):
    """Exporting the program that was just analysed reuses its plan and robot check: the KRL is the
    previewed one, and the planning (minutes on a long tilted part) is not done twice. Another
    program or another config is planned afresh."""
    from arc3d_krl import export

    text = square("TX0 TY0 TZ1")
    v = analyze(text, cfg, None, "sq.gcode")
    calls = []
    real = export.optimise_and_check
    monkeypatch.setattr(export, "optimise_and_check", lambda *a: (calls.append(1), real(*a))[1])
    r = convert_text(text, "sq.gcode", cfg, tmp_path)
    assert not calls
    assert [m["src"] for m in v["krl"]["modules"]][0].split("PATH")[1] == r.krl.main.src.split("PATH")[1]
    convert_text(square("TX0 TY0 TZ1", side=30.0), "other.gcode", cfg, tmp_path)
    assert len(calls) == 1


def test_torch_turn_sampling_follows_from_the_torch(cfg):
    """While the tool turns about the TCP, a torch point L from the TCP moves L x angle between two
    samples, and a capsule sees an obstacle within radius + margin: no gap between samples while
    the step is at most 2 (r + margin) / L. The mock torch allows 18 deg and more, so it keeps the
    5 deg step; a long thin torch gets a finer one (the planner and the check both use it), instead
    of a gap that a thin obstacle could pass through."""
    assert robot.ori_sample_deg(cfg) == robot.ORI_SAMPLE_DEG == 5.0
    thin = parse_config(cfg.raw_text.replace(
        '{ name = "nozzle", a = [51.85, 0.0, 251.45], b = [94.98, 0.0, 294.58], radius = 13.0 }',
        '{ name = "nozzle", a = [51.85, 0.0, 251.45], b = [94.98, 0.0, 294.58], radius = 13.0 },\n'
        '  { name = "probe", a = [0.0, 0.0, 0.0], b = [-300.0, 0.0, 0.0], radius = 4.0 }'))
    step = robot.ori_sample_deg(thin)
    # the probe's far end is 300 mm off the flange axis: about 460 mm from the TCP; covered 2 x (4 + 1) mm
    assert 1.0 < step < 1.5 and step == pytest.approx(math.degrees(10.0 / math.hypot(306.6, 107.0 + 300.0)), rel=0.02)
    assert robot.lin_sample_count(0.0, 90.0, step) > robot.lin_sample_count(0.0, 90.0) == 18
    text = (ROOT / "examples" / "tilted_square.gcode").read_text()  # the torch turns on the spot at its corners
    tp = build_toolpath_for(text, cfg)
    coarse = robot.check_path(tp, plan(tp, cfg), cfg)
    fine = robot.check_path(tp, plan(tp, thin), thin)
    assert len(fine.view["samples"]) > len(coarse.view["samples"])
    _, _, check = run(square("TX0.5 TY0 TZ0.866"), thin)  # the planner follows the same finer points
    assert check.view["optimiser"]["check_disagrees_moves"] == 0
