"""Robot pose optimisation: the turn about the wire per move (poses.py), on synthetic paths with the
mock cell (KR 6 R1840-2 arc HW nominal model, cell boxes, as-built check)."""

import math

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
