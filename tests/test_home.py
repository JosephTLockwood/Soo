"""[krl] home_at_start / home_at_end: the program comes from [home] and returns to it, straight up
the work Z first (robot.home_moves, plan.HomeMove), only where that way passes the robot check."""

from pathlib import Path

import krl_check
import numpy as np
import pytest

from arc3d_krl import robot as rb
from arc3d_krl.config import parse_config
from arc3d_krl.krl import HeaderInfo, emit_mock
from arc3d_krl.plan import plan
from arc3d_krl.planner import plan_and_check
from arc3d_krl.toolpath import build_toolpath_for

ROOT = Path(__file__).resolve().parents[1]
HOME = '[home]\nstatus = "mock"\nnote = "test"\naxes = { a1 = 0.0, a2 = -90.0, a3 = 90.0, a4 = 0.0, a5 = 45.0, a6 = 0.0 }\n'
INFO = HeaderInfo("test", "2026-11-30T00:00:00Z", "t.gcode", "0" * 64, "cfg.toml", "0" * 64)


def _config(krl: str = "home_at_start = true\nhome_at_end = true", home: str = HOME, edit=lambda t: t):
    text = (ROOT / "config" / "mock_cell.toml").read_text(encoding="utf-8")
    a = text.index("[home]")
    text = text[:a] + home + "\n" + text[text.index("[speeds]", a):]
    k = text.index("[krl]")
    return parse_config(edit(text[:k] + "[krl]\n" + krl + "\n" + text[k + len("[krl]\n"):]))


def _run(cfg, example: str = "square.gcode"):
    tp = build_toolpath_for((ROOT / "examples" / example).read_text(encoding="utf-8"), cfg)
    pl, check = plan_and_check(tp, plan(tp, cfg), cfg)
    return tp, pl, check


def _modules(out):
    return [{"name": m.name, "src": m.src, "dat": m.dat, "role": m.role} for m in out.modules]


@pytest.mark.parametrize("example", ["square.gcode", "tilted_square.gcode", "two_layer_arcs.gcode", "cone.gcode"])
def test_program_comes_from_home_and_returns_to_it(example):
    cfg = _config()
    tp, pl, check = _run(cfg, example)
    assert not check.errors and not [d for d in check.diagnostics if d.code == "ROBOT_HOME"]
    for h, move in ((pl.home_start, pl.moves[0]), (pl.home_end, pl.moves[-1])):
        assert h is not None and h.lift_mm in rb.HOME_LIFTS_MM and h.home == (0.0, -90.0, 90.0, 0.0, 45.0, 0.0)
        # the lift is straight up the work Z from the point, in the point's orientation
        work = cfg.frame("work_frame")
        end = move.move.end
        assert (h.lifted.x, h.lifted.y, h.lifted.z) == pytest.approx(work.apply((end[0], end[1], end[2] + h.lift_mm)))
        assert (h.lifted.a, h.lifted.b, h.lifted.c) == (move.pose.a, move.pose.b, move.pose.c)
        # and the joints at its top put the TCP there
        scene = rb.RobotScene(cfg, [p.move for p in pl.moves])
        tcp = scene.tcp_of(rb.forward(cfg.robot().dims, np.array(h.joints_top)))[0]
        top = np.array(cfg.frame("base").compose(work).apply((end[0], end[1], end[2] + h.lift_mm)))
        assert np.abs(tcp - top).max() < 1e-6
    # the 3D view gets both motions: HOME first, HOME last
    samples = check.view["samples"]
    assert samples[0]["home"] == "start" and samples[0]["joints"] == [0.0, -90.0, 90.0, 0.0, 45.0, 0.0]
    assert samples[-1]["home"] == "end" and samples[-1]["joints"] == [0.0, -90.0, 90.0, 0.0, 45.0, 0.0]
    assert all(s["ok"] for s in samples if s.get("home"))
    out = emit_mock(tp, pl, cfg, "A3D_HOME", INFO)
    sim = krl_check.simulate(_modules(out))
    krl_check.assert_matches_program(sim, tp, pl, out.trace)
    assert set(sim["home"]) == {"from", "to"}


def test_off_by_default_and_each_side_on_its_own():
    tp, pl, check = _run(_config(krl=""))
    assert pl.home_start is None and pl.home_end is None and not any(s.get("home") for s in check.view["samples"])
    cfg = _config(krl="home_at_end = true")
    tp, pl, _ = _run(cfg)
    assert pl.home_start is None and pl.home_end is not None
    out = emit_mock(tp, pl, cfg, "A3D_HOME", INFO)
    sim = krl_check.simulate(_modules(out))
    krl_check.assert_matches_program(sim, tp, pl, out.trace)
    assert set(sim["home"]) == {"to"} and sim["start_joints"] is not None  # the first-point posture move stays
    src = out.modules[0].src.split("\r\n")
    reset = max(i for i, ln in enumerate(src) if ln == "ARC3D_MOCK_ARC=FALSE")
    assert src.index(next(ln for ln in src if "to HOME: joint move" in ln)) > reset  # home only once the arc flag is off


def test_split_program_returns_home_once_from_the_main_module():
    cfg = _config(edit=lambda t: t.replace("max_motions_per_module = 5000", "max_motions_per_module = 4"))
    tp, pl, _ = _run(cfg, "square.gcode")
    assert len(pl.parts) > 1
    out = emit_mock(tp, pl, cfg, "A3D_HOME", INFO)
    sim = krl_check.simulate(_modules(out))
    krl_check.assert_matches_program(sim, tp, pl, out.trace)
    assert sum("to HOME: joint move" in m.src for m in out.modules) == 1 and "to HOME: joint move" in out.modules[0].src


@pytest.mark.parametrize("home, edit, reason", [
    ('[home]\nstatus = "unknown"\nnote = "none"\n', lambda t: t, "[home] does not give the axes"),
    ('[home]\nstatus = "mock"\nnote = "t"\naxes = { a1 = 0.0, a2 = -90.0 }\n', lambda t: t, "[home] does not give the axes"),
    (HOME, lambda t: t.replace("regrip_axis_percent = 10", "# regrip_axis_percent = 10"), "regrip_axis_percent"),
    # A4 = 170 is outside the KR's -165..165: the joint move cannot end there
    (HOME.replace("a4 = 0.0", "a4 = 170.0"), lambda t: t, "joint limit"),
])
def test_a_way_home_that_cannot_be_written_is_a_warning_not_a_move(home, edit, reason):
    cfg = _config(home=home, edit=edit)
    tp, pl, check = _run(cfg)
    assert pl.home_start is None and pl.home_end is None and not check.errors
    warn = [d for d in check.diagnostics if d.code == "ROBOT_HOME"]
    assert warn and all(d.severity.value == "warning" for d in warn) and all(reason in d.message for d in warn)
    out = emit_mock(tp, pl, cfg, "A3D_HOME", INFO)
    assert "HOME:" not in "".join(m.src for m in out.modules)
    krl_check.assert_matches_program(krl_check.simulate(_modules(out)), tp, pl, out.trace)


def test_home_inside_the_table_is_refused():
    """A HOME with the torch down in the weld table: every lift ends in a joint move into the cell."""
    cfg = _config(home=HOME.replace("a2 = -90.0", "a2 = -20.0").replace("a3 = 90.0", "a3 = 80.0"))
    _, pl, check = _run(cfg)
    assert pl.home_end is None
    assert any(d.code == "ROBOT_HOME" and "collision" in d.message for d in check.diagnostics)
    assert any(s.get("home") == "end" and not s["ok"] for s in check.view["samples"])  # shown where it hits


def test_setting_is_validated():
    with pytest.raises(Exception):
        _config(krl='home_at_end = "yes"')
