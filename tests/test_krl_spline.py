"""[krl] bead_motion = "spline": each bead as one CP spline block of SLIN segments (krl.py)."""

import re

import pytest

from arc3d_krl import planner
from arc3d_krl.analysis import analyze
from arc3d_krl.config import load_config, parse_config
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath_for

import krl_check
from conftest import MOCK_CONFIG, ROOT, SQUARE

ARCS = ROOT / "examples" / "two_layer_arcs.gcode"
TILTED = ROOT / "examples" / "tilted_square.gcode"


@pytest.fixture(scope="module")
def cfg():
    text = load_config(MOCK_CONFIG).raw_text
    return parse_config(text.replace("max_motions_per_module = 5000", 'max_motions_per_module = 5000\nbead_motion = "spline"'))


def program(path, cfg):
    text = path.read_text()
    v = analyze(text, cfg, None, path.name)
    assert v["ok"], [d for d in v["diagnostics"] if d["severity"] == "error"][:3]
    tp = build_toolpath_for(text, cfg)
    pl, _ = planner.plan_and_check(tp, plan(tp, cfg), cfg)
    return v, tp, pl


@pytest.mark.parametrize("path", [SQUARE, ARCS], ids=["square", "arcs"])
def test_a_bead_is_one_spline_block_that_means_the_same_program(cfg, path):
    """Every bead becomes SPLINE ... ENDSPLINE holding its welding moves as SLIN segments, the arc
    flag switched by PATH triggers at the block's first start point and last end point. Read back by
    the independent reader, the program is the toolpath move for move: same poses, speeds and weld
    state as with LINs. Travel moves stay LINs."""
    v, tp, pl = program(path, cfg)
    src = v["krl"]["modules"][0]["src"]
    beads = {m.bead for m in tp.moves if m.deposit}
    assert src.count("SPLINE WITH $VEL.CP=") == src.count("ENDSPLINE") == len(beads)
    sim = krl_check.simulate(v["krl"]["modules"])
    krl_check.assert_matches_program(sim, tp, pl, v["krl"]["trace"])
    assert [lin["spline"] for lin in sim["lins"]] == [m.deposit for m in tp.moves]
    assert "TRIGGER WHEN DISTANCE" not in src  # DISTANCE triggers are for single motions, not blocks
    # between SPLINE and ENDSPLINE: only segments, PATH triggers and comments
    for block in re.findall(r"SPLINE WITH[^\r]*\r\n(.*?)ENDSPLINE", src, flags=re.S):
        for line in block.split("\r\n"):
            assert not line or line.startswith((";", "SLIN {", "TRIGGER WHEN PATH=0 ")), line


def test_a_speed_change_inside_a_bead_is_on_its_segment(cfg, tmp_path):
    text = "G21\nG90\nG0 X0 Y0 Z5\nG1 Z1 F600\nM100\nG1 X20 F480\nG1 X40 F600\nG1 X60\nM101\nG0 Z5\n"
    v = analyze(text, cfg, None, "speeds.gcode")
    assert v["ok"]
    src = v["krl"]["modules"][0]["src"]
    assert "SPLINE WITH $VEL.CP=0.008000" in src
    assert len(re.findall(r"SLIN \{[^}]*\} WITH \$VEL\.CP=0\.010000", src)) == 2
    tp = build_toolpath_for(text, cfg)
    krl_check.assert_matches_program(krl_check.simulate(v["krl"]["modules"]), tp, plan(tp, cfg), v["krl"]["trace"])


def test_a_bead_that_turns_the_torch_on_the_spot_keeps_its_lins(cfg):
    """A spline block cannot hold two points at one place. The tilted square turns the torch at its
    corners without moving, so its bead stays exact-stop LINs."""
    v, tp, pl = program(TILTED, cfg)
    src = v["krl"]["modules"][0]["src"]
    assert "SPLINE" not in src and "TRIGGER WHEN DISTANCE=0" in src
    krl_check.assert_matches_program(krl_check.simulate(v["krl"]["modules"]), tp, pl, v["krl"]["trace"])


def test_lin_is_the_default_and_other_values_are_refused():
    base = load_config(MOCK_CONFIG)
    assert base.bead_motion == "lin"
    with pytest.raises(Exception) as bad:
        parse_config(base.raw_text.replace("max_motions_per_module = 5000", 'max_motions_per_module = 5000\nbead_motion = "spl"'))
    assert any("bead_motion" in d.message for d in bad.value.errors)
