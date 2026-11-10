"""KRL with an orientation per point (krl.py, $ORI_TYPE #VAR), read back by the independent KRL
checker (krl_check.py) and pinned by a golden file."""

import os

import pytest

import krl_check
from arc3d_krl import planner, slicer
from arc3d_krl.analysis import analyze
from arc3d_krl.config import load_config, parse_config
from arc3d_krl.export import convert_text
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath_for

from conftest import GOLDEN, MOCK_CONFIG, ROOT, SQUARE

FIXED_TIME = "2000-01-01T00:00:00+00:00"
TILTED = ROOT / "examples" / "tilted_square.gcode"


@pytest.fixture(scope="module")
def cfg():
    return load_config(MOCK_CONFIG)


def optimised(text, cfg):
    tp = build_toolpath_for(text, cfg)
    pl, _ = planner.plan_and_check(tp, plan(tp, cfg), cfg)
    return tp, pl


def _lines(text):
    return text.replace("\r\n", "\n").splitlines()


def test_tilted_square_matches_golden(cfg, tmp_path):
    """Golden file: review tests/golden/A3D_TILTED_SQUARE.src when this changes.
    Regenerate with UPDATE_GOLDEN=1 (and re-read the diff before committing)."""
    r = convert_text(TILTED.read_text(), TILTED.name, cfg, tmp_path, generated_at=FIXED_TIME)
    golden = GOLDEN / "A3D_TILTED_SQUARE.src"
    if os.environ.get("UPDATE_GOLDEN"):
        golden.write_text(r.krl.main.src, encoding="utf-8", newline="")
    assert _lines(r.krl.main.src) == _lines(golden.read_text(encoding="utf-8"))


def test_ori_type_only_when_the_orientation_varies(cfg, tmp_path):
    plain = convert_text(SQUARE.read_text(), "square.gcode", cfg, tmp_path / "a", generated_at=FIXED_TIME)
    assert "$ORI_TYPE" not in plain.krl.main.src  # NX-style files: exactly as before
    tilted = convert_text(TILTED.read_text(), TILTED.name, cfg, tmp_path / "b", generated_at=FIXED_TIME)
    src = tilted.krl.main.src.split("\r\n")
    assert src.index("$ORI_TYPE=#VAR") < next(i for i, ln in enumerate(src) if ln.startswith("LIN"))


def test_every_lin_has_its_pose_and_traces_its_axis_line(cfg):
    text = TILTED.read_text()
    v = analyze(text, cfg, None, TILTED.name)
    assert v["ok"], [d for d in v["diagnostics"] if d["severity"] == "error"][:3]
    tp, pl = optimised(text, cfg)
    sim = krl_check.simulate(v["krl"]["modules"])
    krl_check.assert_matches_program(sim, tp, pl, v["krl"]["trace"])
    lins = [ln for ln in v["krl"]["modules"][0]["src"].splitlines() if ln.startswith("LIN")]
    assert any("axis L6" in ln and "chosen" in ln for ln in lins)  # G1 Z1 carries the axis set on L6
    assert any("turn 180" in ln and "chosen" not in ln for ln in lins)  # TR180 is kept as given
    lin_trace = [t for t in v["krl"]["trace"] if t["what"] == "LIN"]
    assert {t.get("tool_line") for t in lin_trace} >= {6, 10, 12, 14, 17}


def test_split_program_sets_ori_type_in_main_and_in_every_part(cfg):
    text = TILTED.read_text()
    small = parse_config(cfg.raw_text.replace("max_motions_per_module = 5000", "max_motions_per_module = 8"))
    v = analyze(text, small, None, TILTED.name)
    assert v["ok"] and len(v["krl"]["modules"]) > 2
    assert all("$ORI_TYPE=#VAR" in m["src"] for m in v["krl"]["modules"])  # a part selected alone turns the same way
    tp, pl = optimised(text, small)
    krl_check.assert_matches_program(krl_check.simulate(v["krl"]["modules"]), tp, pl, v["krl"]["trace"])


def test_sliced_ramp_reads_back(cfg):
    plate = slicer.Plate(slicer.SliceSettings.for_bead(6.0, 2.0))
    plate.add("ramp_45.stl", (ROOT / "examples" / "parts" / "ramp_45.stl").read_bytes())
    text = slicer.run(plate, cfg.deposition()).text
    v = analyze(text, cfg, None, "ramp_45.gcode")
    assert v["ok"], [d for d in v["diagnostics"] if d["severity"] == "error"][:3]
    tp, pl = optimised(text, cfg)
    krl_check.assert_matches_program(krl_check.simulate(v["krl"]["modules"]), tp, pl, v["krl"]["trace"])


def test_checker_refuses_a_turning_lin_without_ori_type(cfg):
    v = analyze(TILTED.read_text(), cfg, None, TILTED.name)
    mods = [dict(m) for m in v["krl"]["modules"]]
    mods[0]["src"] = mods[0]["src"].replace("$ORI_TYPE=#VAR\r\n", "")
    with pytest.raises(AssertionError, match="ORI_TYPE"):
        krl_check.simulate(mods)
