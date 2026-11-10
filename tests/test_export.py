import json
import os
import re

import pytest

from arc3d_krl.cli import EXIT_BLOCKED, EXIT_ERRORS, EXIT_OK, main
from arc3d_krl.config import parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.export import ExportBlocked, Mode, convert, convert_text, production_blockers

from conftest import GOLDEN, MOCK_CONFIG, SQUARE, TEMPLATE_CONFIG, cell_toml, process_toml, robot_toml

FIXED_TIME = "2000-01-01T00:00:00+00:00"

VERIFIED_CONFIG = """
[markers]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
deposit_on = "M100"
deposit_off = "M101"
[tool]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
torch_axis = "+X"
frame = { x = 1.0, y = 2.0, z = 3.0, a = 0.0, b = 0.0, c = 0.0 }
[load]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
mass_kg = 1.0
cog = { x = 0.0, y = 0.0, z = 0.0 }
inertia = { x = 0.0, y = 0.0, z = 0.0 }
[base]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
frame = { x = 0.0, y = 0.0, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }
[work_frame]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
frame = { x = 0.0, y = 0.0, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }
[orientation]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
a = 0.0
b = 90.0
c = 0.0
[home]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
axes = { a1 = 0.0 }
[speeds]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
weld_min_m_s = 0.001
weld_max_m_s = 0.02
travel_m_s = 0.05
travel_max_m_s = 0.25
[limits]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
work_volume_min = [0.0, 0.0, 0.0]
work_volume_max = [600.0, 600.0, 400.0]
[weld]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
interface = "mock"
[deposition]
status = "verified"
verified_by = "test"
verified_on = 2026-01-01
max_tilt_deg = 30.0
lead_lag_deg = 0.0
overhang_limit_deg = { flat = 15.0, horizontal = 30.0, vertical_up = 15.0, overhead = 0.0 }
""" + robot_toml("verified") + cell_toml("verified") + process_toml("verified")


def _convert(tmp_path, gcode=SQUARE, config=MOCK_CONFIG, **kw):
    return convert(gcode, config, tmp_path, generated_at=FIXED_TIME, **kw)


def _lines(text):
    return text.replace("\r\n", "\n").splitlines()


# --- mock output ------------------------------------------------------------


def test_square_matches_golden(tmp_path):
    """Golden file: review tests/golden/A3D_SQUARE.src when this changes.
    Regenerate with UPDATE_GOLDEN=1 (and re-read the diff before committing)."""
    r = _convert(tmp_path)
    golden = GOLDEN / "A3D_SQUARE.src"
    if os.environ.get("UPDATE_GOLDEN"):
        golden.parent.mkdir(exist_ok=True)
        golden.write_text(r.krl.main.src, encoding="utf-8", newline="")
    assert _lines(r.krl.main.src) == _lines(golden.read_text(encoding="utf-8"))


def test_files_written(tmp_path):
    r = _convert(tmp_path)
    assert set(r.files) == {"A3D_SQUARE.src", "A3D_SQUARE.dat", "report_json", "report_md", "config_used"}
    assert all(p.exists() for p in r.files.values())
    assert [m.role for m in r.krl.modules] == ["main"]
    assert r.files["A3D_SQUARE.src"].read_bytes().count(b"\r\n") == len(_lines(r.krl.main.src))  # CRLF kept
    assert r.files["config_used"].read_text(encoding="utf-8") == MOCK_CONFIG.read_text(encoding="utf-8")


def test_mock_is_labelled_and_switches_nothing(tmp_path):
    r = _convert(tmp_path)
    src, dat = r.krl.main.src, r.krl.main.dat
    for text in (src, dat):
        assert "MOCK / PREVIEW - OFFLINE-GENERATED, UNVERIFIED KRL" in text
    # The header states what the robot check found, and never without "NOT VERIFIED".
    assert "; Reachability:          passed (nominal model, NOT VERIFIED)" in src
    assert "; Collisions (as-built): passed" in src
    assert "HALT" in src
    assert "MOCK: example TCP" in src and "MOCK: example base" in src
    # No physical I/O, no ArcTech, no load data in mock output.
    code = "\n".join(l.split(";")[0] for l in _lines(src))
    for forbidden in ("$OUT", "$ANOUT", "PULSE", "ARC_ON", "ARC_OFF", "ARC_SWI", "$LOAD"):
        assert forbidden not in code
    assert r.report["robot_ready"] is False


def test_weld_triggers_wrap_the_bead(tmp_path):
    lines = [l for l in _lines(_convert(tmp_path).krl.main.src) if not l.startswith(";")]
    path = lines[lines.index("PTP $AXIS_ACT") + 1 :]
    motions = [l.split(";")[0].strip() for l in path if l.startswith(("LIN", "TRIGGER"))]
    kinds = ["ON" if "=TRUE" in m else "OFF" if "=FALSE" in m else "LIN" for m in motions]
    # rapid, descent, ON, 3 weld LINs, OFF (before the last weld LIN), weld LIN, retract
    assert kinds == ["LIN", "LIN", "ON", "LIN", "LIN", "LIN", "OFF", "LIN", "LIN"]
    assert "DISTANCE=0" in motions[2] and "DISTANCE=1" in motions[6]


def test_every_lin_traces_to_a_gcode_line(tmp_path):
    r = _convert(tmp_path)
    src = _lines(r.krl.main.src)
    lin_lines = [i + 1 for i, l in enumerate(src) if l.startswith("LIN ")]
    traced = {t["krl_line"]: t["gcode_line"] for t in r.krl.trace if t["what"] == "LIN"}
    assert sorted(traced) == lin_lines
    gcode = _lines(SQUARE.read_text(encoding="utf-8"))
    for krl_line, g_line in traced.items():
        assert re.search(rf"; L{g_line} ", src[krl_line - 1])
        assert gcode[g_line - 1].startswith("G")


def test_velocity_is_m_per_s(tmp_path):
    src = _convert(tmp_path).krl.main.src
    assert "$VEL.CP=0.010000 ; m/s <- F600 mm/min" in src  # 600 mm/min = 0.01 m/s


def test_points_are_in_base_with_configured_orientation(tmp_path):
    src = _convert(tmp_path).krl.main.src
    # mock work_frame puts G-code 0,0 at the table centre: BASE = G-code + (304.8, 457.2, 0)
    assert "LIN {X 354.800,Y 467.200,Z 1.000,A 0.000,B 90.000,C 0.000}" in src


def test_report(tmp_path):
    r = _convert(tmp_path)
    rep = json.loads(r.files["report_json"].read_text(encoding="utf-8"))
    assert rep["checks"]["reachability"] == "passed (nominal model, NOT VERIFIED)"
    assert rep["checks"]["collisions"] == "passed (nominal model, NOT VERIFIED; cell boxes NOT VERIFIED)"
    assert rep["robot"]["status"] == "checked" and rep["robot"]["summary"]["as_built"] == "checked"
    # 8 mm travel at 0.01 m/s (descent) and 0.05 m/s (retract) + 160 mm weld at 0.01 m/s
    est = round(4 / 10 + 4 / 50 + 160 / 10, 1)
    assert rep["stats"] == {
        "moves": 7,
        "beads": 1,
        "layers": 1,
        "weld_length_mm": 160.0,
        "travel_length_mm": 8.0,
        "est_time_s": est,
    }
    assert rep["layers"] == [{"index": 0, "z": 1.0, "beads": [1], "move_count": 4, "weld_length_mm": 160.0}]
    assert rep["modules"] == [{"name": "A3D_SQUARE", "role": "main", "motions": 7}]
    assert rep["production_blockers"]


# --- validation against config ------------------------------------------------


def test_weld_speed_limit(tmp_path):
    g = tmp_path / "fast.gcode"
    g.write_text("G21\nG90\nG0 X10 Y10 Z5\nM100\nG1 X50 F6000\nM101\n")
    with pytest.raises(ConversionError) as e:
        _convert(tmp_path / "out", gcode=g)
    err = e.value.errors[0]
    assert err.code == "PLAN_WELD_SPEED" and err.source.line == 5
    assert not (tmp_path / "out").exists()  # nothing written on error


def test_work_volume_limit(tmp_path):
    g = tmp_path / "far.gcode"
    g.write_text("G21\nG90\nG0 X10 Y10 Z5\nG0 X900\n")
    with pytest.raises(ConversionError) as e:
        _convert(tmp_path / "out", gcode=g)
    assert e.value.errors[0].code == "PLAN_OUT_OF_VOLUME" and e.value.errors[0].source.line == 4


def test_unknown_config_refuses_even_mock(tmp_path):
    with pytest.raises(ConversionError) as e:
        _convert(tmp_path, config=TEMPLATE_CONFIG)
    assert e.value.stage == "config"
    assert {d.code for d in e.value.errors} == {"PLAN_CONFIG_UNKNOWN"}


def test_verified_needs_signature():
    with pytest.raises(ConversionError) as e:
        parse_config('[base]\nstatus = "verified"\nframe = {x=0,y=0,z=0,a=0,b=0,c=0}\n')
    assert e.value.errors[0].code == "CFG_VERIFIED_UNSIGNED"


def test_unimplemented_weld_interface_rejected():
    with pytest.raises(ConversionError) as e:
        parse_config('[weld]\nstatus = "mock"\ninterface = "arctech"\n')
    assert e.value.errors[0].code == "CFG_WELD_INTERFACE"


# --- production gate ----------------------------------------------------------


def test_production_blocked_with_mock_config(tmp_path):
    with pytest.raises(ExportBlocked) as e:
        _convert(tmp_path / "out", mode=Mode.PRODUCTION)
    assert any("[tool] is 'mock'" in r for r in e.value.reasons)
    assert not (tmp_path / "out").exists()


def test_production_blocked_even_when_everything_is_verified(tmp_path):
    cfg = tmp_path / "verified.toml"
    cfg.write_text(VERIFIED_CONFIG)
    reasons = production_blockers(parse_config(VERIFIED_CONFIG))
    assert not any("config [" in r for r in reasons)
    assert not any("reachability" in r or "collision" in r for r in reasons)  # now config sections
    assert any("weld on/off" in r for r in reasons)
    assert any("[robot] is 'mock'" in r for r in production_blockers(parse_config(robot_toml())))
    with pytest.raises(ExportBlocked):
        _convert(tmp_path / "out", config=cfg, mode=Mode.PRODUCTION)


# --- CLI ------------------------------------------------------------------------


def test_cli_exit_codes(tmp_path, capsys):
    common = ["--config", str(MOCK_CONFIG), "--out", str(tmp_path)]
    assert main(["convert", str(SQUARE), *common]) == EXIT_OK
    assert main(["convert", str(SQUARE), *common, "--mode", "production"]) == EXIT_BLOCKED
    bad = tmp_path / "bad.gcode"
    bad.write_text("G21\nG90\nG0 X1 Y1 Z1\nM3\n")
    assert main(["convert", str(bad), *common]) == EXIT_ERRORS
    assert "bad.gcode:4: error [GC_UNSUPPORTED_M]" in capsys.readouterr().err


# --- export from memory (the app) ---------------------------------------------------


def test_convert_text_matches_convert(tmp_path):
    from_file = _convert(tmp_path / "a")
    cfg = parse_config(MOCK_CONFIG.read_text(encoding="utf-8"), MOCK_CONFIG)
    r = convert_text(SQUARE.read_text(encoding="utf-8"), "square.gcode", cfg, tmp_path / "b", generated_at=FIXED_TIME)
    assert r.name == "A3D_SQUARE"
    assert r.krl.main.src == from_file.krl.main.src  # same header, sha256s and body


def test_convert_text_with_unsaved_config(tmp_path):
    # The app re-parses its edited TOML without a path; config_used records exactly that text.
    text = MOCK_CONFIG.read_text(encoding="utf-8").replace("travel_m_s = 0.050", "travel_m_s = 0.040")
    cfg = parse_config(text)
    assert cfg.path is None
    r = convert_text("G21\nG90\nG0 X10 Y10 Z5\n", "dropped.gcode", cfg, tmp_path, generated_at=FIXED_TIME)
    assert r.files["config_used"].read_text(encoding="utf-8") == text
    assert "; Config : (unsaved config)" in r.krl.main.src
    assert "$VEL.CP=0.040000" in r.krl.main.src
    assert r.report["source"]["file"] == "dropped.gcode"


def test_convert_text_production_blocked_before_parsing(tmp_path):
    cfg = parse_config(MOCK_CONFIG.read_text(encoding="utf-8"))
    with pytest.raises(ExportBlocked):
        # Unparseable G-code: production must refuse before the parser ever sees it.
        convert_text("@@@ not g-code", "bad.gcode", cfg, tmp_path / "out", mode=Mode.PRODUCTION)
    assert not (tmp_path / "out").exists()


def test_header_says_not_checked_without_a_robot_model(tmp_path):
    """With [robot] unknown the header must say NOT CHECKED, not 'passed'."""
    text = MOCK_CONFIG.read_text(encoding="utf-8").replace('[robot]\nstatus = "mock"', '[robot]\nstatus = "unknown"')
    assert '[robot]\nstatus = "unknown"' in text
    cfg = tmp_path / "no_robot.toml"
    cfg.write_text(text, encoding="utf-8")
    src = _convert(tmp_path / "out", config=cfg).krl.main.src
    assert "; Reachability:          NOT CHECKED" in src
    assert "passed (nominal model" not in src


@pytest.mark.parametrize("name", ["END", "lin", "Halt", "BAS", "NUL", "SPLINE"])
def test_keywords_system_modules_and_devices_are_not_module_names(name):
    from arc3d_krl.krl import validate_name

    with pytest.raises(ValueError, match="cannot be a module name"):
        validate_name(name)


def test_tool_in_the_x_out_convention_is_written_in_kukas():
    """The robot check converts an x_out [tool] frame (X out of the flange) to its own flange frame;
    the KRL must carry the same tool in KUKA's $FLANGE convention (Z out), not the raw numbers."""
    import numpy as np

    from arc3d_krl import robot
    from arc3d_krl.config import load_config, parse_config
    from arc3d_krl.krl import tool_frame_kuka

    from conftest import MOCK_CONFIG

    cfg = load_config(MOCK_CONFIG)
    assert tool_frame_kuka(cfg) == cfg.frame("tool")  # already KUKA's: as given
    text = cfg.raw_text.replace("[tool]", '[tool]\nflange_convention = "x_out"', 1)
    x_out = parse_config(text)
    f = tool_frame_kuka(x_out)
    # the same tool as the check's, seen from KUKA's flange frame
    rot, off = robot.tool_in_internal_flange(x_out)
    k = robot.KUKA_FLANGE_IN_INTERNAL
    assert np.allclose(k @ np.array([f.x, f.y, f.z]), off, atol=1e-9)
    assert np.allclose(k @ np.array(f.rotation), rot, atol=1e-9)
