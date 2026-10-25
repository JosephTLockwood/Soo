import json

import pytest

from arc3d_krl.analysis import analyze
from arc3d_krl.config import load_config, parse_config
from arc3d_krl.diagnostics import ConversionError

from conftest import ARCS, ERRORS, HEADER, MOCK_CONFIG, SQUARE, TEMPLATE_CONFIG

# Keys of ProgramView and its parts in docs/API.md.
PROGRAM_KEYS = {
    "name", "path", "sha256", "text", "line_count", "ok", "stage_failed", "analysis", "diagnostics", "moves", "events",
    "layers", "stats", "bounds", "scene", "krl", "checks", "production_blockers", "robot",
}  # fmt: skip
MOVE_KEYS = {"id", "line", "kind", "deposit", "bead", "layer", "start", "end", "feed_mm_min", "vel_m_s", "tool_axis", "turn_deg"}
STATS_KEYS = {"moves", "beads", "layers", "weld_length_mm", "travel_length_mm", "est_time_s"}


def _view(path, cfg, **kw):
    v = analyze(path.read_text(encoding="utf-8"), cfg, None, path.name, str(path), **kw)
    json.dumps(v)  # must be JSON-serialisable as-is
    assert set(v) == PROGRAM_KEYS
    assert all(set(m) == MOVE_KEYS for m in v["moves"])
    assert set(v["stats"]) == STATS_KEYS
    assert all(set(d) == {"severity", "code", "message", "line", "text", "stage"} for d in v["diagnostics"])
    return v


def _errors(v):
    return [d for d in v["diagnostics"] if d["severity"] == "error"]


def test_square(mock_cfg):
    v = _view(SQUARE, mock_cfg)
    assert v["ok"] is True and v["stage_failed"] is None
    # The only warning: the mock [tool] TCP is still the placeholder, not the torch capsules' wire tip.
    assert [d["code"] for d in v["diagnostics"] if d["severity"] != "info"] == ["ROBOT_TORCH_TCP"]
    assert v["name"] == "square.gcode" and v["line_count"] == 11 and len(v["sha256"]) == 64
    assert [m["line"] for m in v["moves"]] == [3, 4, 6, 7, 8, 9, 11]
    first, weld = v["moves"][0], v["moves"][2]
    assert first["start"] is None and first["kind"] == "rapid" and first["vel_m_s"] == 0.05
    assert weld == {
        "id": 2, "line": 6, "kind": "linear", "deposit": True, "bead": 1, "layer": 0,
        "start": [10.0, 10.0, 1.0], "end": [50.0, 10.0, 1.0], "feed_mm_min": 600.0, "vel_m_s": 0.01,
        "tool_axis": None, "turn_deg": None,
    }  # fmt: skip
    assert v["events"] == [
        {"line": 5, "kind": "deposit_on", "bead": 1, "after_move": 1},
        {"line": 10, "kind": "deposit_off", "bead": 1, "after_move": 5},
    ]
    assert v["layers"] == [{"index": 0, "z": 1.0, "beads": [1], "move_count": 4, "weld_length_mm": 160.0}]
    assert v["stats"]["est_time_s"] == pytest.approx(16.5)
    assert v["bounds"] == {"min": [10.0, 10.0, 1.0], "max": [50.0, 50.0, 5.0]}
    # Mock base 874.8/-863.6/419.1 with identity rotations and work frame.
    assert v["scene"] == {
        "work_volume": {"min": [-304.8, -457.2, 0.0], "max": [304.8, 457.2, 600.0]},
        "robot_base_in_work": [-1179.6, 406.4, -419.1],
        "torch_axis_in_work": [0.0, 0.0, -1.0],
    }
    (module,) = v["krl"]["modules"]
    assert module["name"] == "A3D_SQUARE" and module["role"] == "main"
    assert "MOCK / PREVIEW" in module["src"] and "DECL BOOL ARC3D_MOCK_ARC" in module["dat"]
    assert {t["module"] for t in v["krl"]["trace"]} == {"A3D_SQUARE"}
    # The mock cell has the nominal CAD robot model, table and bead geometry.
    assert v["checks"]["reachability"] == "passed (nominal model, NOT VERIFIED)"
    assert v["checks"]["as_built_collisions"] == "passed (nominal model, NOT VERIFIED; bead geometry NOT VERIFIED; bead 6 x 2 mm)"
    assert v["robot"]["status"] == "checked" and v["robot"]["summary"]["as_built"] == "checked"
    assert v["checks"]["gcode_parse"] == "passed"
    assert v["production_blockers"]


def test_robot_base_uses_both_inverses():
    text = MOCK_CONFIG.read_text(encoding="utf-8").replace(
        "frame = { x = 304.8, y = 457.2, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }",
        "frame = { x = 100.0, y = 0.0, z = 0.0, a = 90.0, b = 0.0, c = 0.0 }",
    )  # work frame: 100 mm along BASE X, turned 90 deg
    v = analyze(SQUARE.read_text(encoding="utf-8"), parse_config(text), None, "square.gcode", None)
    # Robot origin in BASE is (-874.8, 863.6, -419.1); shift by -100 in X, then rotate -90 about Z.
    assert v["scene"]["robot_base_in_work"] == pytest.approx([863.6, 974.8, -419.1])
    assert v["scene"]["torch_axis_in_work"] == pytest.approx([0, 0, -1])


def test_errors_file_is_partial_not_an_exception(mock_cfg):
    v = _view(ERRORS, mock_cfg)
    assert v["ok"] is False and v["stage_failed"] == "gcode"
    assert [d["line"] for d in _errors(v)] == [9, 10, 11, 12, 14, 14, 17, 18]
    assert all(d["stage"] == "gcode" and d["text"] for d in _errors(v))
    assert [m["line"] for m in v["moves"]] == [5, 6, 8, 13, 16]  # what could be read
    assert all(m["vel_m_s"] is None for m in v["moves"])
    assert v["krl"] is None and v["stats"]["est_time_s"] is None
    assert v["checks"]["gcode_parse"] == "FAILED" and v["checks"]["speed_limits"] == "NOT RUN"
    assert v["scene"]["work_volume"] is not None  # config is fine, so the scene still has context


def test_arc_file(mock_cfg):
    v = _view(ARCS, mock_cfg)
    assert v["ok"] is True, v["diagnostics"]
    assert [(l["index"], l["z"], l["beads"]) for l in v["layers"]] == [(0, 1.0, [1, 2]), (1, 2.5, [3, 4])]
    arcs = [m for m in v["moves"] if m["kind"] == "arc"]
    assert arcs and all(m["deposit"] and m["layer"] in (0, 1) for m in arcs)
    assert {m["line"] for m in arcs} == {11, 13, 15, 17, 23, 30, 32, 34, 36, 42}
    assert all(m["layer"] is None for m in v["moves"] if not m["deposit"])
    assert v["stats"]["layers"] == 2 and v["stats"]["beads"] == 4
    assert v["bounds"]["min"][:2] == pytest.approx([30.0, 20.0]) and v["bounds"]["max"][:2] == pytest.approx([110.0, 80.0])
    assert [e["kind"] for e in v["events"]] == ["deposit_on", "deposit_off"] * 4


def test_split_shows_all_modules(tmp_path):
    cfg = parse_config(MOCK_CONFIG.read_text(encoding="utf-8").replace("= 5000", "= 50"))
    v = analyze(ARCS.read_text(encoding="utf-8"), cfg, None, "two_layer_arcs.gcode", None)
    roles = [m["role"] for m in v["krl"]["modules"]]
    assert roles[0] == "main" and roles[1:] == ["part"] * (len(roles) - 1) and len(roles) > 2
    assert {t["module"] for t in v["krl"]["trace"]} == {m["name"] for m in v["krl"]["modules"][1:]}


def test_unknown_config_sections():
    cfg = load_config(TEMPLATE_CONFIG)  # every section unknown
    v = _view(SQUARE, cfg)
    assert v["ok"] is False and v["stage_failed"] == "config"
    assert {d["code"] for d in v["diagnostics"] if d["stage"] == "config"} == {"PLAN_CONFIG_UNKNOWN"}
    assert v["scene"] == {"work_volume": None, "robot_base_in_work": None, "torch_axis_in_work": None}
    assert v["krl"] is None and all(m["vel_m_s"] is None for m in v["moves"])
    # Without configured markers nothing is deposited, and the marker lines say why.
    assert len(v["moves"]) == 7 and not any(m["deposit"] for m in v["moves"])
    marker_errors = [d for d in v["diagnostics"] if d["stage"] == "gcode"]
    assert [d["line"] for d in marker_errors] == [5, 10] and all("[markers]" in d["message"] for d in marker_errors)
    assert any("config [tool] is 'unknown'" in b for b in v["production_blockers"])


def test_config_that_failed_to_load():
    with pytest.raises(ConversionError) as e:
        parse_config("[gcode]\narc_chord_tolerance_mm = 0\n")
    v = analyze(SQUARE.read_text(encoding="utf-8"), None, e.value.diagnostics, "square.gcode", None)
    assert v["stage_failed"] == "config" and v["ok"] is False
    assert _errors(v)[0]["stage"] == "config" and _errors(v)[0]["code"] == "CFG_VALUE"
    assert v["moves"] and v["krl"] is None and v["scene"]["work_volume"] is None
    assert v["production_blockers"][0] == "config could not be loaded"
    json.dumps(v)


def test_plan_failure_keeps_moves_without_speeds(mock_cfg):
    v = analyze(HEADER + "M100\nG1 X50 F6000\nM101\n", mock_cfg, None, "fast.gcode", None)
    assert v["stage_failed"] == "plan" and v["krl"] is None
    assert [(d["code"], d["line"], d["stage"]) for d in _errors(v)] == [("PLAN_WELD_SPEED", 5, "plan")]
    assert len(v["moves"]) == 2 and all(m["vel_m_s"] is None for m in v["moves"])
    assert v["checks"]["speed_limits"] == "FAILED" and v["checks"]["work_volume"] == "passed (against config values)"


def test_empty_text(mock_cfg):
    v = analyze("", mock_cfg, None, "empty.gcode", None)
    assert v["stage_failed"] == "gcode" and v["moves"] == [] and v["bounds"] is None
    assert v["layers"] == [] and v["line_count"] == 0
