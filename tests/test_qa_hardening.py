"""Regression tests for the QA / hardening pass (docs/QA_REPORT.md), one section per finding."""

import json
import random

import pytest

from arc3d_krl import toolpath as toolpath_mod
from arc3d_krl.analysis import MAX_DIAGNOSTICS_PER_CODE, analyze
from arc3d_krl.config import load_config
from arc3d_krl.toolpath import build_toolpath

from conftest import HEADER, MARKERS, MOCK_CONFIG

CFG = load_config(MOCK_CONFIG)


def _codes(v, severity="error"):
    return [d["code"] for d in v["diagnostics"] if d["severity"] == severity]


def _strict_json(v):
    """The view must survive the API's JSON encoder (no NaN / inf anywhere)."""
    return json.dumps(v, allow_nan=False)


# --- G-code numbers out of range -------------------------------------------------------------
# A 400-digit number parsed to inf: G/M words crashed the G-code stage (OverflowError), and an
# inf coordinate made every API response a 500 until another file was loaded.


@pytest.mark.parametrize("word", ["G", "M", "X", "F", "P", "N"])
def test_huge_numbers_are_a_line_error_not_a_crash(word):
    text = HEADER + f"G0 X0 Y0 Z5\n{word}{'9' * 400}\n"
    v = analyze(text, CFG, None, "huge.gcode")
    _strict_json(v)
    errors = [d for d in v["diagnostics"] if d["severity"] == "error"]
    assert [d["code"] for d in errors] == ["LEX_NUMBER_RANGE"]
    assert errors[0]["line"] == 5 and len(errors[0]["message"]) < 120


def test_largest_plain_number_still_reads():
    blocks = build_toolpath(HEADER + "G0 X999999999 Y0 Z5\n", MARKERS, partial=True)
    assert "LEX_NUMBER_RANGE" not in [d.code for d in blocks.diagnostics]


@pytest.mark.parametrize("text", ["G0 X1e3 Y0 Z5", "G0 X1.5E+2 Y0 Z5", "G0 X.5e1 Y0 Z5"])
def test_exponent_notation_says_so(text):
    v = analyze(HEADER + text + "\n", CFG, None, "e.gcode")
    assert _codes(v)[0] == "LEX_EXPONENT"
    assert "exponent" in v["diagnostics"][0]["message"]


def test_a_real_e_word_is_still_the_extruder_error():
    v = analyze(HEADER + "G0 X1 Y0 Z5 E3\n", CFG, None, "e.gcode")
    assert _codes(v)[0] == "GC_UNSUPPORTED_WORD"


@pytest.mark.parametrize(
    "line, expected",
    [("G0 X-0 Y-0.0 Z5", (0.0, 0.0, 5.0)), ("G0 X.5 Y+.5 Z5.", (0.5, 0.5, 5.0)), ("g0 x00010 y0 z5", (10.0, 0.0, 5.0))],
)
def test_odd_but_valid_number_forms(line, expected):
    tp = build_toolpath(HEADER + line + "\n", MARKERS)
    assert tp.moves[-1].end == expected


# --- Too many moves --------------------------------------------------------------------------
# Arcs make up to 10k pieces each, so a modest file could build millions of moves (minutes, GBs).


def test_move_cap_stops_reading_at_the_line_that_crosses_it(monkeypatch):
    monkeypatch.setattr(toolpath_mod, "MAX_MOVES", 50)
    lines = [f"G1 X{i % 7} Y0 Z5 F600" for i in range(100)]
    tp = build_toolpath(HEADER + "G0 X0 Y0 Z5\n" + "\n".join(lines) + "\n", MARKERS, partial=True)
    errors = [d for d in tp.diagnostics if d.severity.value == "error"]
    assert [d.code for d in errors] == ["GC_TOO_MANY_MOVES"]
    assert errors[0].source.line == 4 + 49  # move 51: HEADER and the G0 are moves 1-2
    assert len(tp.moves) == 50


def test_move_cap_counts_arc_pieces(monkeypatch):
    monkeypatch.setattr(toolpath_mod, "MAX_MOVES", 100)
    text = HEADER + "G17\nG0 X100 Y0 Z5\n" + "G3 X100 Y0 I-100 J0 F600\n" * 3
    tp = build_toolpath(text, MARKERS, partial=True)
    assert [d.code for d in tp.diagnostics if d.severity.value == "error"] == ["GC_TOO_MANY_MOVES"]
    assert len(tp.moves) <= 100


def test_move_cap_default_is_documented():
    assert toolpath_mod.MAX_MOVES == 500_000


# --- Diagnostic floods -----------------------------------------------------------------------
# 50k out-of-volume moves produced 150k diagnostics (40 MB of JSON) for the Problems panel.


def test_repeated_diagnostics_are_capped_and_counted():
    n = 3 * MAX_DIAGNOSTICS_PER_CODE
    text = HEADER + "G0 X0 Y0 Z5\n" + "".join(f"G0 X{5000 + i % 3} Y0 Z5\n" for i in range(n))
    v = analyze(text, CFG, None, "out.gcode")
    assert not v["ok"] and v["stage_failed"] == "plan"
    listed = [d for d in v["diagnostics"] if d["code"] == "PLAN_OUT_OF_VOLUME"]
    assert len(listed) == MAX_DIAGNOSTICS_PER_CODE
    summary = [d for d in v["diagnostics"] if d["code"] == "DIAGNOSTICS_TRUNCATED"]
    assert len(summary) == 1 and summary[0]["severity"] == "error" and f"{n:,} in all" in summary[0]["message"]


def test_garbage_file_is_bounded_and_fast():
    rng = random.Random(1)
    lines = ["".join(chr(rng.randrange(33, 127)) for _ in range(rng.randrange(1, 40))) for _ in range(20_000)]
    v = analyze("\n".join(lines), CFG, None, "junk.gcode")
    _strict_json(v)
    assert not v["ok"] and len(v["diagnostics"]) < 10 * MAX_DIAGNOSTICS_PER_CODE


# --- As-built check: slow cases ------------------------------------------------------------------
# A 45-degree raster with a rotated tool frame took 23-56 s (20 s budget, plus an unbudgeted
# travel-TCP query that took 93 s with a 100 mm bead). Grids are now built lazily, long beads are
# split into cell-sized pieces, and the travel TCP check runs in budgeted chunks.

import numpy as np  # noqa: E402

from arc3d_krl import robot as robot_mod  # noqa: E402
from arc3d_krl.config import parse_config  # noqa: E402
from arc3d_krl.robot import BeadGrid  # noqa: E402


def test_split_bead_grid_finds_the_same_nearest_distances():
    rng = np.random.default_rng(3)
    a = rng.uniform(-200, 200, (40, 3)) * [1, 1, 0.05]
    b = a + rng.uniform(-300, 300, (40, 3)) * [1, 1, 0]  # long beads, many cells each
    order = np.arange(40)
    fine = BeadGrid(a, b, order, 6.0, 2.0, reach=3.0)  # cell 6 mm: every bead split
    whole = BeadGrid(a, b, order, 6.0, 2.0, reach=400.0)  # cell > every bead: no split
    assert len(fine.a) > 5 * len(a) and len(whole.a) == len(a)
    p = rng.uniform(-200, 200, (3000, 3)) * [1, 1, 0.05]
    at = np.full(len(p), 40)
    limit = np.full(len(p), 3.0)
    fp, fs, fd = fine.nearest_hits(p, at, limit)
    wp, ws, wd = whole.nearest_hits(p, at, limit)
    assert fp.tolist() == wp.tolist() and len(fp) > 20
    assert fd == pytest.approx(wd, abs=1e-9)
    assert fine.order[fs].tolist() == whole.order[ws].tolist()  # same bead named


def _raster(layers, lines, half=140.0):
    out = ["G21", "G90", "G0 X-140 Y-140 Z20"]
    for layer in range(layers):
        z = 1.0 + layer * 1.5
        for i in range(lines):
            d = 2 * half * i / lines
            out += [f"G0 X{-half + d:.3f} Y{-half:.3f} Z{z + 8:.3f}", f"G1 Z{z:.3f} F600", "M100",
                    f"G1 X{half:.3f} Y{half - d:.3f} F600", "M101", f"G0 Z{z + 8:.3f}"]  # fmt: skip
    return "\n".join(out) + "\n"


def _variant(*replacements):
    text = MOCK_CONFIG.read_text(encoding="utf-8")
    for old, new in replacements:
        assert old in text, old
        text = text.replace(old, new)
    return parse_config(text)


TOOL_FRAME = "frame = { x = 107.0, y = 0.0, z = 306.6, a = 0.0, b = -45.0, c = 0.0 }"


@pytest.mark.parametrize(
    "replacements",
    [
        # a 100 mm bead: the travel TCP query alone took 93 s
        [("bead_width_mm = 6.0", "bead_width_mm = 100.0"), ("bead_height_mm = 2.0", "bead_height_mm = 100.0"),
         ("\nclearance_mm = 1.0\n", "\nclearance_mm = 50.0\n")],
        # the torch rotated into the part: 23 s at the old 20 s budget
        [(TOOL_FRAME, TOOL_FRAME.replace("a = 0.0, b = -45.0, c = 0.0", "a = 90.0, b = 45.0, c = 30.0"))],
    ],
    ids=["huge_bead", "rotated_tool"],
)
def test_pathological_as_built_cases_stop_once_the_program_fails(replacements):
    import time

    cfg = _variant(*replacements)
    t = time.perf_counter()
    v = analyze(_raster(20, 60), cfg, None, "raster.gcode")
    elapsed = time.perf_counter() - t
    assert not v["ok"] and "ROBOT_COLLISION" in _codes(v)
    # the check stops after collisions on AS_BUILT_MAX_COLLIDING_MOVES moves (no clock: the same
    # result on any computer); room for a loaded machine
    assert elapsed < 25, f"{elapsed:.1f} s"


def test_an_early_stop_is_an_error_naming_the_cause():
    cfg = _variant((TOOL_FRAME, TOOL_FRAME.replace("a = 0.0, b = -45.0, c = 0.0", "a = 90.0, b = 45.0, c = 30.0")))
    v = analyze(_raster(20, 60), cfg, None, "raster.gcode")
    (d,) = [d for d in v["diagnostics"] if d["code"] == "ROBOT_AS_BUILT_INCOMPLETE"]
    assert d["severity"] == "error" and "stopped after collisions on" in d["message"] and "not checked" in d["message"]
    assert v["checks"]["as_built_collisions"].startswith("FAILED")


def test_normal_programs_build_no_bead_grid_for_the_links(monkeypatch):
    built = []
    orig = BeadGrid.__init__

    def counting(self, *a, **kw):
        built.append(1)
        orig(self, *a, **kw)

    monkeypatch.setattr(BeadGrid, "__init__", counting)
    v = analyze(_raster(5, 20), CFG, None, "raster.gcode")
    # one grid, for the wire tip next to bead starts and ends (it must not be inside material there);
    # none for the links, which never come near the part in a normal program (the expensive ones)
    assert v["ok"] and v["robot"]["summary"]["as_built"] == "checked" and len(built) <= 1


# --- Robot check sample cap -------------------------------------------------------------------
# Samples every 5 mm with no cap: a wide [limits] and long moves meant unbounded memory.


def test_overlong_path_is_a_robot_error_not_a_memory_blowup(monkeypatch):
    monkeypatch.setattr(robot_mod, "MAX_CHECK_SAMPLES", 100)
    text = HEADER.replace("X10 Y10", "X-200 Y-200") + "G0 X200 Y200 Z5\nG0 X-200 Y200 Z5\n"
    v = analyze(text, CFG, None, "long.gcode")
    assert not v["ok"] and v["stage_failed"] == "robot" and "ROBOT_PATH_TOO_LONG" in _codes(v)
    assert v["robot"]["status"] == "not_checked" and v["krl"] is None
    assert v["checks"]["reachability"].startswith("NOT CHECKED (the path is too long")


# --- Files and the session --------------------------------------------------------------------

import hashlib  # noqa: E402

from fastapi.testclient import TestClient  # noqa: E402

from arc3d_krl.app.server import create_app  # noqa: E402
from arc3d_krl.app.session import Session  # noqa: E402

from conftest import SQUARE  # noqa: E402

TOKEN = "t"
H = {"X-Arc3d-Token": TOKEN}


def _client(tmp_path, settings=None):
    sp = tmp_path / "settings.json"
    if settings is not None:
        sp.write_text(json.dumps(settings), encoding="utf-8")
    session = Session(settings_path=sp)
    return TestClient(create_app(session, TOKEN), raise_server_exceptions=False), session


def test_inf_coordinate_no_longer_breaks_every_response(tmp_path):
    c, _ = _client(tmp_path)
    r = c.post("/api/program/text", json={"name": "a.gcode", "text": HEADER + "G0 X" + "9" * 400 + " Y0 Z5\n"}, headers=H)
    assert r.status_code == 200 and "LEX_NUMBER_RANGE" in _codes(r.json()["program"])
    assert c.get("/api/session", headers=H).status_code == 200


def test_saved_config_and_config_used_hash_match_the_header(tmp_path):
    # Path.write_text turned LF into CRLF on Windows: the file's sha256 was not the one in the
    # KRL header / report, breaking traceability.
    c, s = _client(tmp_path)
    assert c.post("/api/config/save", json={"path": str(tmp_path / "c.toml")}, headers=H).status_code == 200
    on_disk = (tmp_path / "c.toml").read_bytes()
    assert hashlib.sha256(on_disk).hexdigest() == s.cfg.sha256 and b"\r\n" not in on_disk
    c.post("/api/program/text", json={"name": "sq.gcode", "text": SQUARE.read_text(encoding="utf-8")}, headers=H)
    r = c.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path / "out")}, headers=H)
    assert r.status_code == 200
    used = next((tmp_path / "out").rglob("*_config_used.toml")).read_bytes()
    src = next((tmp_path / "out").rglob("A3D_SQ*.src")).read_text(encoding="utf-8")
    header_sha = [ln for ln in src.splitlines() if "sha256" in ln][1].split()[-1]
    assert header_sha == hashlib.sha256(used).hexdigest() == r.json()["report"]["config"]["sha256"]


def test_crlf_config_keeps_its_bytes_and_hash(tmp_path):
    crlf = MOCK_CONFIG.read_bytes().replace(b"\n", b"\r\n")
    (tmp_path / "crlf.toml").write_bytes(crlf)
    c, s = _client(tmp_path)
    assert c.post("/api/config/open", json={"path": str(tmp_path / "crlf.toml")}, headers=H).status_code == 200
    assert s.cfg.sha256 == hashlib.sha256(crlf).hexdigest()


def test_config_with_a_byte_order_mark_opens(tmp_path):
    (tmp_path / "bom.toml").write_bytes(b"\xef\xbb\xbf" + MOCK_CONFIG.read_bytes())
    c, _ = _client(tmp_path)
    assert c.post("/api/config/open", json={"path": str(tmp_path / "bom.toml")}, headers=H).status_code == 200


@pytest.mark.parametrize("data, hint", [(b"\xff\xfe[\x00m\x00", "UTF-16"), (b"\x00\x01\x02\xff" * 10, "UTF-8")])
def test_non_utf8_config_is_a_clear_422(tmp_path, data, hint):
    (tmp_path / "bad.toml").write_bytes(data)
    c, _ = _client(tmp_path)
    r = c.post("/api/config/open", json={"path": str(tmp_path / "bad.toml")}, headers=H)
    assert r.status_code == 422 and hint in r.json()["diagnostics"][0]["message"]


def test_app_starts_when_the_last_config_is_unreadable(tmp_path):
    # Startup crashed (UnicodeDecodeError) when settings.json pointed at a non-UTF-8 config.
    (tmp_path / "bad.toml").write_bytes(b"\xff\xfe[\x00m\x00")
    c, s = _client(tmp_path, {"last_config": str(tmp_path / "bad.toml")})
    cfg = c.get("/api/session", headers=H).json()["config"]
    assert cfg["path"] is None  # the built-in mock example
    (notice,) = [d for d in cfg["diagnostics"] if d["code"] == "CFG_LAST_NOT_OPENED"]
    assert notice["severity"] == "warning" and "bad.toml" in notice["message"] and "UTF-16" in notice["message"]


@pytest.mark.parametrize("last", [123, ["x"], "", "C:/does/not/exist.toml"])
def test_odd_settings_values_do_not_stop_startup(tmp_path, last):
    c, _ = _client(tmp_path, {"last_config": last})
    assert c.get("/api/session", headers=H).status_code == 200


def test_saving_onto_a_folder_or_bad_path_is_a_422(tmp_path):
    c, _ = _client(tmp_path)
    r = c.post("/api/config/save", json={"path": str(tmp_path)}, headers=H)
    assert r.status_code == 422 and "folder" in r.json()["detail"]
    r = c.post("/api/config/save", json={"path": 5}, headers=H)
    assert r.status_code == 422
    r = c.post("/api/config/save", json={"path": "Z:\\\x00bad\\c.toml"}, headers=H)
    assert r.status_code == 422


@pytest.mark.parametrize("body", [{"gcode": [{"a": 1}]}, {"gcode": "abc"}, {"krl": 5}])
def test_malformed_settings_bodies_are_422(tmp_path, body):
    c, _ = _client(tmp_path)
    r = c.put("/api/config/settings", json=body, headers=H)
    assert r.status_code == 422 and "must be an object" in r.json()["detail"]


def test_internal_failure_view_is_complete(tmp_path, monkeypatch):
    from arc3d_krl.app import session as session_mod

    def boom(*a, **kw):
        raise RuntimeError("boom")

    monkeypatch.setattr(session_mod, "analyze", boom)
    c, _ = _client(tmp_path)
    r = c.post("/api/program/text", json={"name": "sq.gcode", "text": SQUARE.read_text(encoding="utf-8")}, headers=H)
    p = r.json()["program"]
    assert r.status_code == 200 and not p["ok"] and p["robot"]["status"] == "not_checked"
    assert p["production_blockers"] and all(v.startswith("NOT RUN") for v in p["checks"].values())
    assert "boom" in p["diagnostics"][0]["message"]


def test_toolpath_cache_follows_markers_and_gcode_settings():
    text = HEADER + "G1 Z1 F600\nM100\nG1 X40 F600\nM101\nG0 Z5\n"
    assert analyze(text, CFG, None, "a.gcode")["ok"]
    other = _variant(('deposit_on = "M100"', 'deposit_on = "M110"'))
    assert "GC_UNSUPPORTED_M" in _codes(analyze(text, other, None, "a.gcode"))
    no_units = text.replace("G21\n", "")
    assert "GC_NO_UNITS" in _codes(analyze(no_units, CFG, None, "a.gcode"))
    assume = _variant(("assume_mm_if_no_units = false", "assume_mm_if_no_units = true"))
    assert analyze(no_units, assume, None, "a.gcode")["ok"]


# --- Config validation found by fuzzing every field -----------------------------------------

from arc3d_krl.diagnostics import ConversionError  # noqa: E402


def _config_codes(*replacements):
    with pytest.raises(ConversionError) as e:
        _variant(*replacements)
    return [d.code for d in e.value.errors]


def test_torch_capsule_name_of_the_wrong_type_is_an_error_not_a_crash():
    # TypeError: unhashable type 'list' escaped parse_config
    assert "CFG_TORCH" in _config_codes(('{ name = "body"', "{ name = []"))


@pytest.mark.parametrize(
    "old, new",
    [
        (TOOL_FRAME, TOOL_FRAME.replace("c = 0.0", "c = 1e12")),  # written verbatim into $TOOL
        (TOOL_FRAME, TOOL_FRAME.replace("x = 107.0", "x = 1e6")),
        ("a = 0.0\nb = 90.0\nc = 0.0", "a = 0.0\nb = 90.0\nc = 400.0"),  # [orientation]
        ("work_volume_max = [", "work_volume_max = [1e7, "),
    ],
)
def test_absurd_frames_angles_and_volumes_are_refused(old, new):
    if old.startswith("work_volume_max"):
        text = MOCK_CONFIG.read_text(encoding="utf-8")
        line = next(ln for ln in text.splitlines() if ln.startswith("work_volume_max"))
        old, new = line, "work_volume_max = [1e7" + line[line.index(","):]
    assert "CFG_VALUE" in _config_codes((old, new))


def test_huge_robot_dims_are_refused_not_an_overflow():
    # a2 = 1e300 overflowed in the kinematics: INTERNAL error in the robot stage
    text = MOCK_CONFIG.read_text(encoding="utf-8")
    line = next(ln for ln in text.splitlines() if ln.startswith("dims ="))
    a2 = line[line.index("a2 = ") :].split(",")[0]
    assert "CFG_VALUE" in _config_codes((a2, "a2 = 1e300"))


@pytest.mark.parametrize("key, value", [("note", "1e12"), ("note", "[1, 2]"), ("verified_by", "5")])
def test_notes_and_signatures_must_be_text(key, value):
    import tomllib

    from arc3d_krl.app import toml_writer
    from arc3d_krl.config import parse_config

    data = tomllib.loads(MOCK_CONFIG.read_text(encoding="utf-8"))
    data["weld"][key] = tomllib.loads(f"v = {value}")["v"]
    with pytest.raises(ConversionError) as e:
        parse_config(toml_writer.dumps(data))
    assert [x.code for x in e.value.errors] == ["CFG_VALUE"]


@pytest.mark.parametrize("section_head", ['[weld]\nstatus = "mock"', '[speeds]\nstatus = "mock"', '[markers]\nstatus = "mock"'])
def test_unknown_keys_are_refused_in_every_section(section_head):
    # Only some sections rejected unknown keys: "[weld] job = 3" silently did nothing.
    assert "CFG_UNKNOWN_KEY" in _config_codes((section_head, f"{section_head}\njob = 3"))


def test_speeds_in_the_wrong_unit_warn():
    cfg = _variant(("travel_max_m_s = ", "travel_max_m_s = 25.0 #"))
    assert [w.code for w in cfg.warnings] == ["CFG_SPEED_HIGH"]


def test_config_fuzz_never_crashes_or_writes_absurd_krl():
    """Every leaf value of the mock config set to an odd value: parse_config refuses it, or the
    analysis runs with no INTERNAL error and gives strict JSON."""
    import copy
    import math

    from arc3d_krl.app import toml_writer
    from arc3d_krl.config import parse_config
    from arc3d_krl.robot import preview

    from conftest import ARCS

    prog = ARCS.read_text(encoding="utf-8")
    odd = [0, -1.0, 1e12, float("nan"), "", "abc", True, [], {}, [1, 2, 3]]

    def leaves(d, path=()):
        if isinstance(d, dict):
            for k, x in d.items():
                yield from leaves(x, path + (k,))
        elif isinstance(d, list) and d and all(isinstance(x, (dict, list)) for x in d):
            for i, x in enumerate(d):
                yield from leaves(x, path + (i,))
        else:
            yield path

    for path in leaves(CFG.data):
        for value in odd:
            data = copy.deepcopy(CFG.data)
            target = data
            for k in path[:-1]:
                target = target[k]
            is_nan = isinstance(value, float) and math.isnan(value)
            target[path[-1]] = 12345.678 if is_nan else value
            text = toml_writer.dumps(data)
            if is_nan:
                text = text.replace("12345.678", "nan", 1)
            try:
                cfg = parse_config(text)
            except ConversionError:
                continue
            v = analyze(prog, cfg, None, "t.gcode")
            _strict_json(v)
            _strict_json(preview(cfg))
            assert "INTERNAL" not in _codes(v), (path, value)
            if v["krl"]:
                for m in v["krl"]["modules"]:
                    for num in __import__("re").findall(r"-?\d+\.\d+", m["src"]):
                        assert abs(float(num)) < 1e6, (path, value, num)


# --- KRL semantics: an independent reading of the output matches the program ------------------

import glob  # noqa: E402
import math  # noqa: E402
from pathlib import Path  # noqa: E402

from arc3d_krl.plan import plan as plan_fn  # noqa: E402
from arc3d_krl.planner import plan_and_check as optimise_and_check  # noqa: E402
from arc3d_krl.toolpath import build_toolpath_for  # noqa: E402

import krl_check  # noqa: E402

EXAMPLES = sorted(p for p in glob.glob(str(MOCK_CONFIG.parents[1] / "examples" / "*.gcode")) if "errors" not in p)


def _check_krl(text, cfg, name="p.gcode"):
    v = analyze(text, cfg, None, name)
    _strict_json(v)
    assert "INTERNAL" not in _codes(v)
    if not v["ok"]:
        return v, None
    tp = build_toolpath_for(text, cfg)
    sim = krl_check.simulate(v["krl"]["modules"])
    planned, _ = optimise_and_check(tp, plan_fn(tp, cfg), cfg)  # the poses the KRL was written with
    krl_check.assert_matches_program(sim, tp, planned, v["krl"]["trace"])
    return v, sim


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: Path(p).stem)
def test_examples_krl_means_the_gcode(path):
    v, sim = _check_krl(Path(path).read_text(encoding="utf-8"), CFG, Path(path).name)
    assert v["ok"] and sim["lins"]
    assert all(len(m["name"]) <= 24 for m in v["krl"]["modules"])


@pytest.mark.parametrize("limit", [40, 75, 300])
def test_split_programs_keep_the_meaning(limit):
    # square_tube: 1000 motions, 25 beads of up to 37 motions
    cfg = _variant(("max_motions_per_module = 5000", f"max_motions_per_module = {limit}"))
    text = (MOCK_CONFIG.parents[1] / "examples" / "square_tube.gcode").read_text(encoding="utf-8")
    v, sim = _check_krl(text, cfg, "square_tube.gcode")
    assert v["ok"] and len(v["krl"]["modules"]) > 2 and sim["calls"]
    for m in v["krl"]["modules"][1:]:
        assert sum(1 for t in v["krl"]["trace"] if t["module"] == m["name"] and t["what"] == "LIN") <= limit


def _random_program(rng, n_items):
    """A structurally valid program with random beads, arcs, travel, dwells and formatting."""
    def num(x):  # the text written; callers keep float(text) as the position the file means
        return rng.choice([f"{x:.3f}", f"{x:.1f}", f"{x:g}", f"{x:.4f}".rstrip("0").rstrip(".")])

    # Layer-like: travel lifts clear of the part first, and each descent is above everything
    # deposited so far (random heights put the torch into earlier beads: a real, but boring, error).
    lines = ["G21", "G90", "G17", "G0 X0 Y0 Z30"]
    x, y, z = 0.0, 0.0, 30.0
    top = 0.0
    on = False
    for _ in range(n_items):
        r = rng.random()
        if not on and r < 0.15:
            sx, sy = num(rng.uniform(-120, 120)), num(rng.uniform(-120, 120))
            x, y = float(sx), float(sy)
            z = max(z, top + 15)
            lines += [f"G0 Z{z:g}", f"G0 X{sx} Y{sy}"]
        elif not on and r < 0.25:
            sz = num(top + rng.uniform(3, 5))
            z = float(sz)
            lines.append(f"G1 Z{sz} F{rng.choice([300, 600, 900])}")
            top = max(top, z)
        elif not on and r < 0.35:
            lines.append("M100")
            on, beadlen = True, 0
            top = max(top, z)  # a bead may start at travel height: that is material too
        elif on and r < 0.75:
            sx, sy = num(rng.uniform(-120, 120)), num(rng.uniform(-120, 120))
            x, y = float(sx), float(sy)
            lines.append(f"G1 X{sx} Y{sy} F{rng.choice([300, 480, 600, 1100])}")
            beadlen = 1
        elif on and r < 0.85:
            # an arc through the current point: centre offset, end on the same circle
            radius = rng.uniform(2, 30)
            a0, sweep = rng.uniform(0, 2 * math.pi), rng.uniform(0.2, 2 * math.pi)
            cx, cy = x - radius * math.cos(a0), y - radius * math.sin(a0)
            g = rng.choice([2, 3])
            a1 = a0 + (sweep if g == 3 else -sweep)
            ex, ey = cx + radius * math.cos(a1), cy + radius * math.sin(a1)
            if max(abs(ex), abs(ey), abs(cx) + radius, abs(cy) + radius) < 200:
                lines.append(f"G{g} X{ex:.4f} Y{ey:.4f} I{cx - x:.4f} J{cy - y:.4f} F600")
                x, y = float(f"{ex:.4f}"), float(f"{ey:.4f}")
                beadlen = 1
        elif on and r < 0.95 and beadlen:
            lines.append("M101")
            on = False
        elif r < 0.97:
            lines.append(rng.choice(["; a comment", "(another comment)", "", "%", "N10 ; numbered"]))
    if on:
        if not beadlen:
            lines.append(f"G1 X{num(x + 5)} F600")
        lines.append("M101")
    lines.append(f"G0 Z{num(z + 10)}")
    if rng.random() < 0.3:
        lines = [ln.lower() for ln in lines]
    eol = rng.choice(["\n", "\r\n", "\r"])
    return eol.join(lines) + eol


def test_random_programs_krl_means_the_gcode():
    rng = random.Random(20261022)
    checked = 0
    for _ in range(120):
        text = _random_program(rng, rng.randrange(5, 120))
        v, sim = _check_krl(text, CFG)
        if sim is not None:
            checked += 1
        else:  # a random path may be unreachable or hit something; it must say why, on a line
            assert v["stage_failed"] in ("plan", "robot"), [d["message"] for d in v["diagnostics"] if d["severity"] == "error"][:3]
    assert checked > 60


def test_random_garbage_lines_never_crash():
    rng = random.Random(7)
    alphabet = "GMXYZIJKFPNSETR0123456789.-+ ;()%/#=[]\t\u00e9\u2028\ufeff"
    for _ in range(300):
        text = "\n".join("".join(rng.choice(alphabet) for _ in range(rng.randrange(0, 25))) for _ in range(rng.randrange(1, 30)))
        v = analyze(HEADER + text, CFG, None, "g.gcode")
        _strict_json(v)
        assert "INTERNAL" not in _codes(v)
        for d in v["diagnostics"]:
            assert d["message"] and (d["line"] is None or 1 <= d["line"] <= v["line_count"])


# --- Packs on Windows ---------------------------------------------------------------------------

from arc3d_krl import packs  # noqa: E402

import test_packs as TP  # noqa: E402


@pytest.fixture(scope="module")
def exported(tmp_path_factory):
    out = tmp_path_factory.mktemp("packs")
    paths = TP.make_pack.export(out, "_pack", MOCK_CONFIG)
    return {TP.manifest_of(p.read_bytes())["kind"]: p.read_bytes() for p in paths}


@pytest.mark.parametrize("bad", ["nul", "con", "com1", "lpt9", "aux"])
def test_windows_device_names_are_refused_as_pack_ids(exported, bad):
    # "nul" was a PermissionError (500) when storing the folder; "con" etc. made folders Explorer
    # can hardly delete.
    reasons = TP.reasons(TP.rebuild(exported["cell"], lambda m: m.__setitem__("id", bad)))
    assert any("Windows device name" in r for r in reasons)


def test_windows_device_names_are_refused_as_mesh_names(exported):
    entries = TP.unzip(exported["torch"])
    m = json.loads(entries.pop("manifest.json"))
    (old,) = entries
    m["torch"]["meshes"]["file"] = "nul.glb"
    reasons = TP.reasons(packs.build_pack(m, {"nul.glb": entries[old]}))
    assert any("Windows device name" in r for r in reasons)


def test_mesh_names_differing_only_in_case_are_refused(exported):
    entries = TP.unzip(exported["torch"])
    (old,) = [n for n in entries if n != "manifest.json"]
    data = TP.raw_zip([("manifest.json", entries["manifest.json"]), (old, entries[old]), (old.upper().replace(".GLB", ".glb"), entries[old])])
    assert any("appears twice" in r for r in TP.reasons(data))


def test_failed_replace_keeps_the_old_pack(exported, tmp_path, monkeypatch):
    lib = packs.Library(tmp_path / "library")
    monkeypatch.setattr(TP.robots, "_custom", lib)
    lib.install(packs.read_pack(exported["cell"]))
    pid = TP.manifest_of(exported["cell"])["id"]
    newer = packs.read_pack(TP.rebuild(exported["cell"], lambda m: m.__setitem__("name", "newer")))
    real = packs.os.replace
    calls = []

    def flaky(a, b):
        calls.append((a, b))
        if len(calls) == 2:  # the new folder into place
            raise PermissionError("in use")
        return real(a, b)

    monkeypatch.setattr(packs.os, "replace", flaky)
    with pytest.raises(PermissionError):
        lib.install(newer, replace=True)
    monkeypatch.setattr(packs.os, "replace", real)
    lib.invalidate()
    kept = lib.get("cell", pid)
    assert kept is not None and kept.manifest["name"] != "newer" and not lib.problems


def test_remove_is_all_or_nothing(exported, tmp_path, monkeypatch):
    lib = packs.Library(tmp_path / "library")
    monkeypatch.setattr(TP.robots, "_custom", lib)
    lib.install(packs.read_pack(exported["cell"]))
    pid = TP.manifest_of(exported["cell"])["id"]
    monkeypatch.setattr(packs.os, "replace", lambda a, b: (_ for _ in ()).throw(PermissionError("in use")))
    with pytest.raises(PermissionError):
        lib.remove("cell", pid)
    lib.invalidate()
    assert lib.get("cell", pid) is not None and not lib.problems
