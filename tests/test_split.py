import re

import pytest

from arc3d_krl.diagnostics import ConversionError, Diagnostics
from arc3d_krl.export import convert
from arc3d_krl.krl import default_name
from arc3d_krl.plan import split_parts
from arc3d_krl.toolpath import build_toolpath

from conftest import ARCS, HEADER, MARKERS, MOCK_CONFIG

FIXED_TIME = "2000-01-01T00:00:00+00:00"


def _config(tmp_path, limit, dwell="unknown"):
    text = MOCK_CONFIG.read_text(encoding="utf-8")
    text = text.replace("max_motions_per_module = 5000", f"max_motions_per_module = {limit}")
    text = text.replace('dwell_p_units = "unknown"', f'dwell_p_units = "{dwell}"')
    path = tmp_path / f"cfg_{limit}_{dwell}.toml"
    path.write_text(text, encoding="utf-8")
    return path


def _assert_valid_split(moves, parts, limit):
    assert parts[0][0] == 0 and parts[-1][1] == len(moves)
    assert all(a < b and b - a <= limit for a, b in parts)
    assert all(p[1] == q[0] for p, q in zip(parts, parts[1:]))
    for _, cut in parts[:-1]:  # deposition is OFF at every cut: no bead spans two parts
        before, after = moves[cut - 1], moves[cut]
        assert not (before.deposit and after.deposit and before.bead == after.bead)


# --- where to cut -------------------------------------------------------------------


def test_small_program_is_one_part():
    tp = build_toolpath(ARCS.read_text(encoding="utf-8"), MARKERS)
    assert split_parts(tp.moves, 5000, Diagnostics()) == [(0, len(tp.moves))]


def test_layer_boundary_preferred():
    tp = build_toolpath(ARCS.read_text(encoding="utf-8"), MARKERS)
    d = Diagnostics()
    parts = split_parts(tp.moves, 100, d)
    assert not d.items
    _assert_valid_split(tp.moves, parts, 100)
    assert len(parts) == 2
    for (a, b), layer in zip(parts, (0, 1)):
        assert {m.layer for m in tp.moves[a:b] if m.deposit} == {layer}
    assert not tp.moves[parts[1][0]].deposit  # part 2 starts with travel, not an arc-on trigger


def test_bead_boundary_when_a_layer_is_too_long():
    tp = build_toolpath(ARCS.read_text(encoding="utf-8"), MARKERS)
    d = Diagnostics()
    parts = split_parts(tp.moves, 50, d)
    assert not d.items
    _assert_valid_split(tp.moves, parts, 50)
    assert len(parts) > 2
    assert all(not tp.moves[a].deposit for a, _ in parts)


def test_touching_beads_can_be_split_between_them():
    tp = build_toolpath(HEADER + "M100\nG1 X20 F600\nM101\nM100\nG1 X30\nM101\n", MARKERS)
    parts = split_parts(tp.moves, 2, Diagnostics())
    assert parts == [(0, 2), (2, 3)]


def test_bead_longer_than_limit_is_an_error():
    tp = build_toolpath(ARCS.read_text(encoding="utf-8"), MARKERS)  # bead 1 has 36 motions
    d = Diagnostics()
    split_parts(tp.moves, 30, d)
    (err,) = d.errors
    assert err.code == "PLAN_BEAD_TOO_LONG" and "bead 1" in err.message and err.source.line == 10


# --- KRL modules --------------------------------------------------------------------


def test_split_program_modules(tmp_path):
    r = convert(ARCS, _config(tmp_path, 50), tmp_path / "out", generated_at=FIXED_TIME)
    main, *parts = r.krl.modules
    assert main.role == "main" and main.name == "A3D_TWO_LAYER_ARCS"
    assert [p.name for p in parts] == [f"A3D_TWO_LAYER_ARCS_P{i:02d}" for i in range(1, len(parts) + 1)]
    assert all(p.role == "part" and len(p.name) <= 24 for p in parts)

    # Main: init, HALT, BCO, then the calls in order; no path motion of its own.
    code = main_code = [l.split(";")[0].strip() for l in main.src.splitlines()]
    assert "HALT" in code and "BAS(#INITMOV,0)" in code and "PTP $AXIS_ACT" in code
    assert [l for l in code if l.endswith("( )") and not l.startswith("DEF")] == [f"{p.name}( )" for p in parts]
    assert code.index("PTP $AXIS_ACT") < code.index(f"{parts[0].name}( )")
    assert not any(l.startswith(("LIN", "TRIGGER")) for l in code)
    assert "DECL" not in main.dat  # the arc flag lives in each part's .dat

    for module in r.krl.modules:
        for text in (module.src, module.dat):
            assert "MOCK / PREVIEW - OFFLINE-GENERATED, UNVERIFIED KRL" in text
        assert "; Reachability:" in module.src and "NOT VERIFIED" in module.src
    for p in parts:
        code = [l.split(";")[0].strip() for l in p.src.splitlines()]
        assert code[2] == f"DEF {p.name}( )"
        assert "PTP $AXIS_ACT" not in code and "BAS(#INITMOV,0)" not in code
        # A part selected on its own on the smartPAD: it stops at a HALT and sets the program's
        # base and tool itself before it moves (not whatever was last active).
        first_motion = next(i for i, l in enumerate(code) if l.startswith(("LIN", "PTP", "SPLINE")))
        assert code.index("HALT") < first_motion
        for var in ("$BASE=", "$TOOL="):
            mine = [l for l in code[:first_motion] if l.startswith(var)]
            assert mine == [l for l in main_code if l.startswith(var)] and len(mine) == 1
        assert "$IPO_MODE=#BASE" in code[:first_motion]
        assert "DECL BOOL ARC3D_MOCK_ARC=FALSE" in p.dat and f"DEFDAT {p.name}" in p.dat
        # Arc flag forced off at the start and the end; every ON has its OFF in the same module.
        flags = [l for l in code if "ARC3D_MOCK_ARC" in l]
        assert flags[0] == flags[-1] == "ARC3D_MOCK_ARC=FALSE"
        assert sum("=TRUE" in l for l in flags) == sum("DISTANCE=1" in l for l in flags)

    # Files: every module's .src/.dat written, main first.
    names = [k for k in r.files if k.endswith((".src", ".dat"))]
    assert names[:2] == ["A3D_TWO_LAYER_ARCS.src", "A3D_TWO_LAYER_ARCS.dat"]
    assert len(names) == 2 * len(r.krl.modules) and all(r.files[k].exists() for k in names)
    assert [m["role"] for m in r.report["modules"]] == ["main"] + ["part"] * len(parts)
    assert sum(m["motions"] for m in r.report["modules"]) == r.report["stats"]["moves"]


def test_split_trace_covers_every_lin(tmp_path):
    r = convert(ARCS, _config(tmp_path, 50), tmp_path / "out", generated_at=FIXED_TIME)
    gcode = ARCS.read_text(encoding="utf-8").splitlines()
    total = 0
    for module in r.krl.modules:
        src = module.src.splitlines()
        lins = [i + 1 for i, l in enumerate(src) if l.startswith("LIN ")]
        traced = {t["krl_line"]: t["gcode_line"] for t in r.krl.trace if t["module"] == module.name and t["what"] == "LIN"}
        assert sorted(traced) == lins
        for krl_line, g_line in traced.items():
            assert re.search(rf"; L{g_line} ", src[krl_line - 1])
            assert gcode[g_line - 1].startswith("G")
        total += len(lins)
    assert total == r.report["stats"]["moves"]


def test_bead_too_long_fails_conversion(tmp_path):
    with pytest.raises(ConversionError) as e:
        convert(ARCS, _config(tmp_path, 30), tmp_path / "out")
    assert e.value.stage == "plan" and e.value.errors[0].code == "PLAN_BEAD_TOO_LONG"
    assert not (tmp_path / "out").exists()


def test_split_names_must_fit(tmp_path):
    with pytest.raises(ValueError, match="at most 20"):
        convert(ARCS, _config(tmp_path, 50), tmp_path / "out", name="A" * 21)
    assert len(default_name("a_very_long_file_name_for_a_part")) == 20


def test_dwell_becomes_wait_sec(tmp_path):
    g = tmp_path / "dwell.gcode"
    g.write_text(HEADER + "G1 Z1 F600\nM100\nG1 X20\nM101\nG4 P2.5\nG0 Z5\n", encoding="utf-8")
    r = convert(g, _config(tmp_path, 5000, dwell="s"), tmp_path / "out", generated_at=FIXED_TIME)
    src = r.krl.main.src.splitlines()
    (wait,) = [l for l in src if l.startswith("WAIT") and "| dwell" in l]
    assert wait == "WAIT SEC 2.500 ; L8 G4 P2.5 | dwell"
    assert {"module": "A3D_DWELL", "krl_line": src.index(wait) + 1, "gcode_line": 8, "what": "WAIT"} in r.krl.trace
    # After the weld LIN that carries the OFF trigger, before the retract.
    assert src.index(wait) > max(i for i, l in enumerate(src) if "weld b1" in l)
    assert r.report["stats"]["est_time_s"] == pytest.approx(round(4 / 10 + 10 / 10 + 2.5 + 4 / 50, 1))
