"""Per-move tool orientation in Soo's G-code dialect (TX TY TZ TR) and the Toolpath IR."""

import math

import numpy as np
import pytest

from arc3d_krl import robot
from arc3d_krl.config import load_config
from arc3d_krl.diagnostics import ConversionError, Diagnostics
from arc3d_krl.export import convert_text
from arc3d_krl.frames import abc_to_matrix
from arc3d_krl.gcode import lex
from arc3d_krl.orientation import default_turn, reference, tool_rotation, turn_of, turned
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath

from conftest import MARKERS, MOCK_CONFIG, SQUARE

FIXED_TIME = "2026-01-01T00:00:00Z"
S30, C30 = math.sin(math.radians(30)), math.cos(math.radians(30))


def tp(body: str, partial=False):
    return build_toolpath("G21\nG90\n" + body, MARKERS, partial=partial)


def errors(body: str) -> list[str]:
    return [d.code for d in tp(body, partial=True).diagnostics if d.severity.value == "error"]


# --- lexer and interpreter -------------------------------------------------------------------


def test_lexer_reads_the_two_letter_words():
    words = lex("G1 X5 tx0.5 TY-0.5 TZ0.7071 TR90\n", Diagnostics())[0].words
    assert [(w.letter, w.value) for w in words] == [("G", 1), ("X", 5), ("TX", 0.5), ("TY", -0.5), ("TZ", 0.7071),
                                                    ("TR", 90)]


def test_tool_axis_is_modal_and_traces_to_its_line():
    t = tp("G0 X0 Y0 Z5\nG1 Z1 F600 TX0 TY0 TZ1\nM100\nG1 X10\nG1 X20 TX0.5 TY0 TZ0.8660254 TR30\nM101\n")
    m = t.moves
    assert m[0].tool is None  # before any tool axis: the constant [orientation]
    assert m[1].tool.axis == (0.0, 0.0, 1.0) and m[1].tool.turn_deg is None and m[1].tool.source.line == 4
    assert m[2].tool is m[1].tool  # carried on, still from line 4
    assert m[3].tool.turn_deg == 30 and m[3].tool.tilt_deg == pytest.approx(30) and m[3].tool.source.line == 7
    assert t.has_orientation


def test_tr_alone_turns_the_current_axis_and_an_axis_without_tr_is_free():
    t = tp("G0 X0 Y0 Z5 TX0 TY1 TZ0 TR45\nG0 TR-10\nG0 X1 TX0 TY1 TZ0\n")
    assert [(m.tool.axis, m.tool.turn_deg) for m in t.moves] == [((0, 1, 0), 45), ((0, 1, 0), -10), ((0, 1, 0), None)]
    assert t.moves[1].length == 0  # a turn on the spot: kept, no zero-length warning
    assert "GC_ZERO_LENGTH" not in {d.code for d in t.diagnostics}


@pytest.mark.parametrize(
    "body, code",
    [
        ("G0 X0 Y0 Z5 TX0 TZ1\n", "GC_ORIENT_PARTIAL"),
        ("G0 X0 Y0 Z5 TX0 TY0 TZ2\n", "GC_ORIENT_NOT_UNIT"),
        ("G0 X0 Y0 Z5 TX0 TY0 TZ0\n", "GC_ORIENT_NOT_UNIT"),
        ("G0 X0 Y0 Z5 TR10\n", "GC_ORIENT_NO_AXIS"),
        ("G0 X0 Y0 Z5 TX0 TY0 TZ1 TR400\n", "GC_ORIENT_BAD_TURN"),
        ("G17\nG0 X0 Y0 Z5\nG1 F600\nG2 X10 Y0 I5 J0 TX0 TY0 TZ1\n", "GC_ORIENT_MOTION"),
        ("G0 X0 Y0 Z5 TX0 TY0 TZ1 TX0\n", "GC_DUPLICATE_WORD"),
        ("G0 X0 Y0 Z5\nM100 TX0 TY0 TZ1\n", "GC_MARKER_NOT_ALONE"),
        # NX A/B/C and a lone T stay refused: they never mean a Soo orientation
        ("G0 X0 Y0 Z5 A10\n", "GC_UNSUPPORTED_WORD"),
        ("G0 X0 Y0 Z5 T1\n", "GC_UNSUPPORTED_WORD"),
    ],
)
def test_bad_orientation_fails_loudly(body, code):
    assert code in errors(body)


def test_reorienting_on_the_spot_while_welding_is_flagged():
    t = tp("G0 X0 Y0 Z1\nM100\nG1 X5 F600\nG1 TX0 TY0 TZ1\nM101\n")
    assert "GC_REORIENT_IN_PLACE" in {d.code for d in t.diagnostics}


# --- the encoding -------------------------------------------------------------------------------


def test_vertical_torch_with_tr0_is_the_mock_orientation():
    r = np.array(tool_rotation((0.0, 0.0, 1.0), 0.0, "+X"))
    assert r == pytest.approx(np.array(abc_to_matrix(0.0, 90.0, 0.0)), abs=1e-12)


@pytest.mark.parametrize("torch_axis", ["+X", "-X", "+Y", "-Y", "+Z", "-Z"])
def test_tool_rotation_is_a_rotation_with_the_wire_along_minus_axis(torch_axis):
    rng = np.random.default_rng(1)
    for _ in range(50):
        a = rng.normal(size=3)
        a = tuple(a / np.linalg.norm(a))
        turn = float(rng.uniform(-180, 180))
        r = np.array(tool_rotation(a, turn, torch_axis))
        assert r.T @ r == pytest.approx(np.eye(3), abs=1e-9) and np.linalg.det(r) == pytest.approx(1.0)
        wire = r @ np.array({"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0),
                             "+Z": (0, 0, 1), "-Z": (0, 0, -1)}[torch_axis], dtype=float)
        assert wire == pytest.approx(-np.array(a), abs=1e-9)
        assert turn_of(a, turned(a, turn)) == pytest.approx(turn, abs=1e-9)


def test_reference_and_turn_sign():
    assert reference((0.0, 0.0, 1.0)) == pytest.approx((1, 0, 0))
    assert reference((1.0, 0.0, 0.0)) == pytest.approx((0, 1, 0))  # along X: +Y instead
    assert turned((0.0, 0.0, 1.0), 90.0) == pytest.approx((0, 1, 0))  # right-handed about the axis


def test_free_turn_follows_the_configured_orientation():
    cfg_rot = abc_to_matrix(160.0, 90.0, 0.0)  # torch turned half round about the vertical
    assert default_turn((0.0, 0.0, 1.0), cfg_rot, "+X") == pytest.approx(160.0)
    # tilted 30 deg towards +X: the turn that keeps the configured side
    assert default_turn((S30, 0.0, C30), abc_to_matrix(0.0, 90.0, 0.0), "+X") == pytest.approx(0.0, abs=1e-9)


# --- plan and KRL: NX files unchanged, an explicit vertical axis the same as none ------------------


def test_a_vertical_tool_axis_with_tr0_writes_the_same_krl(tmp_path):
    """TX0 TY0 TZ1 TR0 is exactly the mock [orientation] (A0 B90 C0). Without TR the turn is free
    and the pose optimiser chooses it (test_poses.py)."""
    cfg = load_config(MOCK_CONFIG)
    plain = SQUARE.read_text()
    with_axis = plain.replace("G0 X10 Y10 Z5", "G0 X10 Y10 Z5 TX0 TY0 TZ1 TR0", 1)
    assert with_axis != plain
    a = convert_text(plain, "s.gcode", cfg, tmp_path / "a", name="A3D_S", generated_at=FIXED_TIME)
    b = convert_text(with_axis, "s.gcode", cfg, tmp_path / "b", name="A3D_S", generated_at=FIXED_TIME)
    lins = lambda r: [ln.split(";")[0] for ln in r.krl.main.src.splitlines() if ln.startswith("LIN")]  # noqa: E731
    assert lins(a) == lins(b)


def test_tilted_axis_points_the_wire_into_the_work():
    cfg = load_config(MOCK_CONFIG)
    t = build_toolpath("G21\nG90\nG0 X0 Y0 Z5 TX0.5 TY0 TZ0.8660254 TR0\n", MARKERS)
    p = plan(t, cfg).moves[0]
    wire = np.array(abc_to_matrix(p.pose.a, p.pose.b, p.pose.c)) @ np.array([1.0, 0.0, 0.0])  # tool +X in BASE
    assert wire == pytest.approx([-0.5, 0.0, -0.8660254], abs=1e-6)  # BASE = work rotation in the mock
    assert p.turn_deg == 0.0


def test_steep_tilt_is_a_warning_with_its_line():
    cfg = load_config(MOCK_CONFIG)
    t = build_toolpath("G21\nG90\nG0 X0 Y0 Z5\nG0 X1 TX1 TY0 TZ0\n", MARKERS)
    d = [x for x in plan(t, cfg).diagnostics if x.code == "PLAN_TOOL_AXIS_TILT"]
    assert d and d[0].source.line == 4 and "90.0 deg" in d[0].message


# --- robot check: orientation is interpolated along a move ------------------------------------------


def test_slerp_halfway_and_ends():
    a = np.array([abc_to_matrix(0, 90, 0)] * 3, dtype=float)
    b = np.array([abc_to_matrix(90, 90, 0)] * 3, dtype=float)
    out = robot.slerp(a, b, np.array([0.0, 0.5, 1.0]))
    assert out[0] == pytest.approx(a[0], abs=1e-12) and out[2] == pytest.approx(b[0], abs=1e-9)
    assert out[1] == pytest.approx(np.array(abc_to_matrix(45, 90, 0)), abs=1e-9)
    flip = np.array([abc_to_matrix(180, 90, 0)])  # 180 deg apart: still a proper rotation halfway
    mid = robot.slerp(a[:1], flip, np.array([0.5]))[0]
    assert mid.T @ mid == pytest.approx(np.eye(3), abs=1e-9)


def test_check_samples_turn_the_torch_gradually():
    from arc3d_krl.robot import _Checker

    cfg = load_config(MOCK_CONFIG)
    t = build_toolpath("G21\nG90\nG0 X0 Y0 Z50 TX0 TY0 TZ1 TR0\nG1 X40 F600 TR80\n", MARKERS)
    pl = plan(t, cfg)
    c = _Checker(t, pl, cfg, cfg.robot())
    c._samples()
    flange_z = c.flange_rot[:, :, 2]  # internal flange X is out of the flange; Z turns with TR
    steps = np.degrees(np.arccos(np.clip((flange_z[1:] * flange_z[:-1]).sum(axis=1), -1, 1)))
    assert steps.max() < 15  # 80 deg over 8 samples of 5 mm, not one jump at the end
    with pytest.raises(ConversionError):
        build_toolpath("G21\nG90\nG0 X0 Y0 Z5 TX0 TY0 TZ0.5\n", MARKERS)
