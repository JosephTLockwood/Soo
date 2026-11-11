import json
import re
import time

import numpy as np
import pytest

from arc3d_krl import robot
from arc3d_krl.analysis import analyze
from arc3d_krl.config import RobotDims, parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.export import convert_text, production_blockers
from arc3d_krl.frames import matrix_to_abc
from arc3d_krl.robot import BRANCHES, JOINT_SIGN, branch_name, forward, inverse, inverse_all, segment_box_distance

from conftest import ERRORS, MOCK_CONFIG, SQUARE, SYNTH_DIMS, cell_toml, corner_origin, legacy_tool, robot_toml, without_torch

DIMS = RobotDims(**SYNTH_DIMS)
PEDESTAL = '{ name = "pedestal", min = [-300.0, -300.0, -600.0], max = [300.0, 300.0, 0.0] }'
# The arm tests use the centre-line torch (no [tool] torch_capsules): their TCP is not the real torch's.
MOCK_NO_ROBOT = without_torch(legacy_tool(corner_origin(MOCK_CONFIG.read_text(encoding="utf-8")))).split("[robot]")[0]


def mock_with_robot(robot_extra="", cell=PEDESTAL, robot_status="mock", process=None):
    """The mock cell (base at the CAD nominal) with the synthetic arm and a pedestal box,
    the mock tool rotated so the TCP sits 400 mm along flange Z (sideways), as the arm
    tests were written for; no [process] unless given."""
    text = MOCK_NO_ROBOT.replace("frame = { x = 400.0, y = 0.0, z = 0.0", "frame = { x = 0.0, y = 0.0, z = 400.0")
    text += robot_toml(robot_status, robot_extra)
    if cell is not None:
        text += cell_toml("mock", cell)
    if process is not None:
        text += process
    return parse_config(text)


def bare_cell(abc, robot_extra="", cell=None):
    """Identity base / work frame / tool, so G-code coordinates are ROBROOT coordinates."""
    a, b, c = abc
    text = f"""
[markers]
status = "mock"
deposit_on = "M100"
deposit_off = "M101"
[tool]
status = "mock"
torch_axis = "+X"
flange_convention = "x_out"
frame = {{ x = 0.0, y = 0.0, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }}
[base]
status = "mock"
frame = {{ x = 0.0, y = 0.0, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }}
[work_frame]
status = "mock"
frame = {{ x = 0.0, y = 0.0, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }}
[orientation]
status = "mock"
a = {a}
b = {b}
c = {c}
[speeds]
status = "mock"
weld_min_m_s = 0.002
weld_max_m_s = 0.02
travel_m_s = 0.05
travel_max_m_s = 0.25
[limits]
status = "mock"
work_volume_min = [-3000.0, -3000.0, -3000.0]
work_volume_max = [3000.0, 3000.0, 3000.0]
[weld]
status = "mock"
interface = "mock"
"""
    text += robot_toml("mock", robot_extra)
    if cell is not None:
        text += cell_toml("mock", cell)
    return parse_config(text)


def pose_of(joints):
    """Flange position and KUKA A/B/C for joints (tool = identity, so this is the TCP)."""
    fk = forward(DIMS, joints)
    return fk.points[0, 4], matrix_to_abc(tuple(map(tuple, fk.rotation[0])))


def gcode_for(points, feed=600):
    lines = ["G21", "G90"]
    for i, p in enumerate(points):
        lines.append(f"{'G0' if i == 0 else 'G1'} X{p[0]:.4f} Y{p[1]:.4f} Z{p[2]:.4f}" + (f" F{feed}" if i == 1 else ""))
    return "\n".join(lines) + "\n"


def issues(v, kind=None, severity="error"):
    return [i for i in v["robot"]["issues"] if (kind is None or i["kind"] == kind) and i["severity"] == severity]


# --- kinematics ----------------------------------------------------------------------------


def test_home_pose_geometry():
    fk = forward(DIMS, [0, -90, 90, 0, 0, 0])
    base, a2, a3, wrist, flange = fk.points[0]
    d = DIMS
    assert np.allclose(a2, [d.a1, 0, d.d1])
    assert np.allclose(a3, [d.a1, 0, d.d1 + d.a2])  # A2 = -90: upper arm vertical
    assert np.allclose(wrist, [d.a1 + d.d4, 0, d.d1 + d.a2 + d.a3])  # A3 = +90: forearm horizontal forward
    assert np.allclose(flange, [d.a1 + d.d4 + d.d6, 0, d.d1 + d.a2 + d.a3])
    assert np.allclose(fk.rotation[0], np.eye(3))  # flange +X out of the face, pointing forward


def test_sign_table_is_the_only_place_for_axis_directions():
    assert JOINT_SIGN.tolist() == [-1, 1, 1, -1, 1, -1]
    # A1 positive turns the arm clockwise seen from above (towards -Y).
    assert forward(DIMS, [10, -90, 90, 0, 0, 0]).points[0, 4, 1] < 0
    # A2 positive lowers the upper arm, A5 positive tilts the flange down.
    assert forward(DIMS, [0, -80, 90, 0, 0, 0]).points[0, 2, 0] > DIMS.a1
    assert forward(DIMS, [0, -90, 90, 0, 30, 0]).rotation[0][2, 0] < 0


def _random_joints(n, seed, a5=None):
    rng = np.random.default_rng(seed)
    q = rng.uniform([-170, -195, -115, -180, -120, -180], [170, 40, 150, 180, 120, 180], size=(n, 6))
    if a5 is not None:
        q[:, 4] = rng.uniform(-a5, a5, n)
    return q


@pytest.mark.parametrize("a5", [None, 0.5, 1e-4])
def test_fk_ik_round_trip_all_branches(a5):
    q = _random_joints(3000, 7, a5)
    fk = forward(DIMS, q)
    joints, reach = inverse_all(DIMS, fk.rotation, fk.points[:, 4])
    assert reach.any(axis=1).all()
    for b in range(len(BRANCHES)):
        ok = reach[:, b]
        back = forward(DIMS, joints[ok, b])
        assert np.abs(back.points[:, 4] - fk.points[ok, 4]).max() < 1e-6
        assert np.abs(back.rotation - fk.rotation[ok]).max() < 1e-6  # A4/A6 split is ill-conditioned at A5 ~ 0
    # The joints we started from are one of the 8 solutions (angles mod 360).
    diff = (joints - q[:, None, :] + 180.0) % 360.0 - 180.0
    best = np.abs(diff).max(axis=2).min(axis=1)
    if a5 is None or a5 > 1e-3:
        assert best.max() < 1e-5
    else:  # at A5 ~ 0 only A4 + A6 is determined
        sums = np.abs((diff[..., 3] + diff[..., 5] + 180) % 360 - 180)
        assert (np.abs(diff[..., [0, 1, 2, 4]]).max(axis=2) + sums).min(axis=1).max() < 1e-3


def test_branch_names_and_unreachable():
    assert branch_name(0) == "front / elbow up / wrist +" and branch_name(7) == "back / elbow down / wrist -"
    _, reach = inverse(DIMS, np.eye(3)[None], np.array([[5000.0, 0, 0]]), 0)
    assert not reach[0]


def test_segment_box_distance_matches_brute_force():
    rng = np.random.default_rng(3)
    a, b = rng.uniform(-100, 100, (500, 3)), rng.uniform(-100, 100, (500, 3))
    lo = rng.uniform(-50, 0, (500, 3))
    hi = lo + rng.uniform(1, 60, (500, 3))
    t = np.linspace(0, 1, 4001)[None, :, None]
    p = a[:, None] + t * (b - a)[:, None]
    d = np.maximum(np.maximum(lo[:, None] - p, 0), p - hi[:, None])
    brute = np.sqrt((d * d).sum(axis=2)).min(axis=1)
    got = segment_box_distance(a, b, lo, hi)
    assert np.all(got <= brute + 1e-9)  # never overestimates
    assert np.abs(got - brute).max() < 0.05


def test_segment_box_within_answers_as_the_distance_does():
    """The early-exit test the planner uses gives the answer of segment_box_distance < limit:
    short and long segments, far, near and through the box, limits from 0 up."""
    rng = np.random.default_rng(5)
    lo, hi = np.array([-40.0, -30.0, -20.0]), np.array([35.0, 45.0, 10.0])
    a = rng.uniform(-150, 150, (4000, 3))
    b = a + rng.normal(0, 1, (4000, 3)) * rng.choice([2.0, 20.0, 200.0], (4000, 1))
    d = segment_box_distance(a, b, np.broadcast_to(lo, a.shape), np.broadcast_to(hi, a.shape))
    for limit in (0.0, 0.5, 13.0, 68.0, 120.0):
        got = robot.segment_box_within(a, b, lo, hi, limit)
        want = d < limit
        # equal, but for a distance within the search's own tolerance of the limit
        differ = got != want
        assert not differ.any() or np.abs(d[differ] - limit).max() < 1e-5, limit
        assert want.any() and not want.all() or limit == 0.0
    assert robot.segment_box_within(a[:0], b[:0], lo, hi, 5.0).shape == (0,)


# --- path check through analyze ------------------------------------------------------------------


def test_square_checks_clean_with_the_synthetic_arm():
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(), None, "square.gcode", None)
    json.dumps(v)
    r = v["robot"]
    assert v["ok"] is True and r["status"] == "checked" and r["reason"] is None and not r["issues"]
    assert r["model"]["name"] == "synthetic test arm" and r["model"]["status"] == "mock"
    assert r["model"]["dims_mm"] == SYNTH_DIMS and r["model"]["max_speed_deg_s"] is None
    assert r["base_in_work"] == {"x": -874.8, "y": 863.6, "z": -419.1, "a": 0.0, "b": 0.0, "c": 0.0}
    assert r["summary"]["branch"] == "front / elbow up / wrist +"
    # First move: end point only. Then <= 5 mm spacing: 4 + 8 x 4 + 4 / ceil(len/5).
    assert len(r["samples"]) == 1 + 1 + 4 * 8 + 1
    assert r["samples"][0]["move"] == 0 and r["samples"][0]["s"] == 1.0
    for s in r["samples"]:
        m = v["moves"][s["move"]]
        start = m["start"] or m["end"]
        tcp = [a + s["s"] * (b - a) for a, b in zip(start, m["end"])]
        assert s["points"][5] == pytest.approx(tcp, abs=0.01)  # last point is the TCP, work frame
        assert s["points"][0] == [-874.8, 863.6, -419.1]  # ROBROOT
        assert s["flange_x"] == [0.0, 0.0, -1.0] and s["ok"]
    assert v["checks"]["reachability"] == "passed (nominal model, NOT VERIFIED)"
    assert v["checks"]["collisions"] == "passed (nominal model, NOT VERIFIED; cell boxes NOT VERIFIED)"
    # Cell boxes are given in ROBROOT and shown in the work frame.
    assert r["cell"] == [{"name": "pedestal", "min": [-1174.8, 563.6, -1019.1], "max": [-574.8, 1163.6, -419.1]}]
    assert {d["code"] for d in v["diagnostics"] if d["stage"] == "robot"} >= {"ROBOT_ROBROOT_ASSUMED"}
    assert v["krl"] is not None


def test_unknown_robot_is_not_checked_and_does_not_block(mock_cfg):
    cfg = parse_config(mock_cfg.raw_text.replace('[robot]\nstatus = "mock"', '[robot]\nstatus = "unknown"'))
    v = analyze(SQUARE.read_text(encoding="utf-8"), cfg, None, "square.gcode", None)
    assert v["ok"] is True and v["robot"]["status"] == "not_checked" and "[robot] is unknown" in v["robot"]["reason"]
    assert v["robot"]["model"] is None and v["robot"]["samples"] == []
    assert v["checks"]["reachability"].startswith("NOT CHECKED")


def test_not_checked_after_gcode_errors():
    v = analyze(ERRORS.read_text(encoding="utf-8"), mock_with_robot(), None, "errors.gcode", None)
    assert v["robot"]["status"] == "not_checked" and v["robot"]["reason"] == "G-code errors"
    assert v["robot"]["model"]["name"] == "synthetic test arm"  # still shown for the 3D view


def test_unreachable_blocks_export(tmp_path):
    big_volume = ("work_volume_max = [609.6, 914.4, 600.0]", "work_volume_max = [5000.0, 5000.0, 4000.0]")
    cfg = parse_config(mock_with_robot().raw_text.replace(*big_volume))
    far = "G21\nG90\nG0 X10 Y10 Z5\nG1 X4000 Y4000 Z300 F600\n"
    v = analyze(far, cfg, None, "far.gcode", None)
    assert v["ok"] is False and v["stage_failed"] == "robot" and v["krl"] is None
    (u,) = issues(v, "unreachable")
    assert u["move"] == 1 and u["line"] == 4 and len(u["joints"]) == 6
    assert any(d["code"] == "ROBOT_UNREACHABLE" and d["stage"] == "robot" and d["line"] == 4 for d in v["diagnostics"])
    assert v["checks"]["reachability"] == "FAILED (nominal model, NOT VERIFIED)"
    bad = [s for s in v["robot"]["samples"] if not s["ok"]]
    assert bad and all(s["move"] == 1 for s in bad)
    with pytest.raises(ConversionError) as e:
        convert_text(far, "far.gcode", cfg, tmp_path / "out")
    assert e.value.stage == "robot" and not (tmp_path / "out").exists()


def test_unreachable_with_unknown_model_does_not_block():
    cfg = mock_with_robot(robot_status="unknown")
    v = analyze(SQUARE.read_text(encoding="utf-8"), cfg, None, "square.gcode", None)
    assert v["ok"] and v["robot"]["status"] == "not_checked"


def test_joint_limit():
    limits = "[[-10, 10], [-195, 40], [-115, 150], [-185, 185], [-120, 120], [-350, 350]]"
    text = re.sub(r"(?m)^joint_limits_deg = .*$", f"joint_limits_deg = {limits}", mock_with_robot().raw_text)
    assert f"joint_limits_deg = {limits}" in text
    v = analyze(SQUARE.read_text(encoding="utf-8"), parse_config(text), None, "square.gcode", None)
    lim = issues(v, "joint_limit")
    assert lim and v["stage_failed"] == "robot"
    # Every move breaks the same limit: ONE issue for the run, every sample still marked.
    (issue,) = lim
    assert (issue["move"], issue["last_move"]) == (0, len(v["moves"]) - 1)
    assert (issue["line"], issue["last_line"]) == (3, 11)
    assert issue["message"] == f"joint limit: A1 outside [-10, 10] on {len(v['moves'])} consecutive moves (L3–L11)"
    assert all(not s["ok"] for s in v["robot"]["samples"])
    assert [d["line"] for d in v["diagnostics"] if d["code"] == "ROBOT_JOINT_LIMIT"] == [3]


@pytest.mark.parametrize("a5, severity", [(0.5, "error"), (3.0, "warning"), (20.0, None)])
def test_wrist_singularity_band(a5, severity):
    p, abc = pose_of([20, -70, 100, 30, a5, 10])
    v = analyze(gcode_for([p]), bare_cell(abc, "home_joints = [20, -70, 100, 30, 10, 10]\n"), None, "w.gcode", None)
    sing = [i for i in v["robot"]["issues"] if i["kind"] == "singularity"]
    if severity is None:
        assert not sing and v["ok"]
    else:
        assert [i["severity"] for i in sing] == [severity]
        assert abs(sing[0]["joints"][4]) == pytest.approx(a5, abs=1e-3)
        assert v["ok"] is (severity == "warning")
    assert v["robot"]["summary"]["min_abs_a5_deg"] == pytest.approx(a5, abs=1e-3)


def test_start_branch_follows_home_joints():
    q = [20, -70, 100, 30, 40, 10]
    p, abc = pose_of(q)
    # Same flange pose, wrist flipped: A4+180, A5 negated, A6+180.
    flipped = [20, -70, 100, 30 - 180, -40, 10 - 180]
    for home, wrist in ((q, "wrist +"), (flipped, "wrist -")):
        cfg = bare_cell(abc, f"home_joints = {home}\n")
        v = analyze(gcode_for([p]), cfg, None, "b.gcode", None)
        assert v["robot"]["summary"]["branch"].endswith(wrist)
        assert v["robot"]["samples"][0]["joints"] == pytest.approx(home, abs=1e-3)


def test_configuration_change_is_an_error():
    # Flange pointing down; the path ends with the wrist centre right at the A2 axis,
    # which only the "back" (over-the-shoulder) configuration can reach.
    abc = (0.0, 90.0, 0.0)
    d = DIMS
    end = (d.a1, 0.0, d.d1 - d.d6)
    v = analyze(gcode_for([(900.0, 0.0, 300.0), end]), bare_cell(abc), None, "c.gcode", None)
    kinds = {i["kind"] for i in issues(v)}
    assert "config_change" in kinds and v["stage_failed"] == "robot"
    assert "a KUKA LIN cannot change configuration" in issues(v, "config_change")[0]["message"]


def test_collision_with_a_box_and_exclusions():
    clean = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(), None, "square.gcode", None)
    # A box around the elbow (A3 axis centre) of the first sample, in ROBROOT coordinates.
    elbow_work = np.array(clean["robot"]["samples"][0]["points"][2])
    elbow = elbow_work + np.array([874.8, -863.6, 419.1])
    lo, hi = (elbow - 30).round(1).tolist(), (elbow + 30).round(1).tolist()
    box = f'{{ name = "beam", min = {lo}, max = {hi} }}'
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(cell=PEDESTAL + ", " + box), None, "sq", None)
    col = issues(v, "collision")
    assert col and "vs beam" in col[0]["message"] and v["stage_failed"] == "robot"
    assert v["checks"]["collisions"].startswith("FAILED")
    # The pedestal under ROBROOT never collides with the base; the torch tip is excluded.
    table = '{ name = "table", min = [400.0, -1300.0, -100.0], max = [1600.0, 400.0, 418.0] }'  # 2 mm under TCP
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot("collision_margin_mm = 0.0\n", PEDESTAL + ", " + table), None, "sq", None)
    assert not issues(v, "collision")


def test_unknown_cell_skips_collisions_only():
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(cell=None), None, "square.gcode", None)
    assert v["ok"] and v["checks"]["collisions"] == "NOT CHECKED ([cell] is unknown)"
    assert v["checks"]["reachability"].startswith("passed")


def test_joint_speed_warning_only_when_max_given():
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot("max_speed_deg_s = [1, 1, 1, 1, 1, 1]\n"), None, "s", None)
    speed = issues(v, "joint_speed", "warning")
    assert speed and v["ok"] and "deg/s" in speed[0]["message"]
    assert "estimated from $VEL.CP" in speed[0]["message"] and "$VEL.ORI" in speed[0]["message"]
    assert v["robot"]["model"]["max_speed_deg_s"] == [1.0] * 6
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(), None, "s", None)
    assert not issues(v, "joint_speed", "warning") and v["checks"]["joint_speed"].startswith("NOT CHECKED")


def test_decimation_keeps_issue_samples(monkeypatch):
    monkeypatch.setattr(robot, "MAX_SAMPLES_OUT", 10)
    slow = "max_speed_deg_s = [0.01, 0.01, 0.01, 0.01, 0.01, 0.01]\n"
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(slow), None, "s", None)
    assert any(i["kind"] == "joint_speed" for i in v["robot"]["issues"])
    samples = v["robot"]["samples"]
    assert len(samples) == 10 and all(not s["ok"] for s in samples)
    monkeypatch.setattr(robot, "MAX_SAMPLES_OUT", 12)
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(), None, "s", None)
    moves = [s["move"] for s in v["robot"]["samples"]]
    assert len(moves) == 12 and moves == sorted(moves)


def test_production_blockers_use_robot_and_cell_sections():
    reasons = production_blockers(mock_with_robot())
    assert "config [robot] is 'mock', must be 'verified'" in reasons
    assert "config [cell] is 'mock', must be 'verified'" in reasons
    assert not any("not implemented" in r and ("reach" in r or "collision" in r) for r in reasons)
    assert any("weld on/off" in r for r in reasons) and any("NX" in r for r in reasons)


def test_krl_joint_values_only_for_the_first_point_and_no_status_turn(tmp_path):
    """The path is LINs in BASE without status/turn. The one joint target is the first point's
    posture: the joints the robot check found there, before any LIN and after the HALT."""
    r = convert_text(SQUARE.read_text(encoding="utf-8"), "square.gcode", mock_with_robot(), tmp_path)
    lines = [l.split(";")[0].strip() for l in r.krl.main.src.splitlines()]
    joint = [i for i, l in enumerate(lines) if "A1 " in l]
    assert len(joint) == 1 and lines[joint[0]].startswith("PTP {A1 ")
    first_lin = next(i for i, l in enumerate(lines) if l.startswith("LIN "))
    assert lines.index("HALT") < lines.index("PTP $AXIS_ACT") < joint[0] < first_lin
    assert re.fullmatch(r"BAS\(#VEL_PTP,\d+\)", lines[joint[0] - 1])
    got = [float(x) for x in re.findall(r"A\d (-?\d+\.\d+)", lines[joint[0]])]
    want = r.report["robot"]["samples"][0]["joints"] if "samples" in r.report["robot"] else None
    lim = mock_with_robot().robot().joint_limits_deg
    assert len(got) == 6 and all(lo <= v <= hi for v, (lo, hi) in zip(got, lim))
    if want is not None:
        assert all(abs(a - b) <= 0.0006 for a, b in zip(got, want))
    code = "\n".join(lines)
    assert " S " not in code and " T " not in code and "E6AXIS" not in code
    assert r.report["robot"]["status"] == "checked" and r.report["checks"]["reachability"].startswith("passed")


# --- config validation -------------------------------------------------------------------------


@pytest.mark.parametrize(
    "extra_or_change",
    [
        ("d1 = 520.0", "d1 = -520.0"),
        ("a2 = 780.0", "a2 = nan"),
        ("d4 = 820.0", "d4 = inf"),
        ("joint_limits_deg = [[-170, 170]", "joint_limits_deg = [[170, -170]"),
        ("joint_limits_deg = [[-170, 170], ", "joint_limits_deg = ["),
        "max_speed_deg_s = [1, 2, 3]\n",
        "max_speed_deg_s = [1, 2, 3, 4, 5, 0]\n",
        "home_joints = [0, -90, 90, 0, 0, 999]\n",
        "home_joints = [0, -90, 90, 0, 0, nan]\n",
        "wrist_singularity_deg = 0\n",
        "wrist_singularity_deg = 3.0\nwrist_warning_deg = 2.0\n",
        "link_radius_mm = { elbow = 50.0 }\n",
        "link_radius_mm = { torch = -1.0 }\n",
        "collision_margin_mm = nan\n",
        "max_speed = [1, 1, 1, 1, 1, 1]\n",
        ('name = "synthetic test arm"', "name = 5"),
    ],
)
def test_robot_section_validation(extra_or_change):
    if isinstance(extra_or_change, tuple):
        text = robot_toml().replace(*extra_or_change)
    else:
        text = robot_toml(extra=extra_or_change)
    with pytest.raises(ConversionError) as e:
        parse_config(text)
    assert e.value.errors[0].code in ("CFG_VALUE", "CFG_UNKNOWN_KEY")


@pytest.mark.parametrize(
    "boxes",
    [
        '{ name = "t", min = [0.0, 0.0, 0.0], max = [0.0, 1.0, 1.0] }',
        '{ name = "t", min = [0.0, 0.0], max = [1.0, 1.0, 1.0] }',
        '{ name = "t", min = [0.0, 0.0, nan], max = [1.0, 1.0, 1.0] }',
        '{ min = [0.0, 0.0, 0.0], max = [1.0, 1.0, 1.0] }',
        '{ name = "t", min = [0.0, 0.0, 0.0], max = [1.0, 1.0, 1.0], colour = "red" }',
    ],
)
def test_cell_section_validation(boxes):
    with pytest.raises(ConversionError) as e:
        parse_config(cell_toml("mock", boxes))
    assert e.value.errors[0].code == "CFG_VALUE"


def test_mock_config_has_the_nominal_cad_robot(mock_cfg):
    m = mock_cfg.robot()
    assert m.status.value == "mock" and m.name == "KR 6 R1840-2 arc HW" and "NOT VERIFIED" in m.source
    assert m.joint_limits_deg == ((-170, 170), (-185, 65), (-119, 181), (-165, 165), (-115, 140), (-350, 350))  # KUKA datasheet
    assert m.max_speed_deg_s == (220, 210, 270, 430, 430, 628) and m.home_joints == (0, -90, 90, 0, 0, 0)  # KUKA datasheet
    # CAD cross-check: home pose -> A3 axis (170, 0, 1235), wrist (1007, 0, 1445),
    # flange face (1087, 0, 1445) with normal +X.
    fk = forward(m.dims, [0, -90, 90, 0, 0, 0])
    assert fk.points[0, 2] == pytest.approx([170, 0, 1235])
    assert fk.points[0, 3] == pytest.approx([1007, 0, 1445])
    assert fk.points[0, 4] == pytest.approx([1087, 0, 1445])
    assert fk.rotation[0][:, 0] == pytest.approx([1, 0, 0])
    assert [b.name for b in mock_cfg.cell_boxes()] == ["Weld table (top + legs)", "Pedestal", "Reamer (Robacta)", "Pallet / floor"]
    assert mock_cfg.process().bead_width_mm == 6.0 and mock_cfg.process().clearance_mm == 1.0
    # the forearm as measured capsules (tube about A4, A3 housing), not the one 275 mm capsule
    assert [c.name for c in m.forearm_capsules] == ["tube", "A3 housing"]


def test_cad_home_is_not_used_as_the_wrist_reference(mock_cfg):
    # home_joints has A5 = 0 (singular); the start branch uses A5 = +45 instead.
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_cfg, None, "square.gcode", None)
    assert v["ok"] and v["robot"]["summary"]["branch"] == "front / elbow up / wrist +"
    assert v["robot"]["home_joints"] == [0, -90, 90, 0, 0, 0]


# --- performance ----------------------------------------------------------------------------------


def test_100k_moves_analyse_in_seconds(mock_cfg):
    # The full mock cell (CAD robot, cell boxes, as-built check): 50 layers x 40 beads x 50
    # moves, with a lift, travel and descent around every bead.
    cfg = parse_config(mock_cfg.raw_text.replace("max_motions_per_module = 5000", "max_motions_per_module = 200000"))
    lines = ["G21", "G90", "G0 X100 Y100 Z20"]
    for layer in range(50):
        z = 1 + 2 * layer
        for bead in range(40):
            lines += [f"G0 X100 Y{100 + bead * 4} Z{z + 5}", f"G1 Z{z} F600", "M100"]
            lines += [f"G1 X{102 + 2 * i}" + (" F480" if i == 0 else "") for i in range(50)]
            lines += ["M101", f"G0 Z{z + 5}"]
    t = time.perf_counter()
    v = analyze("\n".join(lines) + "\n", cfg, None, "big.gcode", None)
    elapsed = time.perf_counter() - t
    assert v["ok"] and v["robot"]["status"] == "checked" and v["robot"]["summary"]["as_built"] == "checked"
    assert len(v["moves"]) == 106_001
    assert len(v["robot"]["samples"]) <= 20_000
    assert elapsed < 20, f"{elapsed:.1f} s"  # ~5 s on the dev laptop


def test_tcp_on_the_table_top_is_not_a_table_collision(mock_cfg):
    # Work Z = 0 is the weld-table surface ([base] sits on the table box's top corner);
    # the last 40 mm of the torch are excluded from the cell check.
    text = "G21\nG90\nG0 X100 Y100 Z20\nG1 Z0 F600\nM100\nG1 X150 F480\nM101\nG0 Z20\n"
    v = analyze(text, mock_cfg, None, "z0.gcode", None)
    assert v["ok"], [d for d in v["diagnostics"] if d["severity"] != "info"]
    assert v["checks"]["collisions"].startswith("passed")


def test_mock_link_radii_and_torch_gap_in_report(mock_cfg, tmp_path):
    assert mock_cfg.robot().link_radius_mm == {"base": 236.0, "upper_arm": 221.0, "forearm": 275.0, "wrist": 56.0}
    r = convert_text(SQUARE.read_text(encoding="utf-8"), "square.gcode", mock_cfg, tmp_path)
    gaps = r.report["robot"]["known_gaps"]
    assert "guarding walls are not modelled" in gaps
    assert any("torch is checked as [tool] torch_capsules" in g for g in gaps)
    assert not any("45 deg neck" in g for g in gaps)
    assert any("work Z=0 touches it" in g for g in gaps)
    assert "torch_capsules" in r.files["report_md"].read_text(encoding="utf-8")
    # without capsules the report still says the torch is only its centre line
    r = convert_text(SQUARE.read_text(encoding="utf-8"), "square.gcode", parse_config(without_torch(mock_cfg.raw_text)), tmp_path / "c")
    assert any("torch geometry (45 deg neck) is not modelled" in g for g in r.report["robot"]["known_gaps"])


def test_link_radius_note_names_the_missing_links(mock_cfg):
    # the mock has every link radius and the torch capsules: no note
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_cfg, None, "square.gcode", None)
    assert not [d for d in v["diagnostics"] if d["code"] == "ROBOT_LINK_RADIUS"]
    v = analyze(SQUARE.read_text(encoding="utf-8"), parse_config(without_torch(mock_cfg.raw_text)), None, "square.gcode", None)
    (note,) = [d["message"] for d in v["diagnostics"] if d["code"] == "ROBOT_LINK_RADIUS"]
    assert note == (
        "torch has no radius in [robot] link_radius_mm and no [tool] torch_capsules: "
        "checked as its centre line plus the 10 mm margin"
    )
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_with_robot(), None, "square.gcode", None)
    (note,) = [d["message"] for d in v["diagnostics"] if d["code"] == "ROBOT_LINK_RADIUS"]
    assert note.startswith("base, upper arm, forearm, wrist and torch have no radius")


TURN_ON_A_SHORT_MOVE = """G21
G90
G0 X-20 Y-20 Z10 TX0 TY0 TZ1 TR0
G1 Z1 F1200
M100
G1 X20 F1200
G1 X20.2 TX0.6428 TY0 TZ0.766 TR0
G1 X40
M101
G0 Z25
"""


def test_joint_speed_is_not_estimated_from_vel_cp_where_the_torch_mostly_turns(mock_cfg):
    """L7 tilts the torch 40 deg over 0.2 mm: $VEL.CP makes that ~18000 deg/s of A4, but the
    controller times it by $VEL.ORI1/2, which Soo does not know. No made-up warning; an info that
    says why, at the line."""
    v = analyze(TURN_ON_A_SHORT_MOVE, mock_cfg, None, "turn.gcode", None)
    assert v["ok"] and not issues(v, "joint_speed")
    info = [d for d in v["diagnostics"] if d["code"] == "ROBOT_SPEED_ORIENTATION"]
    assert len(info) == 1 and info[0]["severity"] == "info" and info[0]["line"] == 7 and "$VEL.ORI" in info[0]["message"]
    assert "estimated from $VEL.CP" in v["checks"]["joint_speed"]
