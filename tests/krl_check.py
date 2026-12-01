"""Independent reading of the KRL Soo writes, for tests: what would the robot do?

Walks the main module (following its part-module calls in order) and returns one entry per LIN
with its pose, $VEL.CP, whether the mock arc flag is on during it, and the G-code line it says it
came from, plus the WAIT SEC dwells. Trigger semantics (see krl.py): TRIGGER WHEN DISTANCE=0 sets
the flag at the START of the next LIN, DISTANCE=1 clears it at the END of the next LIN, so both
of those LINs are welded. Anything it doesn't recognise is an AssertionError: this is a second,
deliberately separate implementation of the format, not a copy of krl.py.
"""

from __future__ import annotations

import re

_NUM = r"(-?\d+\.\d+)"
_FRAME = re.compile(rf"\{{X {_NUM},Y {_NUM},Z {_NUM},A {_NUM},B {_NUM},C {_NUM}\}}")
_NAME = re.compile(r"^[A-Za-z_][A-Za-z0-9_]{0,23}$")
FLAG = "ARC3D_MOCK_ARC"


def check_module_text(name: str, text: str) -> list[str]:
    """Module-level rules: CRLF only, the DEF/DEFDAT name matches, ends with END/ENDDAT."""
    assert _NAME.match(name), name
    assert text.endswith("\r\n") and "\n" not in text.replace("\r\n", ""), f"{name}: not pure CRLF"
    lines = text.split("\r\n")[:-1]
    assert lines[0] == "&ACCESS RVP" and lines[1] == "&REL 1", name
    return lines


def simulate(modules: list[dict], part_halt: bool = True) -> dict:
    """modules: [{name, src, dat, role}], main first (the ProgramView / KrlOutput shape).
    part_halt=False: the config's [krl] part_halt is off, so part modules must have no HALT."""
    by_name = {m["name"]: m for m in modules}
    main = modules[0]
    assert main["role"] == "main"
    for m in modules:
        dat = check_module_text(m["name"], m["dat"])
        assert f"DEFDAT {m['name']}" in dat and dat[-1] == "ENDDAT"
        assert any("MOCK" in ln for ln in dat), f"{m['name']}.dat has no MOCK label"
        src = check_module_text(m["name"], m["src"])
        assert src[2] == f"DEF {m['name']}( )" and src[-1] == "END"
        assert any("MOCK / PREVIEW" in ln for ln in src) and any("NOT ROBOT-READY" in ln for ln in src), m["name"]
        assert not any(re.search(r"\$OUT|\$IN\[|ARC_ON|ArcOn|\$LOAD\s*=", ln.split(";")[0]) for ln in src), m["name"]

    out = {"lins": [], "dwells": [], "halt_before_motion": False, "calls": [], "regrips": [], "start_joints": None, "home": {}}
    state = {"flag": False, "vel": None, "base": None, "tool": None, "seen_lin": False}

    def run(name: str, depth: int) -> None:
        assert depth < 2, "part modules must not call further modules"
        pending_on = pending_off = None
        # this module's own guard and setup, before its first motion (a part selected on its own)
        own = {"halt": False, "base": None, "tool": None, "ori": False, "moved": False}
        for i, raw in enumerate(by_name[name]["src"].split("\r\n")[:-1], start=1):
            code, _, comment = raw.partition(";")
            code = code.strip()
            if not code or (code.startswith(("&", "DEF ", "END")) and code != "ENDSPLINE") or code == "BAS(#INITMOV,0)":
                continue
            if code == "HALT":
                if not state["seen_lin"]:
                    out["halt_before_motion"] = True
                assert not own["moved"], f"{name}:{i}: HALT after the module's motion started"
                own["halt"] = True
                continue
            if code in ("PTP $AXIS_ACT", "$IPO_MODE=#BASE"):
                continue
            if code == "$ORI_TYPE=#VAR":
                assert not own["moved"], f"{name}:{i}: $ORI_TYPE set after the module's motion started"
                state["ori_type"] = "#VAR"
                own["ori"] = True
                continue
            if code == f"{FLAG}=FALSE":
                assert not state["flag"], f"{name}:{i}: arc flag reset while ON (a split inside a bead?)"
                # Advance run: a plain assignment runs up to $ADVANCE motions early. After any motion
                # (in this module or, for a part, in the module before it) it needs an advance stop.
                if state["seen_lin"]:
                    assert state.get("advance_stopped"), f"{name}:{i}: flag reset without an advance stop before it"
                continue
            if code == "WAIT SEC 0":
                state["advance_stopped"] = True
                continue
            if code.startswith(("$BASE=", "$TOOL=")):
                which = "base" if code.startswith("$BASE") else "tool"
                frame = tuple(map(float, _FRAME.search(code).groups()))
                assert not own["moved"], f"{name}:{i}: ${which.upper()} set after the module's motion started"
                # one base and one tool for the whole program, whichever module sets them
                assert state[which] in (None, frame), f"{name}:{i}: ${which.upper()} differs from the main module's"
                state[which] = own[which] = frame
                continue
            if code.startswith("$VEL.CP="):
                state["vel"] = float(code.split("=")[1])
                continue
            if code == f"TRIGGER WHEN DISTANCE=0 DELAY=0 DO {FLAG}=TRUE":
                assert pending_on is None
                pending_on = i
                continue
            if code == f"TRIGGER WHEN DISTANCE=1 DELAY=0 DO {FLAG}=FALSE":
                assert pending_off is None
                pending_off = i
                continue
            if code.startswith("WAIT SEC "):
                assert not state["flag"], f"{name}:{i}: dwell with the arc on"
                out["dwells"].append({"seconds": float(code.split()[2]), "after_lin": len(out["lins"]), "module": name, "krl_line": i})
                continue
            if re.fullmatch(r"BAS\(#VEL_PTP,\d{1,3}\)", code):
                assert 1 <= int(code[13:-1]) <= 100, f"{name}:{i}: axis speed percent"
                state["ptp_percent"] = int(code[13:-1])
                continue
            if code.startswith(("PTP {", "LIN ", "SPLINE ")) and not own["moved"]:
                own["moved"] = True
                # every module that moves has stopped at a HALT and set its frames first
                if depth > 0 and not part_halt:
                    assert not own["halt"], f"{name}:{i}: a part with a HALT although [krl] part_halt is off"
                else:
                    assert own["halt"], f"{name}:{i}: motion in a module without a HALT before it"
                if depth > 0:
                    assert own["base"] is not None and own["tool"] is not None, f"{name}:{i}: a part without its own $BASE/$TOOL"
                    assert own["ori"] == (state.get("ori_type") == "#VAR"), f"{name}:{i}: a part without the main module's $ORI_TYPE"
            hm = re.match(r"\s*L(\d+) (from|to) HOME: (HOME itself|joint move|lower|lift)", comment)
            if hm and code.startswith(("PTP {A1 ", "LIN ")):
                # [krl] home_at_start / home_at_end: main module only, arc off, before the first LIN / after the last
                side, what = hm.group(2), hm.group(3)
                assert depth == 0 and out["halt_before_motion"], f"{name}:{i}: move {side} HOME out of place"
                assert not state["flag"] and pending_on is None and pending_off is None, f"{name}:{i}: move {side} HOME with the arc on"
                assert (not out["lins"]) if side == "from" else (not out["calls"] or len(out["calls"]) == len(modules) - 1), f"{name}:{i}"
                seq = out["home"].setdefault(side, {"gcode_line": int(hm.group(1)), "steps": []})
                if code.startswith("PTP"):
                    assert state.get("ptp_percent") is not None, f"{name}:{i}: joint move without an axis speed set"
                    value = tuple(float(x) for x in re.findall(r"A\d (-?\d+\.\d+)", code))
                    assert len(value) == 6, f"{name}:{i}"
                else:
                    assert state["vel"] is not None and state["base"] is not None and state["tool"] is not None, f"{name}:{i}"
                    value = tuple(map(float, _FRAME.search(code).groups()))
                seq["steps"].append((what, value))
                state["advance_stopped"] = False
                state["seen_lin"] = True
                continue
            if code.startswith("PTP {A1 ") and re.match(r"\s*L\d+ first point posture", comment):
                # the posture at the first point: once, in the main module, before any LIN, after the HALT
                assert depth == 0 and not out["lins"] and out["start_joints"] is None, f"{name}:{i}: first-point posture out of place"
                assert out["halt_before_motion"], f"{name}:{i}: joint move before the HALT"
                assert state.get("ptp_percent") is not None, f"{name}:{i}: joint move without an axis speed set"
                joints = tuple(float(x) for x in re.findall(r"A\d (-?\d+\.\d+)", code))
                assert len(joints) == 6, f"{name}:{i}"
                out["start_joints"] = {"joints": joints, "gcode_line": int(re.match(r"\s*L(\d+)", comment).group(1))}
                continue
            if code.startswith("PTP {A1 ") or (code.startswith("LIN ") and re.match(r"\s*L\d+ regrip (lift|lower)", comment)):
                # a regrip between beads: never with the arc on or about to switch
                assert not state["flag"] and pending_on is None and pending_off is None, f"{name}:{i}: regrip with the arc on"
                m = re.match(r"\s*L(\d+) regrip (lift|joint move|lower)", comment)
                assert m, f"{name}:{i}: regrip motion without its G-code line"
                assert out["lins"] and out["lins"][-1]["gcode_line"] == int(m.group(1)), f"{name}:{i}: regrip not after its move"
                if code.startswith("PTP"):
                    assert state.get("ptp_percent") is not None, f"{name}:{i}: joint move without an axis speed set"
                    joints = tuple(float(x) for x in re.findall(r"A\d (-?\d+\.\d+)", code))
                    assert len(joints) == 6, f"{name}:{i}"
                    out["regrips"].append({"after_lin": len(out["lins"]), "joints": joints, "module": name, "krl_line": i,
                                           "gcode_line": int(m.group(1)), "lift": None, "lower": None})
                else:
                    pose = tuple(map(float, _FRAME.search(code).groups()))
                    if m.group(2) == "lift":
                        state["regrip_lift"] = pose
                    else:
                        assert out["regrips"] and out["regrips"][-1]["after_lin"] == len(out["lins"]), f"{name}:{i}: lower without a joint move"
                        out["regrips"][-1]["lower"] = pose
                        out["regrips"][-1]["lift"] = state.pop("regrip_lift", None)
                        assert out["regrips"][-1]["lift"] is not None, f"{name}:{i}: lower without a lift"
                state["advance_stopped"] = False
                continue
            if code.startswith("SPLINE WITH $VEL.CP="):
                assert not state.get("spline") and pending_on is None and pending_off is None, f"{name}:{i}: SPLINE inside a block"
                state["spline"] = True
                state["block_vel"] = float(code.split("=")[1])
                continue
            if code == "ENDSPLINE":
                assert state.get("spline") and pending_on is None and pending_off is None, f"{name}:{i}"
                assert not state["flag"], f"{name}:{i}: a spline block ends with the arc flag ON"
                state["spline"] = False
                continue
            if code == f"TRIGGER WHEN PATH=0 ONSTART DELAY=0 DO {FLAG}=TRUE":
                assert state.get("spline") and pending_on is None, f"{name}:{i}: PATH trigger outside a spline block"
                pending_on = i
                continue
            if code == f"TRIGGER WHEN PATH=0 DELAY=0 DO {FLAG}=FALSE":
                assert state.get("spline") and pending_off is None, f"{name}:{i}: PATH trigger outside a spline block"
                pending_off = i
                continue
            # only segments, PATH triggers and comments may stand inside a spline block
            assert not state.get("spline") or code.startswith("SLIN "), f"{name}:{i}: {code.split()[0]} inside a spline block"
            assert not code.startswith("SLIN ") or state.get("spline"), f"{name}:{i}: SLIN outside a spline block"
            lin_vel = state["vel"]
            if code.startswith("SLIN "):
                lin_vel = float(code.split("WITH $VEL.CP=")[1]) if " WITH $VEL.CP=" in code else state["block_vel"]
                # the first point of a block must not be where the block starts, nor two points coincide
                here = tuple(map(float, _FRAME.search(code).groups()))[:3]
                assert out["lins"] and here != out["lins"][-1]["pose"][:3], f"{name}:{i}: spline segment of no length"
                code = "LIN " + code[5:]
            if code.startswith("LIN "):
                state["advance_stopped"] = False
                assert state["base"] is not None and state["tool"] is not None and lin_vel is not None, f"{name}:{i}"
                m = re.match(r"\s*L(\d+)\b", comment)
                assert m, f"{name}:{i}: LIN without its G-code line"
                welded = state["flag"] or pending_on is not None
                pose = tuple(map(float, _FRAME.search(code).groups()))
                if out["lins"] and any(abs(((a - b) + 180) % 360 - 180) > 1e-6 for a, b in zip(pose[3:], out["lins"][-1]["pose"][3:])):
                    # the tool turns along this LIN: only defined continuously with #VAR set explicitly
                    assert state.get("ori_type") == "#VAR", f"{name}:{i}: orientation changes without $ORI_TYPE=#VAR"
                out["lins"].append(
                    {"pose": tuple(map(float, _FRAME.search(code).groups())), "vel": lin_vel, "welded": welded,
                     "spline": bool(state.get("spline")),
                     "gcode_line": int(m.group(1)), "module": name, "krl_line": i,
                     "trigger_on": pending_on, "trigger_off": pending_off}
                )  # fmt: skip
                state["flag"] = welded and pending_off is None
                state["seen_lin"] = True
                pending_on = pending_off = None
                continue
            call = re.fullmatch(r"([A-Za-z_][A-Za-z0-9_]*)\( \)", code)
            if call:
                assert call.group(1) in by_name and by_name[call.group(1)]["role"] == "part", code
                out["calls"].append(call.group(1))
                run(call.group(1), depth + 1)
                continue
            raise AssertionError(f"{name}:{i}: statement the checker does not know: {raw!r}")
        assert pending_on is None and pending_off is None, f"{name}: trigger with no LIN after it"

    run(main["name"], 0)
    assert not state["flag"], "the program ends with the arc flag ON"
    assert sorted(out["calls"]) == sorted(m["name"] for m in modules[1:]), "every part module is called once"
    out["base"], out["tool"] = state["base"], state["tool"]
    return out


def assert_matches_program(sim: dict, toolpath, planned, trace: list[dict] | None = None) -> None:
    """The simulated KRL does what the toolpath and plan say, move for move."""
    moves = toolpath.moves
    assert sim["halt_before_motion"], "mock KRL must HALT before the first motion"
    assert len(sim["lins"]) == len(moves), (len(sim["lins"]), len(moves))
    for k, (lin, m, p) in enumerate(zip(sim["lins"], moves, planned.moves)):
        assert lin["gcode_line"] == m.source.line, k
        assert lin["welded"] == m.deposit, (k, m.source.line, lin["welded"], m.deposit)
        want = (p.pose.x, p.pose.y, p.pose.z, p.pose.a, p.pose.b, p.pose.c)
        assert all(abs(a - b) <= 0.0005 + 1e-9 for a, b in zip(lin["pose"][:3], want[:3])), (k, lin["pose"], want)
        assert all(abs(((a - b) + 180) % 360 - 180) <= 0.0005 + 1e-9 for a, b in zip(lin["pose"][3:], want[3:])), k
        assert abs(lin["vel"] - p.vel_m_s) <= 5e-7, (k, lin["vel"], p.vel_m_s)
    # the first point's posture: the plan's joints, named for the first move's G-code line
    # (a plan made without the robot check has none to compare)
    if sim["start_joints"] is not None:
        assert sim["start_joints"]["gcode_line"] == moves[0].source.line
    if sim["start_joints"] is not None and planned.start_joints is not None:
        assert all(abs(a - b) <= 0.0005 + 1e-9 for a, b in zip(sim["start_joints"]["joints"], planned.start_joints))
    # every regrip of the plan, after its move, with the plan's joints and poses
    want = [(k + 1, p.regrip) for k, p in enumerate(planned.moves) if p.regrip is not None]
    assert len(sim["regrips"]) == len(want), (len(sim["regrips"]), len(want))
    for got, (after, g) in zip(sim["regrips"], want):
        assert got["after_lin"] == after, (got["after_lin"], after)
        assert not moves[after - 1].deposit, "a regrip after a welding move"
        assert all(abs(a - b) <= 0.0005 + 1e-9 for a, b in zip(got["joints"], g.joints_top)), (got["joints"], g.joints_top)
        assert (got["lift"] is not None) == (g.lift_mm > 0), after
        if g.lift_mm > 0:
            for pose, f in ((got["lift"], g.lifted_from), (got["lower"], g.pose)):
                assert all(abs(a - b) <= 0.0005 + 1e-9 for a, b in zip(pose[:3], (f.x, f.y, f.z))), (after, pose, f)
                assert all(abs(((a - b) + 180) % 360 - 180) <= 0.0005 + 1e-9 for a, b in zip(pose[3:], (f.a, f.b, f.c))), after
    # the moves from and to HOME: exactly where the plan has them, with its joints and poses
    for side, h in (("from", planned.home_start), ("to", planned.home_end)):
        assert (side in sim["home"]) == (h is not None), side
        if h is None:
            continue
        lift = [("lower", h.point)] if side == "from" else [("lift", h.lifted)]
        ptp = [("HOME itself", h.home), ("joint move", h.joints_top)] if side == "from" else [("joint move", h.home)]
        want_steps = (ptp + lift if side == "from" else lift + ptp) if h.lift_mm > 0 else ptp
        got_steps = sim["home"][side]["steps"]
        assert [w for w, _ in got_steps] == [w for w, _ in want_steps], (side, got_steps)
        for (_, got), (_, wanted) in zip(got_steps, want_steps):
            wanted = wanted if isinstance(wanted, tuple) else (wanted.x, wanted.y, wanted.z, wanted.a, wanted.b, wanted.c)
            assert all(abs(a - b) <= 0.0005 + 1e-9 for a, b in zip(got, wanted)), (side, got, wanted)
        assert sim["home"][side]["gcode_line"] == (moves[0] if side == "from" else moves[-1]).source.line
    dwells = [i for i in toolpath.items if type(i).__name__ == "DwellEvent"]
    assert [round(d.seconds, 3) for d in dwells] == [d["seconds"] for d in sim["dwells"]]
    if trace is not None:
        lin_trace = [(t["module"], t["krl_line"], t["gcode_line"]) for t in trace if t["what"] == "LIN"]
        assert lin_trace == [(lin["module"], lin["krl_line"], lin["gcode_line"]) for lin in sim["lins"]]
        on = [(t["module"], t["krl_line"]) for t in trace if t["what"] == "trigger_on"]
        assert on == [(lin["module"], lin["trigger_on"]) for lin in sim["lins"] if lin["trigger_on"]]
        off = [(t["module"], t["krl_line"]) for t in trace if t["what"] == "trigger_off"]
        assert off == [(lin["module"], lin["trigger_off"]) for lin in sim["lins"] if lin["trigger_off"]]
