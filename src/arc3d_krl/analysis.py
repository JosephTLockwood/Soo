"""One call for the app: G-code text + config -> the ProgramView JSON of docs/API.md.

Never raises for bad G-code or a bad/unknown config. Problems become diagnostics
tagged with the stage that found them. The G-code stage always runs (in partial
mode, so the preview shows whatever could be read); plan and the robot check run
only when config and G-code are clean, and the KRL preview only when the robot
check found no errors, so a KRL preview is never built from broken input.
"""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any

from . import progress
from .config import CellConfig
from .diagnostics import ConversionError, Diagnostic, Severity
from .export import NOT_IMPLEMENTED_BLOCKERS, header_info, layer_dicts, production_blockers, toolpath_stats
from .frames import AXIS_VECTORS, Vec3, matvec
from .gcode import split_lines
from .krl import KrlOutput, default_name, emit_mock
from .plan import Plan, check_mock_config, plan
from .planner import plan_and_check as optimise_and_check
from .planner import remember
from .robot import RobotCheck, check_labels, not_checked
from .toolpath import DepositEvent, DwellEvent, Move, Toolpath, build_toolpath_for

STAGES = ("config", "gcode", "plan", "robot")
_SPEED_CODES = {"PLAN_WELD_SPEED", "PLAN_TRAVEL_SPEED"}
_VOLUME_CODES = {"PLAN_OUT_OF_VOLUME"}
# The view lists at most this many diagnostics of one code per stage (a file with an error on
# every line would otherwise send and draw hundreds of thousands); the rest are counted.
MAX_DIAGNOSTICS_PER_CODE = 200


def _r(v: float, nd: int = 4) -> float:
    return round(v, nd) + 0.0  # + 0.0 turns -0.0 into 0.0


def _vec(p: Vec3 | None, nd: int = 4) -> list[float] | None:
    return None if p is None else [_r(x, nd) for x in p]


def _internal(stage: str, exc: Exception) -> Diagnostic:
    return Diagnostic(
        Severity.ERROR, "INTERNAL", f"internal error in the {stage} stage ({type(exc).__name__}: {exc}); please report it"
    )


def analyze(
    text: str,
    cfg: CellConfig | None,
    config_error: list[Diagnostic] | None = None,
    name: str = "untitled.gcode",
    path: str | None = None,
    robot_planning: bool = True,
) -> dict[str, Any]:
    """ProgramView for `text`. cfg=None (with config_error) when the config failed to load.

    robot_planning=False stops after reading and planning the moves: the pose search and the
    robot check (most of the time on a long program) are left out, and so is the KRL preview,
    whose poses come from that search. The view says "analysis": "pending" and is never ok.
    The app shows it while it asks about the part's orientation (docs/API.md, Progress).

    Never raises: an unexpected exception becomes an INTERNAL error diagnostic of
    the stage it happened in (that stage counts as failed and krl is null). A progress.Cancelled
    (a BaseException) does pass through."""
    try:
        return _analyze(text, cfg, config_error, name, path, robot_planning)
    except Exception as exc:  # last resort: the view itself could not be built
        return failed_view(text, name, path, _internal("analysis", exc).message)


def failed_view(text: str, name: str, path: str | None, message: str) -> dict[str, Any]:
    """A complete ProgramView for an internal failure: nothing drawn, export blocked, the reason shown."""
    sha = hashlib.sha256(text.encode("utf-8", "replace")).hexdigest()
    not_run = "NOT RUN (internal error)"
    return {
        "name": name, "path": path, "sha256": sha, "text": text, "line_count": len(split_lines(text)),
        "ok": False, "stage_failed": "plan", "analysis": "done",
        "diagnostics": [{"severity": "error", "code": "INTERNAL", "message": message, "line": None, "text": None,
                         "stage": "plan"}],
        "moves": [], "events": [], "layers": [],
        "stats": {"moves": 0, "beads": 0, "layers": 0, "weld_length_mm": 0.0, "travel_length_mm": 0.0,
                  "est_time_s": None},
        "bounds": None, "scene": {"work_volume": None, "robot_base_in_work": None, "torch_axis_in_work": None},
        "krl": None,
        "checks": {k: not_run for k in ("gcode_parse", "speed_limits", "work_volume", "reachability", "singularities",
                                        "collisions", "as_built_collisions", "joint_speed")},
        "production_blockers": ["the program could not be analysed (internal error)", *NOT_IMPLEMENTED_BLOCKERS],
        "robot": not_checked(None, "internal error").view,
    }  # fmt: skip


# Why the robot check has not run while the planning waits (robot.not_checked's reason).
PENDING_REASON = "the robot planning has not run yet"


def _analyze(
    text: str, cfg: CellConfig | None, config_error: list[Diagnostic] | None, name: str, path: str | None,
    robot_planning: bool = True,
) -> dict[str, Any]:
    diagnostics: list[dict] = []
    failed: set[str] = set()
    per_code: dict[tuple[str, str, str], int] = {}  # (stage, code, severity) -> count

    def add(items: list[Diagnostic], stage: str) -> None:
        for d in items:
            if d.severity is Severity.ERROR:
                failed.add(stage)
            key = (stage, d.code, d.severity.value)
            per_code[key] = per_code.get(key, 0) + 1
            if per_code[key] <= MAX_DIAGNOSTICS_PER_CODE:
                diagnostics.append({**d.to_dict(), "stage": stage})

    # --- config ---------------------------------------------------------------
    if config_error:
        add(config_error, "config")
    if cfg is None:
        if not config_error:
            add([Diagnostic(Severity.ERROR, "CFG_NONE", "no config is loaded")], "config")
    else:
        try:
            check_mock_config(cfg)
        except ConversionError as exc:
            add(exc.diagnostics, "config")
        except Exception as exc:
            add([_internal("config", exc)], "config")

    # --- G-code (always, best effort) ------------------------------------------
    progress.phase("plan", "Reading the program")
    try:
        toolpath = _toolpath(text, cfg)
        add(toolpath.diagnostics, "gcode")
    except Exception as exc:
        toolpath = Toolpath()
        add([_internal("gcode", exc)], "gcode")

    # --- plan + KRL (only on clean input) --------------------------------------
    planned: Plan | None = None
    krl: KrlOutput | None = None
    plan_codes: set[str] = set()
    plan_ran = cfg is not None and not failed
    if plan_ran:
        assert cfg is not None
        progress.phase("plan", "Planning moves")
        try:
            planned = plan(toolpath, cfg)
            add(planned.diagnostics, "plan")
        except ConversionError as exc:
            add(exc.diagnostics, "plan")
            plan_codes = {d.code for d in exc.errors}
        except Exception as exc:
            add([_internal("plan", exc)], "plan")
            plan_codes = {"INTERNAL"}
    robot: RobotCheck | None = None
    pending = planned is not None and not robot_planning
    if pending:
        robot = not_checked(cfg, PENDING_REASON)
    elif planned is not None:
        assert cfg is not None
        try:
            planned, robot = optimise_and_check(toolpath, planned, cfg)
            remember(text, cfg, toolpath, planned, robot)
            add(robot.diagnostics, "robot")
        except Exception as exc:
            add([_internal("robot", exc)], "robot")
            robot = not_checked(cfg, "internal error in the robot check")
    if robot is None:
        reason = next(
            (why for stage, why in (("config", "config errors"), ("gcode", "G-code errors"), ("plan", "plan errors"))
             if stage in failed),
            "not run",
        )  # fmt: skip
        try:
            robot = not_checked(cfg, reason)
        except Exception as exc:
            add([_internal("robot", exc)], "robot")
            robot = not_checked(None, reason)
    if planned is not None and not failed and not pending:
        assert cfg is not None
        progress.phase("plan", "Writing the KRL preview")
        try:
            info = header_info(name, hashlib.sha256(text.encode("utf-8")).hexdigest(), cfg, robot=robot)
            krl = emit_mock(toolpath, planned, cfg, default_name(Path(name).stem), info)
        except ValueError as exc:  # module naming
            add([Diagnostic(Severity.ERROR, "KRL_NAME", str(exc))], "plan")
        except Exception as exc:  # incl. KrlGuardError: never show KRL that failed the line guard
            add([_internal("plan", exc)], "plan")
            krl = None

    try:
        scene = _scene(cfg)
    except Exception as exc:
        scene = {"work_volume": None, "robot_base_in_work": None, "torch_axis_in_work": None}
        add([_internal("config", exc)], "config")

    for (stage, code, severity), count in per_code.items():
        if count > MAX_DIAGNOSTICS_PER_CODE:
            diagnostics.append(
                {"severity": severity, "code": "DIAGNOSTICS_TRUNCATED", "line": None, "text": None, "stage": stage,
                 "message": f"{count - MAX_DIAGNOSTICS_PER_CODE:,} more {severity}s [{code}] like the ones above are "
                            f"not listed ({count:,} in all)"}
            )  # fmt: skip

    stage_failed = next((s for s in STAGES if s in failed), None)

    def plan_check(codes: set[str]) -> str:
        if not plan_ran:
            return "NOT RUN"
        return "FAILED" if plan_codes & (codes | {"INTERNAL"}) else "passed (against config values)"

    return {
        "name": name,
        "path": path,
        "sha256": hashlib.sha256(text.encode("utf-8")).hexdigest(),
        "text": text,
        "line_count": len(split_lines(text)),
        "ok": stage_failed is None and krl is not None,
        "stage_failed": stage_failed,
        # "pending": robot_planning=False; the robot check, the KRL preview and export wait for it
        "analysis": "pending" if pending else "done",
        "diagnostics": diagnostics,
        "moves": _moves(toolpath, planned),
        "events": _events(toolpath),
        "layers": layer_dicts(toolpath),
        "stats": toolpath_stats(toolpath, planned),
        "bounds": _bounds(toolpath),
        "scene": scene,
        "krl": None
        if krl is None
        else {
            "modules": [{"name": m.name, "src": m.src, "dat": m.dat, "role": m.role} for m in krl.modules],
            "trace": krl.trace,
        },
        "checks": {
            "gcode_parse": "FAILED" if "gcode" in failed else "passed",
            "speed_limits": plan_check(_SPEED_CODES),
            "work_volume": plan_check(_VOLUME_CODES),
            **check_labels(cfg, robot),
            "weld_io": "MOCK (no I/O switched)",
        },
        "robot": robot.view,
        "production_blockers": ([PENDING_REASON] if pending else []) + production_blockers(cfg)
        if cfg is not None
        else ["config could not be loaded", *NOT_IMPLEMENTED_BLOCKERS],
    }


# The last toolpath built, keyed on everything it depends on. A config edit re-analyses the
# program, and most edits (frames, speeds, robot, cell) leave the toolpath as it was; on a
# large program lexing and interpreting it again is a good part of the time.
_TOOLPATH_CACHE: dict[tuple, Toolpath] = {}


def _toolpath(text: str, cfg: CellConfig | None) -> Toolpath:
    markers = cfg.markers() if cfg is not None and cfg.section("markers").usable else None
    settings = (
        None if cfg is None else (cfg.assume_mm_if_no_units, cfg.arc_chord_tolerance_mm, cfg.dwell_p_units)
    )
    key = (hashlib.sha256(text.encode("utf-8")).hexdigest(), len(text), markers, settings)
    if key not in _TOOLPATH_CACHE:
        _TOOLPATH_CACHE.clear()
        _TOOLPATH_CACHE[key] = build_toolpath_for(text, cfg, partial=True)
    return _TOOLPATH_CACHE[key]


def _moves(toolpath: Toolpath, planned: Plan | None) -> list[dict]:
    vel = {id(p.move): p.vel_m_s for p in planned.moves} if planned else {}
    turn = {id(p.move): p.turn_deg for p in planned.moves} if planned else {}
    out = []
    for i, m in enumerate(toolpath.moves):
        v = vel.get(id(m))
        out.append(
            {
                "id": i,
                "line": m.source.line,
                "kind": m.kind.value,
                "deposit": m.deposit,
                "bead": m.bead,
                "layer": m.layer,
                "start": _vec(m.start),
                "end": _vec(m.end),
                "feed_mm_min": None if m.feed_mm_min is None else _r(m.feed_mm_min),
                "vel_m_s": None if v is None else _r(v, 6),
                # tool axis at the end of the move (work frame, wire tip up the torch; TX TY TZ), and
                # the turn about it the KRL uses; null without TX TY TZ (the constant [orientation])
                "tool_axis": None if m.tool is None else _vec(m.tool.axis, 5),
                "turn_deg": None if turn.get(id(m)) is None else _r(turn[id(m)], 3),
            }
        )
    return out


def _events(toolpath: Toolpath) -> list[dict]:
    out = []
    last_move: int | None = None
    for item in toolpath.items:
        if isinstance(item, Move):
            last_move = 0 if last_move is None else last_move + 1
        elif isinstance(item, DepositEvent):
            out.append({"line": item.source.line, "kind": item.kind.value, "bead": item.bead, "after_move": last_move})
        elif isinstance(item, DwellEvent):
            out.append(
                {
                    "line": item.source.line,
                    "kind": item.kind.value,
                    "bead": None,
                    "seconds": _r(item.seconds, 3),
                    "after_move": last_move,
                }
            )
    return out


def _bounds(toolpath: Toolpath) -> dict | None:
    points = [p for m in toolpath.moves for p in (m.start, m.end) if p is not None]
    if not points:
        return None
    return {
        "min": [_r(min(p[i] for p in points)) for i in range(3)],
        "max": [_r(max(p[i] for p in points)) for i in range(3)],
    }


def _scene(cfg: CellConfig | None) -> dict:
    """Context for the 3D view, in work-frame mm. A field is null when the config
    sections it needs are missing or 'unknown'."""
    scene: dict[str, Any] = {"work_volume": None, "robot_base_in_work": None, "torch_axis_in_work": None}
    if cfg is None:
        return scene
    def usable(*names: str) -> bool:
        return all(cfg.section(n).usable for n in names)  # type: ignore[union-attr]

    if usable("limits"):
        lim = cfg.limits()
        scene["work_volume"] = {"min": _vec(lim.min_xyz), "max": _vec(lim.max_xyz)}
    if usable("base", "work_frame"):
        # $BASE maps BASE -> WORLD, work_frame maps work -> BASE. The robot base is
        # taken as the WORLD origin ($ROBROOT = $WORLD, as the config assumes).
        in_base = cfg.frame("base").inverse().apply((0.0, 0.0, 0.0))
        scene["robot_base_in_work"] = _vec(cfg.frame("work_frame").inverse().apply(in_base))
    if usable("orientation", "tool"):
        scene["torch_axis_in_work"] = _vec(matvec(cfg.orientation().rotation, AXIS_VECTORS[cfg.torch_axis()]), 6)
    return scene
