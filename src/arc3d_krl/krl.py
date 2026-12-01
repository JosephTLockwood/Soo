"""KRL text generation (mock / preview only for now).

Design notes (KRL-specific, see docs/ARCHITECTURE.md):
- Every motion is a LIN with a full {X,Y,Z,A,B,C} in BASE coordinates, its own orientation
  per point when the G-code has tool axes ($ORI_TYPE=#VAR, set explicitly). No PTP to
  Cartesian points, so no Status/Turn bits are needed or invented.
- Every LIN carries a trailing comment with its G-code source line. G2/G3 arcs
  arrive already linearised, so each piece is a LIN tagged "arc k/n" (native
  CIRC is a later option).
- Weld on/off is switched with path TRIGGERs, not with statements placed next
  to a LIN (the advance run would fire those early). Bead start/end points are
  exact-stop (no approximation), so DISTANCE=0 / DISTANCE=1 fire exactly at the
  programmed start / end point.
- In mock mode the trigger only sets a BOOL in the module's .dat. No $OUT,
  no ArcTech call, no Fronius job: nothing physical is switched.
- G4 dwell becomes WAIT SEC, which stops the advance run. Dwells only happen
  with deposition OFF, at an exact stop, so that is harmless.
- A program over [krl] max_motions_per_module becomes a main module (INIT,
  HALT, BCO, then calls) plus part modules <NAME>_P01.. that each hold whole
  beads (plan.split_parts). The arc is off at every split.
- Free text (file names, G-code lines, who verified what) only ever lands in a
  comment, and always through krl_comment(), so a CR/LF in it can never start
  a live KRL line. As a last line of defence every finished module is checked
  line by line against the statement forms this module writes (_check_lines).
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field

from .config import CellConfig, Status
from .frames import Frame, matmul, matrix_to_abc, matvec
from .plan import Plan, PlannedMove
from .toolpath import DepositEvent, DwellEvent, EventKind, Item, Move, MoveKind, Toolpath

MOCK_FLAG = "ARC3D_MOCK_ARC"
OUTPUT_CLASS = "OFFLINE-GENERATED, UNVERIFIED KRL"
_NAME_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]{0,23}$")
MAX_SPLIT_NAME = 20  # leaves room for the "_Pnn" part suffix within 24 characters
COMMENT_TEXT_MAX = 100

# Control characters (incl. CR, LF, VT, FF, NEL) and Unicode line/paragraph separators.
_CONTROL = re.compile(r"[\x00-\x1f\x7f-\x9f\u2028\u2029]")

# Every non-comment line a module may contain. Anything else means text escaped
# from a comment, or a bug: the module is refused rather than written.
_N = r"-?\d+\.\d+"
_FRAME = rf"\{{X {_N},Y {_N},Z {_N},A {_N},B {_N},C {_N}\}}"
_NAME = r"[A-Za-z_][A-Za-z0-9_]{0,23}"
_STATEMENTS = re.compile(
    "|".join(
        [
            r"&ACCESS RVP",
            r"&REL 1",
            rf"DEF {_NAME}\( \)",
            rf"DEFDAT {_NAME}",
            r"ENDDAT",
            r"END",
            r"BAS\(#INITMOV,0\)",
            r"HALT",
            rf"\$(BASE|TOOL)={_FRAME}",
            r"\$IPO_MODE=#BASE",
            r"\$ORI_TYPE=#VAR",
            rf"{MOCK_FLAG}=FALSE",
            rf"DECL BOOL {MOCK_FLAG}=FALSE",
            r"PTP \$AXIS_ACT",
            rf"\$VEL\.CP={_N}",
            rf"TRIGGER WHEN DISTANCE=0 DELAY=0 DO {MOCK_FLAG}=TRUE",
            rf"TRIGGER WHEN DISTANCE=1 DELAY=0 DO {MOCK_FLAG}=FALSE",
            rf"LIN {_FRAME}",
            rf"WAIT SEC {_N}",
            r"WAIT SEC 0",
            r"BAS\(#VEL_PTP,\d{1,3}\)",
            rf"SPLINE WITH \$VEL\.CP={_N}",
            r"ENDSPLINE",
            rf"SLIN {_FRAME}(?: WITH \$VEL\.CP={_N})?",
            rf"TRIGGER WHEN PATH=0 ONSTART DELAY=0 DO {MOCK_FLAG}=TRUE",
            rf"TRIGGER WHEN PATH=0 DELAY=0 DO {MOCK_FLAG}=FALSE",
            rf"PTP \{{A1 {_N},A2 {_N},A3 {_N},A4 {_N},A5 {_N},A6 {_N}\}}",
            rf"{_NAME}_P\d\d\( \)",
        ]
    )
)
_LINE = re.compile(rf"(?:{_STATEMENTS.pattern})(?: ;.*)?", re.ASCII)


class KrlGuardError(RuntimeError):
    """A generated line is not one of the statement forms this module writes."""


def krl_comment(text: object, limit: int = COMMENT_TEXT_MAX) -> str:
    """Make free text safe to put after ';' in KRL: control characters and line
    separators become spaces, and the length is capped."""
    clean = _CONTROL.sub(" ", str(text)).strip()
    return clean if len(clean) <= limit else clean[: limit - 3] + "..."


def _check_lines(module: str, lines: list[str]) -> None:
    for i, line in enumerate(lines, start=1):
        if _CONTROL.search(line) or not (line.startswith(";") or _LINE.fullmatch(line)):
            raise KrlGuardError(f"{module} line {i} is not a statement form ARC3D generates: {line[:80]!r}")


@dataclass(frozen=True)
class HeaderInfo:
    tool_version: str
    generated_at: str
    source_name: str
    source_sha256: str
    config_name: str
    config_sha256: str
    # (label, result) pairs from the robot check, written into the header verbatim.
    checks: tuple[tuple[str, str], ...] = ()


@dataclass(frozen=True)
class KrlModule:
    name: str
    src: str
    dat: str
    role: str  # "main" (selected and started) or "part" (called by main)


@dataclass
class KrlOutput:
    name: str  # main module name
    modules: list[KrlModule]
    # .src line -> G-code line, across all modules: {module, krl_line, gcode_line, what, ...}
    trace: list[dict] = field(default_factory=list)

    @property
    def main(self) -> KrlModule:
        return self.modules[0]


# Names a module must not have: KRL keywords and statements, the system modules every program
# calls into, and names Windows keeps for devices (the KRC's file system is Windows).
RESERVED_NAMES = frozenset("""
    AND ANIN ANOUT B_AND B_EXOR B_NOT B_OR BAS BOOL BRAKE C_DIS C_ORI C_PTP C_SPL C_VEL CASE CAST_FROM CAST_TO CHAR CIRC
    CIRC_REL CONFIRM CONST CONTINUE DECL DEF DEFAULT DEFDAT DEFFCT DELAY DIGIN DISTANCE DO ELSE END ENDDAT ENDFCT ENDFOR
    ENDIF ENDLOOP ENDSPLINE ENDSWITCH ENDWHILE ENUM EXIT EXOR EXT EXTFCT FALSE FOR GLOBAL GOTO HALT IF IMPORT INT
    INTERRUPT IR_STOPM IS LIN LIN_REL LOOP MAXIMUM MINIMUM NOT OR P00 PRIO PTP PTP_REL PTP_SPLINE PUBLIC PULSE REAL
    REPEAT RESUME RETURN SCIRC SEC SIGNAL SLIN SPL SPLINE SPTP STRUC SWITCH THEN TO TRIGGER TRUE UNTIL WAIT WHEN WHILE
    CELL SPS
    CON PRN AUX NUL COM1 COM2 COM3 COM4 COM5 COM6 COM7 COM8 COM9 LPT1 LPT2 LPT3 LPT4 LPT5 LPT6 LPT7 LPT8 LPT9
""".split())


def validate_name(name: str) -> str:
    if not _NAME_RE.match(name):
        raise ValueError(
            f"'{name}' is not a valid KRL module name (letter/underscore first, then letters, digits, "
            "underscores; max 24 characters)"
        )
    if name.upper() in RESERVED_NAMES:
        raise ValueError(f"'{name}' cannot be a module name: it is a KRL keyword, a system module or a Windows device name")
    return name


def default_name(stem: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_]", "_", stem).upper()
    return validate_name(("A3D_" + cleaned)[:MAX_SPLIT_NAME])


def part_name(name: str, index: int) -> str:
    """Name of part module `index` (1-based)."""
    if len(name) > MAX_SPLIT_NAME:
        raise ValueError(
            f"'{name}' is too long for a split program: part modules are named {name}_P01.., "
            f"so the name may have at most {MAX_SPLIT_NAME} characters"
        )
    return validate_name(f"{name}_P{index:02d}")


def _num(v: float) -> str:
    s = f"{v:.3f}"
    return "0.000" if s == "-0.000" else s


def frame_aggregate(f: Frame) -> str:
    return (
        f"{{X {_num(f.x)},Y {_num(f.y)},Z {_num(f.z)},"
        f"A {_num(f.a)},B {_num(f.b)},C {_num(f.c)}}}"
    )


def _gcode_text(text: str) -> str:
    return krl_comment(text.split(";")[0])


def _section(title: str) -> str:
    return f";--- {title} ".ljust(67, "-")


class _Writer:
    def __init__(self, module: str) -> None:
        self.module = module
        self.lines: list[str] = []
        self.trace: list[dict] = []

    def add(self, line: str = "") -> int:
        self.lines.append(line)
        return len(self.lines)  # 1-based line number in the .src

    def traced(self, line: str, gcode_line: int, what: str, **extra) -> int:
        ln = self.add(line)
        self.trace.append({"module": self.module, "krl_line": ln, "gcode_line": gcode_line, "what": what, **extra})
        return ln

    def text(self) -> str:
        _check_lines(self.module, self.lines)
        return "\r\n".join(self.lines) + "\r\n"  # KRC files are CRLF


class _PathContext:
    """Facts about the whole program that the per-module path writer needs."""

    def __init__(self, toolpath: Toolpath, plan: Plan):
        self.plan = plan
        self.planned: dict[int, PlannedMove] = {id(p.move): p for p in plan.moves}
        self.regrip_percent: float | None = None  # set by render()
        self.spline_beads: set[int] = set()  # beads written as a spline block (emit_mock)
        self.robot_tag = self.speeds_tag = "MOCK"
        self.first_of_bead: dict[int, int] = {}  # bead -> id(move)
        self.last_of_bead: dict[int, int] = {}
        self.arc_piece: dict[int, tuple[int, int]] = {}  # id(move) -> (k, n) within its G2/G3
        moves = [p.move for p in plan.moves]
        for m in moves:
            if m.deposit and m.bead is not None:
                self.first_of_bead.setdefault(m.bead, id(m))
                self.last_of_bead[m.bead] = id(m)
        run: list[Move] = []
        for m in moves + [None]:  # type: ignore[list-item]
            if run and (m is None or m.kind is not MoveKind.ARC or m.source is not run[0].source):
                for k, a in enumerate(run, start=1):
                    self.arc_piece[id(a)] = (k, len(run))
                run = []
            if m is not None and m.kind is MoveKind.ARC:
                run.append(m)
        self.on_events = {
            e.bead: e for e in toolpath.items if isinstance(e, DepositEvent) and e.kind is EventKind.DEPOSIT_ON
        }
        self.off_events = {
            e.bead: e for e in toolpath.items if isinstance(e, DepositEvent) and e.kind is EventKind.DEPOSIT_OFF
        }


def emit_mock(toolpath: Toolpath, plan: Plan, cfg: CellConfig, name: str, info: HeaderInfo) -> KrlOutput:
    validate_name(name)
    mock_sections = sorted(n for n, s in cfg.sections.items() if s.status is Status.MOCK)
    unknown_sections = sorted(n for n, s in cfg.sections.items() if s.status is Status.UNKNOWN)
    ctx = _PathContext(toolpath, plan)
    if cfg.section("speeds").usable:
        ctx.regrip_percent = cfg.speeds().regrip_axis_percent
        ctx.speeds_tag = cfg.section("speeds").status.value.upper()
    ctx.robot_tag = cfg.section("robot").status.value.upper()
    if cfg.bead_motion == "spline":
        # A spline block cannot hold two points at the same place (a torch turning on the spot):
        # such a bead keeps its exact-stop LINs, and says so.
        by_bead: dict[int, list[PlannedMove]] = {}
        for p in plan.moves:
            if p.move.deposit and p.move.bead is not None:
                by_bead.setdefault(p.move.bead, []).append(p)
        for bead, ps in by_bead.items():
            if all(_xyz(p.pose) != _xyz(q.pose) for p, q in zip(ps, ps[1:])) and all(p.move.length > 0 for p in ps):
                ctx.spline_beads.add(bead)

    weld = cfg.weld_parameters().summary()
    weld_lines = [
        f"; Weld parameters ([process], {cfg.section('process').status.value.upper()}):",
        f";   {krl_comment(weld, 200)}",
        ";   Recorded only: none of them is sent to the power source (the weld interface is MOCK).",
    ] if weld else []

    def header(extra: list[str]) -> list[str]:
        return _header_lines("MOCK / PREVIEW", mock_sections, unknown_sections, toolpath, info, weld_lines + extra)

    parts = plan.parts or [(0, len(plan.moves))]
    if len(parts) == 1:
        w = _Writer(name)
        _begin(w, name, header([]))
        _init(w, cfg, ctx, with_flag=True, varying=toolpath.has_orientation)
        w.add(_section("PATH"))
        _path(w, toolpath.items, ctx)
        _end(w, with_flag=True, home=lambda: _to_home(w, cfg, ctx))
        modules = [KrlModule(name, w.text(), _dat(name, with_flag=True), "main")]
        return KrlOutput(name, modules, w.trace)

    names = [part_name(name, i) for i in range(1, len(parts) + 1)]
    groups = _items_by_part(toolpath.items, parts)

    main = _Writer(name)
    _begin(
        main,
        name,
        header(
            [
                "; Split program: this main module does INIT / HALT / BCO, then calls the",
                f";   {len(parts)} part modules below in order. Every split is where deposition",
                ";   is OFF (between beads; layer boundaries preferred).",
            ]
        ),
    )
    _init(main, cfg, ctx, with_flag=False, varying=toolpath.has_orientation)
    main.add(_section("PARTS"))
    for part, items in zip(names, groups):
        main.add(f"{part}( ) ; {_part_summary(items)}")
    _to_home(main, cfg, ctx)
    main.add(_section("END"))
    main.add("END")
    modules = [
        KrlModule(
            name,
            main.text(),
            _dat(name, with_flag=False, note=f"; Main module: each part module declares its own {MOCK_FLAG}."),
            "main",
        )
    ]
    trace: list[dict] = []
    for i, (part, items) in enumerate(zip(names, groups), start=1):
        w = _Writer(part)
        _begin(
            w,
            part,
            header(
                [
                    f"; Part {i} of {len(parts)}, called from {name} after its INIT / HALT / BCO.",
                    ";   Do not select this module on its own "
                    + ("(it stops at a HALT first). " if cfg.part_halt else "(it has NO HALT: [krl] part_halt = false). ")
                    + f"{_part_summary(items)}.",
                ]
            ),
        )
        w.add(_section("PART START"))
        if cfg.part_halt:
            w.add("; MOCK output: every part stops here. Called from the main module, press Start to go on.")
            w.add("; Selected on its own, a part would otherwise start moving from wherever the arm is.")
            w.add("HALT")
        else:
            w.add("; NO HALT here ([krl] part_halt = false): the parts run on from one to the next. Selected on")
            w.add("; its own, this part starts moving from wherever the arm is. Only the main module stops.")
        w.add("; The frames again, so a part never runs with whatever tool and base were last active.")
        _frames(w, cfg, varying=toolpath.has_orientation)
        w.add("; The arc is OFF at every split point.")
        _reset_flag(w)
        w.add(_section("PATH"))
        _path(w, items, ctx)
        _end(w, with_flag=True)
        modules.append(KrlModule(part, w.text(), _dat(part, with_flag=True), "part"))
        trace.extend(w.trace)
    return KrlOutput(name, modules, trace)


def _items_by_part(items: list[Item], parts: list[tuple[int, int]]) -> list[list[Item]]:
    """Events go with the next move (so a bead's start lands with its first LIN);
    events after the last move go to the last part."""
    part_of_move = [i for i, (a, b) in enumerate(parts) for _ in range(a, b)]
    groups: list[list[Item]] = [[] for _ in parts]
    pending: list[Item] = []
    move_idx = 0
    for item in items:
        if isinstance(item, Move):
            groups[part_of_move[move_idx]].extend(pending + [item])
            pending = []
            move_idx += 1
        else:
            pending.append(item)
    groups[-1].extend(pending)
    return groups


def _part_summary(items: list[Item]) -> str:
    moves = [i for i in items if isinstance(i, Move)]
    layers = sorted({m.layer for m in moves if m.layer is not None})
    text = f"G-code L{items[0].source.line}-L{items[-1].source.line}, {len(moves)} motions"
    if layers:
        text += f", layer {layers[0]}" if len(layers) == 1 else f", layers {layers[0]}-{layers[-1]}"
    return text


def _begin(w: _Writer, name: str, header: list[str]) -> None:
    w.add("&ACCESS RVP")
    w.add("&REL 1")
    w.add(f"DEF {name}( )")
    for line in header:
        w.add(line)


def _init(w: _Writer, cfg: CellConfig, ctx: _PathContext, with_flag: bool, varying: bool = False) -> None:
    w.add(_section("INIT"))
    w.add("BAS(#INITMOV,0)")
    w.add("; MOCK output: stop here so nobody runs this on the real cell by accident.")
    w.add("HALT")
    _frames(w, cfg, varying)
    if with_flag:
        w.add(f"{MOCK_FLAG}=FALSE")
    w.add("; BCO run at the current pose (no motion). The path from here to the first")
    w.add("; point is NOT planned: in production this must be a verified approach.")
    w.add("PTP $AXIS_ACT")
    if ctx.plan.home_start is not None:
        _from_home(w, cfg, ctx)
    else:
        _first_posture(w, ctx)


def _frames(w: _Writer, cfg: CellConfig, varying: bool) -> None:
    """$BASE, $TOOL and the interpolation settings: in INIT, and again at the start of every part."""
    base_tag = _value_tag(cfg, "base", "example base, NOT calibrated")
    tool_tag = _value_tag(cfg, "tool", "example TCP, NOT measured")
    w.add(f"$BASE={frame_aggregate(cfg.frame('base'))} ; {base_tag}")
    w.add(f"$TOOL={frame_aggregate(tool_frame_kuka(cfg))} ; {tool_tag}")
    w.add("; $LOAD is NOT set: tool load data must come from a verified measurement.")
    w.add("$IPO_MODE=#BASE")
    if varying:
        w.add("; The orientation changes from point to point: each LIN turns the tool continuously")
        w.add("; from its start orientation to its target (the robot check assumes exactly this).")
        w.add("$ORI_TYPE=#VAR")


def _first_posture(w: _Writer, ctx: _PathContext) -> None:
    """A joint move to the first point, with the joints the robot check found there. A LIN from an
    unknown pose keeps whatever arm configuration and wrist turns the arm happens to have; the
    check followed the path from one particular posture. The first LIN after this goes to the same
    point (a move of nothing, or of the model's error)."""
    q = ctx.plan.start_joints
    first = ctx.plan.moves[0].move.source.line if ctx.plan.moves else None
    if q is None or first is None:
        w.add("; The arm's posture at the first point is NOT set (no robot check, or the point is out of")
        w.add("; reach): the first LIN keeps the configuration the arm has.")
        return
    if ctx.regrip_percent is None:
        w.add("; The arm's posture at the first point is NOT set: [speeds] regrip_axis_percent (the speed")
        w.add("; of joint moves) is not given. The first LIN keeps the configuration the arm has.")
        return
    joints = ",".join(f"A{k + 1} {v:.3f}" for k, v in enumerate(q))
    w.add(f"; L{first} first point: a joint move there, so the arm is in the posture the robot check followed")
    w.add(f";   the path from. Joint values from the {ctx.robot_tag} [robot] model: check A1..A6 against the")
    w.add(";   simulator before running. The way from the current pose to this posture is NOT checked.")
    w.add(f"BAS(#VEL_PTP,{ctx.regrip_percent:.0f}) ; % of the axis speeds <- [speeds] regrip_axis_percent ({ctx.speeds_tag})")
    w.traced(f"PTP {{{joints}}} ; L{first} first point posture", first, "START_PTP")


def _axes(q: tuple[float, ...]) -> str:
    return "{" + ",".join(f"A{k + 1} {v:.3f}" for k, v in enumerate(q)) + "}"


def _from_home(w: _Writer, cfg: CellConfig, ctx: _PathContext) -> None:
    """[krl] home_at_start (plan.HomeMove): to HOME, a joint move to above the first point, straight
    down onto it. It replaces the joint move to the first point's posture (_first_posture)."""
    h = ctx.plan.home_start
    assert h is not None and ctx.regrip_percent is not None, "a move from HOME needs [speeds] regrip_axis_percent"
    home_tag = _value_tag(cfg, "home", "example HOME, NOT the cell's")
    w.add(f"; L{h.line} from HOME ([krl] home_at_start): to HOME, a joint move to {h.lift_mm:g} mm above the first point,")
    w.add(";   then straight down onto it. The way from the current pose to HOME is NOT checked; the way from HOME")
    w.add(f";   to the first point passed the robot check with the {ctx.robot_tag} [robot] model: check A1..A6 against")
    w.add(";   the simulator before running.")
    w.add(f"BAS(#VEL_PTP,{ctx.regrip_percent:.0f}) ; % of the axis speeds <- [speeds] regrip_axis_percent ({ctx.speeds_tag})")
    w.traced(f"PTP {_axes(h.home)} ; L{h.line} from HOME: HOME itself <- [home] ({home_tag})", h.line, "HOME_PTP")
    w.traced(f"PTP {_axes(h.joints_top)} ; L{h.line} from HOME: joint move to above the first point", h.line, "START_PTP")
    if h.lift_mm > 0:
        w.add(f"$VEL.CP={cfg.speeds().travel_m_s:.6f} ; m/s <- travel (config)")
        w.traced(f"LIN {frame_aggregate(h.point)} ; L{h.line} from HOME: lower to the first point", h.line, "HOME_LOWER")


def _to_home(w: _Writer, cfg: CellConfig, ctx: _PathContext) -> None:
    """[krl] home_at_end (plan.HomeMove): after the last point, straight up and a joint move to HOME.
    Written once, in the main module, after the arc flag is off."""
    h = ctx.plan.home_end
    if h is None:
        return
    assert ctx.regrip_percent is not None, "a move to HOME needs [speeds] regrip_axis_percent"
    home_tag = _value_tag(cfg, "home", "example HOME, NOT the cell's")
    w.add(_section("TO HOME"))
    w.add(f"; L{h.line} to HOME ([krl] home_at_end): {h.lift_mm:g} mm straight up from the last point, then a joint move")
    w.add(f";   to HOME. Both passed the robot check with the {ctx.robot_tag} [robot] model (joint limits, the cell, the")
    w.add(";   part as built): check A1..A6 against the simulator before running.")
    if h.lift_mm > 0:
        w.add(f"$VEL.CP={cfg.speeds().travel_m_s:.6f} ; m/s <- travel (config)")
        w.traced(f"LIN {frame_aggregate(h.lifted)} ; L{h.line} to HOME: lift", h.line, "HOME_LIFT")
    w.add(f"BAS(#VEL_PTP,{ctx.regrip_percent:.0f}) ; % of the axis speeds <- [speeds] regrip_axis_percent ({ctx.speeds_tag})")
    w.traced(f"PTP {_axes(h.home)} ; L{h.line} to HOME: joint move <- [home] ({home_tag})", h.line, "HOME_PTP")


def _xyz(f: Frame) -> tuple[str, str, str]:
    return (f"{f.x:.3f}", f"{f.y:.3f}", f"{f.z:.3f}")  # as written


def _path(w: _Writer, items: list[Item], ctx: _PathContext) -> None:
    current_vel: float | None = None
    block_vel: float | None = None  # $VEL.CP of the spline block being written
    for item in items:
        if isinstance(item, DwellEvent):
            w.traced(
                f"WAIT SEC {item.seconds:.3f} ; L{item.source.line} {_gcode_text(item.source.text)} | dwell",
                item.source.line,
                "WAIT",
            )
            continue
        if isinstance(item, DepositEvent):
            if item.kind is EventKind.DEPOSIT_ON:
                w.add(
                    f"; L{item.source.line} {_gcode_text(item.source.text)} -> bead {item.bead} START: "
                    f"MOCK arc-on flag at the START point of the next LIN (no I/O)"
                )
            # The OFF trigger is written just before the last welded LIN (below),
            # because a TRIGGER belongs to the motion that follows it.
            continue

        m = item
        p = ctx.planned[id(m)]
        spline = m.deposit and m.bead in ctx.spline_beads
        if spline and ctx.first_of_bead.get(m.bead) == id(m):  # type: ignore[arg-type]
            w.add(f"; bead {m.bead} as ONE spline block of SLIN segments: the same straight pieces as LINs, planned")
            w.add(";   as one motion (no exact stop at every point). KSS 8.x syntax, NOT yet confirmed on the controller.")
            w.add(f"SPLINE WITH $VEL.CP={p.vel_m_s:.6f} ; m/s <- F{m.feed_mm_min:g} mm/min")
            block_vel = p.vel_m_s
        if spline:
            if ctx.first_of_bead.get(m.bead) == id(m):  # type: ignore[arg-type]
                on = ctx.on_events[m.bead]  # type: ignore[index]
                w.traced(f"TRIGGER WHEN PATH=0 ONSTART DELAY=0 DO {MOCK_FLAG}=TRUE", on.source.line, "trigger_on")
            last = ctx.last_of_bead.get(m.bead) == id(m)  # type: ignore[arg-type]
            if last:
                off = ctx.off_events[m.bead]  # type: ignore[index]
                w.add(f"; L{off.source.line} {_gcode_text(off.source.text)} -> bead {m.bead} END: "
                      f"MOCK arc-off flag at the END point of the next segment (no I/O)")
                w.traced(f"TRIGGER WHEN PATH=0 DELAY=0 DO {MOCK_FLAG}=FALSE", off.source.line, "trigger_off")
            tag = f"weld b{m.bead}"
            if id(m) in ctx.arc_piece:
                k, n = ctx.arc_piece[id(m)]
                tag += f" arc {k}/{n}"
            extra = {}
            if m.tool is not None:
                if m.tool.source.line != m.source.line:
                    tag += f" axis L{m.tool.source.line}"
                if p.turn_deg is not None:
                    tag += f" turn {p.turn_deg:g}" + (" chosen" if m.tool.turn_deg is None else "")
                extra["tool_line"] = m.tool.source.line
            vel = "" if p.vel_m_s == block_vel else f" WITH $VEL.CP={p.vel_m_s:.6f}"
            w.traced(f"SLIN {frame_aggregate(p.pose)}{vel} ; L{m.source.line} {_gcode_text(m.source.text)} | {tag}",
                     m.source.line, "LIN", deposit=True, spline=True, **extra)
            if last:
                w.add("ENDSPLINE")
            continue
        if p.vel_m_s != current_vel:
            unit = "travel (config)" if m.kind is MoveKind.RAPID else f"F{m.feed_mm_min:g} mm/min"
            w.add(f"$VEL.CP={p.vel_m_s:.6f} ; m/s <- {unit}")
            current_vel = p.vel_m_s
        if m.deposit and ctx.first_of_bead.get(m.bead) == id(m):  # type: ignore[arg-type]
            on = ctx.on_events[m.bead]  # type: ignore[index]
            w.traced(f"TRIGGER WHEN DISTANCE=0 DELAY=0 DO {MOCK_FLAG}=TRUE", on.source.line, "trigger_on")
        if m.deposit and ctx.last_of_bead.get(m.bead) == id(m):  # type: ignore[arg-type]
            off = ctx.off_events[m.bead]  # type: ignore[index]
            w.add(
                f"; L{off.source.line} {_gcode_text(off.source.text)} -> bead {m.bead} END: "
                f"MOCK arc-off flag at the END point of the next LIN (no I/O)"
            )
            w.traced(f"TRIGGER WHEN DISTANCE=1 DELAY=0 DO {MOCK_FLAG}=FALSE", off.source.line, "trigger_off")

        tag = f"weld b{m.bead}" if m.deposit else ("rapid" if m.kind is MoveKind.RAPID else "travel")
        if id(m) in ctx.arc_piece:
            k, n = ctx.arc_piece[id(m)]
            tag += f" arc {k}/{n}"
        extra = {}
        if m.tool is not None:
            # where the tool axis came from (it is modal) and the turn about the wire used
            if m.tool.source.line != m.source.line:
                tag += f" axis L{m.tool.source.line}"
            if p.turn_deg is not None:
                tag += f" turn {p.turn_deg:g}" + (" chosen" if m.tool.turn_deg is None else "")
            extra["tool_line"] = m.tool.source.line
        w.traced(
            f"LIN {frame_aggregate(p.pose)} ; L{m.source.line} {_gcode_text(m.source.text)} | {tag}",
            m.source.line,
            "LIN",
            deposit=m.deposit,
            **extra,
        )
        if p.regrip is not None:
            _regrip(w, m, p, ctx)


def _regrip(w: _Writer, m: Move, p: PlannedMove, ctx: _PathContext) -> None:
    """The arm changes posture here, between two beads (plan.Regrip): up, a joint move, down. The
    joint values come from the [robot] model, so they are only as right as that model is."""
    g = p.regrip
    assert g is not None and ctx.regrip_percent is not None, "a regrip needs [speeds] regrip_axis_percent"
    line = m.source.line
    joints = ",".join(f"A{k + 1} {v:.3f}" for k, v in enumerate(g.joints_top))
    w.add(f"; L{line} regrip: the arm changes posture between beads (lift {g.lift_mm:g} mm, joint move, lower).")
    w.add(f";   Joint values from the {ctx.robot_tag} [robot] model: check A1..A6 against the simulator before running.")
    if g.lift_mm > 0:
        w.traced(f"LIN {frame_aggregate(g.lifted_from)} ; L{line} regrip lift", line, "REGRIP_LIFT")
    w.add(f"BAS(#VEL_PTP,{ctx.regrip_percent:.0f}) ; % of the axis speeds <- [speeds] regrip_axis_percent ({ctx.speeds_tag})")
    w.traced(f"PTP {{{joints}}} ; L{line} regrip joint move", line, "REGRIP_PTP")
    if g.lift_mm > 0:
        w.traced(f"LIN {frame_aggregate(g.pose)} ; L{line} regrip lower", line, "REGRIP_LOWER")


def _end(w: _Writer, with_flag: bool, home=None) -> None:
    w.add(_section("END"))
    if with_flag:
        _reset_flag(w)
    if home is not None:
        home()  # the move to HOME, after the arc flag is off
    w.add("END")


def _reset_flag(w: _Writer) -> None:
    """The flag reset after motion. A plain assignment does not stop the advance run, so alone it
    would run up to $ADVANCE motions early: inside the last bead when that ends within the last
    few motions. WAIT SEC 0 stops the advance run, so the reset runs once the motion before it
    has ended (where the bead's own trigger has already switched the flag off)."""
    w.add("WAIT SEC 0 ; stops the advance run: the reset below must not run before the motion above has ended")
    w.add(f"{MOCK_FLAG}=FALSE")


def _dat(name: str, with_flag: bool, note: str = "") -> str:
    dat = _Writer(name)
    dat.add("&ACCESS RVP")
    dat.add("&REL 1")
    dat.add(f"DEFDAT {name}")
    dat.add(f"; MOCK / PREVIEW - {OUTPUT_CLASS}. See {name}.src header.")
    if note:
        dat.add(note)
    if with_flag:
        dat.add(f"; {MOCK_FLAG} stands in for the arc-on signal. It switches nothing.")
        dat.add(f"DECL BOOL {MOCK_FLAG}=FALSE")
    dat.add("ENDDAT")
    return dat.text()


def tool_frame_kuka(cfg: CellConfig) -> Frame:
    """[tool] frame as $TOOL wants it: in KUKA's $FLANGE convention (Z out of the flange). A config
    in the x_out convention (X out of the flange, synthetic test setups) is converted, so the KRL
    carries the same tool the robot check used."""
    f = cfg.frame("tool")
    if cfg.flange_convention() == "kuka":
        return f
    to_kuka = ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # x_out flange axes -> KUKA $FLANGE axes
    x, y, z = matvec(to_kuka, (f.x, f.y, f.z))
    return Frame(x, y, z, *matrix_to_abc(matmul(to_kuka, f.rotation)))


def _value_tag(cfg: CellConfig, section: str, mock_text: str) -> str:
    s = cfg.section(section)
    if s.status is Status.VERIFIED:
        return krl_comment(f"verified by {s.verified_by} on {s.verified_on}")
    return f"MOCK: {mock_text}"


def _header_lines(
    mode: str,
    mock_sections: list[str],
    unknown_sections: list[str],
    toolpath: Toolpath,
    info: HeaderInfo,
    extra: list[str],
) -> list[str]:
    bar = ";" + "=" * 68
    return [
        bar,
        f"; {mode} - {OUTPUT_CLASS}",
        "; NOT ROBOT-READY. Do not run on the real cell or with the arc enabled.",
        f"; Config sections with MOCK example values: {', '.join(mock_sections) or 'none'}",
        f"; Config sections UNKNOWN (not used):       {', '.join(unknown_sections) or 'none'}",
        *(
            [f"; {label + ':':<23}{krl_comment(result)}" for label, result in info.checks]
            or ["; Reachability / singularities: NOT CHECKED", "; Collisions:                   NOT CHECKED"]
        ),
        f"; Weld on/off: MOCK flag {MOCK_FLAG} via TRIGGER, no I/O is switched",
        ";" + "-" * 68,
        f"; Source : {krl_comment(info.source_name)}",
        f";          sha256 {krl_comment(info.source_sha256)}",
        f"; Config : {krl_comment(info.config_name)}",
        f";          sha256 {krl_comment(info.config_sha256)}",
        f"; By     : {krl_comment(f'arc3d-krl {info.tool_version} at {info.generated_at}')}",
        f"; Beads {toolpath.bead_count}, moves {len(toolpath.moves)}, "
        f"weld {toolpath.weld_length_mm:.1f} mm, travel {toolpath.travel_length_mm:.1f} mm "
        "(travel excludes the unplanned approach)",
        "; Trailing ';Lnn' on each LIN = source line in the G-code file.",
        *(
            ["; Orientation: per move from the G-code's tool axes (TX TY TZ), $ORI_TYPE #VAR;",
             ";   'turn .. chosen' = turn about the wire picked by the pose optimiser"]
            if toolpath.has_orientation else []
        ),
        *extra,
        bar,
    ]
