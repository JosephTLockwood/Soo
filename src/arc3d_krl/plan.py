"""Place the toolpath in the robot BASE frame and check it against config limits.

Orientation is given in the work frame (G-code frame) and composed with
work_frame -> BASE, so a rotated work frame keeps the torch pointing the same way
relative to the part. A move without TX/TY/TZ (every NX file) gets the constant
[orientation]; a move with a tool axis (orientation.py) gets that axis, with its
TR turn or, when the turn is free, the turn nearest the [orientation].
Reachability, singularities and collisions are NOT checked here (robot.py).

It also decides how the motions are split into KRL modules when there are more
than [krl] max_motions_per_module (see split_parts).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .config import CellConfig
from .diagnostics import Diagnostic, Diagnostics
from .frames import AXIS_VECTORS, Frame, matmul, matrix_to_abc, matvec
from .orientation import default_turn, tool_rotation
from .toolpath import Move, MoveKind, Toolpath

# Sections mock export needs values for (mock or verified). Load and home are
# intentionally absent: mock output never sets $LOAD, and moves to [home] only where
# [krl] home_at_start / home_at_end ask for it and [home] is given (HomeMove).
MOCK_REQUIRED = ("markers", "tool", "base", "work_frame", "orientation", "speeds", "limits", "weld")

MM_PER_MIN_PER_M_PER_S = 60_000.0
TORCH_TILT_WARN_DEG = 45.0
TILT_SLACK_DEG = 0.5  # the G-code writes unit vectors to 4 decimals
MAX_PARTS = 99  # part modules are named <NAME>_P01 .. <NAME>_P99
MIN_VEL_M_S = 0.0001  # $VEL.CP is written with 6 decimals; slower is a mistake, not a speed


@dataclass(frozen=True)
class Regrip:
    """A change of arm posture at the end of a travel move, where a LIN cannot make it (another arm
    configuration, or A4/A6 a whole turn away): lift straight up the work Z by lift_mm, a joint move
    (PTP) to the new posture at that point, and back down. The TCP ends where it was, in `pose`."""

    lift_mm: float
    pose: Frame  # TCP pose in BASE after the regrip (the travel move's end point, new orientation)
    lifted_from: Frame  # TCP pose in BASE at the top of the lift, old orientation
    joints_top: tuple[float, ...]  # PTP target, KUKA deg: the new posture at the top of the lift
    joints: tuple[float, ...]  # joints once back down: where the next chain starts
    branch: int
    turn_deg: float | None = None


@dataclass(frozen=True)
class HomeMove:
    """The way between [home] and the program's first or last point, as the robot check followed
    it (robot.home_moves): straight up the work Z by lift_mm from the point (LIN, in the point's
    orientation), and a joint move (PTP) between the top of that lift and HOME. Run from HOME to
    the point before the program, from the point to HOME after it."""

    lift_mm: float
    point: Frame  # TCP pose in BASE at the path's point
    lifted: Frame  # TCP pose in BASE at the top of the lift
    joints_top: tuple[float, ...]  # KUKA deg: the posture at the top of the lift
    home: tuple[float, ...]  # [home] axes A1..A6, KUKA deg
    line: int  # G-code line of the move the point belongs to


@dataclass(frozen=True)
class Chain:
    """A stretch of moves the arm does in one configuration, joints followed continuously (LINs).
    Chains meet at travel moves; where the posture differs there, the move before carries a Regrip."""

    first: int  # index of its first move
    branch: int
    start_joints: tuple[float, ...]  # joints at the start of its first move (chain 0: at its end)


@dataclass(frozen=True)
class PlannedMove:
    move: Move
    pose: Frame  # TCP pose in BASE coordinates (mm, deg)
    vel_m_s: float  # value for $VEL.CP
    turn_deg: float | None = None  # TR used for a move with a tool axis (given, or chosen when free)
    regrip: Regrip | None = None  # done after this move (a travel move between beads)


@dataclass
class Plan:
    moves: list[PlannedMove]
    torch_tilt_deg: float  # angle between the [orientation] torch axis and work-frame -Z
    diagnostics: list[Diagnostic]
    # [start, end) indices into moves, one per KRL module. A single entry means
    # one module; more means a main module calling one part module per entry.
    parts: list[tuple[int, int]] = field(default_factory=list)
    max_tilt_deg: float = 0.0  # largest torch tilt from vertical over all moves
    # Set by the pose optimiser (poses.py): the arm configuration branch the whole path was planned
    # in, and its first pose's joints (the A4/A6 turns are counted from there). None: the robot
    # check chooses them itself at the first point.
    branch: int | None = None
    reference_joints: tuple[float, ...] | None = None
    # Set by the pose planner: the chains the path was planned in (each its own configuration).
    # Empty: one chain for the whole program, as branch / reference_joints say.
    chains: list[Chain] = field(default_factory=list)
    # Set with the robot check (planner.plan_and_check): the joints at the end of the first move as
    # the check counted them. The program's first motion goes there as a joint move, so the arm is
    # in the checked posture whatever pose it started from. None: not checked, or out of reach.
    start_joints: tuple[float, ...] | None = None
    # Set with the robot check where [krl] home_at_start / home_at_end are on and the way passes
    # the check: from HOME to the first point, from the last point to HOME. None: not written.
    home_start: HomeMove | None = None
    home_end: HomeMove | None = None


def orientation_abc(work: Frame, axis, turn_deg: float, torch_axis: str) -> tuple[float, float, float]:
    """KUKA A/B/C in BASE of the tool frame for a work-frame tool axis and turn."""
    return matrix_to_abc(matmul(work.rotation, tool_rotation(axis, turn_deg, torch_axis)))


def torch_tilt_deg(orientation: Frame, torch_axis: str) -> float:
    v = matvec(orientation.rotation, AXIS_VECTORS[torch_axis])
    cos = max(-1.0, min(1.0, -v[2]))
    return math.degrees(math.acos(cos))


def check_mock_config(cfg: CellConfig) -> None:
    """Raises ConversionError(stage='config') if a section mock output needs is unknown."""
    d = Diagnostics()
    for name in MOCK_REQUIRED:
        if not cfg.section(name).usable:
            d.error("PLAN_CONFIG_UNKNOWN", f"config [{name}] is 'unknown'; even mock output needs example values")
    d.raise_if_errors("config")


def plan(toolpath: Toolpath, cfg: CellConfig) -> Plan:
    """Raises ConversionError(stage='plan') on any error."""
    check_mock_config(cfg)
    d = Diagnostics()
    work = cfg.frame("work_frame")
    orient = cfg.orientation()
    speeds = cfg.speeds()
    limits = cfg.limits()

    tilt = torch_tilt_deg(orient, cfg.torch_axis())
    if tilt > TORCH_TILT_WARN_DEG:
        d.warning(
            "PLAN_TORCH_TILT",
            f"torch axis ({cfg.torch_axis()} of TOOL) is {tilt:.1f} deg from straight down in the work frame; "
            "check [orientation] and [tool] torch_axis",
        )

    # Without a tool axis the pose rotation is the same for every point.
    pose_abc = work.compose(Frame(0.0, 0.0, 0.0, orient.a, orient.b, orient.c))
    torch_axis = cfg.torch_axis()
    per_axis: dict[tuple, tuple[tuple[float, float, float], float]] = {}
    steep: list[Move] = []
    max_tilt = tilt
    # Tool axes are judged against what the weld procedure allows ([deposition] max_tilt_deg) when
    # that is known, else against TORCH_TILT_WARN_DEG; a little slack for rounding in the G-code.
    allowed = cfg.deposition().max_tilt_deg if cfg.section("deposition").usable else TORCH_TILT_WARN_DEG
    allowed_from = "[deposition] max_tilt_deg" if cfg.section("deposition").usable else "the default warning angle"
    # Metal in = metal out: the wire fed per mm of travel is the bead's cross-section, and a bead
    # bead_width x bead_height cannot hold more than that rectangle.
    wire_mm3_min = cfg.weld_parameters().wire_mm3_per_min()
    bead_box_mm2 = cfg.process().bead_width_mm * cfg.process().bead_height_mm if wire_mm3_min is not None else 0.0
    overfilled: list[Move] = []
    planned: list[PlannedMove] = []
    for m in toolpath.moves:
        if wire_mm3_min is not None and m.deposit and m.feed_mm_min and wire_mm3_min / m.feed_mm_min > bead_box_mm2:
            overfilled.append(m)
        for i, axis in enumerate("XYZ"):
            if not (limits.min_xyz[i] <= m.end[i] <= limits.max_xyz[i]):
                d.error(
                    "PLAN_OUT_OF_VOLUME",
                    f"{axis}={m.end[i]:.3f} mm is outside the allowed work volume "
                    f"[{limits.min_xyz[i]:g}, {limits.max_xyz[i]:g}]",
                    m.source,
                )

        if m.kind is MoveKind.RAPID:
            vel = speeds.travel_m_s
        else:
            vel = m.feed_mm_min / MM_PER_MIN_PER_M_PER_S  # type: ignore[operator]
            if m.deposit:
                if not (speeds.weld_min_m_s <= vel <= speeds.weld_max_m_s):
                    d.error(
                        "PLAN_WELD_SPEED",
                        f"weld speed F{m.feed_mm_min:g} mm/min = {vel:.4f} m/s is outside "
                        f"[{speeds.weld_min_m_s:g}, {speeds.weld_max_m_s:g}] m/s",
                        m.source,
                    )
            elif vel > speeds.travel_max_m_s:
                d.error(
                    "PLAN_TRAVEL_SPEED",
                    f"travel speed F{m.feed_mm_min:g} mm/min = {vel:.4f} m/s exceeds "
                    f"travel_max_m_s {speeds.travel_max_m_s:g}",
                    m.source,
                )

        if vel < MIN_VEL_M_S:
            d.error(
                "PLAN_SPEED_TOO_LOW",
                f"$VEL.CP would be {vel:.3g} m/s, below {MIN_VEL_M_S:g} m/s"
                + (f" (F{m.feed_mm_min:g} mm/min)" if m.feed_mm_min is not None else " ([speeds] travel_m_s)"),
                m.source,
            )

        if m.tool is None:
            pose = Frame(*work.apply(m.end), pose_abc.a, pose_abc.b, pose_abc.c)
            planned.append(PlannedMove(m, pose, vel))
            continue
        key = (m.tool.axis, m.tool.turn_deg)
        if key not in per_axis:
            turn = m.tool.turn_deg
            if turn is None:
                turn = default_turn(m.tool.axis, orient.rotation, torch_axis)
            per_axis[key] = (orientation_abc(work, m.tool.axis, turn, torch_axis), turn)
        abc, turn = per_axis[key]
        if m.tool.tilt_deg > allowed + TILT_SLACK_DEG:
            steep.append(m)
        max_tilt = max(max_tilt, m.tool.tilt_deg)
        planned.append(PlannedMove(m, Frame(*work.apply(m.end), *abc), vel, turn))

    if steep:
        worst = max(steep, key=lambda m: m.tool.tilt_deg)  # type: ignore[union-attr]
        d.warning(
            "PLAN_TOOL_AXIS_TILT",
            f"{len(steep)} move(s) tilt the torch more than {allowed:g} deg from vertical ({allowed_from}; up to "
            f"{worst.tool.tilt_deg:.1f} deg at L{worst.source.line}); check them against the weld procedure",  # type: ignore[union-attr]
            steep[0].source,
        )

    if overfilled:
        slowest = min(overfilled, key=lambda m: m.feed_mm_min)  # type: ignore[arg-type,return-value]
        wp, pr = cfg.weld_parameters(), cfg.process()
        d.warning(
            "PLAN_BEAD_OVERFILL",
            f"{len(overfilled)} welding move(s) lay down more metal than the bead can hold: {wp.wire_diameter_mm:g} mm "
            f"wire at {wp.wire_feed_m_min:g} m/min and F{slowest.feed_mm_min:g} mm/min is "
            f"{wire_mm3_min / slowest.feed_mm_min:.1f} mm2 of metal, the [process] bead "  # type: ignore[operator]
            f"{pr.bead_width_mm:g} x {pr.bead_height_mm:g} mm is at most {bead_box_mm2:.1f} mm2. "
            "Check the wire feed, the weld speed and the bead size against each other",
            overfilled[0].source,
        )

    parts = split_parts(toolpath.moves, cfg.max_motions_per_module, d)

    d.raise_if_errors("plan")
    return Plan(planned, tilt, list(d.items), parts, max_tilt)


def split_parts(moves: list[Move], limit: int, d: Diagnostics) -> list[tuple[int, int]]:
    """Cut the motions into modules of at most `limit` motions each.

    A cut is only made where deposition is OFF (never inside a bead, so the arc
    is always off when one module returns and the next is called). Layer
    boundaries are preferred, then any bead boundary. Within each, a cut before
    a travel move is preferred, so a part module does not start with a bead's
    arc-on TRIGGER (that only happens when two beads touch with no travel
    between them). Within that, the latest cut that fits, so modules are as full
    as possible. A bead longer than the limit is an error.
    """
    n = len(moves)
    if n <= limit:
        return [(0, n)]

    def can_cut(k: int) -> bool:  # between moves[k - 1] and moves[k]
        a, b = moves[k - 1], moves[k]
        return not (a.deposit and b.deposit and a.bead == b.bead)

    # Index of the last deposit move before k, and the layers either side of k.
    last_deposit: list[int] = [-1] * (n + 1)
    for k in range(1, n + 1):
        last_deposit[k] = k - 1 if moves[k - 1].deposit else last_deposit[k - 1]
    after: list[int | None] = [None] * (n + 1)
    for k in range(n - 1, -1, -1):
        after[k] = moves[k].layer if moves[k].deposit else after[k + 1]

    def layer_cut(k: int) -> bool:
        # Only a boundary if the module [s, k) deposits some of the layer it closes.
        if not can_cut(k) or last_deposit[k] < s or after[k] is None:
            return False
        return moves[last_deposit[k]].layer != after[k]

    def travel_next(k: int) -> bool:
        return not moves[k].deposit

    preferences = (
        lambda k: layer_cut(k) and travel_next(k),
        layer_cut,
        lambda k: can_cut(k) and travel_next(k),
        can_cut,
    )
    parts: list[tuple[int, int]] = []
    s = 0
    while n - s > limit:
        window = range(s + limit, s, -1)
        cut = next((k for ok in preferences for k in window if ok(k)), None)
        if cut is None:
            # Every move in the window continues one bead.
            bead = moves[s].bead
            bead_moves = [m for m in moves if m.deposit and m.bead == bead]
            d.error(
                "PLAN_BEAD_TOO_LONG",
                f"bead {bead} has {len(bead_moves)} motions, more than [krl] max_motions_per_module={limit}; "
                "KRL modules are never split inside a bead (raise the limit or shorten the bead)",
                bead_moves[0].source,
            )
            return [(0, n)]
        parts.append((s, cut))
        s = cut
    parts.append((s, n))
    if len(parts) > MAX_PARTS:
        d.error(
            "PLAN_TOO_MANY_PARTS",
            f"{n} motions need {len(parts)} part modules at [krl] max_motions_per_module={limit}; "
            f"at most {MAX_PARTS} are supported",
        )
    return parts


def estimate_time_s(toolpath: Toolpath, planned: Plan) -> float:
    """Rough cycle time: sum of length / $VEL.CP per motion, plus dwells.

    Ignores acceleration, exact stops at every point and controller overrides,
    and leaves out the first move (it starts from the unknown robot pose).
    """
    motion = sum(p.move.length / 1000.0 / p.vel_m_s for p in planned.moves)
    return motion + toolpath.dwell_s
