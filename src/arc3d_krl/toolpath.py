"""Modal G-code interpreter -> intermediate toolpath.

The toolpath is the single source of truth between parsing and any output
(KRL, preview, report). Coordinates are mm in the *work frame* (the G-code's
own coordinate system); placing it in the robot BASE happens later.

Supported subset (everything else is an error, with a reason):
  G0 G1        rapid / linear
  G2 G3        XY arcs with I/J centre offsets (incremental from the start point),
               linearised here into MoveKind.ARC pieces within a chord tolerance
  G4 P         dwell, alone on its line; P units come from config
  G17          XY plane (must be selected before an arc)
  G20 G21      inch / mm
  G90          absolute
  G94          feed per minute
  M2 M30       program end
  configured deposition markers (default test markers M100 / M101)
  TX TY TZ TR  Soo's tool orientation on G0/G1 lines (orientation.py): tool axis unit
               vector in the work frame and an optional turn about it
Words: G M X Y Z I J F P N TX TY TZ TR.

After the whole file is read, beads are grouped into layers by Z (planar v1).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from enum import Enum

from .config import DEFAULT_ARC_CHORD_TOLERANCE_MM, CellConfig, Markers
from .diagnostics import Diagnostic, Diagnostics, SourceRef
from .frames import Vec3
from .gcode import ORIENTATION_WORDS, Block, Word, iter_blocks
from .orientation import UNIT_TOLERANCE, tilt_deg, unit


class MoveKind(str, Enum):
    RAPID = "rapid"  # G0
    LINEAR = "linear"  # G1
    ARC = "arc"  # one linearised piece of a G2/G3


class EventKind(str, Enum):
    DEPOSIT_ON = "deposit_on"
    DEPOSIT_OFF = "deposit_off"
    DWELL = "dwell"


@dataclass(frozen=True)
class ToolAxis:
    """Requested torch orientation at the END of a move, in the work frame (orientation.py).
    Modal: every move after the line that set it carries it until another line changes it."""

    axis: Vec3  # unit vector from the wire tip up the torch
    turn_deg: float | None  # TR; None = free (chosen by the planner / optimiser)
    source: SourceRef  # the line that set it

    @property
    def tilt_deg(self) -> float:
        return tilt_deg(self.axis)


@dataclass(frozen=True)
class Move:
    kind: MoveKind
    start: Vec3 | None  # None only for the first move (robot start pose unknown)
    end: Vec3
    feed_mm_min: float | None  # None for rapids
    deposit: bool
    bead: int | None
    source: SourceRef
    layer: int | None = None  # index into Toolpath.layers; None for non-deposit moves
    tool: ToolAxis | None = None  # None: the constant [orientation] (every NX file without TX/TY/TZ)

    @property
    def length(self) -> float:
        return math.dist(self.start, self.end) if self.start else 0.0


@dataclass(frozen=True)
class DepositEvent:
    kind: EventKind
    bead: int
    source: SourceRef


@dataclass(frozen=True)
class DwellEvent:
    seconds: float
    source: SourceRef
    kind: EventKind = field(default=EventKind.DWELL, init=False)


Item = Move | DepositEvent | DwellEvent

# Beads whose deposit Z stays within this band are planar; a bead whose first
# point is within this band of a layer's Z belongs to that layer.
LAYER_Z_TOL_MM = 0.01


@dataclass(frozen=True)
class Layer:
    index: int  # 0 = lowest Z
    z: float
    beads: tuple[int, ...]
    move_count: int  # deposit moves (each arc piece counts)
    weld_length_mm: float


@dataclass
class Toolpath:
    items: list[Item] = field(default_factory=list)
    diagnostics: list[Diagnostic] = field(default_factory=list)
    layers: list[Layer] = field(default_factory=list)

    # Derived lists and sums, cached: every stage asks for them, and on a 100k-move program
    # rebuilding them each time cost seconds. Keyed on the items list, so replacing or
    # appending to items recomputes them.
    _cache: dict = field(default_factory=dict, init=False, repr=False, compare=False)

    def _cached(self, name: str, compute):
        key = (id(self.items), len(self.items))
        if self._cache.get("key") != key:
            self._cache.clear()
            self._cache["key"] = key
        if name not in self._cache:
            self._cache[name] = compute()
        return self._cache[name]

    @property
    def moves(self) -> list[Move]:
        return self._cached("moves", lambda: [i for i in self.items if isinstance(i, Move)])

    @property
    def bead_count(self) -> int:
        return self._cached(
            "beads", lambda: sum(1 for i in self.items if isinstance(i, DepositEvent) and i.kind is EventKind.DEPOSIT_ON)
        )

    @property
    def weld_length_mm(self) -> float:
        return self._cached("weld", lambda: sum(m.length for m in self.moves if m.deposit))

    @property
    def travel_length_mm(self) -> float:
        return self._cached("travel", lambda: sum(m.length for m in self.moves if not m.deposit))

    @property
    def has_orientation(self) -> bool:
        """Any move carries a TX/TY/TZ tool axis (Soo's dialect), so orientation varies per move."""
        return self._cached("ori", lambda: any(m.tool is not None for m in self.moves))

    @property
    def dwell_s(self) -> float:
        return sum(i.seconds for i in self.items if isinstance(i, DwellEvent))


_UNSUPPORTED_LETTERS = {
    "A": "rotary/orientation words are not supported yet; NX A/B/C do not map directly to KUKA A/B/C",
    "B": "rotary/orientation words are not supported yet; NX A/B/C do not map directly to KUKA A/B/C",
    "C": "rotary/orientation words are not supported yet; NX A/B/C do not map directly to KUKA A/B/C",
    "K": "K is not supported: only XY-plane (G17) arcs with I/J centres, and no I/J/K tool vectors",
    "R": "R-form arcs are ambiguous (two possible centres; the sign convention for arcs over 180 deg "
    "differs between controllers); post arcs with I/J centres",
    "E": "E (extruder) values are not supported and never imply welding; deposition comes only from configured markers",
    "S": "S (spindle) words are never mapped to weld state",
    "T": "tool change is not supported",
}
_ALLOWED_LETTERS = {"G", "M", "X", "Y", "Z", "I", "J", "F", "P", "N", *ORIENTATION_WORDS}

_G_GROUPS = {
    0: "motion",
    1: "motion",
    2: "motion",
    3: "motion",
    4: "dwell",  # non-modal
    17: "plane",
    20: "units",
    21: "units",
    90: "distance",
    94: "feedmode",
}
_G_REASONS = {
    18: "only the XY plane (G17) is supported",
    19: "only the XY plane (G17) is supported",
    91: "incremental mode G91 is not supported yet",
    93: "inverse-time feed G93 is not supported",
}
_M_REASONS = {
    0: "M0 program stop is not mapped yet",
    1: "M1 optional stop is not mapped yet",
    3: "spindle codes are never mapped to weld state",
    4: "spindle codes are never mapped to weld state",
    5: "spindle codes are never mapped to weld state",
    6: "tool change is not supported",
}
_INCH = 25.4
_ARC_MAX_PIECE_RAD = math.pi / 2  # never more than 90 deg per piece, however loose the tolerance
_SAME_POINT_MM = 1e-6
_ARC_AMBIGUOUS_END_MM = 0.001  # an arc ending this close to (but not on) its start is ambiguous
ARC_MAX_PIECES = 10_000
# Most motions (arc pieces included) one program may have. The KRL side tops out at 99 part
# modules of [krl] max_motions_per_module, and the app has to draw and check every move, so a
# file beyond this stops at the line that crosses it instead of exhausting memory.
MAX_MOVES = 500_000
SHORT_BEAD_WARN_MM = 0.5
_DWELL_MIN_S = 0.001  # KRL WAIT SEC is written with 3 decimals
_DWELL_WARN_S = 60.0  # longer is legal but often means the P units are wrong


def _fmt_word(letter: str, value: float) -> str:
    return f"{letter}{value:g}"


def arc_piece_count(radius: float, sweep_rad: float, chord_tol_mm: float) -> int:
    """Pieces needed so no chord strays more than chord_tol_mm from the true arc.
    Returns ARC_MAX_PIECES + 1 for anything over the cap (callers report an error)."""
    if chord_tol_mm >= radius:
        max_step = _ARC_MAX_PIECE_RAD
    else:
        max_step = min(_ARC_MAX_PIECE_RAD, 2.0 * math.acos(1.0 - chord_tol_mm / radius))
    if max_step <= 0 or abs(sweep_rad) / max_step > ARC_MAX_PIECES:
        return ARC_MAX_PIECES + 1
    return max(1, math.ceil(abs(sweep_rad) / max_step - 1e-9))


class _Interpreter:
    def __init__(
        self,
        markers: Markers | None,
        assume_mm: bool,
        chord_tol_mm: float,
        dwell_p_units: str,
        diags: Diagnostics,
    ):
        self.markers = markers
        self.assume_mm = assume_mm
        self.chord_tol_mm = chord_tol_mm
        self.dwell_p_units = dwell_p_units
        self.d = diags
        self.units: str | None = None
        self.absolute = False
        self.plane: int | None = None
        self.motion: int | None = None
        self.feed: float | None = None
        self.feed_units: str | None = None  # units in force when F was given
        self.pos: list[float | None] = [None, None, None]
        self.deposit = False
        self.bead = 0
        self.bead_moves = 0
        self.ended_at: SourceRef | None = None
        self.items: list[Item] = []
        self.last_source: SourceRef | None = None
        self.warned_assumed_units = False
        self.move_count = 0
        self.tool: ToolAxis | None = None  # modal tool orientation (TX TY TZ TR)
        self.stopped = False  # MAX_MOVES reached: the rest of the file is not interpreted

    # --- helpers -----------------------------------------------------------
    def _scale(self, src: SourceRef) -> float | None:
        if self.units is None:
            if not self.assume_mm:
                self.d.error(
                    "GC_NO_UNITS",
                    "units unknown: add G21 (mm) or G20 (inch) before the first move/feed, "
                    "or set [gcode] assume_mm_if_no_units in config",
                    src,
                )
                return None
            if not self.warned_assumed_units:
                self.d.warning("GC_ASSUMED_MM", "no G20/G21 seen; assuming mm per config", src)
                self.warned_assumed_units = True
            self.units = "mm"
        return _INCH if self.units == "in" else 1.0

    def _is_marker(self, letter: str, value: float) -> str | None:
        if self.markers is None:
            return None
        if (letter, value) == self.markers.deposit_on:
            return "on"
        if (letter, value) == self.markers.deposit_off:
            return "off"
        return None

    # --- block processing --------------------------------------------------
    def _room(self, n: int, src: SourceRef) -> bool:
        """False (after reporting it once) when n more moves would pass MAX_MOVES."""
        if self.move_count + n <= MAX_MOVES:
            self.move_count += n
            return True
        self.d.error(
            "GC_TOO_MANY_MOVES",
            f"the program has more than {MAX_MOVES:,} motions (arc pieces included); the rest of the file "
            "from this line on was not read. Split the part into several programs",
            src,
        )
        self.stopped = True
        return False

    def block(self, b: Block) -> None:
        src = b.source
        if self.stopped:
            return
        self.last_source = src
        if self.ended_at is not None:
            self.d.error("GC_AFTER_END", f"content after program end (line {self.ended_at.line})", src)
            return

        seen: set[str] = set()
        ok = True
        for w in b.words:
            if w.letter in _UNSUPPORTED_LETTERS:
                self.d.error("GC_UNSUPPORTED_WORD", f"'{w.raw}': {_UNSUPPORTED_LETTERS[w.letter]}", src)
                ok = False
            elif w.letter not in _ALLOWED_LETTERS:
                self.d.error("GC_UNKNOWN_WORD", f"'{w.raw}': unknown or unsupported word", src)
                ok = False
            if w.letter != "G":
                if w.letter in seen:
                    self.d.error("GC_DUPLICATE_WORD", f"word '{w.letter}' appears more than once", src)
                    ok = False
                seen.add(w.letter)
        if not ok:
            return

        # Deposition markers must be alone on their line, so the order of
        # "move" vs "arc on/off" is never ambiguous.
        marker = next((m for w in b.words if (m := self._is_marker(w.letter, w.value))), None)
        if marker:
            others = [w.raw for w in b.words if w.letter != "N" and not self._is_marker(w.letter, w.value)]
            if others:
                self.d.error(
                    "GC_MARKER_NOT_ALONE",
                    f"deposition marker shares its line with {' '.join(others)}; put the marker on its own line",
                    src,
                )
                return
            self._marker(marker, src)
            return

        motion_in_block: int | None = None
        groups: dict[str, int] = {}
        for w in b.all("G"):
            if w.value != int(w.value):
                self.d.error("GC_UNSUPPORTED_G", f"'{w.raw}' is not supported", src)
                return
            g = int(w.value)
            group = _G_GROUPS.get(g)
            if group is None:
                self.d.error("GC_UNSUPPORTED_G", f"'{w.raw}': {_G_REASONS.get(g, 'unknown or unsupported G-code')}", src)
                return
            if group in groups:
                self.d.error("GC_G_CONFLICT", f"G{groups[group]} and G{g} are in the same modal group", src)
                return
            groups[group] = g
            if group == "units":
                self.units = "in" if g == 20 else "mm"
            elif group == "distance":
                self.absolute = True
            elif group == "plane":
                self.plane = g
            elif group == "motion":
                motion_in_block = g

        # A dwell is alone on its line, so it never hides inside a move.
        if "dwell" in groups:
            others = [w.raw for w in b.words if w.letter not in "NP" and not (w.letter == "G" and w.value == 4)]
            if others:
                self.d.error(
                    "GC_DWELL_NOT_ALONE",
                    f"G4 dwell shares its line with {' '.join(others)}; put 'G4 P...' on its own line",
                    src,
                )
                return
            self._dwell(b.get("P"), src)
            return
        p_word = b.get("P")
        if p_word is not None:
            self.d.error("GC_P_WITHOUT_DWELL", f"'{p_word.raw}': P is only supported as the time of a G4 dwell", src)
            return
        centre_words = [w for w in b.words if w.letter in "IJ"]
        active = motion_in_block if motion_in_block is not None else self.motion
        if centre_words and active not in (2, 3):
            mode = f"G{active}" if active is not None else "not set"
            self.d.error(
                "GC_ARC_WORD_WITHOUT_ARC",
                f"'{centre_words[0].raw}' is an arc centre word but the motion mode is {mode}; only G2/G3 use I/J",
                src,
            )
            return

        m_word = b.get("M")
        if m_word is not None:
            mv = m_word.value
            if mv in (2, 30):
                others = [w.raw for w in b.words if w.letter not in "NM"]
                if others:
                    self.d.error(
                        "GC_END_NOT_ALONE",
                        f"program end shares its line with {' '.join(others)}; put {m_word.raw} on its own line",
                        src,
                    )
                    return
                self.ended_at = src
                return
            reason = _M_REASONS.get(int(mv)) if mv == int(mv) else None
            if reason is None:
                reason = (
                    "unknown M-code (no deposition markers configured: [markers] is unknown)"
                    if self.markers is None
                    else "unknown M-code (not a configured marker)"
                )
            self.d.error("GC_UNSUPPORTED_M", f"'{m_word.raw}': {reason}", src)
            return

        f_word = b.get("F")
        if f_word is not None:
            scale = self._scale(src)
            if scale is None:
                return
            if f_word.value <= 0:
                self.d.error("GC_BAD_FEED", f"feed must be > 0, got {f_word.value:g}", src)
                return
            self.feed = f_word.value * scale
            self.feed_units = self.units

        if motion_in_block is not None:
            self.motion = motion_in_block

        axes = {w.letter: w.value for w in b.words if w.letter in ("X", "Y", "Z")}
        ori = {w.letter: w.value for w in b.words if w.letter in ORIENTATION_WORDS}
        if ori:
            tool = self._orientation(ori, src)
            if tool is None:
                return
            if self.motion not in (0, 1):
                mode = f"G{self.motion}" if self.motion is not None else "not set"
                self.d.error(
                    "GC_ORIENT_MOTION",
                    f"tool orientation words need a G0/G1 move, but the motion mode is {mode}; an arc keeps the "
                    "orientation it starts with (set TX TY TZ on a G1 before it)",
                    src,
                )
                return
            self._move(axes, src, tool)
            return
        if self.motion in (2, 3) and (axes or centre_words):
            # I/J without X/Y/Z is a full circle back to the start point.
            self._arc(axes, {w.letter: w.value for w in centre_words}, src)
        elif axes:
            self._move(axes, src)

    def _orientation(self, ori: dict[str, float], src: SourceRef) -> ToolAxis | None:
        """The tool orientation a line with TX/TY/TZ/TR sets, or None after reporting why not.
        TX TY TZ come together (a unit vector); TR alone turns the current axis. A line with
        the axis but no TR leaves the turn free."""
        vec = [k for k in ("TX", "TY", "TZ") if k in ori]
        if vec and len(vec) != 3:
            missing = ", ".join(k for k in ("TX", "TY", "TZ") if k not in ori)
            self.d.error("GC_ORIENT_PARTIAL", f"tool axis needs TX, TY and TZ together on one line (missing {missing})", src)
            return None
        turn = ori.get("TR")
        if turn is not None and not -360.0 <= turn <= 360.0:
            self.d.error("GC_ORIENT_BAD_TURN", f"TR{turn:g}: the turn must be within -360 to 360 deg", src)
            return None
        if not vec:
            if self.tool is None:
                self.d.error("GC_ORIENT_NO_AXIS", f"TR{turn:g} turns the tool axis, but no TX TY TZ tool axis is set yet", src)
                return None
            return ToolAxis(self.tool.axis, turn, src)
        v = (ori["TX"], ori["TY"], ori["TZ"])
        length = math.sqrt(sum(c * c for c in v))
        if abs(length - 1.0) > UNIT_TOLERANCE:
            self.d.error(
                "GC_ORIENT_NOT_UNIT",
                f"tool axis TX{v[0]:g} TY{v[1]:g} TZ{v[2]:g} has length {length:.4f}; it must be a unit vector "
                f"(within {UNIT_TOLERANCE:g})",
                src,
            )
            return None
        return ToolAxis(unit(v), turn, src)

    def _target(self, axes: dict[str, float], src: SourceRef) -> Vec3 | None:
        """End point in mm, or None after reporting why it can't be known."""
        if not self.absolute:
            self.d.error("GC_NO_DISTANCE_MODE", "distance mode unknown: add G90 before the first move", src)
            return None
        scale = self._scale(src)
        if scale is None:
            return None

        target: list[float] = []
        for i, letter in enumerate("XYZ"):
            if letter in axes:
                target.append(axes[letter] * scale)
            elif self.pos[i] is None:
                self.d.error(
                    "GC_UNKNOWN_START",
                    f"{letter} position is unknown: the first move must give X, Y and Z",
                    src,
                )
                return None
            else:
                target.append(self.pos[i])  # type: ignore[arg-type]
        return (target[0], target[1], target[2])

    def _feed_stale(self, src: SourceRef) -> bool:
        """Controllers differ on whether F is rescaled when G20/G21 changes, so
        after a units change the feed must be restated before the next feed move."""
        if self.feed_units is not None and self.feed_units != self.units:
            self.d.error(
                "GC_FEED_UNITS_CHANGED",
                f"units changed since F was given (F was in {self.feed_units}, now {self.units}); restate F",
                src,
            )
            return True
        return False

    def _move(self, axes: dict[str, float], src: SourceRef, tool: ToolAxis | None = None) -> None:
        """A G0/G1 to `axes` (missing ones modal). `tool`: a new orientation set on this line
        (it becomes modal only if the move is accepted)."""
        if self.motion is None:
            self.d.error("GC_NO_MOTION_MODE", "axis words without an active G0/G1/G2/G3", src)
            return
        end = self._target(axes, src)
        if end is None:
            return
        start: Vec3 | None = None if None in self.pos else (self.pos[0], self.pos[1], self.pos[2])  # type: ignore[assignment]

        if self.motion == 0:
            if self.deposit:
                self.d.error(
                    "GC_RAPID_WHILE_DEPOSITING",
                    "G0 rapid while deposition is ON: the arc is never on during travel. "
                    "End the bead with the stop marker first",
                    src,
                )
                return
            kind, feed = MoveKind.RAPID, None
        else:
            if self.feed is None:
                self.d.error("GC_NO_FEED", "G1 without a feed rate (no F seen yet)", src)
                return
            if self._feed_stale(src):
                return
            kind, feed = MoveKind.LINEAR, self.feed

        if not self._room(1, src):
            return
        new_tool = tool if tool is not None else self.tool
        move = Move(kind, start, end, feed, self.deposit, self.bead if self.deposit else None, src, tool=new_tool)
        if start is not None and move.length < 1e-9:
            if tool is None or tool == self.tool:
                self.d.warning("GC_ZERO_LENGTH", "move has zero length (kept, emitted as-is)", src)
            elif self.deposit:
                self.d.warning(
                    "GC_REORIENT_IN_PLACE",
                    "the torch turns on the spot while deposition is ON: metal piles up there for as long as the turn takes",
                    src,
                )
        self.items.append(move)
        self.tool = new_tool
        self.pos = list(end)
        if self.deposit:
            self.bead_moves += 1

    def _arc(self, axes: dict[str, float], centre: dict[str, float], src: SourceRef) -> None:
        g = self.motion
        end = self._target(axes, src)
        if end is None:
            return
        problems = []
        if not centre:
            problems.append(("GC_ARC_NO_CENTER", f"G{g} without I or J: the arc centre is missing (only I/J centres are supported)"))
        if self.plane is None:
            problems.append(("GC_ARC_NO_PLANE", f"G{g} before a plane is selected: add G17 (XY) before the first arc"))
        if None in self.pos:
            problems.append(("GC_UNKNOWN_START", f"G{g} needs a known start point: position the torch with G0/G1 first"))
        if self.feed is None:
            problems.append(("GC_NO_FEED", f"G{g} without a feed rate (no F seen yet)"))
        for code, msg in problems:
            self.d.error(code, msg, src)
        if problems or self._feed_stale(src):
            return

        # Units are known (_target succeeded) and the start point is complete.
        scale = _INCH if self.units == "in" else 1.0
        start: Vec3 = (self.pos[0], self.pos[1], self.pos[2])  # type: ignore[assignment]
        cx, cy = start[0] + centre.get("I", 0.0) * scale, start[1] + centre.get("J", 0.0) * scale
        r0 = math.hypot(start[0] - cx, start[1] - cy)
        r1 = math.hypot(end[0] - cx, end[1] - cy)
        if r0 < _SAME_POINT_MM:
            self.d.error("GC_ARC_ZERO_RADIUS", "arc centre (I/J) is on the start point: the radius is zero", src)
            return
        limit = max(0.01, 1e-6 * max(r0, r1))
        if abs(r0 - r1) > limit:
            self.d.error(
                "GC_ARC_RADIUS_MISMATCH",
                f"start radius {r0:.4f} mm and end radius {r1:.4f} mm differ by {abs(r0 - r1):.4f} mm "
                f"(limit {limit:g} mm): the centre or the end point is wrong",
                src,
            )
            return

        a0 = math.atan2(start[1] - cy, start[0] - cx)
        a1 = math.atan2(end[1] - cy, end[0] - cx)
        gap = math.hypot(end[0] - start[0], end[1] - start[1])
        full = gap < 1e-9  # same programmed point (tiny float noise only)
        if not full and gap < _ARC_AMBIGUOUS_END_MM:
            self.d.error(
                "GC_ARC_AMBIGUOUS_END",
                f"arc ends {gap * 1000:.2f} um from its start: it could mean a full circle or almost nothing. "
                "Program the end point exactly on the start (full circle) or clearly away from it",
                src,
            )
            return
        if g == 3:  # counter-clockwise seen from +Z
            sweep = 2 * math.pi if full else (a1 - a0) % (2 * math.pi)
        else:  # G2, clockwise
            sweep = -(2 * math.pi if full else (a0 - a1) % (2 * math.pi))

        # Helical Z and the (tolerated) radius difference are interpolated linearly.
        n = arc_piece_count(max(r0, r1), sweep, self.chord_tol_mm)
        if n > ARC_MAX_PIECES:
            self.d.error(
                "GC_ARC_TOO_MANY_PIECES",
                f"arc of radius {max(r0, r1):.3f} mm would need more than {ARC_MAX_PIECES} pieces at "
                f"[gcode] arc_chord_tolerance_mm={self.chord_tol_mm:g}",
                src,
            )
            return
        if not self._room(n, src):
            return
        prev = start
        for k in range(1, n + 1):
            if k == n:
                p = end  # exactly the programmed end point
            else:
                t = k / n
                ang, r = a0 + sweep * t, r0 + (r1 - r0) * t
                p = (cx + r * math.cos(ang), cy + r * math.sin(ang), start[2] + (end[2] - start[2]) * t)
            self.items.append(
                Move(MoveKind.ARC, prev, p, self.feed, self.deposit, self.bead if self.deposit else None, src, tool=self.tool)
            )
            prev = p
        self.pos = list(end)
        if self.deposit:
            self.bead_moves += n

    def _dwell(self, p_word: Word | None, src: SourceRef) -> None:
        if p_word is None:
            self.d.error("GC_DWELL_NO_P", "G4 without P: the dwell time is missing", src)
            return
        problems = []
        if p_word.value <= 0:
            problems.append(("GC_DWELL_BAD_P", f"dwell time must be > 0, got '{p_word.raw}'"))
        if self.deposit:
            problems.append(
                (
                    "GC_DWELL_WHILE_DEPOSITING",
                    "G4 dwell while deposition is ON: process timing at the arc is not designed yet. "
                    "End the bead with the stop marker first",
                )
            )
        if self.dwell_p_units == "unknown":
            problems.append(
                (
                    "GC_DWELL_UNITS",
                    "G4 P units (seconds or milliseconds) depend on the NX post: "
                    'set [gcode] dwell_p_units = "s" or "ms" in config',
                )
            )
        for code, msg in problems:
            self.d.error(code, msg, src)
        if problems:
            return
        seconds = p_word.value / 1000.0 if self.dwell_p_units == "ms" else p_word.value
        if seconds < _DWELL_MIN_S:
            self.d.error(
                "GC_DWELL_BAD_P",
                f"'{p_word.raw}' is {seconds:g} s, shorter than {_DWELL_MIN_S:g} s; check [gcode] dwell_p_units",
                src,
            )
            return
        if seconds > _DWELL_WARN_S:
            self.d.warning(
                "GC_DWELL_LONG", f"'{p_word.raw}' is a {seconds:g} s dwell; check [gcode] dwell_p_units", src
            )
        self.items.append(DwellEvent(seconds, src))

    def _marker(self, which: str, src: SourceRef) -> None:
        if which == "on":
            if self.deposit:
                self.d.error("GC_DEPOSIT_ALREADY_ON", "deposition start marker while deposition is already ON", src)
                return
            if None in self.pos:
                self.d.error("GC_DEPOSIT_NO_POSITION", "deposition start before the torch position is known", src)
                return
            self.deposit = True
            self.bead += 1
            self.bead_moves = 0
            self.items.append(DepositEvent(EventKind.DEPOSIT_ON, self.bead, src))
        else:
            if not self.deposit:
                self.d.error("GC_DEPOSIT_NOT_ON", "deposition stop marker while deposition is OFF", src)
                return
            if self.bead_moves == 0:
                self.d.error("GC_EMPTY_BEAD", "deposition stop with no welded move since the start marker", src)
            self.deposit = False
            self.items.append(DepositEvent(EventKind.DEPOSIT_OFF, self.bead, src))

    def finish(self) -> None:
        if self.stopped:
            return  # GC_TOO_MANY_MOVES already says the file was not read to its end
        if self.deposit:
            self.d.error("GC_DEPOSIT_LEFT_ON", "file ends with deposition still ON (missing stop marker)", self.last_source)
        if not any(isinstance(i, Move) for i in self.items):
            self.d.error("GC_NO_MOTION", "file contains no motion")


def _assign_layers(items: list[Item], diags: Diagnostics) -> tuple[list[Item], list[Layer]]:
    """Group beads into layers by the Z of their first deposit point (planar v1)."""
    bead_moves: dict[int, list[Move]] = {}
    bead_source: dict[int, SourceRef] = {}
    for i in items:
        if isinstance(i, Move) and i.deposit and i.bead is not None:
            bead_moves.setdefault(i.bead, []).append(i)
        elif isinstance(i, DepositEvent) and i.kind is EventKind.DEPOSIT_ON:
            bead_source[i.bead] = i.source

    bead_z: dict[int, float] = {}
    for bead, moves in bead_moves.items():
        weld = sum(m.length for m in moves)
        if weld < SHORT_BEAD_WARN_MM:
            diags.warning(
                "GC_SHORT_BEAD",
                f"bead {bead} welds only {weld:.3f} mm (< {SHORT_BEAD_WARN_MM:g} mm); check the path",
                bead_source.get(bead, moves[0].source),
            )
        first = moves[0].start or moves[0].end
        bead_z[bead] = first[2]
        zs = [p[2] for m in moves for p in (m.start, m.end) if p is not None]
        if max(zs) - min(zs) > LAYER_Z_TOL_MM:
            diags.warning(
                "GC_NON_PLANAR_BEAD",
                f"non-planar bead: bead {bead} deposit Z varies by {max(zs) - min(zs):.3f} mm; planar v1 "
                f"assigns it to the layer of its first point (Z={first[2]:.3f})",
                bead_source.get(bead, moves[0].source),
            )

    groups: list[tuple[float, list[int]]] = []
    for bead in sorted(bead_z, key=lambda b: (bead_z[b], b)):
        if groups and bead_z[bead] - groups[-1][0] <= LAYER_Z_TOL_MM:
            groups[-1][1].append(bead)
        else:
            groups.append((bead_z[bead], [bead]))
    layer_of = {b: idx for idx, (_, beads) in enumerate(groups) for b in beads}

    layers = [
        Layer(
            index=idx,
            z=z,
            beads=tuple(sorted(beads)),
            move_count=sum(len(bead_moves[b]) for b in beads),
            weld_length_mm=sum(m.length for b in beads for m in bead_moves[b]),
        )
        for idx, (z, beads) in enumerate(groups)
    ]
    items = [
        replace(i, layer=layer_of[i.bead]) if isinstance(i, Move) and i.deposit and i.bead is not None else i
        for i in items
    ]
    return items, layers


def build_toolpath(
    text: str,
    markers: Markers | None,
    assume_mm: bool = False,
    *,
    arc_chord_tolerance_mm: float = DEFAULT_ARC_CHORD_TOLERANCE_MM,
    dwell_p_units: str = "unknown",
    partial: bool = False,
) -> Toolpath:
    """Parse G-code text into a toolpath.

    Raises ConversionError on any error, unless partial=True: then the errors are
    in Toolpath.diagnostics and the toolpath holds every move that could be
    interpreted (bad blocks are skipped). A partial toolpath is for display only.
    markers=None means no deposition markers are configured: every M-code other
    than M2/M30 is then an error and nothing is deposited.
    """
    diags = Diagnostics()
    interp = _Interpreter(markers, assume_mm, arc_chord_tolerance_mm, dwell_p_units, diags)
    for b in iter_blocks(text, diags):
        interp.block(b)
        if interp.stopped:
            break
    interp.finish()
    items, layers = _assign_layers(interp.items, diags)
    if not partial:
        diags.raise_if_errors("gcode")
    return Toolpath(items=items, diagnostics=list(diags.items), layers=layers)


def build_toolpath_for(text: str, cfg: CellConfig | None, partial: bool = False) -> Toolpath:
    """build_toolpath with the [markers] and [gcode] settings of a config.
    Without a config, or with [markers] unknown, no deposition markers are known."""
    if cfg is None:
        return build_toolpath(text, None, partial=partial)
    markers = cfg.markers() if cfg.section("markers").usable else None
    return build_toolpath(
        text,
        markers,
        cfg.assume_mm_if_no_units,
        arc_chord_tolerance_mm=cfg.arc_chord_tolerance_mm,
        dwell_p_units=cfg.dwell_p_units,
        partial=partial,
    )
