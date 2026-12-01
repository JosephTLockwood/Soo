"""Cell / process configuration.

Every machine value lives here, never in code. Each section carries a status:

  unknown   - no value yet. Mock export refuses to use it; production is blocked.
  mock      - example value for preview/simulation only. Labelled MOCK in the KRL.
  verified  - measured/confirmed on the real cell. Requires verified_by + verified_on.

Production export requires every section in PRODUCTION_SECTIONS to be verified.
"""

from __future__ import annotations

import datetime as dt
import hashlib
import math
import re
import tomllib
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Any

from . import robots
from .diagnostics import Diagnostic, Diagnostics
from .frames import Frame


class Status(str, Enum):
    UNKNOWN = "unknown"
    MOCK = "mock"
    VERIFIED = "verified"


# Sections that must be verified before production export can even be considered.
PRODUCTION_SECTIONS = (
    "markers",
    "tool",
    "load",
    "base",
    "work_frame",
    "orientation",
    "home",
    "speeds",
    "limits",
    "weld",
    "robot",
    "cell",
    "process",
    "deposition",
)

_FRAME_KEYS = ("x", "y", "z", "a", "b", "c")
_TORCH_AXES = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")

# Defaults for the non-machine settings sections when a key is absent.
DEFAULT_ARC_CHORD_TOLERANCE_MM = 0.05
ARC_CHORD_TOLERANCE_RANGE_MM = (0.001, 5.0)
DEFAULT_MAX_MOTIONS_PER_MODULE = 5000
DWELL_P_UNITS = ("unknown", "s", "ms")  # G4 P units depend on the NX post
_GCODE_KEYS = ("assume_mm_if_no_units", "arc_chord_tolerance_mm", "dwell_p_units")
_KRL_KEYS = ("max_motions_per_module", "bead_motion", "part_halt", "home_at_start", "home_at_end")
BEAD_MOTIONS = ("lin", "spline")
# [process] weld parameters (all optional): key -> (lowest, highest, unit). Plausibility bounds, not
# machine values: a number outside them is a typo or a unit mistake (wire feed typed in mm/min, ...).
WELD_PARAMETER_RANGES: dict[str, tuple[float, float, str]] = {
    "wire_diameter_mm": (0.1, 5.0, "mm"),
    "wire_feed_m_min": (0.1, 40.0, "m/min"),
    "current_a": (1.0, 1000.0, "A"),
    "voltage_v": (1.0, 100.0, "V"),
    "gas_flow_l_min": (0.1, 50.0, "l/min"),
}
WELD_JOB_RANGE = (1, 9999)
WELD_GAS_TEXT_MAX = 60

# [robot] defaults for check settings (not machine values).
DEFAULT_WRIST_SINGULARITY_DEG = 1.0  # |A5| below this is an error
DEFAULT_WRIST_WARNING_DEG = 5.0  # |A5| below this is a warning
DEFAULT_COLLISION_MARGIN_MM = 10.0
DEFAULT_AS_BUILT_CLEARANCE_MM = 2.0
ROBOT_DIM_KEYS = ("d1", "a1", "a2", "a3", "d4", "d6")
ROBOT_LINKS = ("base", "upper_arm", "forearm", "wrist", "torch")
# [tool] frame and torch_capsules are in KUKA's $FLANGE frame by default (Z out of the flange;
# at mechanical zero X points down, Y left): the numbers as read off the smartPAD.
FLANGE_CONVENTIONS = ("kuka", "x_out")
# [tool] torch_capsules: collision capsules of the torch in the FLANGE frame (mm).
MAX_TORCH_CAPSULES = 8
TORCH_CAPSULE_MAX_RADIUS_MM = 300.0
TORCH_CAPSULE_MAX_REACH_MM = 2000.0  # every capsule end within this distance of the flange
# [robot] forearm_capsules: the forearm (links 3 + 4) as capsules in the FOREARM frame (mm): origin
# the A3 axis centre, +X along the forearm towards the wrist, +Z towards the A4 axis offset (a3),
# +Y along the A3 axis. Instead of one capsule A3 -> wrist centre of radius link_radius_mm.forearm.
MAX_FOREARM_CAPSULES = 4
FOREARM_CAPSULE_MAX_RADIUS_MM = 500.0
FOREARM_CAPSULE_MAX_REACH_MM = 3000.0


@dataclass(frozen=True)
class Section:
    name: str
    status: Status
    values: dict[str, Any]
    verified_by: str | None = None
    verified_on: str | None = None
    note: str = ""

    @property
    def usable(self) -> bool:
        return self.status is not Status.UNKNOWN


@dataclass(frozen=True)
class Markers:
    deposit_on: tuple[str, float]
    deposit_off: tuple[str, float]


@dataclass(frozen=True)
class Speeds:
    weld_min_m_s: float
    weld_max_m_s: float
    travel_m_s: float
    travel_max_m_s: float
    # % of the axis speeds for joint moves: a regrip (the arm changing posture between beads) and
    # the move to the first point's posture. None: not given; a program that needs a regrip cannot
    # be exported, and the first point's posture is not set.
    regrip_axis_percent: float | None = None


@dataclass(frozen=True)
class Limits:
    """Allowed volume for programmed points, in work-frame (G-code) coordinates, mm."""

    min_xyz: tuple[float, float, float]
    max_xyz: tuple[float, float, float]


@dataclass(frozen=True)
class RobotDims:
    """KUKA offset arm + spherical wrist, mm (see robot.py for the geometry)."""

    d1: float  # A2 axis height above ROBROOT
    a1: float  # A2 axis offset forward of the A1 axis
    a2: float  # A2 axis -> A3 axis (upper arm)
    a3: float  # A4 axis offset from the A3 axis, perpendicular to the forearm (+ = up at HOME)
    d4: float  # A3 axis -> wrist centre, along the forearm
    d6: float  # wrist centre -> flange face


@dataclass(frozen=True)
class RobotModel:
    name: str
    status: Status
    source: str
    dims: RobotDims
    joint_limits_deg: tuple[tuple[float, float], ...]  # A1..A6 (min, max)
    max_speed_deg_s: tuple[float, ...] | None  # None: joint speed check not run
    home_joints: tuple[float, ...] | None
    wrist_singularity_deg: float
    wrist_warning_deg: float
    link_radius_mm: dict[str, float]  # links not given are checked as centre lines (radius 0)
    collision_margin_mm: float
    catalog_id: str | None = None  # robot library entry the values were taken from (robots/catalog.json)
    # Forearm capsules in the forearm frame (see FOREARM_CAPSULE_*), or None: one capsule A3 -> wrist
    forearm_capsules: tuple["TorchCapsule", ...] | None = None


@dataclass(frozen=True)
class TorchCapsule:
    """Collision capsule of the torch: segment a -> b in the FLANGE frame (mm), radius (mm)."""

    name: str
    a: tuple[float, float, float]
    b: tuple[float, float, float]
    radius: float


@dataclass(frozen=True)
class CellBox:
    """Axis-aligned box in ROBROOT (= WORLD, assumed) coordinates, mm."""

    name: str
    min_xyz: tuple[float, float, float]
    max_xyz: tuple[float, float, float]


@dataclass(frozen=True)
class ProcessGeometry:
    """Bead cross-section for the as-built collision check (mm)."""

    bead_width_mm: float
    bead_height_mm: float
    clearance_mm: float


@dataclass(frozen=True)
class WeldParameters:
    """[process] weld parameters, each None when not given. Soo records them in the KRL header and
    checks the wire fed against the bead size; none of them is sent to the power source."""

    wire_diameter_mm: float | None = None
    wire_feed_m_min: float | None = None
    current_a: float | None = None
    voltage_v: float | None = None
    job_number: int | None = None
    shielding_gas: str | None = None
    gas_flow_l_min: float | None = None

    def wire_mm3_per_min(self) -> float | None:
        """Volume of wire fed per minute (mm^3), or None without the wire's diameter and feed."""
        if self.wire_diameter_mm is None or self.wire_feed_m_min is None:
            return None
        return math.pi * self.wire_diameter_mm**2 / 4.0 * self.wire_feed_m_min * 1000.0

    def summary(self) -> str:
        """The given values in one line, '' when there are none."""
        parts = []
        if self.wire_diameter_mm is not None:
            parts.append(f"wire {self.wire_diameter_mm:g} mm")
        if self.wire_feed_m_min is not None:
            parts.append(f"wire feed {self.wire_feed_m_min:g} m/min")
        if self.current_a is not None:
            parts.append(f"{self.current_a:g} A")
        if self.voltage_v is not None:
            parts.append(f"{self.voltage_v:g} V")
        if self.job_number is not None:
            parts.append(f"job {self.job_number}")
        if self.shielding_gas is not None:
            parts.append(f"gas {self.shielding_gas}")
        if self.gas_flow_l_min is not None:
            parts.append(f"gas flow {self.gas_flow_l_min:g} l/min")
        return ", ".join(parts)


WELD_POSITIONS = ("flat", "horizontal", "vertical_up", "overhead")


@dataclass(frozen=True)
class Deposition:
    """[deposition]: what the weld procedure allows the torch and the bead to do (degrees).

    max_tilt_deg: torch axis from vertical, at most. lead_lag_deg: along the travel
    direction, + = push (lead, the wire points ahead), - = drag (lag). overhang_limit_deg:
    per weld position, the steepest overhang (growth direction from vertical) a bead may
    be deposited at."""

    max_tilt_deg: float
    lead_lag_deg: float
    overhang_limit_deg: dict[str, float]
    status: Status


@dataclass
class CellConfig:
    path: Path | None
    raw_text: str
    sections: dict[str, Section] = field(default_factory=dict)
    assume_mm_if_no_units: bool = False
    arc_chord_tolerance_mm: float = DEFAULT_ARC_CHORD_TOLERANCE_MM
    dwell_p_units: str = "unknown"
    max_motions_per_module: int = DEFAULT_MAX_MOTIONS_PER_MODULE
    # How the welding moves of a bead are written: "lin" (exact-stop LINs) or "spline" (one CP
    # spline block of SLIN segments per bead; KSS 8.x syntax NOT yet confirmed on the controller).
    bead_motion: str = "lin"
    # A split program's part modules each stop at a HALT before they move (one Start press per part).
    part_halt: bool = True
    # The program moves to [home] before the first point / after the last one (robot.home_moves:
    # written only where the way between HOME and the path passes the robot check). Off by default.
    home_at_start: bool = False
    home_at_end: bool = False
    data: dict[str, Any] = field(default_factory=dict)  # the parsed TOML, as read
    # config warnings that don't stop it loading, e.g. a robot / torch / cell pack it names that is
    # not imported here (the stored values are used, without that pack's 3D model)
    warnings: list[Diagnostic] = field(default_factory=list)

    @property
    def sha256(self) -> str:
        return hashlib.sha256(self.raw_text.encode("utf-8")).hexdigest()

    def section(self, name: str) -> Section:
        return self.sections.get(name) or Section(name, Status.UNKNOWN, {})

    # Typed accessors. Callers must check `section(...).usable` first.
    def markers(self) -> Markers:
        v = self.section("markers").values
        return Markers(_parse_marker(v["deposit_on"]), _parse_marker(v["deposit_off"]))

    def frame(self, name: str) -> Frame:
        return Frame(**{k: float(self.section(name).values["frame"][k]) for k in _FRAME_KEYS})

    def orientation(self) -> Frame:
        v = self.section("orientation").values
        return Frame(a=float(v["a"]), b=float(v["b"]), c=float(v["c"]))

    def torch_axis(self) -> str:
        return self.section("tool").values["torch_axis"]

    def torch_capsules(self) -> tuple[TorchCapsule, ...] | None:
        """[tool] torch_capsules, or None (unknown [tool] or no capsules: centre-line torch)."""
        s = self.section("tool")
        if not s.usable or "torch_capsules" not in s.values:
            return None
        return tuple(
            TorchCapsule(c["name"], tuple(map(float, c["a"])), tuple(map(float, c["b"])), float(c["radius"]))  # type: ignore[arg-type]
            for c in s.values["torch_capsules"]
        )

    def flange_convention(self) -> str:
        """How [tool] frame and torch_capsules are expressed: "kuka" = KUKA's $FLANGE (Z out of the
        flange, as on the pendant; the default) or "x_out" = Soo's internal flange frame."""
        return self.section("tool").values.get("flange_convention", "kuka")

    def torch_model(self) -> str | None:
        """[tool] torch_model: the torch library entry (robots/torches.json) drawn in the viewer."""
        s = self.section("tool")
        return s.values.get("torch_model") if s.usable else None

    def speeds(self) -> Speeds:
        v = self.section("speeds").values
        pct = v.get("regrip_axis_percent")
        return Speeds(*(float(v[k]) for k in ("weld_min_m_s", "weld_max_m_s", "travel_m_s", "travel_max_m_s")),
                      None if pct is None else float(pct))

    def home_axes(self) -> tuple[float, ...] | None:
        """[home] axes A1..A6 in deg, or None: [home] unknown, or not all six given."""
        s = self.section("home")
        axes = s.values.get("axes") if s.usable else None
        if not isinstance(axes, dict) or any(f"a{i}" not in axes for i in range(1, 7)):
            return None
        return tuple(float(axes[f"a{i}"]) for i in range(1, 7))

    def limits(self) -> Limits:
        v = self.section("limits").values
        return Limits(tuple(map(float, v["work_volume_min"])), tuple(map(float, v["work_volume_max"])))

    def weld_interface(self) -> str:
        return self.section("weld").values.get("interface", "unknown")

    def robot(self) -> RobotModel:
        s = self.section("robot")
        v = s.values
        return RobotModel(
            name=v["name"],
            status=s.status,
            source=v["source"],
            dims=RobotDims(**{k: float(v["dims"][k]) for k in ROBOT_DIM_KEYS}),
            joint_limits_deg=tuple((float(lo), float(hi)) for lo, hi in v["joint_limits_deg"]),
            max_speed_deg_s=tuple(map(float, v["max_speed_deg_s"])) if "max_speed_deg_s" in v else None,
            home_joints=tuple(map(float, v["home_joints"])) if "home_joints" in v else None,
            wrist_singularity_deg=float(v.get("wrist_singularity_deg", DEFAULT_WRIST_SINGULARITY_DEG)),
            wrist_warning_deg=float(v.get("wrist_warning_deg", DEFAULT_WRIST_WARNING_DEG)),
            link_radius_mm={k: float(r) for k, r in v.get("link_radius_mm", {}).items()},
            collision_margin_mm=float(v.get("collision_margin_mm", DEFAULT_COLLISION_MARGIN_MM)),
            catalog_id=v.get("catalog_id"),
            forearm_capsules=tuple(
                TorchCapsule(c["name"], tuple(map(float, c["a"])), tuple(map(float, c["b"])), float(c["radius"]))  # type: ignore[arg-type]
                for c in v["forearm_capsules"]
            ) if "forearm_capsules" in v else None,
        )

    def process(self) -> ProcessGeometry:
        v = self.section("process").values
        return ProcessGeometry(
            float(v["bead_width_mm"]),
            float(v["bead_height_mm"]),
            float(v.get("clearance_mm", DEFAULT_AS_BUILT_CLEARANCE_MM)),
        )

    def weld_parameters(self) -> WeldParameters:
        """The weld parameters given in [process]; all None while the section is unknown."""
        s = self.section("process")
        if not s.usable:
            return WeldParameters()
        v = s.values
        num = {k: None if v.get(k) is None else float(v[k]) for k in WELD_PARAMETER_RANGES}
        return WeldParameters(job_number=v.get("job_number"), shielding_gas=v.get("shielding_gas"), **num)

    def deposition(self) -> Deposition:
        s = self.section("deposition")
        v = s.values
        return Deposition(float(v["max_tilt_deg"]), float(v["lead_lag_deg"]),
                          {k: float(v["overhang_limit_deg"][k]) for k in WELD_POSITIONS}, s.status)

    def cell_pack(self) -> str | None:
        """[cell] pack_id: the imported cell pack the boxes came from (its mesh is drawn)."""
        s = self.section("cell")
        return s.values.get("pack_id") if s.usable else None

    def cell_boxes(self) -> list[CellBox]:
        return [
            CellBox(b["name"], tuple(map(float, b["min"])), tuple(map(float, b["max"])))  # type: ignore[arg-type]
            for b in self.section("cell").values["boxes"]
        ]


_MARKER_RE = re.compile(r"M(\d{1,4})", re.ASCII)
# M-codes with a standard meaning on common controllers; never usable as markers.
RESERVED_M_CODES = frozenset({0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 30, 98, 99})
_HOME_AXES = tuple(f"a{i}" for i in range(1, 7)) + tuple(f"e{i}" for i in range(1, 7))


def _parse_marker(text: object) -> tuple[str, float]:
    m = _MARKER_RE.fullmatch(text.strip().upper()) if isinstance(text, str) else None
    if m is None:
        raise ValueError(f"marker {text!r} must be an M-code with an integer number, e.g. 'M100'")
    return "M", float(int(m.group(1)))


def _is_num(x: object) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _is_date(x: object) -> bool:
    if isinstance(x, dt.date):  # TOML date or datetime
        return True
    if not isinstance(x, str):
        return False
    try:
        dt.date.fromisoformat(x)  # the whole string: "2026-10-22", nothing after it
        return len(x) == 10
    except ValueError:
        return False


# Plausibility bounds. These are not machine values: a number outside them is a typo or a unit
# mistake (and would not even fit KRL's REAL with 0.001 resolution), so it is an error.
MAX_POSITION_MM = 100_000.0  # frame X/Y/Z, work volume, cell boxes: 100 m
MAX_ANGLE_DEG = 360.0  # frame and orientation A/B/C
MAX_ROBOT_DIM_MM = 20_000.0
# $VEL.CP is in m/s; a value above this is almost certainly mm/s or mm/min typed by mistake.
SPEED_WARN_M_S = 3.0


# Keys each section must provide when its status is not 'unknown'.
_REQUIRED_KEYS: dict[str, tuple[str, ...]] = {
    "markers": ("deposit_on", "deposit_off"),
    "tool": ("frame", "torch_axis"),
    "load": ("mass_kg", "cog", "inertia"),
    "base": ("frame",),
    "work_frame": ("frame",),
    "orientation": ("a", "b", "c"),
    "home": ("axes",),
    "speeds": ("weld_min_m_s", "weld_max_m_s", "travel_m_s", "travel_max_m_s"),
    "limits": ("work_volume_min", "work_volume_max"),
    "weld": ("interface",),
    "robot": ("name", "source", "dims", "joint_limits_deg"),
    "cell": ("boxes",),
    "process": ("bead_width_mm", "bead_height_mm"),
    "deposition": ("max_tilt_deg", "lead_lag_deg", "overhang_limit_deg"),
}
# Sections that reject keys they don't know (a typo in an optional key would
# otherwise silently switch a check off).
_OPTIONAL_KEYS: dict[str, tuple[str, ...]] = {
    "tool": ("torch_model", "torch_capsules", "flange_convention"),
    "robot": (
        "max_speed_deg_s",
        "home_joints",
        "wrist_singularity_deg",
        "wrist_warning_deg",
        "link_radius_mm",
        "collision_margin_mm",
        "catalog_id",
        "forearm_capsules",
    ),
    "cell": ("pack_id",),
    "process": ("clearance_mm", *WELD_PARAMETER_RANGES, "job_number", "shielding_gas"),
    "speeds": ("regrip_axis_percent",),
}


def read_config_text(path: Path | str) -> str:
    """A config file's text exactly as stored (line endings kept, so the sha256 written into the
    KRL header matches the file), minus a UTF-8 byte order mark (Notepad writes one). Raises
    ConversionError(stage='config') if it is not UTF-8 text."""
    data = Path(path).read_bytes()
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError as exc:
        d = Diagnostics()
        hint = " (it looks like UTF-16: save it as UTF-8)" if data[:2] in (b"\xff\xfe", b"\xfe\xff") else ""
        d.error("CFG_ENCODING", f"config is not UTF-8 text (byte {exc.start}){hint}")
        d.raise_if_errors("config")
        raise  # unreachable


def write_config_text(path: Path | str, text: str) -> None:
    """Write a config byte for byte (no newline translation, so its sha256 is the one Soo used),
    via a temporary file, so a failed write never leaves a half-written config behind."""
    path = Path(path)
    tmp = path.with_name(f".{path.name}.tmp")
    try:
        tmp.write_bytes(text.encode("utf-8"))
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


def load_config(path: Path | str, diags: Diagnostics | None = None) -> CellConfig:
    path = Path(path)
    return parse_config(read_config_text(path), path, diags)


def parse_config(text: str, path: Path | None = None, diags: Diagnostics | None = None) -> CellConfig:
    """Parse and validate a config. Raises ConversionError(stage='config') on any error."""
    diags = diags or Diagnostics()
    try:
        data = tomllib.loads(text)
    except tomllib.TOMLDecodeError as exc:
        diags.error("CFG_TOML", f"config is not valid TOML: {exc}")
        diags.raise_if_errors("config")
        raise  # unreachable

    cfg = CellConfig(path=path, raw_text=text, data=data)
    _settings(cfg, data, diags)

    known = set(_REQUIRED_KEYS) | {"config", "gcode", "krl"}
    for name in data:
        if name not in known:
            diags.error("CFG_UNKNOWN_SECTION", f"unknown config section [{name}]")

    for name, keys in _REQUIRED_KEYS.items():
        raw = data.get(name)
        if raw is None:
            cfg.sections[name] = Section(name, Status.UNKNOWN, {})
            continue
        if not isinstance(raw, dict):
            diags.error("CFG_VALUE", f"[{name}] must be a table")
            continue
        status_text = str(raw.get("status", "")).lower()
        try:
            status = Status(status_text)
        except ValueError:
            diags.error("CFG_STATUS", f"[{name}] status must be one of unknown/mock/verified, got '{status_text}'")
            continue
        values = {k: v for k, v in raw.items() if k not in ("status", "verified_by", "verified_on", "note")}
        meta_ok = True
        for key in ("note", "verified_by"):
            if key in raw and not isinstance(raw[key], str):
                diags.error("CFG_VALUE", f"[{name}] {key} must be text, got {type(raw[key]).__name__}")
                meta_ok = False
        if "verified_on" in raw and not _is_date(raw["verified_on"]):
            diags.error("CFG_VALUE", f"[{name}] verified_on must be a date (YYYY-MM-DD), got {raw['verified_on']!r}")
            meta_ok = False
        if not meta_ok:
            continue
        section = Section(
            name,
            status,
            values,
            verified_by=raw.get("verified_by"),
            verified_on=str(raw["verified_on"])[:10] if "verified_on" in raw else None,
            note=raw.get("note", ""),
        )
        if status is Status.VERIFIED and not (section.verified_by and section.verified_on):
            diags.error("CFG_VERIFIED_UNSIGNED", f"[{name}] is 'verified' but lacks verified_by / verified_on")
        if status is not Status.UNKNOWN:
            missing = [k for k in keys if k not in values]
            if missing:
                diags.error("CFG_MISSING", f"[{name}] status '{status.value}' but missing: {', '.join(missing)}")
                continue
            _validate_section(section, diags)
        cfg.sections[name] = section

    diags.raise_if_errors("config")
    cfg.warnings = diags.warnings
    return cfg


def _settings(cfg: CellConfig, data: dict[str, Any], diags: Diagnostics) -> None:
    """[gcode] and [krl]: converter settings, not machine values. Absent keys keep their defaults."""
    tables: dict[str, dict[str, Any]] = {}
    for name, keys in (("gcode", _GCODE_KEYS), ("krl", _KRL_KEYS)):
        table = data.get(name, {})
        if not isinstance(table, dict):
            diags.error("CFG_VALUE", f"[{name}] must be a table")
            table = {}
        for k in table:
            if k not in keys:
                diags.error("CFG_UNKNOWN_KEY", f"unknown key '{k}' in [{name}] (known: {', '.join(keys)})")
        tables[name] = table
    gcode, krl = tables["gcode"], tables["krl"]

    v = gcode.get("assume_mm_if_no_units", False)
    if isinstance(v, bool):
        cfg.assume_mm_if_no_units = v
    else:
        diags.error("CFG_VALUE", "[gcode] assume_mm_if_no_units must be true or false")

    v = gcode.get("arc_chord_tolerance_mm", DEFAULT_ARC_CHORD_TOLERANCE_MM)
    lo, hi = ARC_CHORD_TOLERANCE_RANGE_MM
    if _is_num(v) and lo <= v <= hi:
        cfg.arc_chord_tolerance_mm = float(v)
    else:
        diags.error("CFG_VALUE", f"[gcode] arc_chord_tolerance_mm must be a number from {lo:g} to {hi:g} mm, got {v!r}")

    v = gcode.get("dwell_p_units", "unknown")
    if v in DWELL_P_UNITS:
        cfg.dwell_p_units = v
    else:
        diags.error("CFG_VALUE", f"[gcode] dwell_p_units must be one of {', '.join(DWELL_P_UNITS)}, got {v!r}")

    v = krl.get("max_motions_per_module", DEFAULT_MAX_MOTIONS_PER_MODULE)
    if isinstance(v, int) and not isinstance(v, bool) and v >= 1:
        cfg.max_motions_per_module = v
    else:
        diags.error("CFG_VALUE", f"[krl] max_motions_per_module must be an integer >= 1, got {v!r}")
    v = krl.get("bead_motion", "lin")
    if v in BEAD_MOTIONS:
        cfg.bead_motion = v
    else:
        diags.error("CFG_VALUE", f"[krl] bead_motion must be one of {', '.join(BEAD_MOTIONS)}, got {v!r}")
    v = krl.get("part_halt", True)
    if isinstance(v, bool):
        cfg.part_halt = v
    else:
        diags.error("CFG_VALUE", "[krl] part_halt must be true or false")
    for key in ("home_at_start", "home_at_end"):
        v = krl.get(key, False)
        if isinstance(v, bool):
            setattr(cfg, key, v)
        else:
            diags.error("CFG_VALUE", f"[krl] {key} must be true or false")


def _validate_section(s: Section, diags: Diagnostics) -> None:
    """Types and ranges of a section's values. Every number must be finite: a NaN
    would silently disable a limit check or end up in the KRL."""
    v = s.values

    def bad(message: str, code: str = "CFG_VALUE") -> None:
        diags.error(code, f"[{s.name}] {message}")

    def missing_ref(key: str, what: str, effect: str) -> None:
        """A library id that isn't here (e.g. a removed pack, or a config from another PC): the
        config still loads with its stored values. Choosing an unknown id is refused by the app."""
        diags.warning(
            "CFG_UNKNOWN_REF",
            f"[{s.name}] {key} {v[key]!r} is not {what} on this computer: {effect}. "
            "Import its pack (docs/PACKS.md) to get it back.",
        )

    def numbers(d: object, keys: tuple[str, ...], what: str, code: str = "CFG_VALUE") -> bool:
        if not isinstance(d, dict) or set(d) != set(keys):
            bad(f"{what} needs exactly keys {','.join(keys)}", code)
            return False
        if not all(_is_num(d[k]) for k in keys):
            bad(f"{what} values must be finite numbers")
            return False
        return True

    def within(values: list, limit: float, what: str, unit: str) -> None:
        if any(abs(x) > limit for x in values):
            bad(f"{what} must be within +-{limit:g} {unit} (got {max(values, key=abs):g}): a typo or wrong units?")

    # Every section rejects keys it doesn't know: a typo in an optional key would silently switch
    # a check off, and an unknown key ("job = 3") would look like it does something.
    known = set(_REQUIRED_KEYS[s.name]) | set(_OPTIONAL_KEYS.get(s.name, ()))
    for k in v:
        if k not in known:
            bad(f"unknown key '{k}' (known: {', '.join(sorted(known))})", "CFG_UNKNOWN_KEY")

    if "frame" in v and numbers(v["frame"], _FRAME_KEYS, "frame", "CFG_FRAME"):
        within([v["frame"][k] for k in "xyz"], MAX_POSITION_MM, "frame x, y, z", "mm")
        within([v["frame"][k] for k in "abc"], MAX_ANGLE_DEG, "frame a, b, c", "deg")
    if s.name == "tool":
        if v["torch_axis"] not in _TORCH_AXES:
            bad(f"torch_axis must be one of {', '.join(_TORCH_AXES)}", "CFG_TORCH_AXIS")
        if v.get("flange_convention", "kuka") not in FLANGE_CONVENTIONS:
            bad(f"flange_convention must be one of {', '.join(FLANGE_CONVENTIONS)}", "CFG_TOOL_CONVENTION")
        _validate_torch(v, bad)
    if s.name == "markers":
        try:
            on, off = _parse_marker(v["deposit_on"]), _parse_marker(v["deposit_off"])
        except ValueError as exc:
            bad(str(exc), "CFG_MARKERS")
            return
        if on == off:
            bad("deposit_on and deposit_off must differ", "CFG_MARKERS")
        for m in (on, off):
            if int(m[1]) in RESERVED_M_CODES:
                bad(f"'M{m[1]:g}' collides with a standard M-code", "CFG_MARKERS")
    if s.name == "load":
        if not (_is_num(v["mass_kg"]) and v["mass_kg"] > 0):
            bad("mass_kg must be a finite number > 0")
        numbers(v["cog"], ("x", "y", "z"), "cog")
        numbers(v["inertia"], ("x", "y", "z"), "inertia")
    if s.name == "orientation":
        if not all(_is_num(v[k]) for k in ("a", "b", "c")):
            bad("a, b, c must be finite numbers (degrees)")
        else:
            within([v[k] for k in "abc"], MAX_ANGLE_DEG, "a, b, c", "deg")
    if s.name == "home":
        axes = v["axes"]
        if not isinstance(axes, dict) or not axes or not set(axes) <= set(_HOME_AXES):
            bad("axes must be a table with keys from a1..a6 (and e1..e6)")
        elif not all(_is_num(x) for x in axes.values()):
            bad("axes values must be finite numbers (degrees)")
        else:
            within(list(axes.values()), 720.0, "axes", "deg")
    if s.name == "speeds":
        pct = v.get("regrip_axis_percent")
        if pct is not None and not (_is_num(pct) and 1 <= pct <= 100):
            bad("regrip_axis_percent must be a number from 1 to 100 (% of the axis speeds)", "CFG_SPEEDS")
        sp = {k: v[k] for k in _REQUIRED_KEYS["speeds"]}
        if not all(_is_num(x) for x in sp.values()):
            bad("all speeds must be finite numbers (m/s)")
        elif any(x <= 0 for x in sp.values()):
            bad("all speeds must be > 0", "CFG_SPEEDS")
        else:
            if sp["weld_min_m_s"] > sp["weld_max_m_s"]:
                bad("weld_min_m_s > weld_max_m_s", "CFG_SPEEDS")
            if sp["travel_m_s"] > sp["travel_max_m_s"]:
                bad("travel_m_s > travel_max_m_s", "CFG_SPEEDS")
            fast = [k for k, x in sp.items() if x > SPEED_WARN_M_S]
            if fast:
                diags.warning(
                    "CFG_SPEED_HIGH",
                    f"[speeds] {', '.join(fast)} above {SPEED_WARN_M_S:g} m/s: these are $VEL.CP values in m/s "
                    "(F in the G-code is mm/min). Check the units",
                )
    if s.name == "limits":
        lo, hi = v["work_volume_min"], v["work_volume_max"]
        if not all(isinstance(x, list) and len(x) == 3 for x in (lo, hi)):
            bad("work_volume_min/max must be [x,y,z] with min < max", "CFG_LIMITS")
        elif not all(_is_num(x) for x in lo + hi):
            bad("work_volume_min/max values must be finite numbers")
        elif any(a >= b for a, b in zip(lo, hi)):
            bad("work_volume_min/max must be [x,y,z] with min < max", "CFG_LIMITS")
        else:
            within(lo + hi, MAX_POSITION_MM, "work_volume_min/max", "mm")
    if s.name == "robot":
        _validate_robot(v, bad, numbers)
        if isinstance(v.get("catalog_id"), str) and v["catalog_id"] not in robots.ids():
            missing_ref("catalog_id", "in the robot library", "its stored [robot] values are used, without a 3D model")
    if s.name == "tool" and isinstance(v.get("torch_model"), str) and v["torch_model"] not in robots.torch_ids():
        missing_ref("torch_model", "in the torch library", "the stored TCP and capsules are used, without the torch model")
    if s.name == "cell":
        if "pack_id" in v and not isinstance(v["pack_id"], str):
            bad("pack_id must be text (an imported cell pack id)")
        elif "pack_id" in v and v["pack_id"] not in robots.cell_pack_ids():
            missing_ref("pack_id", "an imported cell pack", "the stored boxes are used, without its display mesh")
        boxes = v["boxes"]
        if not isinstance(boxes, list):
            bad("boxes must be a list of {name, min, max} tables")
        else:
            for i, b in enumerate(boxes):
                if not isinstance(b, dict) or set(b) != {"name", "min", "max"} or not isinstance(b["name"], str):
                    bad(f"boxes[{i}] needs exactly name (text), min [x,y,z], max [x,y,z]")
                elif not all(isinstance(x, list) and len(x) == 3 and all(_is_num(c) for c in x) for x in (b["min"], b["max"])):
                    bad(f"boxes[{i}] ({b['name']}) min/max must be [x,y,z] finite numbers")
                elif any(lo >= hi for lo, hi in zip(b["min"], b["max"])):
                    bad(f"boxes[{i}] ({b['name']}) needs min < max on every axis")
                else:
                    within(b["min"] + b["max"], MAX_POSITION_MM, f"boxes[{i}] ({b['name']}) min/max", "mm")
    if s.name == "process":
        w, h = v["bead_width_mm"], v["bead_height_mm"]
        clearance = v.get("clearance_mm", DEFAULT_AS_BUILT_CLEARANCE_MM)
        if not (_is_num(w) and _is_num(h) and 0 < h <= w <= 100):
            bad("bead_width_mm and bead_height_mm must be numbers with 0 < height <= width <= 100")
        if not (_is_num(clearance) and 0 <= clearance <= 50):
            bad("clearance_mm must be a number from 0 to 50")
        for key, (lo, hi, unit) in WELD_PARAMETER_RANGES.items():
            if key in v and not (_is_num(v[key]) and lo <= v[key] <= hi):
                bad(f"{key} must be a number from {lo:g} to {hi:g} {unit}, got {v[key]!r}: a typo or wrong units?")
        job = v.get("job_number")
        if job is not None and not (isinstance(job, int) and not isinstance(job, bool)
                                    and WELD_JOB_RANGE[0] <= job <= WELD_JOB_RANGE[1]):
            bad(f"job_number must be a whole number from {WELD_JOB_RANGE[0]} to {WELD_JOB_RANGE[1]}, got {job!r}")
        gas = v.get("shielding_gas")
        if gas is not None and not (isinstance(gas, str) and 0 < len(gas.strip()) <= WELD_GAS_TEXT_MAX):
            bad(f"shielding_gas must be text of 1 to {WELD_GAS_TEXT_MAX} characters, e.g. the gas's name")
    if s.name == "deposition":
        tilt, lead, lim = v["max_tilt_deg"], v["lead_lag_deg"], v["overhang_limit_deg"]
        if not (_is_num(tilt) and 0 <= tilt <= 90):
            bad("max_tilt_deg must be a number from 0 to 90 (torch axis from vertical)")
        if not (_is_num(lead) and -45 <= lead <= 45):
            bad("lead_lag_deg must be a number from -45 (drag) to 45 (push)")
        if numbers(lim, WELD_POSITIONS, "overhang_limit_deg") and not all(0 <= lim[k] <= 90 for k in WELD_POSITIONS):
            bad("overhang_limit_deg values must be 0 to 90 (steepest overhang from vertical per weld position)")
    if s.name == "weld" and v["interface"] not in ("mock", "unknown"):
        bad(
            f"interface {v['interface']!r} is not implemented; only 'mock' exists until the "
            "KUKA-Fronius interface is decided",
            "CFG_WELD_INTERFACE",
        )


def _validate_torch(v: dict[str, Any], bad) -> None:
    if "torch_model" in v and not isinstance(v["torch_model"], str):
        bad("torch_model must be text (a torch library id)", "CFG_TORCH")
    if "torch_capsules" not in v:
        return
    _validate_capsules(v["torch_capsules"], "torch_capsules", MAX_TORCH_CAPSULES, TORCH_CAPSULE_MAX_REACH_MM,
                       TORCH_CAPSULE_MAX_RADIUS_MM, "flange frame", bad, "CFG_TORCH")


def _validate_capsules(caps, key: str, most: int, reach: float, max_radius: float, frame: str, bad,
                       code: str | None = None) -> None:
    extra = (code,) if code else ()
    if not (isinstance(caps, list) and 1 <= len(caps) <= most):
        bad(f"{key} must be a list of 1 to {most} {{name, a, b, radius}} tables", *extra)
        return
    names = set()
    for i, c in enumerate(caps):
        what = f"{key}[{i}]"
        if not isinstance(c, dict) or set(c) != {"name", "a", "b", "radius"}:
            bad(f"{what} needs exactly name (text), a [x,y,z], b [x,y,z], radius (mm)", *extra)
            continue
        if not isinstance(c["name"], str) or not c["name"].strip() or c["name"] in names:
            bad(f"{what} name must be non-empty text, unique", *extra)
        else:
            names.add(c["name"])
        if not all(isinstance(x, list) and len(x) == 3 and all(_is_num(q) for q in x) for x in (c["a"], c["b"])):
            bad(f"{what} a and b must be [x,y,z] finite numbers ({frame}, mm)", *extra)
        elif any(math.hypot(*x) > reach for x in (c["a"], c["b"])):
            bad(f"{what} ends must lie within {reach:g} mm of the {frame} origin", *extra)
        if not (_is_num(c["radius"]) and 0 <= c["radius"] <= max_radius):
            bad(f"{what} radius must be a number from 0 to {max_radius:g} mm", *extra)


def _validate_robot(v: dict[str, Any], bad, numbers) -> None:
    for k in ("name", "source"):
        if not isinstance(v[k], str) or not v[k].strip():
            bad(f"{k} must be non-empty text")
    if "catalog_id" in v and not isinstance(v["catalog_id"], str):
        bad("catalog_id must be text (a robot library id)")
    if numbers(v["dims"], ROBOT_DIM_KEYS, "dims"):
        d = v["dims"]
        if not (d["d1"] > 0 and d["a2"] > 0 and d["d4"] > 0 and d["a1"] >= 0 and d["d6"] >= 0):
            bad("dims need d1, a2, d4 > 0 and a1, d6 >= 0 (a3 may be negative)")
        elif any(abs(x) > MAX_ROBOT_DIM_MM for x in d.values()):
            bad(f"dims must be within +-{MAX_ROBOT_DIM_MM:g} mm: a typo or wrong units?")

    def six(key: str) -> list | None:
        x = v[key]
        if not (isinstance(x, list) and len(x) == 6 and all(_is_num(c) for c in x)):
            bad(f"{key} must be 6 finite numbers (A1..A6)")
            return None
        return x

    limits = v["joint_limits_deg"]
    limits_ok = (
        isinstance(limits, list)
        and len(limits) == 6
        and all(isinstance(p, list) and len(p) == 2 and all(_is_num(c) for c in p) for p in limits)
    )
    if not limits_ok:
        bad("joint_limits_deg must be 6 [min, max] pairs of finite numbers (A1..A6)")
    elif not all(-720 <= lo < hi <= 720 for lo, hi in limits):
        bad("joint_limits_deg needs min < max, within +-720 deg")
        limits_ok = False
    if "max_speed_deg_s" in v and (sp := six("max_speed_deg_s")) is not None and any(x <= 0 for x in sp):
        bad("max_speed_deg_s must all be > 0")
    if "home_joints" in v and (home := six("home_joints")) is not None and limits_ok:
        outside = [f"A{i + 1}" for i, (h, (lo, hi)) in enumerate(zip(home, limits)) if not lo <= h <= hi]
        if outside:
            bad(f"home_joints outside joint_limits_deg: {', '.join(outside)}")
    sing = v.get("wrist_singularity_deg", DEFAULT_WRIST_SINGULARITY_DEG)
    warn = v.get("wrist_warning_deg", DEFAULT_WRIST_WARNING_DEG)
    if not (_is_num(sing) and 0 < sing <= 30):
        bad("wrist_singularity_deg must be a number in (0, 30]")
    elif not (_is_num(warn) and sing <= warn <= 90):
        bad("wrist_warning_deg must be a number from wrist_singularity_deg to 90")
    radii = v.get("link_radius_mm", {})
    if not isinstance(radii, dict) or not set(radii) <= set(ROBOT_LINKS):
        bad(f"link_radius_mm keys must be from {', '.join(ROBOT_LINKS)}")
    elif not all(_is_num(r) and r >= 0 for r in radii.values()):
        bad("link_radius_mm values must be finite numbers >= 0")
    margin = v.get("collision_margin_mm", DEFAULT_COLLISION_MARGIN_MM)
    if not (_is_num(margin) and 0 <= margin <= 500):
        bad("collision_margin_mm must be a number from 0 to 500")
    if "forearm_capsules" in v:
        _validate_capsules(v["forearm_capsules"], "forearm_capsules", MAX_FOREARM_CAPSULES,
                           FOREARM_CAPSULE_MAX_REACH_MM, FOREARM_CAPSULE_MAX_RADIUS_MM, "forearm frame", bad)
