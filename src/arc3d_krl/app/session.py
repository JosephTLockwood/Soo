"""In-memory app session: one config and at most one program.

Config edits are applied to the parsed TOML dict, re-serialised and re-parsed
with the same validator the CLI uses. An edit that doesn't validate is
rejected and the session keeps its last valid config.
"""

from __future__ import annotations

import contextlib
import copy
import functools
import datetime as dt
import hashlib
import json
import os
import re
import sys
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .. import packs, progress, robots, slicer
from ..analysis import analyze, failed_view
from ..robot import preview as robot_preview
from ..config import PRODUCTION_SECTIONS, CellConfig, Status, parse_config, read_config_text, write_config_text
from ..diagnostics import ConversionError, Diagnostic, Severity
from ..plan import MOCK_REQUIRED
from . import toml_writer

SECTION_INFO: dict[str, tuple[str, str]] = {
    "markers": ("Deposition markers", "G-code words that start and stop deposition. Nothing else turns the arc on."),
    "tool": ("Tool (TCP)", "Measured torch TCP on the flange, and which tool axis points along the wire."),
    "load": ("Tool load", "Mass, centre of gravity and inertia of torch, CrashBox and hosepack."),
    "base": ("Base (table)", "Calibrated BASE frame of the weld table, in robot world coordinates."),
    "work_frame": ("Work frame", "Where the G-code origin sits inside the BASE frame."),
    "orientation": ("Torch orientation", "Constant torch orientation in the work frame, KUKA A/B/C in degrees."),
    "home": ("Home position", "HOME axis angles A1-A6 the program starts and ends at."),
    "speeds": ("Speeds", "Allowed weld and travel speeds in m/s ($VEL.CP units)."),
    "limits": ("Work volume", "Volume programmed points must stay inside, in work-frame mm."),
    "weld": ("Weld interface", "How weld on/off reaches the Fronius. Only 'mock' (no I/O) exists today."),
    "robot": ("Robot model", "Kinematics, joint limits and speeds used for the reach, singularity and joint speed check. Choose a model from the robot library or enter measured values."),
    "process": ("Bead size and weld parameters","Nominal bead width and height: the bead the slicer plans parts with (layer height = bead height) and the one the collision check models the growing part with. The weld parameters are optional: Soo writes them into the KRL header and checks the wire fed against the bead size. It does not send them to the power source."),
    "deposition": ("Torch angles and overhang", "What the weld procedure allows: torch tilt from vertical, lead/lag along the travel, and the steepest overhang a bead may be deposited at in each weld position. The slicer tilts the torch into overhangs within these and flags every bead beyond them."),
    "cell": ("Cell geometry", "Simplified boxes (table, pedestal) used for the collision check, in robot base coordinates."),
}
# Library ids a section may name: (key, the ids there are now, what it must be).
_LIBRARY_REFS = {
    "robot": (("catalog_id", robots.ids, "in the robot library (built-in or an imported robot pack)"),),
    "tool": (("torch_model", robots.torch_ids, "in the torch library (built-in or an imported torch pack)"),),
    "cell": (("pack_id", robots.cell_pack_ids, "an imported cell pack"),),
}
GCODE_DEFAULTS = {"assume_mm_if_no_units": False, "arc_chord_tolerance_mm": 0.05, "dwell_p_units": "unknown"}
KRL_DEFAULTS = {"max_motions_per_module": 5000, "bead_motion": "lin", "part_halt": True, "home_at_start": False,
                "home_at_end": False}
_META_KEYS = ("status", "note", "verified_by", "verified_on")
_MAX_TEXT = 500
MAX_CONFIG_BYTES = 5_000_000
MAX_GCODE_BYTES = 200 * 1024 * 1024  # the front end refuses larger files too
_NO_LOCK = contextlib.nullcontext()


def _edit(method):
    """A session change that may replace the program or the config: a running analysis stops as
    the change starts (not once a re-slice is done: it would compete with it for the whole time),
    and waits for it. If the change failed and left everything as it was, the analysis starts
    again."""
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self.lock:
            self._edits += 1
        try:
            return method(self, *args, **kwargs)
        finally:
            with self.lock:
                self._edits -= 1
                self._edit_done.notify_all()
    return wrapper


def _clean_text(field: str, value: Any, max_len: int = _MAX_TEXT) -> str:
    """User text ends up in KRL comments and reports: no control characters, bounded length."""
    text = str(value)
    bad = [c for c in text if (ord(c) < 32 and c != "\t") or c in "\x7f\x85\u2028\u2029"]
    if bad:
        raise SessionError(422, f"{field} may not contain line breaks or control characters")
    if len(text) > max_len:
        raise SessionError(422, f"{field} is longer than {max_len} characters")
    return text


_PREF_KEY = re.compile(r"[A-Za-z0-9_.-]{1,64}")
MAX_PREF_CHARS = 2000  # a folder path or a small JSON object
MAX_PREFS = 64


class SessionError(Exception):
    """Rejected request. `status` is the HTTP status the API should return; `extra` is merged
    into the error body (e.g. a rejected pack's reasons)."""

    def __init__(self, status: int, detail: str, diagnostics: list[Diagnostic] | None = None, extra: dict | None = None):
        super().__init__(detail)
        self.status = status
        self.detail = detail
        self.diagnostics = diagnostics or []
        self.extra = extra or {}


def resource_root() -> Path:
    """Repo root in development, the unpacked bundle when frozen by PyInstaller."""
    if getattr(sys, "frozen", False):
        return Path(getattr(sys, "_MEIPASS"))
    return Path(__file__).resolve().parents[3]


def default_settings_path() -> Path:
    base = os.environ.get("APPDATA") or str(Path.home())
    return Path(base) / "arc3d-krl" / "settings.json"


@dataclass
class Program:
    name: str
    path: str | None
    text: str


class Session:
    def __init__(self, settings_path: Path | None = None, library_dir: Path | None = None):
        self.lock = threading.RLock()
        self.settings_path = settings_path
        self.settings: dict[str, Any] = self._load_settings()
        # Imported packs (user data dir). None: no library (tests that don't need one); the
        # robot library and the config validator see exactly this one.
        self.library = packs.Library(library_dir) if library_dir else None
        robots.use_custom_library(self.library)
        self.program: Program | None = None
        # The program's view, keyed on (config sha256, program sha256): the full analysis, or the
        # pending one (robot planning not run) until the full one is there.
        self._program_cache: tuple[tuple[str, str], dict] | None = None
        # The analysis runs outside self.lock (minutes on a long program), one at a time. It stops
        # when what it analyses is replaced: the program, the config, or the epoch (bumped by every
        # change that drops the cached view without replacing either, e.g. a pack's mesh URLs).
        self._analysis_lock = threading.Lock()
        self._epoch = 0
        self._edits = 0  # changes running (_edit)
        self._edit_done = threading.Condition(self.lock)
        # Parts dropped in as STEP/STL: the program is then G-code the slicer made from them.
        self.plate: slicer.Plate | None = None
        self.slice_result: slicer.SliceResult | None = None

        self.config_path: Path | None = None
        self.config_dirty = False
        # Shown with the config's own warnings: why the last config was not reopened.
        self.notices: list[Diagnostic] = []
        last = self.settings.get("last_config")
        if isinstance(last, str) and last:
            try:
                self.open_config(last)
                return
            except Exception as exc:  # whatever is wrong with that file, the app must still start
                why = exc.detail if isinstance(exc, SessionError) else f"{type(exc).__name__}: {exc}"
                if isinstance(exc, SessionError) and exc.diagnostics:
                    why += ": " + "; ".join(d.message for d in exc.diagnostics[:3])
                self.notices.append(
                    Diagnostic(
                        Severity.WARNING,
                        "CFG_LAST_NOT_OPENED",
                        f"the last config ({last}) could not be reopened ({why[:300]}); the built-in mock "
                        "example is loaded instead",
                    )
                )
        self._set_config_text(read_config_text(resource_root() / "config" / "mock_cell.toml"), None)

    # --- settings ------------------------------------------------------------
    def _load_settings(self) -> dict[str, Any]:
        if not self.settings_path:
            return {}
        try:
            return json.loads(self.settings_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}

    def remember(self, **kw: Any) -> None:
        self.settings.update(kw)
        if not self.settings_path:
            return
        try:
            self.settings_path.parent.mkdir(parents=True, exist_ok=True)
            self.settings_path.write_text(json.dumps(self.settings, indent=2), encoding="utf-8")
        except OSError:
            pass  # convenience only; never fails a request

    # --- UI preferences --------------------------------------------------------
    # Per-user conveniences of the front end (theme, panel height, open sidebar groups, last
    # export folder). They live here, in the settings file, because Soo.exe serves the UI on a
    # new port every launch: a new origin for the browser, so its own storage starts empty.
    def ui_prefs(self) -> dict[str, str]:
        p = self.settings.get("ui_prefs")
        return dict(p) if isinstance(p, dict) else {}

    def set_ui_prefs(self, changes: Any) -> dict[str, str]:
        """Merge {key: text, or None to forget it}. Keys are short names, values short text."""
        if not isinstance(changes, dict):
            raise SessionError(422, "prefs must be an object of key: text (or null)")
        prefs = self.ui_prefs()
        for k, v in changes.items():
            if not (isinstance(k, str) and _PREF_KEY.fullmatch(k)):
                raise SessionError(422, f"preference key {k!r}: 1-64 letters, digits, '.', '_' or '-'")
            if v is None:
                prefs.pop(k, None)
            elif isinstance(v, str) and len(v) <= MAX_PREF_CHARS:
                prefs[k] = v
            else:
                raise SessionError(422, f"preference {k!r}: text of at most {MAX_PREF_CHARS} characters, or null")
        if len(prefs) > MAX_PREFS:
            raise SessionError(422, f"more than {MAX_PREFS} preferences")
        self.remember(ui_prefs=prefs)
        return prefs

    # --- config --------------------------------------------------------------
    def _set_config_text(self, text: str, path: Path | None) -> None:
        try:
            cfg = parse_config(text, path)
        except ConversionError as exc:
            raise SessionError(422, "config does not validate", exc.diagnostics) from exc
        before = self._deposition() if hasattr(self, "cfg") else None
        self.cfg: CellConfig = cfg
        self.config_path = path
        plate = getattr(self, "plate", None)
        if plate is not None:
            changed = [name for name, differs in (("[deposition]", self._deposition() != before),
                                                  ("[process] bead", not self._bead_in_sync(plate.settings))) if differs]
            if changed:  # the torch angles / overhang limits or the bead the parts were sliced with changed
                try:
                    self._reslice(slicer.Plate(self._with_config_bead(plate.settings), plate.parts, plate._next))
                except SessionError as exc:
                    self.notices.append(Diagnostic(Severity.WARNING, "SLICE_NOT_REDONE",
                                                   f"the parts were not sliced again with the new {' and '.join(changed)}: {exc.detail}"))

    def _deposition(self):
        """The config's [deposition] for the slicer, or None while it is unknown."""
        return self.cfg.deposition() if self.cfg.section("deposition").usable else None

    @_edit
    def open_config(self, path: str | Path) -> None:
        p = Path(path)
        if not p.is_file():
            raise SessionError(404, f"config file not found: {p}")
        if p.stat().st_size > MAX_CONFIG_BYTES:
            raise SessionError(422, f"{p.name} is {p.stat().st_size / 1e6:.1f} MB; a cell config is a few kB. Is it the right file?")
        try:
            text = read_config_text(p)
        except ConversionError as exc:
            raise SessionError(422, "config does not validate", exc.diagnostics) from exc
        except OSError as exc:
            raise SessionError(422, f"could not read {p}: {exc}") from exc
        with self.lock:
            self._set_config_text(text, p)
            self.config_dirty = False
            self.notices = []
            self.remember(last_config=str(p))

    def _apply_changes(self, changes: dict[str, dict[str, Any]], merge: bool = False) -> None:
        """Write section changes into the config's own text (its comments and layout kept)."""
        try:
            text = toml_writer.update(self.cfg.raw_text, changes, merge)
        except TypeError as exc:
            raise SessionError(422, str(exc)) from exc
        self._set_config_text(text, self.config_path)
        self.config_dirty = True

    @_edit
    def update_section(self, name: str, body: dict[str, Any]) -> None:
        if name not in SECTION_INFO:
            raise SessionError(404, f"unknown config section '{name}'")
        status = body.get("status")
        if status not in [s.value for s in Status]:
            raise SessionError(422, f"status must be unknown, mock or verified, got {status!r}")
        values = body.get("values") or {}
        if not isinstance(values, dict):
            raise SessionError(422, "values must be an object")
        clash = [k for k in values if k in _META_KEYS]
        if clash:
            raise SessionError(422, f"values may not contain {', '.join(clash)}")

        table: dict[str, Any] = {"status": status}
        if body.get("note"):
            # Notes are free text and may span lines in a hand-written .toml: flatten
            # rather than reject, so a note the app served can always be sent back.
            table["note"] = _clean_text("note", " ".join(str(body["note"]).split()))
        if body.get("verified_by"):
            table["verified_by"] = _clean_text("verified_by", body["verified_by"], 100)
        if body.get("verified_on"):
            try:
                table["verified_on"] = dt.date.fromisoformat(str(body["verified_on"])[:10])
            except ValueError as exc:
                raise SessionError(422, f"verified_on must be an ISO date: {exc}") from exc
        table.update(values)

        with self.lock:
            old = self.cfg.section(name)
            # A stale id already in the config only warns (it still loads); choosing one is refused.
            for key, known, what in _LIBRARY_REFS.get(name, ()):
                new = values.get(key)
                if isinstance(new, str) and new != old.values.get(key) and new not in known():
                    raise SessionError(422, f"[{name}] {key} {new!r} is not {what}")
            if (
                old.status is Status.VERIFIED
                and status == Status.VERIFIED.value
                and values != old.values
                and body.get("reverify") is not True
            ):
                raise SessionError(
                    422,
                    f"[{name}] is verified: changing its values needs a new verification "
                    "(send reverify with who/when) or set it back to mock first",
                )
            self._apply_changes({name: table})

    @_edit
    def update_settings(self, body: dict[str, Any]) -> None:
        with self.lock:
            changes: dict[str, dict[str, Any]] = {}
            for group, defaults in (("gcode", GCODE_DEFAULTS), ("krl", KRL_DEFAULTS)):
                incoming = body.get(group) or {}
                if not isinstance(incoming, dict):
                    raise SessionError(422, f"'{group}' must be an object of settings")
                unknown = [k for k in incoming if k not in defaults]
                if unknown:
                    raise SessionError(422, f"unknown [{group}] setting(s): {', '.join(unknown)}")
                if incoming:
                    changes[group] = incoming
            self._apply_changes(changes, merge=True)

    def save_config(self, path: str | None) -> None:
        with self.lock:
            if path is not None and not isinstance(path, str):
                raise SessionError(422, "'path' must be text")
            target = Path(path) if path else self.config_path
            if target is None:
                raise SessionError(422, "this config has no file yet; choose where to save it")
            if target.is_dir():
                raise SessionError(422, f"{target} is a folder; choose a file name ending in .toml")
            try:
                target.parent.mkdir(parents=True, exist_ok=True)
                write_config_text(target, self.cfg.raw_text)
            except OSError as exc:
                raise SessionError(422, f"could not save the config to {target}: {exc.strerror or exc}") from exc
            except ValueError as exc:  # e.g. a NUL character in the path
                raise SessionError(422, f"not a usable file path: {exc}") from exc
            self._set_config_text(self.cfg.raw_text, target)
            self.config_dirty = False
            self.notices = []
            self.remember(last_config=str(target))

    def config_view(self) -> dict[str, Any]:
        cfg = self.cfg
        sections = []
        for name in PRODUCTION_SECTIONS:
            s = cfg.section(name)
            title, desc = SECTION_INFO.get(name, (name.replace("_", " ").capitalize(), ""))
            sections.append(
                {
                    "name": name,
                    "title": title,
                    "description": desc,
                    "status": s.status.value,
                    "note": s.note,
                    "verified_by": s.verified_by,
                    "verified_on": s.verified_on,
                    "values": s.values,
                    "required_for_mock": name in MOCK_REQUIRED,
                    "required_for_production": True,
                }
            )
        data = cfg.data
        return {
            "path": str(self.config_path) if self.config_path else None,
            "dirty": self.config_dirty,
            "sha256": cfg.sha256,
            "sections": sections,
            "gcode": {**GCODE_DEFAULTS, **{k: v for k, v in data.get("gcode", {}).items() if k in GCODE_DEFAULTS}},
            "krl": {**KRL_DEFAULTS, **{k: v for k, v in data.get("krl", {}).items() if k in KRL_DEFAULTS}},
            "diagnostics": [{**d.to_dict(), "stage": "config"} for d in self.notices + cfg.warnings],
        }

    # --- program -------------------------------------------------------------
    def open_program(self, path: str | Path) -> None:
        p = Path(path)
        if p.suffix.lower() in slicer.MODEL_SUFFIXES:  # a part model, not G-code: slice it
            self.open_model(p, "replace")
            return
        if not p.is_file():
            raise SessionError(404, f"G-code file not found: {p}")
        try:
            size = p.stat().st_size
            if size > MAX_GCODE_BYTES:
                raise SessionError(422, f"{p.name} is {size / 1e6:.0f} MB; the limit is {MAX_GCODE_BYTES / 1e6:.0f} MB")
            data = p.read_bytes()
        except OSError as exc:
            raise SessionError(422, f"could not read {p}: {exc.strerror or exc}") from exc
        self.set_program(p.name, _decode(data, p.name), str(p))
        self.remember(last_gcode_dir=str(p.parent))

    @_edit
    def set_program(self, name: str, text: str, path: str | None = None) -> None:
        name = _clean_text("file name", name or "untitled.gcode", 255)
        with self.lock:
            self.program = Program(name, path, text)
            self._drop_view()
            self.plate = None  # G-code from a file replaces whatever was sliced
            self.slice_result = None

    # --- parts from CAD (slicer.py) -------------------------------------------------
    # One bead: the config's [process] width and height are what the slicer plans with (layer
    # height = bead height) and what the robot check's as-built model uses. Only while [process]
    # is unknown does the slicer keep a bead of its own (and the as-built check is NOT CHECKED).
    _BEAD_KEYS = {"bead_width_mm": "bead_width_mm", "layer_height_mm": "bead_height_mm"}  # slicer -> [process]

    def _config_bead(self) -> tuple[float, float] | None:
        """The config's [process] bead (width, height), or None while it is unknown."""
        if not self.cfg.section("process").usable:
            return None
        p = self.cfg.process()
        return (p.bead_width_mm, p.bead_height_mm)

    def _bead_in_sync(self, st: slicer.SliceSettings) -> bool:
        bead = self._config_bead()
        return bead is None or bead == (st.bead_width_mm, st.layer_height_mm)

    def _with_config_bead(self, st: slicer.SliceSettings) -> slicer.SliceSettings:
        bead = self._config_bead()
        if bead is None or bead == (st.bead_width_mm, st.layer_height_mm):
            return st
        try:
            return st.updated({"bead_width_mm": bead[0], "layer_height_mm": bead[1]})
        except slicer.SliceError as exc:
            raise SessionError(422, f"the config's Bead size ({bead[0]:g} x {bead[1]:g} mm) can't be sliced: {exc}") from exc

    def _slice_defaults(self) -> slicer.SliceSettings:
        """The remembered slice settings with the config's bead (a remembered bead is used only
        while [process] is unknown)."""
        base = slicer.SliceSettings()
        saved = self.settings.get("slice_settings")
        if isinstance(saved, dict):
            saved = dict(saved)
            legacy = saved.pop("step_over_mm", None)  # derived since step_over_pct; older files stored mm
            width = saved.get("bead_width_mm", base.bead_width_mm)
            if "step_over_pct" not in saved and isinstance(legacy, (int, float)) and isinstance(width, (int, float)) and width > 0:
                saved["step_over_pct"] = round(100 * legacy / width, 1)
            try:
                base = base.updated(saved)
            except slicer.SliceError:
                pass  # an old or edited settings file: fall back to the defaults
        return self._with_config_bead(base)

    def _reslice(self, plate: slicer.Plate) -> None:
        """Slice `plate` and make it the program; on failure nothing changes."""
        try:
            result = slicer.run(plate, self._deposition())
        except slicer.SliceError as exc:
            raise SessionError(422, str(exc)) from exc
        self.plate = plate
        self.slice_result = result
        self.program = Program(result.name, None, result.text)
        self._drop_view()

    @_edit
    def import_model(self, name: str, data: bytes, mode: str = "replace") -> None:
        """Add a STEP/STL part to the plate (mode "add") or start a new plate with it."""
        name = _clean_text("file name", name or "part.step", 255)
        if mode not in ("add", "replace"):
            raise SessionError(422, "mode must be 'add' or 'replace'")
        try:  # seconds for a STEP: read it before taking the session lock
            mesh = slicer.load_model(name, data)
        except slicer.SliceError as exc:
            raise SessionError(422, str(exc)) from exc
        with self.lock:
            old = self.plate if mode == "add" else None
            plate = slicer.Plate(old.settings, list(old.parts), old._next) if old else slicer.Plate(self._slice_defaults())
            try:
                plate.add_mesh(name, hashlib.sha256(data).hexdigest(), mesh)
            except slicer.SliceError as exc:
                raise SessionError(422, str(exc)) from exc
            self._reslice(plate)

    def open_model(self, path: str | Path, mode: str = "replace") -> None:
        p = Path(path)
        if not p.is_file():
            raise SessionError(404, f"model file not found: {p}")
        try:
            if p.stat().st_size > slicer.MAX_MODEL_BYTES:
                raise SessionError(422, f"{p.name} is larger than {slicer.MAX_MODEL_BYTES / 1e6:.0f} MB")
            data = p.read_bytes()
        except OSError as exc:
            raise SessionError(422, f"could not read {p}: {exc.strerror or exc}") from exc
        self.import_model(p.name, data, mode)
        self.remember(last_model_dir=str(p.parent))

    def _plate(self) -> slicer.Plate:
        if self.plate is None:
            raise SessionError(409, "no parts are loaded: drop a STEP or STL file first")
        return self.plate

    @_edit
    def update_slice_settings(self, changes: dict[str, Any]) -> None:
        """Bead width and layer height are the config's Bead size while [process] has one: a
        change here writes it there (same status and note), so the robot check models the bead
        the slicer planned."""
        with self.lock:
            old = self._plate()
            try:
                settings = old.settings.updated(changes)
            except slicer.SliceError as exc:
                raise SessionError(422, str(exc)) from exc
            section = self.cfg.section("process")
            bead = {self._BEAD_KEYS[k]: getattr(settings, k) for k in self._BEAD_KEYS
                    if getattr(settings, k) != getattr(old.settings, k)}
            if bead and section.status is Status.VERIFIED:
                raise SessionError(422, "bead width and layer height are the config's Bead size, which is verified: "
                                        "set it back to mock there to change them")
            before = (self.plate, self.slice_result, self.program, self._program_cache)
            self._reslice(slicer.Plate(settings, old.parts, old._next))
            if bead and section.usable:
                try:  # the plate already has this bead, so the config change does not slice again
                    self.update_section("process", {"status": section.status.value, "note": section.note,
                                                    "values": {**section.values, **bead}})
                except SessionError:
                    self.plate, self.slice_result, self.program, self._program_cache = before
                    raise
            self.remember(slice_settings=settings.to_dict())

    @_edit
    def update_part(self, part_id: str, changes: dict[str, Any]) -> None:
        with self.lock:
            old = self._plate()
            plate = slicer.Plate(old.settings, [copy.copy(p) for p in old.parts], old._next)
            try:
                plate.part(part_id).update(changes)
            except slicer.SliceError as exc:
                raise SessionError(422, str(exc)) from exc
            self._reslice(plate)

    def suggest_orientation(self, part_id: str) -> dict[str, Any]:
        """Ranked up axis / turn candidates for one part (slicer.suggest_orientation). Nothing
        changes: the app applies a choice with update_part."""
        with self.lock:
            plate = self._plate()
            try:
                part = plate.part(part_id)
            except slicer.SliceError as exc:
                raise SessionError(404, str(exc)) from exc
            settings = plate.settings
            limits = self.cfg.limits() if self.cfg.section("limits").usable else None
        volume = (limits.min_xyz, limits.max_xyz) if limits else None
        try:  # a few seconds for a big part: outside the lock (the part is not changed)
            candidates = slicer.suggest_orientation(part, settings, volume)
        except slicer.SliceError as exc:
            raise SessionError(422, str(exc)) from exc
        return {"part_id": part_id, "candidates": candidates, "volume_checked": volume is not None,
                "max_overhang_deg": settings.max_overhang_deg}

    @_edit
    def remove_part(self, part_id: str) -> None:
        with self.lock:
            old = self._plate()
            plate = slicer.Plate(old.settings, list(old.parts), old._next)
            try:
                plate.remove(part_id)
            except slicer.SliceError as exc:
                raise SessionError(404, str(exc)) from exc
            if plate.parts:
                self._reslice(plate)
            else:
                self.plate = self.slice_result = self.program = None
                self._drop_view()

    def slicer_record(self) -> dict[str, Any] | None:
        """For the export: the parts and settings the program was sliced from, and what the
        slicer found. None when the program is G-code from a file."""
        if self.plate is None or self.slice_result is None:
            return None
        return {"parts": [{k: v for k, v in p.view().items() if k != "notes"} for p in self.plate.parts],
                "settings": self.plate.settings.to_dict(), "bead": self._bead_view(), "stats": self.slice_result.stats,
                "diagnostics": [d.to_dict() for d in self.slice_result.diagnostics]}

    def _bead_view(self) -> dict[str, Any]:
        """Where the plate's bead comes from, for the UI and the report. in_sync is false only
        when the config's bead could not be sliced (SLICE_NOT_REDONE says why)."""
        section = self.cfg.section("process")
        return {"source": "config" if section.usable else "slicer", "config_status": section.status.value,
                "in_sync": self.plate is not None and self._bead_in_sync(self.plate.settings)}

    def plate_view(self) -> dict[str, Any] | None:
        if self.plate is None or self.slice_result is None:
            return None
        return {"settings": self.plate.settings.to_dict(), "bead": self._bead_view(), "parts": [p.view() for p in self.plate.parts],
                "stats": self.slice_result.stats, "up_axes": list(slicer.UP_AXES),
                "overhang": self.slice_result.overhang}

    def _drop_view(self) -> None:
        """The cached program view no longer holds (an analysis running for it stops)."""
        self._program_cache = None
        self._epoch += 1

    def _state(self) -> tuple[Program | None, CellConfig, int]:
        return self.program, self.cfg, self._epoch

    def _is_current(self, state: tuple[Program | None, CellConfig, int]) -> bool:
        program, cfg, epoch = state
        # The same config text is the same config: saving it to a file parses it into a new
        # object, and that must not stop and restart a planning that is still valid.
        same_cfg = self.cfg is cfg or self.cfg.sha256 == cfg.sha256
        return self.program is program and same_cfg and self._epoch == epoch

    def _cached_view(self, key: tuple[str, str], robot_planning: bool) -> dict[str, Any] | None:
        if self._program_cache and self._program_cache[0] == key:
            view = self._program_cache[1]
            if view["analysis"] == "done" or not robot_planning:
                return view
        return None

    def _analyse(self, program: Program, cfg: CellConfig, slice_diags: list[Diagnostic] | None,
                 robot_planning: bool) -> dict[str, Any]:
        try:
            view = analyze(program.text, cfg, None, program.name, program.path, robot_planning)
        except Exception as exc:  # analyze() must not raise; never let one file break the session
            view = failed_view(program.text, program.name, program.path,
                               f"internal error while analysing: {type(exc).__name__}: {exc}")
        if slice_diags is not None:  # what the slicer found comes first: it explains the rest
            view["diagnostics"] = [{**d.to_dict(), "stage": "slice"} for d in slice_diags] + view["diagnostics"]
        return view

    def _program_view(self, robot_planning: bool) -> tuple[dict[str, Any] | None, tuple]:
        """The program's view and the state it is for. Runs the analysis outside self.lock, so
        the session takes edits meanwhile. An edit (_edit) stops it at its next progress report
        or checkpoint; once the edit is done, the view returned is the pending one of what
        replaced the program (the request that made the edit analyses that), or, if the edit
        changed nothing, the analysis runs again."""
        while True:
            with self.lock:
                state = self._state()
                program, cfg, _ = state
                if program is None:
                    return None, state
                key = (cfg.sha256, hashlib.sha256(program.text.encode("utf-8")).hexdigest())
                cached = self._cached_view(key, robot_planning)
                if cached is not None:
                    return cached, state
                slice_diags = self.slice_result.diagnostics if self.slice_result is not None else None
            # The pending view (seconds) waits for no running analysis: the request answers at once
            # even while a full analysis is still on its way to its next progress report.
            with self._analysis_lock if robot_planning else _NO_LOCK:
                with self.lock:
                    if not self._is_current(state):
                        continue
                    cached = self._cached_view(key, robot_planning)  # done while this one waited
                    if cached is not None:
                        return cached, state
                try:
                    with progress.cancel_when(lambda: self._edits > 0 or not self._is_current(state)):
                        view = self._analyse(program, cfg, slice_diags, robot_planning)
                except progress.Cancelled:
                    stopped = True
                else:
                    stopped = False
            if stopped:
                with self.lock:
                    while self._edits:
                        self._edit_done.wait()
                    if not self._is_current(state):
                        robot_planning = False  # replaced: answer with what replaced it, pending
                continue  # (unchanged: the change failed, analyse again)
            with self.lock:
                if not self._is_current(state):
                    robot_planning = False
                    continue
                if robot_planning or self._cached_view(key, True) is None:
                    self._program_cache = (key, view)
                return view, state

    def program_view(self, robot_planning: bool = True) -> dict[str, Any] | None:
        return self._program_view(robot_planning)[0]

    def view(self, robot_planning: bool = True) -> dict[str, Any]:
        """The whole session. robot_planning=False: the program's pending view unless the full
        one is there already (docs/API.md, Progress). If the program or config is replaced while
        it is analysed, the answer is the pending view of what replaced it."""
        while True:
            program, state = self._program_view(robot_planning)
            with self.lock:
                if not self._is_current(state):  # replaced meanwhile: its own request analyses it
                    robot_planning = False
                    continue
                # robot_preview: the robot at HOME in its cell, so the 3D view shows it before a program loads
                return {"config": self.config_view(), "program": program, "plate": self.plate_view(),
                        "robot_preview": robot_preview(self.cfg)}

    # --- packs (docs/PACKS.md) -----------------------------------------------------
    def _library(self) -> packs.Library:
        if self.library is None:
            raise SessionError(501, "this session has no pack library")
        return self.library

    def packs_view(self) -> dict[str, Any]:
        lib = self.library
        listed = {k: [p.summary() for p in lib.entries(k).values()] if lib else [] for k in packs.KINDS}
        return {"library": str(lib.root) if lib else None, "packs": listed, "problems": lib.problems if lib else []}

    @_edit
    def import_pack(self, data: bytes, file_name: str | None = None, replace: bool = False) -> dict[str, Any]:
        """Validate and store a pack. A cell pack is NOT applied: the result carries the diff
        against the current [cell] boxes; POST /api/cell/apply-pack applies it."""
        lib = self._library()
        name = None
        if file_name:
            try:
                name = _clean_text("file name", Path(str(file_name)).name, 255)
            except SessionError:
                name = None
        try:
            pack = packs.read_pack(data)
        except packs.PackError as exc:
            raise SessionError(
                422, f"pack rejected: {len(exc.reasons)} problem(s)", extra={"status": "invalid", "reasons": exc.reasons}
            ) from exc
        with self.lock:
            try:
                installed, outcome = lib.install(pack, replace=replace, file_name=name)
            except packs.PackExists as exc:
                old = exc.existing
                raise SessionError(
                    409,
                    f"a {old.kind} pack with id {old.id!r} is already imported ({old.manifest['name']}); "
                    "import again with replace to overwrite it",
                    extra={"status": "exists", "kind": old.kind, "id": old.id, "existing": old.summary(),
                           "incoming": {"name": pack.manifest["name"], "source": pack.manifest["source"],
                                        "created": pack.manifest["created"]}},
                ) from exc
            except packs.PackError as exc:
                raise SessionError(422, "pack rejected", extra={"status": "invalid", "reasons": exc.reasons}) from exc
            except OSError as exc:
                raise SessionError(500, f"could not store the pack in {lib.root}: {exc}") from exc
            self._drop_view()  # mesh URLs may have changed
            out: dict[str, Any] = {"status": outcome, "kind": pack.kind, "id": pack.id, "pack": installed.summary()}
            if pack.kind == "cell":
                cell = self.cfg.section("cell")
                out["diff"] = packs.cell_diff(cell.values.get("boxes"), pack.manifest["cell"]["boxes"])
                out["current"] = {"status": cell.status.value, "pack_id": cell.values.get("pack_id")}
            return out

    @_edit
    def remove_pack(self, kind: str, pack_id: str) -> None:
        lib = self._library()
        if kind not in packs.KINDS:
            raise SessionError(404, f"unknown pack kind {kind!r} (robot, torch or cell)")
        section, key, what = {"robot": ("robot", "catalog_id", "robot"), "torch": ("tool", "torch_model", "torch"),
                              "cell": ("cell", "pack_id", "cell geometry")}[kind]
        with self.lock:
            if lib.get(kind, pack_id) is None:
                raise SessionError(404, f"no imported {kind} pack {pack_id!r}")
            if self.cfg.data.get(section, {}).get(key) == pack_id:
                raise SessionError(
                    409, f"the current config uses this pack ([{section}] {key} = {pack_id!r}); choose another {what} first"
                )
            try:
                lib.remove(kind, pack_id)
            except OSError as exc:
                raise SessionError(500, f"could not remove the pack from {lib.root} (is a file of it open?): {exc}") from exc
            self._drop_view()

    def apply_cell_pack(self, pack_id: str) -> None:
        """[cell] boxes from an imported cell pack: status mock, a note naming the pack."""
        p = self._library().get("cell", pack_id)
        if p is None:
            raise SessionError(404, f"no imported cell pack {pack_id!r}")
        m = p.manifest
        head = f"Boxes from imported cell pack {m['name']!r} ({pack_id}). NOT VERIFIED on the cell: check every box "
        head += "against the real cell (ROBROOT assumed = WORLD). Source: "
        note = head + " ".join(str(m["source"]).split())[: _MAX_TEXT - len(head)]
        values = {"boxes": m["cell"]["boxes"], "pack_id": pack_id}
        self.update_section("cell", {"status": Status.MOCK.value, "values": values, "note": note})


def _decode(data: bytes, name: str) -> str:
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError as exc:
        raise SessionError(
            422, f"{name} is not UTF-8/ASCII text (byte {exc.start}); is this really a G-code file?"
        ) from exc
