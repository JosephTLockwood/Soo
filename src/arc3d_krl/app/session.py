"""In-memory app session: one config and at most one program.

Config edits are applied to the parsed TOML dict, re-serialised and re-parsed
with the same validator the CLI uses. An edit that doesn't validate is
rejected and the session keeps its last valid config.
"""

from __future__ import annotations

import copy
import datetime as dt
import hashlib
import json
import os
import sys
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .. import packs, robots
from ..analysis import analyze
from ..robot import preview as robot_preview
from ..config import PRODUCTION_SECTIONS, CellConfig, Status, parse_config
from ..diagnostics import ConversionError, Diagnostic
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
    "process": ("Bead size", "Nominal bead width and height, used to model the part as it grows for the collision check."),
    "cell": ("Cell geometry", "Simplified boxes (table, pedestal) used for the collision check, in robot base coordinates."),
}
# Library ids a section may name: (key, the ids there are now, what it must be).
_LIBRARY_REFS = {
    "robot": (("catalog_id", robots.ids, "in the robot library (built-in or an imported robot pack)"),),
    "tool": (("torch_model", robots.torch_ids, "in the torch library (built-in or an imported torch pack)"),),
    "cell": (("pack_id", robots.cell_pack_ids, "an imported cell pack"),),
}
GCODE_DEFAULTS = {"assume_mm_if_no_units": False, "arc_chord_tolerance_mm": 0.05, "dwell_p_units": "unknown"}
KRL_DEFAULTS = {"max_motions_per_module": 5000}
_META_KEYS = ("status", "note", "verified_by", "verified_on")
_MAX_TEXT = 500


def _clean_text(field: str, value: Any, max_len: int = _MAX_TEXT) -> str:
    """User text ends up in KRL comments and reports: no control characters, bounded length."""
    text = str(value)
    bad = [c for c in text if (ord(c) < 32 and c != "\t") or c in "\x7f\x85\u2028\u2029"]
    if bad:
        raise SessionError(422, f"{field} may not contain line breaks or control characters")
    if len(text) > max_len:
        raise SessionError(422, f"{field} is longer than {max_len} characters")
    return text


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
        self._program_cache: tuple[tuple[str, str], dict] | None = None

        self.config_path: Path | None = None
        self.config_dirty = False
        last = self.settings.get("last_config")
        try:
            if last and Path(last).is_file():
                self.open_config(last)
                return
        except SessionError:
            pass
        self._set_config_text((resource_root() / "config" / "mock_cell.toml").read_text(encoding="utf-8"), None)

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

    # --- config --------------------------------------------------------------
    def _set_config_text(self, text: str, path: Path | None) -> None:
        try:
            cfg = parse_config(text, path)
        except ConversionError as exc:
            raise SessionError(422, "config does not validate", exc.diagnostics) from exc
        self.cfg: CellConfig = cfg
        self.config_path = path

    def open_config(self, path: str | Path) -> None:
        p = Path(path)
        if not p.is_file():
            raise SessionError(404, f"config file not found: {p}")
        with self.lock:
            self._set_config_text(p.read_text(encoding="utf-8"), p)
            self.config_dirty = False
            self.remember(last_config=str(p))

    def _apply_data(self, data: dict[str, Any]) -> None:
        try:
            text = toml_writer.dumps(data)
        except TypeError as exc:
            raise SessionError(422, str(exc)) from exc
        self._set_config_text(text, self.config_path)
        self.config_dirty = True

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
            data = copy.deepcopy(self.cfg.data)
            data[name] = table
            self._apply_data(data)

    def update_settings(self, body: dict[str, Any]) -> None:
        with self.lock:
            data = copy.deepcopy(self.cfg.data)
            for group, defaults in (("gcode", GCODE_DEFAULTS), ("krl", KRL_DEFAULTS)):
                incoming = body.get(group) or {}
                unknown = [k for k in incoming if k not in defaults]
                if unknown:
                    raise SessionError(422, f"unknown [{group}] setting(s): {', '.join(unknown)}")
                if incoming:
                    data.setdefault(group, {}).update(incoming)
            self._apply_data(data)

    def save_config(self, path: str | None) -> None:
        with self.lock:
            target = Path(path) if path else self.config_path
            if target is None:
                raise SessionError(422, "this config has no file yet; choose where to save it")
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(self.cfg.raw_text, encoding="utf-8")
            self._set_config_text(self.cfg.raw_text, target)
            self.config_dirty = False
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
            "diagnostics": [{**d.to_dict(), "stage": "config"} for d in cfg.warnings],
        }

    # --- program -------------------------------------------------------------
    def open_program(self, path: str | Path) -> None:
        p = Path(path)
        if not p.is_file():
            raise SessionError(404, f"G-code file not found: {p}")
        self.set_program(p.name, _decode(p.read_bytes(), p.name), str(p))
        self.remember(last_gcode_dir=str(p.parent))

    def set_program(self, name: str, text: str, path: str | None = None) -> None:
        name = _clean_text("file name", name or "untitled.gcode", 255)
        with self.lock:
            self.program = Program(name, path, text)
            self._program_cache = None

    def program_view(self) -> dict[str, Any] | None:
        with self.lock:
            if self.program is None:
                return None
            key = (self.cfg.sha256, hashlib.sha256(self.program.text.encode("utf-8")).hexdigest())
            if self._program_cache and self._program_cache[0] == key:
                return self._program_cache[1]
            try:
                view = analyze(self.program.text, self.cfg, None, self.program.name, self.program.path)
            except Exception as exc:  # analyze() must not raise; never let one file break the session
                view = _failed_view(self.program, f"{type(exc).__name__}: {exc}")
            self._program_cache = (key, view)
            return view

    def view(self) -> dict[str, Any]:
        with self.lock:
            # robot_preview: the robot at HOME in its cell, so the 3D view shows it before a program loads
            return {"config": self.config_view(), "program": self.program_view(), "robot_preview": robot_preview(self.cfg)}

    # --- packs (docs/PACKS.md) -----------------------------------------------------
    def _library(self) -> packs.Library:
        if self.library is None:
            raise SessionError(501, "this session has no pack library")
        return self.library

    def packs_view(self) -> dict[str, Any]:
        lib = self.library
        listed = {k: [p.summary() for p in lib.entries(k).values()] if lib else [] for k in packs.KINDS}
        return {"library": str(lib.root) if lib else None, "packs": listed, "problems": lib.problems if lib else []}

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
            self._program_cache = None  # mesh URLs may have changed
            out: dict[str, Any] = {"status": outcome, "kind": pack.kind, "id": pack.id, "pack": installed.summary()}
            if pack.kind == "cell":
                cell = self.cfg.section("cell")
                out["diff"] = packs.cell_diff(cell.values.get("boxes"), pack.manifest["cell"]["boxes"])
                out["current"] = {"status": cell.status.value, "pack_id": cell.values.get("pack_id")}
            return out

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
            lib.remove(kind, pack_id)
            self._program_cache = None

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


def _failed_view(program: Program, reason: str) -> dict[str, Any]:
    """A ProgramView for an internal failure: nothing drawn, export blocked, reason shown."""
    text = program.text
    return {
        "name": program.name,
        "path": program.path,
        "sha256": hashlib.sha256(text.encode("utf-8")).hexdigest(),
        "text": text,
        "line_count": len(text.splitlines()),
        "ok": False,
        "stage_failed": "gcode",
        "diagnostics": [
            {"severity": "error", "code": "INTERNAL", "message": f"internal error while analysing: {reason}",
             "line": None, "text": None, "stage": "gcode"}
        ],
        "moves": [],
        "events": [],
        "layers": [],
        "stats": {"moves": 0, "beads": 0, "layers": 0, "weld_length_mm": 0.0, "travel_length_mm": 0.0, "est_time_s": None},
        "bounds": None,
        "scene": {"work_volume": None, "robot_base_in_work": None, "torch_axis_in_work": None},
        "krl": None,
        "checks": {},
        "production_blockers": [],
    }


def _decode(data: bytes, name: str) -> str:
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError as exc:
        raise SessionError(
            422, f"{name} is not UTF-8/ASCII text (byte {exc.start}); is this really a G-code file?"
        ) from exc
