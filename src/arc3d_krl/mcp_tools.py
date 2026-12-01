"""What the MCP server's tools do (docs/MCP.md), as plain functions: no MCP SDK is imported
here, so they can be tested and used without it. mcp_server.py registers them as tools.

Every tool is one call on files: it opens the config in a Session of its own (the app's
session.py, so a part is sliced, a program analysed and a config edit validated by the code the
app runs) and converts with export.convert_text, as the app's Export button and the CLI do.

Three rules no tool may break, whatever it is asked:
  * nothing here marks a config section verified, or writes status / verified_by / verified_on:
    a section becomes verified only by a named person's sign-off, in the app or the file;
  * production export stays blocked: mode "production" answers with the blockers and writes
    nothing, without going near the converter;
  * files are written only where the call says: the KRL under out_dir/<module name>/, the sliced
    G-code in out_dir (an existing file only with overwrite), a config only by set_config_value.
"""

from __future__ import annotations

import json
import re
from collections import Counter
from pathlib import Path
from typing import Any

from . import packs, robots, slicer
from .app.session import GCODE_DEFAULTS, KRL_DEFAULTS, SECTION_INFO, Session, SessionError
from .config import Status
from .diagnostics import ConversionError, Diagnostic
from .export import Mode, convert_text, production_blockers
from .krl import OUTPUT_CLASS

NOTICE = (
    f"MOCK / UNVERIFIED: {OUTPUT_CLASS}. Not robot-ready: nothing here has run on the cell, the weld "
    "interface is a mock (no I/O switched) and production export is blocked."
)
# Config keys that record a person's sign-off. No tool writes them.
SIGN_OFF_KEYS = ("status", "verified_by", "verified_on")
MAX_DIAGNOSTICS = 100  # per answer; the counts cover all of them
MAX_ISSUES = 50
MAX_TRACE_PER_LINE = 12
_SETTINGS = {"gcode": GCODE_DEFAULTS, "krl": KRL_DEFAULTS}
_BEAD_KEYS = ("bead_width_mm", "layer_height_mm")


class ToolError(Exception):
    """A call that cannot be done as asked (bad path, bad value, config that does not validate)."""


class Refused(ToolError):
    """A call no tool may do: a sign-off, or anything that would get around the production gate."""


def _file(path: str, what: str) -> Path:
    if not isinstance(path, str) or not path.strip():
        raise ToolError(f"{what}: a file path is needed")
    p = Path(path).expanduser()
    if not p.is_file():
        raise ToolError(f"{what} not found: {p}")
    return p.resolve()


def _folder(path: str) -> Path:
    if not isinstance(path, str) or not path.strip():
        raise ToolError("out_dir: the folder to write into is needed")
    p = Path(path).expanduser().resolve()
    if p.is_file():
        raise ToolError(f"out_dir {p} is a file, not a folder")
    return p


def _session_error(exc: SessionError) -> ToolError:
    lines = [exc.detail] + [d.format("config") for d in exc.diagnostics[:20]]
    return ToolError("\n".join(lines))


def _session(config_path: str) -> Session:
    """A session with this config open and the user's imported packs, as the app has."""
    path = _file(config_path, "config")
    session = Session(settings_path=None, library_dir=packs.default_library_dir())
    try:
        session.open_config(path)
    except SessionError as exc:
        raise _session_error(exc) from exc
    return session


def _diag_dicts(diags: list[Diagnostic]) -> list[dict[str, Any]]:
    return [d.to_dict() for d in diags]


def _capped(diags: list[dict[str, Any]], most: int = MAX_DIAGNOSTICS) -> dict[str, Any]:
    """Errors first, at most `most`; the counts are of all of them."""
    order = {"error": 0, "warning": 1, "info": 2}
    ranked = sorted(diags, key=lambda d: order.get(d.get("severity"), 3))  # stable: file order within a severity
    return {
        "diagnostic_counts": {
            "total": len(diags),
            "by_severity": dict(Counter(d.get("severity") for d in diags)),
            "by_code": dict(Counter(d.get("code") for d in diags)),
        },
        "diagnostics": ranked[:most],
        "diagnostics_truncated": len(diags) > most,
    }


# --- library ---------------------------------------------------------------------------------

def list_library() -> dict[str, Any]:
    """Robots and torches a config may name ([robot] catalog_id, [tool] torch_model)."""
    library = packs.Library(packs.default_library_dir())
    robots.use_custom_library(library)
    torches = [{k: v for k, v in t.items() if k != "mesh_url"} for t in robots.torch_list()]
    return {
        "notice": "Library values are nominal (data sheet / CAD), not measured on the cell: a config that uses "
                  "them is still MOCK until a person verifies it.",
        "robots": robots.summaries(),
        "torches": torches,
        "cell_packs": sorted(robots.cell_pack_ids()),
        "pack_library": str(library.root),
    }


# --- config ----------------------------------------------------------------------------------

def get_config(config_path: str) -> dict[str, Any]:
    """The config as the app's editor shows it: every section's status, sign-off and values."""
    session = _session(config_path)
    view = session.config_view()
    statuses = Counter(s["status"] for s in view["sections"])
    return {
        "notice": NOTICE,
        **view,
        "status_counts": dict(statuses),
        "production_export": "BLOCKED",
        "production_blockers": production_blockers(session.cfg),
    }


def set_config_value(config_path: str, section: str, key: str, value: Any, save_as: str | None = None) -> dict[str, Any]:
    """Set one value in a config file and save it (to save_as, a new file, when given).

    The section keeps its status: a mock section stays mock. Refused: the sign-off keys, any
    change to a verified section, and filling in a section whose status is unknown (that is a
    status change, for a person to make)."""
    if not isinstance(section, str) or not isinstance(key, str) or not key:
        raise ToolError("section and key must be text")
    if key.lower() in SIGN_OFF_KEYS:
        raise Refused(
            f"refused: [{section}] {key} records a person's sign-off. No tool sets status, verified_by or "
            "verified_on: a section becomes 'verified' only when a named person has measured or confirmed it on "
            "the real cell and signs it in the Soo app (or in the .toml file) themselves. See docs/MAKING_CONFIG_REAL.md."
        )
    if isinstance(value, dict) and any(str(k).lower() in SIGN_OFF_KEYS for k in value):
        raise Refused("refused: a value may not carry status, verified_by or verified_on")
    if save_as is not None:
        target = Path(save_as).expanduser().resolve()
        if target.suffix.lower() != ".toml":
            raise ToolError("save_as must be a .toml file")
        if target.exists():
            raise ToolError(f"save_as {target} already exists: this tool does not overwrite another config. "
                            "Choose a new file name, or leave save_as out to change config_path itself.")
    session = _session(config_path)
    target = target if save_as is not None else session.config_path
    before = {name: (s.status, s.verified_by, s.verified_on) for name, s in session.cfg.sections.items()}

    try:
        if section in _SETTINGS:
            old_value = session.config_view()[section].get(key)
            session.update_settings({section: {key: value}})
        elif section in SECTION_INFO:
            old = session.cfg.section(section)
            if old.status is Status.VERIFIED:
                raise Refused(
                    f"refused: [{section}] is verified (by {old.verified_by} on {old.verified_on}). Changing a "
                    "verified value needs a new verification by a person; that is done in the Soo app, not by a tool."
                )
            if old.status is Status.UNKNOWN:
                raise Refused(
                    f"refused: [{section}] has status 'unknown'. Giving it values means choosing a status, "
                    "which no tool does: a person sets the section up in the Soo app (or the .toml file)."
                )
            old_value = old.note if key == "note" else old.values.get(key)
            body: dict[str, Any] = {"status": old.status.value, "note": old.note, "values": dict(old.values)}
            if key == "note":
                body["note"] = value
            else:
                body["values"][key] = value
            session.update_section(section, body)
        else:
            raise ToolError(f"unknown config section '{section}' (sections: {', '.join([*SECTION_INFO, *_SETTINGS])})")
    except SessionError as exc:
        raise _session_error(exc) from exc

    after = {name: (s.status, s.verified_by, s.verified_on) for name, s in session.cfg.sections.items()}
    if after != before:  # cannot happen through the calls above; never save if it somehow does
        raise Refused("refused: the change would have altered a section's status or sign-off; nothing was saved")
    try:
        session.save_config(str(target))
    except SessionError as exc:
        raise _session_error(exc) from exc
    new = session.cfg.section(section) if section in SECTION_INFO else None
    return {
        "notice": NOTICE,
        "saved_to": str(target),
        "section": section,
        "key": key,
        "old_value": old_value,
        "new_value": value,
        "section_status": new.status.value if new else None,
        "status_changed": False,
        "sha256": session.cfg.sha256,
        "warnings": [d.to_dict() for d in session.cfg.warnings],
    }


# --- slice and convert -----------------------------------------------------------------------

def _load_source(session: Session, source: Path, slice_settings: dict[str, Any] | None,
                 up: str | None, rotate_deg: float | None) -> bool:
    """Make `source` the session's program; a STEP/STL part is sliced. True when it was a part."""
    is_model = source.suffix.lower() in slicer.MODEL_SUFFIXES
    if not is_model and (slice_settings or up is not None or rotate_deg is not None):
        raise ToolError(f"{source.name} is G-code: slice_settings, up and rotate_deg only apply to a STEP/STL part")
    try:
        if is_model and slice_settings:
            if not isinstance(slice_settings, dict):
                raise ToolError("slice_settings must be an object of setting: value")
            bead = [k for k in _BEAD_KEYS if k in slice_settings]
            if bead and session.cfg.section("process").usable:
                raise ToolError(
                    f"{', '.join(bead)}: the bead is the config's [process] bead_width_mm / bead_height_mm (the "
                    "robot check models the part with it). Change it there with set_config_value."
                )
            try:
                wanted = slicer.SliceSettings().updated(slice_settings)
            except slicer.SliceError as exc:
                raise ToolError(f"slice_settings: {exc}") from exc
            # where the app keeps the remembered slice settings: the first slice then uses them
            session.settings["slice_settings"] = {k: getattr(wanted, k) for k in slice_settings}
        session.open_program(source)
        if is_model and (up is not None or rotate_deg is not None):
            changes = {k: v for k, v in (("up", up), ("rotate_deg", rotate_deg)) if v is not None}
            session.update_part(session.plate.parts[0].id, changes)
    except SessionError as exc:
        raise _session_error(exc) from exc
    return is_model


def slice_part(model_path: str, config_path: str, out_dir: str, slice_settings: dict[str, Any] | None = None,
               up: str | None = None, rotate_deg: float | None = None, overwrite: bool = False) -> dict[str, Any]:
    """Slice one STEP/STL part into G-code, written to out_dir/<part name>.gcode."""
    source = _file(model_path, "part model")
    if source.suffix.lower() not in slicer.MODEL_SUFFIXES:
        raise ToolError(f"{source.name} is not a part model ({', '.join(slicer.MODEL_SUFFIXES)})")
    folder = _folder(out_dir)
    session = _session(config_path)
    _load_source(session, source, slice_settings, up, rotate_deg)
    result, plate = session.slice_result, session.plate_view()
    target = folder / result.name
    if target.exists() and not overwrite:
        raise ToolError(f"{target} already exists; pass overwrite=true to replace it, or choose another out_dir")
    try:
        folder.mkdir(parents=True, exist_ok=True)
        target.write_bytes(result.text.encode("utf-8"))
    except OSError as exc:
        raise ToolError(f"could not write {target}: {exc.strerror or exc}") from exc
    return {
        "notice": "G-code made by Soo's slicer from the part model. The bead settings are example values, not a "
                  "qualified weld procedure. " + NOTICE,
        "gcode_path": str(target),
        "lines": result.text.count("\n") + 1,
        "parts": [{k: v for k, v in p.items() if k != "sha256"} for p in plate["parts"]],
        "settings": plate["settings"],
        "bead": plate["bead"],
        "stats": result.stats,
        **_capped(_diag_dicts(result.diagnostics)),
    }


def summarise_report(report: dict[str, Any], max_diagnostics: int = MAX_DIAGNOSTICS) -> dict[str, Any]:
    """A conversion report without its per-move tables (sequence, trace, layers): those are in
    the report file, and explain_diagnostic reads them for one code."""
    out = {k: v for k, v in report.items() if k not in ("sequence", "trace", "layers", "diagnostics", "robot", "slicer")}
    out["layer_count"] = len(report.get("layers", []))
    robot = dict(report.get("robot", {}))
    issues = robot.get("issues", [])
    robot["issue_count"] = len(issues)
    robot["issues"] = issues[:MAX_ISSUES]
    out["robot"] = robot
    out.update(_capped(report.get("diagnostics", []), max_diagnostics))
    sl = report.get("slicer")
    if sl:
        out["slicer"] = {**{k: v for k, v in sl.items() if k != "diagnostics"}, **_capped(sl.get("diagnostics", []), max_diagnostics)}
    return out


def convert(source_path: str, config_path: str, out_dir: str, name: str | None = None, mode: str = "mock",
            slice_settings: dict[str, Any] | None = None, up: str | None = None,
            rotate_deg: float | None = None) -> dict[str, Any]:
    """G-code (or a STEP/STL part, sliced first) + config -> mock KRL and its report under
    out_dir/<module name>/. mode "production" is always blocked: the answer lists why."""
    try:
        wanted = Mode(mode)
    except ValueError:
        raise ToolError("mode must be 'mock' or 'production'") from None
    source = _file(source_path, "source")
    folder = _folder(out_dir)
    session = _session(config_path)
    if wanted is Mode.PRODUCTION:
        # Never handed to the converter: this tool has no path that writes production output.
        return {
            "status": "blocked",
            "notice": "PRODUCTION EXPORT BLOCKED. Nothing was written. No tool can unblock it: the reasons below "
                      "are cleared by people (sign-offs on the real cell) and by features that do not exist yet.",
            "reasons": production_blockers(session.cfg),
        }
    is_model = _load_source(session, source, slice_settings, up, rotate_deg)
    program = session.program
    try:
        result = convert_text(program.text, program.name, session.cfg, folder, mode=Mode.MOCK, name=name or None,
                              slicer=session.slicer_record())
    except ConversionError as exc:
        return {
            "status": "errors",
            "notice": f"{exc.stage}: conversion failed, nothing was written. " + NOTICE,
            "stage": exc.stage,
            "source": program.name,
            **_capped(_diag_dicts(exc.diagnostics)),
        }
    except ValueError as exc:  # e.g. an invalid KRL module name
        raise ToolError(str(exc)) from exc
    except OSError as exc:
        raise ToolError(f"could not write output: {exc}") from exc
    return {
        "status": "written",
        "notice": NOTICE,
        "out_dir": str(result.out_dir),
        "files": {k: str(p) for k, p in result.files.items()},
        "sliced_from_part": is_model,
        "report": summarise_report(result.report),
    }


# --- report ----------------------------------------------------------------------------------

def _read_report(report_path: str) -> tuple[Path, dict[str, Any]]:
    if not isinstance(report_path, str) or not report_path.strip():
        raise ToolError("report_path: a *_report.json file or the folder a conversion wrote is needed")
    p = Path(report_path).expanduser().resolve()
    if p.is_dir():
        found = sorted(p.glob("*_report.json"))
        if len(found) != 1:
            raise ToolError(f"{p} holds {len(found)} *_report.json files; give the report file itself")
        p = found[0]
    if not p.is_file():
        raise ToolError(f"report not found: {p}")
    try:
        report = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ToolError(f"could not read {p}: {exc}") from exc
    if not isinstance(report, dict) or "output_class" not in report or "production_blockers" not in report:
        raise ToolError(f"{p} is not a Soo conversion report")
    return p, report


def get_report(report_path: str, max_diagnostics: int = MAX_DIAGNOSTICS) -> dict[str, Any]:
    """A conversion's report (checks, diagnostics, robot check, production blockers)."""
    path, report = _read_report(report_path)
    return {"notice": NOTICE, "report_path": str(path), "report": summarise_report(report, max(0, int(max_diagnostics)))}


_PACKAGE = Path(__file__).resolve().parent


def raised_in(code: str) -> list[dict[str, Any]]:
    """Where the converter's source names this diagnostic code: file, line and what that module is."""
    if not re.fullmatch(r"[A-Z][A-Z0-9_]{2,60}", code):
        return []
    literal = re.compile(rf"""(["']){re.escape(code)}\1""")
    out = []
    for path in sorted(_PACKAGE.rglob("*.py")):
        if path.name in ("mcp_tools.py", "mcp_server.py"):
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except OSError:
            continue
        lines = [i for i, line in enumerate(text.split("\n"), 1) if literal.search(line)]
        if lines:
            doc = re.match(r'\s*(?:from __future__[^\n]*\n\s*)?"""(.*?)(?:\n\n|""")', text, re.S)
            out.append({"file": f"src/arc3d_krl/{path.relative_to(_PACKAGE).as_posix()}", "lines": lines,
                        "module": " ".join(doc.group(1).split()) if doc else ""})
    return out


def explain_diagnostic(code: str, report_path: str | None = None, source_path: str | None = None,
                       config_path: str | None = None, max_occurrences: int = 10) -> dict[str, Any]:
    """One diagnostic code: where the converter raises it, and each occurrence with its message,
    the offending G-code line and the KRL lines written for that line.

    The occurrences come from a conversion's report (report_path), or, for input that did not
    convert, from analysing source_path with config_path as the app does (nothing is written)."""
    if not isinstance(code, str) or not code.strip():
        raise ToolError("code: a diagnostic code such as GC_RAPID_WHILE_DEPOSITING is needed")
    code = code.strip().strip("[]").upper()
    where = raised_in(code)
    trace: list[dict[str, Any]] = []
    sequence: list[dict[str, Any]] = []
    if report_path:
        path, report = _read_report(report_path)
        origin = str(path)
        diags = [{**d, "stage": "slice"} for d in (report.get("slicer") or {}).get("diagnostics", [])]
        diags += report.get("diagnostics", [])
        trace, sequence = report.get("trace", []), report.get("sequence", [])
    elif source_path and config_path:
        source = _file(source_path, "source")
        session = _session(config_path)
        _load_source(session, source, None, None, None)
        view = session.program_view(True)
        origin = f"analysis of {source.name} (nothing written)"
        diags = view["diagnostics"]
        trace = (view.get("krl") or {}).get("trace", [])
    else:
        raise ToolError("give report_path (a conversion's report), or source_path and config_path to analyse the input")

    found = [d for d in diags if d.get("code") == code]
    if not found and not where:
        known = sorted({d.get("code") for d in diags})
        raise ToolError(f"unknown diagnostic code {code}: the converter's source does not name it and {origin} "
                        f"has none (codes there: {', '.join(known) or 'none'})")
    by_line: dict[int, list[dict[str, Any]]] = {}
    lines = {d.get("line") for d in found[:max_occurrences]}
    for t in trace:
        if t.get("gcode_line") in lines:
            by_line.setdefault(t["gcode_line"], []).append(t)
    moves = {s.get("line"): s for s in sequence if s.get("line") in lines and "end_mm" in s}
    occurrences = []
    for d in found[: max(0, int(max_occurrences))]:
        krl = by_line.get(d.get("line"), [])
        occurrences.append({
            "severity": d.get("severity"),
            "stage": d.get("stage"),
            "message": d.get("message"),
            "gcode_line": d.get("line"),
            "gcode_text": (d.get("text") or "").strip() or None,
            "move": moves.get(d.get("line")),
            "krl": krl[:MAX_TRACE_PER_LINE],
            "krl_lines_total": len(krl),
        })
    return {
        "notice": NOTICE,
        "code": code,
        "from": origin,
        "meaning": "The message of each occurrence is the converter's own statement of what is wrong and why; "
                   "raised_in names the stage (module) that checks it. An 'error' stops the conversion (nothing "
                   "is written); a 'warning' or 'info' does not.",
        "raised_in": where,
        "count": len(found),
        "occurrences": occurrences,
        "occurrences_truncated": len(found) > len(occurrences),
        "krl_note": None if trace else "no KRL trace: the input did not convert, so no KRL line exists for it",
    }
