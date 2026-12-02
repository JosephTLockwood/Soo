"""Top-level conversion: G-code file + config -> KRL files + report.

Two modes:
  mock        example values allowed, labelled MOCK inside the KRL.
  production  blocked while anything required is missing or unverified. In
              this version it is ALWAYS blocked, because the weld interface
              output and the reachability/collision checks do not exist yet.
"""

from __future__ import annotations

import hashlib
import json
import re
from dataclasses import dataclass
from datetime import datetime, timezone
from enum import Enum
from pathlib import Path

from . import __version__
from .config import PRODUCTION_SECTIONS, CellConfig, Status, load_config, write_config_text
from .diagnostics import ConversionError, Diagnostic
from .krl import OUTPUT_CLASS, HeaderInfo, KrlOutput, default_name, emit_mock, validate_name
from .plan import Plan, check_mock_config, estimate_time_s, plan
from .planner import plan_and_check as optimise_and_check
from .planner import recall
from .robot import RobotCheck, check_labels
from .toolpath import DepositEvent, DwellEvent, Move, Toolpath, build_toolpath_for


class Mode(str, Enum):
    MOCK = "mock"
    PRODUCTION = "production"


# Things no config value can fix yet. Remove an entry only when the feature
# exists AND has been validated on the cell.
NOT_IMPLEMENTED_BLOCKERS = (
    "production weld on/off output is not implemented (KUKA-Fronius interface and signal map undecided)",
    "approach from home to the first point is not planned (not implemented)",
    "G-code parser not yet validated against a real NX postprocessor sample",
)


# What the robot check does not cover, stated in every report.
ROBOT_CHECK_GAPS = [
    "guarding walls are not modelled",
    "the part being printed is only an obstacle through the as-built check ([process] bead "
    "geometry); fixtures, clamps and the substrate plate are not modelled",
    "the weld-table top is the BASE surface: a TCP at work Z=0 touches it, which only passes "
    "because the last 40 mm of the torch are excluded from the cell check",
    "ROBROOT is assumed to equal WORLD; A1/A4/A6 sign conventions not yet confirmed on the controller",
    "joint speed is only checked when [robot] max_speed_deg_s is given; acceleration is ignored",
]


def robot_check_gaps(cfg: CellConfig) -> list[str]:
    gaps = list(ROBOT_CHECK_GAPS)
    if cfg.section("robot").usable:
        rm = cfg.robot()
        missing = [k for k in ("base", "upper_arm", "forearm", "wrist", "torch")
                   if k not in rm.link_radius_mm and not (k == "forearm" and rm.forearm_capsules)]
        if cfg.torch_capsules():
            missing = [k for k in missing if k != "torch"]
            gaps.append(
                "the torch is checked as [tool] torch_capsules (nominal from the cell CAD, not measured); "
                "they only sit where the real torch is while the [tool] TCP is at their wire tip"
            )
        elif "torch" in missing:
            gaps.append(
                "the torch geometry (45 deg neck) is not modelled: it is checked as its centre line "
                "(flange -> TCP) plus collision_margin_mm"
            )
        if [k for k in missing if k != "torch"]:
            gaps.append(f"no envelope radius for {', '.join(k for k in missing if k != 'torch')}: checked as centre lines")
    return gaps


class ExportBlocked(Exception):
    def __init__(self, reasons: list[str]):
        self.reasons = reasons
        super().__init__("production export blocked:\n  - " + "\n  - ".join(reasons))


@dataclass
class ExportResult:
    mode: Mode
    name: str
    out_dir: Path
    # "<MODULE>.src" / "<MODULE>.dat" for every KRL module (main first), then
    # "report_json", "report_md", "config_used".
    files: dict[str, Path]
    krl: KrlOutput
    report: dict


def production_blockers(cfg: CellConfig) -> list[str]:
    reasons = []
    for name in PRODUCTION_SECTIONS:
        s = cfg.section(name)
        if s.status is not Status.VERIFIED:
            reasons.append(f"config [{name}] is '{s.status.value}', must be 'verified'")
    reasons.extend(NOT_IMPLEMENTED_BLOCKERS)
    return reasons


def _sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def convert(
    gcode_path: Path | str,
    config_path: Path | str,
    out_dir: Path | str,
    mode: Mode = Mode.MOCK,
    name: str | None = None,
    generated_at: str | None = None,
) -> ExportResult:
    """convert_text() for files on disk. Raises ConversionError (bad input/config),
    ExportBlocked (production gate) or ValueError (bad module name)."""
    gcode_path = Path(gcode_path)
    cfg = load_config(config_path)
    if mode is Mode.PRODUCTION:
        # Checked before even reading the G-code.
        raise ExportBlocked(production_blockers(cfg))
    text = gcode_path.read_bytes().decode("utf-8-sig")  # same as the app: a BOM is not content
    return convert_text(text, gcode_path.name, cfg, out_dir, mode, name, generated_at)


def convert_text(
    gcode_text: str,
    source_name: str,
    cfg: CellConfig,
    out_dir: Path | str,
    mode: Mode = Mode.MOCK,
    name: str | None = None,
    generated_at: str | None = None,
    slicer: dict | None = None,
) -> ExportResult:
    """G-code text + an in-memory config -> KRL files + report in out_dir/<name>/.

    slicer: when the G-code was made by Soo's slicer (slicer.py), its parts, settings and
    findings. They go into the report, and the G-code itself is written next to the KRL
    as <name>_source.gcode (there is no other copy of it for the KRL->G-code trace).

    source_name is the file name shown in the KRL header (the default module name
    comes from its stem). config_used is written from cfg.raw_text, so unsaved
    edits are recorded exactly as they were used. Raises ConversionError (bad
    input/config), ExportBlocked (production gate, before anything is parsed or
    written) or ValueError (bad module name).
    """
    if mode is Mode.PRODUCTION:
        raise ExportBlocked(production_blockers(cfg))

    check_mock_config(cfg)
    seen = recall(gcode_text, cfg)  # the plan the preview showed, when this is the program just analysed
    if seen is not None:
        toolpath, planned, robot = seen
    else:
        toolpath = build_toolpath_for(gcode_text, cfg)
        planned = plan(toolpath, cfg)
        planned, robot = optimise_and_check(toolpath, planned, cfg)  # the arm's posture, then the check
    if robot.errors:  # only possible with a usable [robot] model
        raise ConversionError("robot", robot.diagnostics)

    name = validate_name(name) if name else default_name(Path(source_name).stem)
    info = header_info(source_name, _sha256(gcode_text.encode("utf-8")), cfg, generated_at, robot)
    krl = emit_mock(toolpath, planned, cfg, name, info)
    report = build_report(mode, toolpath, planned, cfg, krl, info, robot)
    if slicer is not None:
        report["slicer"] = slicer

    target = Path(out_dir) / name
    target.mkdir(parents=True, exist_ok=True)
    keep = {f"{m.name}.{ext}" for m in krl.modules for ext in ("src", "dat")}
    keep |= {f"{name}_report.json", f"{name}_report.md", f"{name}_config_used.toml"}
    if slicer is not None:
        keep.add(f"{name}_source.gcode")
    report["removed_stale_files"] = remove_stale_files(target, name, keep)
    files: dict[str, Path] = {}
    for module in krl.modules:
        # newline="" keeps the CRLF line endings the KRL writer produced.
        for ext, content in (("src", module.src), ("dat", module.dat)):
            path = files[f"{module.name}.{ext}"] = target / f"{module.name}.{ext}"
            path.write_text(content, encoding="utf-8", newline="")
    files["report_json"] = target / f"{name}_report.json"
    files["report_md"] = target / f"{name}_report.md"
    files["config_used"] = target / f"{name}_config_used.toml"
    files["report_json"].write_text(json.dumps(report, indent=2), encoding="utf-8")
    files["report_md"].write_text(render_report_md(report), encoding="utf-8")
    # byte for byte, so its sha256 is the one in the KRL header and the report
    write_config_text(files["config_used"], cfg.raw_text)
    if slicer is not None:  # byte for byte too: the KRL header's source sha256
        files["source"] = target / f"{name}_source.gcode"
        files["source"].write_bytes(gcode_text.encode("utf-8"))
    return ExportResult(mode, name, target, files, krl, report)


def _generated_file_re(name: str) -> re.Pattern[str]:
    n = re.escape(name)
    return re.compile(rf"{n}(?:_P\d\d)?\.(?:src|dat)|{n}_report\.(?:json|md)|{n}_config_used\.toml|{n}_source\.gcode", re.ASCII)


def remove_stale_files(target: Path, name: str, keep: set[str]) -> list[str]:
    """Delete KRL modules a previous export of `name` left in `target` that this
    export does not write again (e.g. part modules of an earlier, longer revision),
    so an old part with live TRIGGERs can't be loaded by mistake. Only files
    matching this program's own output names are touched; returns their names."""
    pattern = _generated_file_re(name)
    removed = []
    for f in sorted(target.iterdir()):
        if f.is_file() and pattern.fullmatch(f.name) and f.name not in keep:
            f.unlink()
            removed.append(f.name)
    return removed


_HEADER_CHECKS = (
    ("Reachability", "reachability"),
    ("Singularities", "singularities"),
    ("Collisions (cell)", "collisions"),
    ("Collisions (as-built)", "as_built_collisions"),
)


def header_info(
    source_name: str,
    source_sha256: str,
    cfg: CellConfig,
    generated_at: str | None = None,
    robot: RobotCheck | None = None,
) -> HeaderInfo:
    labels = check_labels(cfg, robot)
    return HeaderInfo(
        checks=tuple((label, labels[key]) for label, key in _HEADER_CHECKS),
        tool_version=__version__,
        generated_at=generated_at or datetime.now(timezone.utc).isoformat(timespec="seconds"),
        source_name=source_name,
        source_sha256=source_sha256,
        config_name=cfg.path.name if cfg.path else "(unsaved config)",
        config_sha256=cfg.sha256,
    )


def build_report(
    mode: Mode,
    toolpath: Toolpath,
    planned: Plan,
    cfg: CellConfig,
    krl: KrlOutput,
    info: HeaderInfo,
    robot: RobotCheck,
) -> dict:
    diags: list[Diagnostic] = toolpath.diagnostics + planned.diagnostics + robot.diagnostics
    sequence = []
    for item in toolpath.items:
        if isinstance(item, Move):
            sequence.append(
                {
                    "line": item.source.line,
                    "type": item.kind.value,
                    "deposit": item.deposit,
                    "bead": item.bead,
                    "layer": item.layer,
                    "end_mm": [round(v, 4) for v in item.end],
                    "feed_mm_min": item.feed_mm_min,
                }
            )
        elif isinstance(item, DepositEvent):
            sequence.append({"line": item.source.line, "type": item.kind.value, "bead": item.bead})
        elif isinstance(item, DwellEvent):
            sequence.append({"line": item.source.line, "type": item.kind.value, "seconds": item.seconds})
    motions = {m.name: 0 for m in krl.modules}
    for t in krl.trace:
        if t["what"] == "LIN":
            motions[t["module"]] += 1
    return {
        "output_class": OUTPUT_CLASS,
        "mode": mode.value,
        "robot_ready": False,
        "program": krl.name,
        "modules": [{"name": m.name, "role": m.role, "motions": motions[m.name]} for m in krl.modules],
        "generated_at": info.generated_at,
        "tool_version": info.tool_version,
        "source": {"file": info.source_name, "sha256": info.source_sha256},
        "config": {
            "file": info.config_name,
            "sha256": info.config_sha256,
            "sections": {n: s.status.value for n, s in cfg.sections.items()},
            "settings": {
                "arc_chord_tolerance_mm": cfg.arc_chord_tolerance_mm,
                "dwell_p_units": cfg.dwell_p_units,
                "max_motions_per_module": cfg.max_motions_per_module,
            },
        },
        "checks": {
            "gcode_parse": "passed",
            "speed_limits": "passed (against config values)",
            "work_volume": "passed (against config values)",
            **check_labels(cfg, robot),
            "weld_io": "MOCK (no I/O switched)",
        },
        "torch_tilt_from_vertical_deg": round(planned.torch_tilt_deg, 3),
        # "per_move": the G-code sets tool axes (TX TY TZ, docs/ARCHITECTURE.md); else [orientation] throughout
        "orientation": "per_move" if toolpath.has_orientation else "constant",
        "max_torch_tilt_deg": round(planned.max_tilt_deg, 3),
        "stats": toolpath_stats(toolpath, planned),
        "layers": layer_dicts(toolpath),
        "robot": {
            **{k: robot.view[k] for k in ("status", "reason", "model", "summary", "issues")},
            # the turn about the wire chosen per move (poses.py), when the G-code left it free
            **({"optimiser": robot.view["optimiser"]} if "optimiser" in robot.view else {}),
            # which implementation planned the postures: the Rust kernel or the numpy reference (kernel.describe)
            **({"implementation": robot.view["implementation"]} if "implementation" in robot.view else {}),
            "known_gaps": robot_check_gaps(cfg),
        },
        "production_blockers": production_blockers(cfg),
        "removed_stale_files": [],
        "diagnostics": [d.to_dict() for d in diags],
        "sequence": sequence,
        "trace": krl.trace,
    }


def _implementation_md(i: dict | None) -> list[str]:
    """One line: what planned the postures (kernel.describe), and why the Rust kernel was not used."""
    if not i:
        return []
    line = f"- Posture search: {i['posture_search']}"
    if i.get("kernel"):
        line += f"; {i['kernel']}"
    if i.get("kernel_not_used"):
        line += f" (Rust kernel not used: {i['kernel_not_used']})"
    return [line]


def _optimiser_md(o: dict | None) -> list[str]:
    if not o:
        return []
    if o["status"] != "optimised":
        return [f"- Turn about the wire: NOT optimised ({o.get('reason')}); {o['free_moves']} move(s) use the configured turn"]
    return [f"- Turn about the wire chosen for {o['free_moves']} move(s) ({o['turn_step_deg']:g} deg steps, "
            f"{o['rounds']} search round(s)); trade-offs:", *[f"  - {t}" for t in o["tradeoffs"]],
            *[f"  - no pose passes at L{p['line']}: {p['reason']}" for p in o["no_pose"][:20]]]


def toolpath_stats(toolpath: Toolpath, planned: Plan | None) -> dict:
    """est_time_s is rough (length / speed + dwells, first move excluded); None without a plan."""
    return {
        "moves": len(toolpath.moves),
        "beads": toolpath.bead_count,
        "layers": len(toolpath.layers),
        "weld_length_mm": round(toolpath.weld_length_mm, 3),
        "travel_length_mm": round(toolpath.travel_length_mm, 3),
        "est_time_s": round(estimate_time_s(toolpath, planned), 1) if planned else None,
    }


def layer_dicts(toolpath: Toolpath) -> list[dict]:
    return [
        {
            "index": layer.index,
            "z": round(layer.z, 4),
            "beads": list(layer.beads),
            "move_count": layer.move_count,
            "weld_length_mm": round(layer.weld_length_mm, 3),
        }
        for layer in toolpath.layers
    ]


def _slicer_md(sl: dict | None) -> list[str]:
    if not sl:
        return []
    st = sl["settings"]
    bead = sl.get("bead") or {}
    source = ("the config's Bead size ([process], " + str(bead.get("config_status")) + "), also the as-built check's bead"
              if bead.get("source") == "config" else "the slicer's own (the config's [process] is unknown: as-built NOT CHECKED)")
    if bead.get("source") == "config" and not bead.get("in_sync"):
        source = "NOT the config's Bead size: that bead could not be sliced (see SLICE_NOT_REDONE)"
    return [
        "## Made from CAD by the Soo slicer",
        "",
        "Soo generated the G-code from the part model(s) below and saved it next to this report"
        " (`*_source.gcode`). The bead settings are example values, not a qualified weld procedure.",
        "",
        *[f"- Part `{p['name']}` (sha256 `{p['sha256'][:16]}...`): up {p['up']}, turned {p['rotate_deg']} deg,"
          f" centred at X {p['x_mm']} Y {p['y_mm']} mm, size {' x '.join(f'{v:.1f}' for v in p['size_mm'])} mm"
          for p in sl["parts"]],
        f"- Layer height {st['layer_height_mm']} mm, bead width {st['bead_width_mm']} mm, step-over"
        f" {st['step_over_mm']} mm ({st['step_over_pct']:g} % of the width), {st['perimeters']} perimeter(s),"
        f" infill {'on' if st['infill'] else 'off'}, weld speed {st['weld_feed_mm_min']} mm/min",
        f"- Bead size from {source}",
        *[f"- {d['severity']} [{d['code']}]" + (f" L{d['line']}" if d["line"] else "") + f": {d['message']}"
          for d in sl["diagnostics"]],
        "",
    ]


def render_report_md(r: dict) -> str:
    lines = [
        f"# Conversion report: {r['program']}",
        "",
        f"**{r['mode'].upper()} / PREVIEW - {r['output_class']}. Not robot-ready.**",
        "",
        f"- Source: `{r['source']['file']}` (sha256 `{r['source']['sha256'][:16]}...`)",
        f"- Config: `{r['config']['file']}` (sha256 `{r['config']['sha256'][:16]}...`)",
        f"- Generated: {r['generated_at']} by arc3d-krl {r['tool_version']}",
        f"- Moves {r['stats']['moves']}, beads {r['stats']['beads']}, layers {r['stats']['layers']}, "
        f"weld {r['stats']['weld_length_mm']} mm, travel {r['stats']['travel_length_mm']} mm",
        f"- Estimated time: {r['stats']['est_time_s']} s (rough: length / speed + dwells; ignores acceleration, "
        "exact stops and the approach move)",
        "- KRL modules: " + ", ".join(f"{m['name']} ({m['role']}, {m['motions']} LIN)" for m in r["modules"]),
        f"- Removed stale files from an earlier export: {', '.join(r['removed_stale_files']) or 'none'}",
        f"- Torch axis tilt from vertical (work frame): {r['torch_tilt_from_vertical_deg']} deg"
        + (f" for moves without a tool axis; per-move tool axes (TX TY TZ) tilt up to {r['max_torch_tilt_deg']} deg"
           if r["orientation"] == "per_move" else " (constant [orientation])"),
        "",
        *_slicer_md(r.get("slicer")),
        "## Checks",
        "",
        *[f"- {k}: **{v}**" for k, v in r["checks"].items()],
        "",
        "## Config status",
        "",
        *[f"- [{k}] {v}" for k, v in r["config"]["sections"].items()],
        "",
        "## Diagnostics",
        "",
        *([f"- {d['severity']} [{d['code']}] L{d['line']}: {d['message']}" for d in r["diagnostics"]] or ["- none"]),
        "",
        "## Layers",
        "",
        *(
            [
                f"- layer {l['index']}: Z {l['z']} mm, beads {l['beads']}, {l['move_count']} moves, "
                f"weld {l['weld_length_mm']} mm"
                for l in r["layers"]
            ]
            or ["- none"]
        ),
        "",
        "## Robot check",
        "",
        f"- Status: {r['robot']['status']}" + (f" ({r['robot']['reason']})" if r["robot"]["reason"] else ""),
        f"- Configuration: {r['robot']['summary']['branch'] or '-'}; "
        f"as-built check: {r['robot']['summary']['as_built']}",
        *_optimiser_md(r["robot"].get("optimiser")),
        *_implementation_md(r["robot"].get("implementation")),
        *[f"- {i['severity']} [{i['kind']}] L{i['line']}: {i['message']}" for i in r["robot"]["issues"]],
        "- Known gaps:",
        *[f"  - {g}" for g in r["robot"]["known_gaps"]],
        "",
        "## Why production export is blocked",
        "",
        *[f"- {b}" for b in r["production_blockers"]],
        "",
        "## Sequence (G-code line -> action)",
        "",
        "| line | action | deposit | bead | end (mm, work frame) | F mm/min |",
        "|---:|---|---|---:|---|---:|",
    ]
    for s in r["sequence"]:
        end = ", ".join(f"{v:g}" for v in s.get("end_mm", [])) or "-"
        dep = "yes" if s.get("deposit") else ("-" if "deposit" not in s else "no")
        action = f"dwell {s['seconds']:g} s" if "seconds" in s else s["type"]
        lines.append(
            f"| {s['line']} | {action} | {dep} | {s.get('bead') or '-'} | {end} | {s.get('feed_mm_min') or '-'} |"
        )
    return "\n".join(lines) + "\n"
