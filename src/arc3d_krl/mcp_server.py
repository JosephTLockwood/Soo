"""The MCP server: `arc3d-krl mcp` (stdio). Registers the functions of mcp_tools.py as tools.

This is the only module that imports the `mcp` SDK (optional: pip install arc3d-krl[mcp]), and
nothing imports this module except the `mcp` command, so the converter, the app and Soo.exe do
not need the SDK. Written for the SDK's 2.x line (MCPServer); the 1.x line (FastMCP, the same
decorator API) is used when that is what is installed.

Long calls (slicing, the robot planning of a conversion: minutes on a big part) run in a worker
thread as one progress job (progress.py); while they run, the job's phase is sent to the client
as MCP progress notifications every PROGRESS_INTERVAL_S, for clients that ask for progress. A
call the client cancels stops the work at its next progress report.
"""

from __future__ import annotations

import functools
import threading
from typing import Any, Callable

import anyio

try:  # SDK 2.x
    from mcp.server.mcpserver import Context, MCPServer
    from mcp.server.mcpserver.exceptions import ToolError as SdkToolError
except ImportError:  # SDK 1.x
    from mcp.server.fastmcp import Context
    from mcp.server.fastmcp import FastMCP as MCPServer
    from mcp.server.fastmcp.exceptions import ToolError as SdkToolError
from mcp.types import ToolAnnotations

from . import mcp_tools, progress

PROGRESS_INTERVAL_S = 2.0

INSTRUCTIONS = (
    "Soo (arc3d-krl) converts Siemens NX G-code, or a STEP/STL part it slices itself, to KUKA KRL for a wire-arc "
    "additive cell. EVERYTHING these tools produce is MOCK / UNVERIFIED: offline-generated KRL that has never run "
    "on the robot and is not robot-ready. Say so whenever you report a result. Production export is always "
    "blocked, and a config section becomes 'verified' only by a named person's sign-off: no tool can do either, "
    "and you must not suggest working around them (for instance by editing the .toml status by other means). "
    "Typical use: get_config -> (slice_part) -> convert -> get_report / explain_diagnostic. Paths are files on "
    "the machine the server runs on; give absolute paths."
)

_READ = ToolAnnotations(readOnlyHint=True, openWorldHint=False)
_WRITE = ToolAnnotations(readOnlyHint=False, destructiveHint=False, openWorldHint=False)
_EDIT = ToolAnnotations(readOnlyHint=False, destructiveHint=True, idempotentHint=True, openWorldHint=False)


def _label(snap: dict[str, Any]) -> str:
    if not snap.get("active"):
        return "working"
    text = snap.get("label") or snap.get("phase") or "working"
    if snap.get("total"):
        text += f" ({snap['done']}/{snap['total']})"
    if snap.get("rounds"):
        text += f", round {snap['round']} of at most {snap['rounds']}"
    return f"{text}, {snap['elapsed_s']:.0f} s"


def _call(fn: Callable[..., dict[str, Any]], *args: Any, **kwargs: Any) -> dict[str, Any]:
    """A refusal or a bad call reaches the client as a tool error with its message (any other
    exception would arrive without one)."""
    try:
        return fn(*args, **kwargs)
    except mcp_tools.ToolError as exc:
        raise SdkToolError(str(exc)) from exc


async def _long(ctx: Context | None, fn: Callable[..., dict[str, Any]], *args: Any, **kwargs: Any) -> dict[str, Any]:
    """Run fn off the event loop as one progress job, reporting its phase to the client."""
    stop = threading.Event()

    def work() -> dict[str, Any]:
        with progress.job(), progress.cancel_when(stop.is_set):
            return _call(fn, *args, **kwargs)

    async def report() -> None:
        ticks = 0
        while True:
            await anyio.sleep(PROGRESS_INTERVAL_S)
            ticks += 1  # MCP progress must rise; the phases restart, so the count of reports is sent
            if ctx is not None:
                await ctx.report_progress(ticks, None, _label(progress.snapshot()))

    try:
        async with anyio.create_task_group() as tg:
            tg.start_soon(report)
            try:
                return await anyio.to_thread.run_sync(work, abandon_on_cancel=True)
            finally:
                tg.cancel_scope.cancel()
    finally:
        stop.set()  # cancelled by the client: the thread stops at its next progress report


def build_server() -> MCPServer:
    server = MCPServer("soo-arc3d-krl", instructions=INSTRUCTIONS)
    tool = functools.partial(server.tool, structured_output=True)

    @tool(annotations=_READ, description=(
        "List the robots and torches of Soo's library (built-in and imported packs): the ids a config may name "
        "as [robot] catalog_id and [tool] torch_model. Library values are nominal data-sheet / CAD values, NOT "
        "measured on the cell."))
    def list_library() -> dict[str, Any]:
        return _call(mcp_tools.list_library)

    @tool(annotations=_READ, description=(
        "Read a Soo cell config (.toml): every section with its status (unknown | mock | verified), sign-off "
        "(verified_by / verified_on), note and values, the [gcode] and [krl] converter settings, config warnings "
        "and the reasons production export is blocked. MOCK / UNVERIFIED: 'mock' values are examples, not the "
        "real cell."))
    def get_config(config_path: str) -> dict[str, Any]:
        return _call(mcp_tools.get_config, config_path)

    @tool(annotations=_EDIT, description=(
        "Set ONE value in a cell config file and save it: section + key + value (JSON: number, text, true/false, "
        "list or object), validated by the same checks as the app; an invalid value changes nothing. section is a "
        "config section (e.g. 'speeds', 'limits', 'process') or 'gcode' / 'krl' for converter settings; key 'note' "
        "sets the section's note. Writes config_path itself, or a NEW file when save_as is given (never over "
        "another existing file). REFUSED, always: status, verified_by, verified_on (a section is marked verified "
        "only by a named person in the Soo app), any change to a verified section, and filling in a section whose "
        "status is unknown. The section keeps its status; the config stays MOCK / UNVERIFIED."))
    def set_config_value(config_path: str, section: str, key: str, value: Any, save_as: str | None = None) -> dict[str, Any]:
        return _call(mcp_tools.set_config_value, config_path, section, key, value, save_as)

    @tool(annotations=_WRITE, description=(
        "Slice one STEP/STL part into G-code with Soo's slicer and write it to out_dir/<part name>.gcode (an "
        "existing file only with overwrite=true). The bead (width, layer height) and the torch-tilt limits come "
        "from the config's [process] and [deposition]. slice_settings (optional): step_over_pct, perimeters, "
        "infill, infill_angle_deg, weld_feed_mm_min, max_overhang_deg, seam_step_deg, tilt_torch. up: which part "
        "axis points up (+Z -Z +Y -Y +X -X); rotate_deg: turn about vertical. Returns the G-code path, stats and "
        "the slicer's findings (overhangs, thin walls). Can take minutes for a big part; progress is reported. "
        "The result is example G-code, not a qualified weld procedure: MOCK / UNVERIFIED."))
    async def slice_part(model_path: str, config_path: str, out_dir: str, slice_settings: dict[str, Any] | None = None,
                         up: str | None = None, rotate_deg: float | None = None, overwrite: bool = False,
                         ctx: Context = None) -> dict[str, Any]:  # type: ignore[assignment]
        return await _long(ctx, mcp_tools.slice_part, model_path, config_path, out_dir, slice_settings, up, rotate_deg, overwrite)

    @tool(annotations=_WRITE, description=(
        "Convert G-code (or a STEP/STL part, which is sliced first) with a cell config to MOCK KUKA KRL: runs the "
        "real pipeline (toolpath, plan, posture planning, robot check, KRL, report) and writes .src/.dat, "
        "<name>_report.json/.md and <name>_config_used.toml into out_dir/<module name>/ (only there; stale "
        "modules of an earlier export of the same name are removed). Returns status 'written' with the report "
        "summary (checks, diagnostics, robot check, production blockers), or status 'errors' with the "
        "diagnostics when the input does not convert (nothing written). mode 'production' is ALWAYS blocked: it "
        "returns status 'blocked' with the reasons and writes nothing. The output is OFFLINE-GENERATED, "
        "UNVERIFIED KRL: never robot-ready. Can take minutes; progress is reported."))
    async def convert(source_path: str, config_path: str, out_dir: str, name: str | None = None, mode: str = "mock",
                      slice_settings: dict[str, Any] | None = None, up: str | None = None, rotate_deg: float | None = None,
                      ctx: Context = None) -> dict[str, Any]:  # type: ignore[assignment]
        return await _long(ctx, mcp_tools.convert, source_path, config_path, out_dir, name, mode, slice_settings, up, rotate_deg)

    @tool(annotations=_READ, description=(
        "Read a conversion's report (a *_report.json file, or the folder `convert` wrote): checks (what passed, "
        "what was NOT CHECKED), diagnostics (errors first, capped at max_diagnostics, with counts per code), the "
        "robot check with its known gaps, config section statuses and the production blockers. The per-move "
        "tables stay in the file; use explain_diagnostic for one code. The report describes MOCK / UNVERIFIED "
        "output."))
    def get_report(report_path: str, max_diagnostics: int = mcp_tools.MAX_DIAGNOSTICS) -> dict[str, Any]:
        return _call(mcp_tools.get_report, report_path, max_diagnostics)

    @tool(annotations=_READ, description=(
        "Explain one diagnostic code (e.g. from convert or get_report): which converter stage raises it (source "
        "file and lines), and for each occurrence its message, the offending G-code line and the KRL lines "
        "written for that line (module + line: the KRL trace). Give report_path for a conversion that was "
        "written, or source_path + config_path for input that failed to convert: that analyses it as the app "
        "does (may take minutes; nothing is written). MOCK / UNVERIFIED output."))
    async def explain_diagnostic(code: str, report_path: str | None = None, source_path: str | None = None,
                                 config_path: str | None = None, max_occurrences: int = 10,
                                 ctx: Context = None) -> dict[str, Any]:  # type: ignore[assignment]
        return await _long(ctx, mcp_tools.explain_diagnostic, code, report_path, source_path, config_path, max_occurrences)

    return server


def main() -> None:
    """Serve on stdio (stdout carries the protocol; the SDK logs to stderr)."""
    server = build_server()
    server.run(transport="stdio")
