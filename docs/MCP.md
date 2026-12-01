# Soo as an MCP server

`arc3d-krl mcp` serves the converter to an AI assistant (Claude Desktop, Claude Code, any
[MCP](https://modelcontextprotocol.io) client) over stdio. The assistant can then slice a part,
convert G-code, read the report and explain a diagnostic by calling the real code, the same
functions the app and the command line run, instead of guessing.

> **Everything the tools produce is MOCK / OFFLINE-GENERATED, UNVERIFIED KRL**, exactly as from
> the app. Every tool description and every result says so. Two things no tool can do, and an
> assistant must not be asked to work around:
>
> - **mark a config section verified**, or write `status`, `verified_by` or `verified_on`. A
>   section becomes verified only when a named person signs it, in the app or the file
>   ([MAKING_CONFIG_REAL.md](MAKING_CONFIG_REAL.md));
> - **unblock production export**. `mode: "production"` answers with the reasons it is blocked
>   and writes nothing.

## Install

The MCP SDK is an optional dependency (it is not part of `Soo.exe`):

```powershell
pip install -e ".[app,mcp]"
```

`[app]` brings STEP import (`cascadio`); without it the tools still work for G-code and STL.
Tested with the `mcp` SDK 2.3 and 1.30.

## Register it

Claude Code, from any folder:

```powershell
claude mcp add soo -- arc3d-krl mcp
```

Claude Desktop: *Settings → Developer → Edit Config* (`claude_desktop_config.json`), then
restart it:

```json
{
  "mcpServers": {
    "soo": { "command": "arc3d-krl", "args": ["mcp"] }
  }
}
```

If `arc3d-krl` is not on the PATH of the client (a virtual environment), give the full path of
that environment's interpreter instead: `"command": "C:\\path\\to\\.venv\\Scripts\\python.exe",
"args": ["-m", "arc3d_krl", "mcp"]`.

The server runs on the machine it is started on and takes **file paths** on that machine; give
absolute paths. It uses the same imported packs (`%APPDATA%\arc3d-krl\library`) as the app.

## Tools

| tool | what it does | writes |
|---|---|---|
| `list_library` | Robots and torches a config may name (`[robot] catalog_id`, `[tool] torch_model`), built-in and imported packs. | nothing |
| `get_config` | A cell config as the app's editor shows it: each section's status, sign-off, note and values, the `[gcode]` / `[krl]` settings, warnings, and the production blockers. | nothing |
| `set_config_value` | Sets **one** value (`section`, `key`, `value`) and saves the config, validated like an edit in the app; an invalid value changes nothing. `section` is a config section or `gcode` / `krl`; key `note` sets the section's note. The section keeps its status. | `config_path`, or a **new** file `save_as` |
| `slice_part` | Slices one STEP/STL part to G-code. Optional `slice_settings` (`step_over_pct`, `perimeters`, `infill`, `infill_angle_deg`, `weld_feed_mm_min`, `max_overhang_deg`, `seam_step_deg`, `tilt_torch`), `up` and `rotate_deg`. The bead comes from the config's `[process]`. | `out_dir/<part>.gcode` (an existing file only with `overwrite`) |
| `convert` | G-code (or a STEP/STL part, sliced first) + config → mock KRL, through the whole pipeline: toolpath, plan, posture planning, robot check, KRL, report. Answers `written` with the report summary, `errors` with the diagnostics (nothing written), or `blocked` for `mode: "production"`. | `out_dir/<module name>/` only |
| `get_report` | A conversion's report from its `*_report.json` or folder: checks (what passed, what was NOT CHECKED), diagnostics (errors first, counted per code), the robot check and its known gaps, section statuses, production blockers. | nothing |
| `explain_diagnostic` | One diagnostic code: the stage (source file and lines) that raises it and, per occurrence, the message, the offending G-code line and the KRL lines written for it. From a report (`report_path`), or for input that did not convert from `source_path` + `config_path` (analysed as the app does). | nothing |

What `set_config_value` refuses, with the reason in the error:

- the keys `status`, `verified_by`, `verified_on`, in any section and any spelling;
- any change to a section that is `verified` (a changed value needs a new verification by a
  person);
- giving values to a section whose status is `unknown` (that is choosing a status);
- `save_as` over a file that exists.

## Long calls

Slicing a big part and the robot planning of a long program take minutes. Those tools
(`slice_part`, `convert`, `explain_diagnostic` on a source file) run off the server's event
loop and send an MCP progress notification every 2 s with the phase the app's progress pill
shows ("Robot check (3/7), 42 s"), to clients that ask for progress. A client that shows no
progress just waits; a client-side tool timeout shorter than the conversion will cut the call
off, and the conversion then stops at its next progress report (when the client cancels).
Calls are independent: nothing is kept between them, so a part is sliced again by `convert`
after `slice_part` unless you pass it the `.gcode` that `slice_part` wrote.

## Limits

- One part per `slice_part` / `convert` call (the app's plate holds several).
- `explain_diagnostic` has no catalogue of meanings: the explanation is the converter's own
  message for each occurrence plus where it is raised.
- The report summary leaves out the per-move tables (`sequence`, `trace`, `layers`); they are
  in the report file.

Code: `src/arc3d_krl/mcp_tools.py` (the tools, no SDK needed), `src/arc3d_krl/mcp_server.py`
(registration, progress), tests in `tests/test_mcp.py`.
