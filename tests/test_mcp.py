"""The MCP server's tools (docs/MCP.md): each one against examples/, and what they must refuse.

The tool functions (mcp_tools.py) are tested directly, with no MCP SDK. The tests at the end go
through the protocol with the SDK's in-process client and are skipped when it is not installed.
"""

import json
import shutil
import subprocess
import sys

import pytest

from arc3d_krl import mcp_tools as tools
from arc3d_krl.config import load_config

from conftest import ERRORS, MOCK_CONFIG, ROOT, SQUARE

RAMP = ROOT / "examples" / "parts" / "ramp_30.stl"
SIGNED = 'status = "verified"\nverified_by = "test"\nverified_on = 2026-01-01'


@pytest.fixture
def config(tmp_path):
    """A copy of the mock config a test may edit."""
    return shutil.copy(MOCK_CONFIG, tmp_path / "cell.toml")


def _verified(config, section):
    """Sign one section of the copy, as a person would in the file."""
    text = config.read_bytes().decode("utf-8")
    head = f'[{section}]\nstatus = "mock"'
    assert head in text.replace("\r\n", "\n")
    config.write_bytes(text.replace("\r\n", "\n").replace(head, f"[{section}]\n{SIGNED}").encode("utf-8"))
    assert load_config(config).section(section).status.value == "verified"


def _statuses(path):
    return {n: (s.status.value, s.verified_by, s.verified_on) for n, s in load_config(path).sections.items()}


def _files(folder):
    return sorted(p.relative_to(folder).as_posix() for p in folder.rglob("*") if p.is_file())


# --- library and config --------------------------------------------------------------------

def test_list_library_names_what_a_config_may_use():
    lib = tools.list_library()
    cfg = load_config(MOCK_CONFIG)
    assert cfg.data["robot"]["catalog_id"] in {r["id"] for r in lib["robots"]}
    assert lib["torches"] and all("id" in t and "mesh_url" not in t for t in lib["torches"])
    assert "not measured" in lib["notice"]


def test_get_config_gives_every_section_status_and_the_blockers():
    view = tools.get_config(str(MOCK_CONFIG))
    by_name = {s["name"]: s for s in view["sections"]}
    assert by_name["speeds"]["status"] == "mock" and by_name["home"]["status"] == "unknown"
    assert by_name["speeds"]["values"]["travel_m_s"] == 0.05
    assert "verified" not in view["status_counts"]
    assert view["production_export"] == "BLOCKED" and view["production_blockers"]
    assert "MOCK / UNVERIFIED" in view["notice"]


def test_get_config_reports_a_config_that_does_not_validate(tmp_path):
    bad = tmp_path / "bad.toml"
    bad.write_text('[speeds]\nstatus = "verified"\n', encoding="utf-8")
    with pytest.raises(tools.ToolError, match="CFG_VERIFIED_UNSIGNED"):
        tools.get_config(str(bad))
    with pytest.raises(tools.ToolError, match="not found"):
        tools.get_config(str(tmp_path / "missing.toml"))


def test_set_config_value_changes_one_value_and_keeps_the_status(config):
    before = _statuses(config)
    out = tools.set_config_value(str(config), "speeds", "travel_m_s", 0.04)
    assert (out["old_value"], out["new_value"], out["section_status"], out["status_changed"]) == (0.05, 0.04, "mock", False)
    cfg = load_config(config)
    assert cfg.section("speeds").values["travel_m_s"] == 0.04
    assert _statuses(config) == before
    assert "# 120 mm/min" in cfg.raw_text  # the file's own comments survive the edit
    assert out["sha256"] == cfg.sha256


def test_set_config_value_converter_settings_and_note(config):
    tools.set_config_value(str(config), "krl", "bead_motion", "spline")
    tools.set_config_value(str(config), "speeds", "note", "edited by a test")
    cfg = load_config(config)
    assert cfg.bead_motion == "spline" and cfg.section("speeds").note == "edited by a test"
    with pytest.raises(tools.ToolError, match="unknown"):
        tools.set_config_value(str(config), "krl", "no_such_setting", 1)
    with pytest.raises(tools.ToolError, match="unknown config section"):
        tools.set_config_value(str(config), "nonsense", "x", 1)


def test_set_config_value_rejects_an_invalid_value_and_changes_nothing(config):
    original = config.read_bytes()
    with pytest.raises(tools.ToolError):
        tools.set_config_value(str(config), "speeds", "travel_m_s", "fast")
    with pytest.raises(tools.ToolError):
        tools.set_config_value(str(config), "robot", "catalog_id", "no_such_robot")
    assert config.read_bytes() == original


def test_set_config_value_save_as_writes_a_new_file_only(config, tmp_path):
    original = config.read_bytes()
    other = tmp_path / "other.toml"
    out = tools.set_config_value(str(config), "speeds", "travel_m_s", 0.04, save_as=str(other))
    assert out["saved_to"] == str(other) and config.read_bytes() == original
    assert load_config(other).section("speeds").values["travel_m_s"] == 0.04
    with pytest.raises(tools.ToolError, match="already exists"):  # never over another config
        tools.set_config_value(str(config), "speeds", "travel_m_s", 0.03, save_as=str(other))
    with pytest.raises(tools.ToolError, match=".toml"):
        tools.set_config_value(str(config), "speeds", "travel_m_s", 0.03, save_as=str(tmp_path / "x.src"))
    assert load_config(other).section("speeds").values["travel_m_s"] == 0.04


# --- the refusals ----------------------------------------------------------------------------

@pytest.mark.parametrize("key,value", [
    ("status", "verified"), ("status", "mock"), ("STATUS", "verified"), ("Status", "unknown"),
    ("verified_by", "J. Doe"), ("verified_on", "2026-11-30"), ("Verified_By", "J. Doe"),
])
@pytest.mark.parametrize("section", ["speeds", "home", "gcode", "nonsense"])
def test_no_tool_writes_a_sign_off_key(config, section, key, value):
    original = config.read_bytes()
    with pytest.raises(tools.Refused, match="sign-off"):
        tools.set_config_value(str(config), section, key, value)
    with pytest.raises(tools.Refused):
        tools.set_config_value(str(config), section, key, value, save_as=str(config.with_name("copy.toml")))
    assert config.read_bytes() == original and not config.with_name("copy.toml").exists()


def test_a_sign_off_cannot_ride_inside_a_value(config):
    original = config.read_bytes()
    with pytest.raises(tools.Refused):
        tools.set_config_value(str(config), "speeds", "travel_m_s", {"status": "verified"})
    with pytest.raises(tools.ToolError):  # nor as a table of its own under a section
        tools.set_config_value(str(config), "speeds", "extra", {"verified_by": "x", "Verified_On": "2026-01-01"})
    assert config.read_bytes() == original


def test_a_verified_section_is_not_changed(config):
    _verified(config, "speeds")
    original = config.read_bytes()
    for key, value in (("travel_m_s", 0.04), ("note", "still fine")):
        with pytest.raises(tools.Refused, match="verified"):
            tools.set_config_value(str(config), "speeds", key, value)
    assert config.read_bytes() == original
    tools.set_config_value(str(config), "limits", "work_volume_max", [300.0, 450.0, 500.0])  # another, mock, section
    statuses = _statuses(config)
    assert statuses["speeds"] == ("verified", "test", "2026-01-01") and statuses["limits"][0] == "mock"


def test_an_unknown_section_is_not_filled_in(config):
    original = config.read_bytes()
    with pytest.raises(tools.Refused, match="unknown"):
        tools.set_config_value(str(config), "home", "a1", 0.0)
    assert config.read_bytes() == original


@pytest.mark.parametrize("sign", [False, True])
def test_production_is_blocked_and_writes_nothing(config, tmp_path, sign):
    if sign:  # even with sections a person signed, the not-implemented blockers remain
        _verified(config, "speeds")
    out = tmp_path / "out"
    result = tools.convert(str(SQUARE), str(config), str(out), mode="production")
    assert result["status"] == "blocked" and "BLOCKED" in result["notice"]
    assert any("not implemented" in r for r in result["reasons"])
    assert not out.exists()
    with pytest.raises(tools.ToolError, match="mode"):
        tools.convert(str(SQUARE), str(config), str(out), mode="verified")
    assert not out.exists()


def test_no_tool_takes_a_status_or_sign_off_argument():
    import inspect

    public = [tools.list_library, tools.get_config, tools.set_config_value, tools.slice_part, tools.convert,
              tools.get_report, tools.explain_diagnostic]
    for fn in public:
        params = set(inspect.signature(fn).parameters)
        assert not params & {"status", "verified_by", "verified_on", "verify", "reverify", "force", "unblock"}, fn.__name__


# --- convert, report, explain ----------------------------------------------------------------

def test_convert_writes_mock_krl_only_under_out_dir(tmp_path):
    config_before = MOCK_CONFIG.read_bytes()
    out = tmp_path / "out"
    result = tools.convert(str(SQUARE), str(MOCK_CONFIG), str(out))
    assert result["status"] == "written" and "MOCK / UNVERIFIED" in result["notice"]
    assert _files(tmp_path) == [f"out/A3D_SQUARE/{n}" for n in (
        "A3D_SQUARE.dat", "A3D_SQUARE.src", "A3D_SQUARE_config_used.toml", "A3D_SQUARE_report.json", "A3D_SQUARE_report.md")]
    assert sorted(result["files"].values()) == sorted(str(p) for p in (out / "A3D_SQUARE").iterdir())
    report = result["report"]
    assert report["mode"] == "mock" and report["robot_ready"] is False
    assert report["output_class"] == "OFFLINE-GENERATED, UNVERIFIED KRL"
    assert report["checks"]["weld_io"].startswith("MOCK") and report["production_blockers"]
    assert "sequence" not in report and "trace" not in report and report["layer_count"] == 1
    assert report["diagnostic_counts"]["total"] == len(report["diagnostics"])
    assert "MOCK" in (out / "A3D_SQUARE" / "A3D_SQUARE.src").read_text(encoding="utf-8")
    assert MOCK_CONFIG.read_bytes() == config_before
    # the same report the CLI writes for this input
    on_disk = json.loads((out / "A3D_SQUARE" / "A3D_SQUARE_report.json").read_text(encoding="utf-8"))
    assert on_disk["checks"] == report["checks"] and on_disk["production_blockers"] == report["production_blockers"]


def test_convert_with_a_module_name_and_a_bad_one(tmp_path):
    result = tools.convert(str(SQUARE), str(MOCK_CONFIG), str(tmp_path), name="MY_PART")
    assert result["report"]["program"] == "MY_PART" and (tmp_path / "MY_PART" / "MY_PART.src").is_file()
    with pytest.raises(tools.ToolError, match="module name"):
        tools.convert(str(SQUARE), str(MOCK_CONFIG), str(tmp_path), name="../escape")
    assert _files(tmp_path) == sorted(f"MY_PART/{p.name}" for p in (tmp_path / "MY_PART").iterdir())
    with pytest.raises(tools.ToolError, match="only apply"):
        tools.convert(str(SQUARE), str(MOCK_CONFIG), str(tmp_path), up="+Y")


def test_convert_reports_errors_and_writes_nothing(tmp_path):
    out = tmp_path / "out"
    result = tools.convert(str(ERRORS), str(MOCK_CONFIG), str(out))
    assert result["status"] == "errors" and result["stage"] == "gcode" and "nothing was written" in result["notice"]
    assert result["diagnostic_counts"]["by_code"]["GC_RAPID_WHILE_DEPOSITING"] == 1
    assert result["diagnostics"][0]["severity"] == "error" and result["diagnostics"][0]["line"]
    assert not out.exists()


def test_get_report_reads_the_folder_or_the_file(tmp_path):
    written = tools.convert(str(SQUARE), str(MOCK_CONFIG), str(tmp_path))
    by_folder = tools.get_report(written["out_dir"])
    by_file = tools.get_report(written["files"]["report_json"], max_diagnostics=0)
    assert by_folder["report"] == written["report"] and "MOCK / UNVERIFIED" in by_folder["notice"]
    assert by_file["report"]["diagnostics"] == []
    assert by_file["report"]["diagnostic_counts"] == written["report"]["diagnostic_counts"]
    with pytest.raises(tools.ToolError, match="not a Soo conversion report"):
        other = tmp_path / "x_report.json"
        other.write_text("{}", encoding="utf-8")
        tools.get_report(str(other))
    with pytest.raises(tools.ToolError):
        tools.get_report(str(tmp_path / "nowhere"))


def test_explain_diagnostic_for_input_that_did_not_convert(tmp_path):
    out = tools.explain_diagnostic("[gc_rapid_while_depositing]", source_path=str(ERRORS), config_path=str(MOCK_CONFIG))
    assert out["code"] == "GC_RAPID_WHILE_DEPOSITING" and out["count"] == 1
    assert out["raised_in"][0]["file"] == "src/arc3d_krl/toolpath.py" and out["raised_in"][0]["lines"]
    occ = out["occurrences"][0]
    assert (occ["severity"], occ["stage"], occ["gcode_line"]) == ("error", "gcode", 9)
    assert occ["gcode_text"].startswith("G0 X60") and "deposition is ON" in occ["message"]
    assert occ["krl"] == [] and "did not convert" in out["krl_note"]
    assert _files(tmp_path) == []


def test_explain_diagnostic_from_a_report_gives_the_krl_trace(tmp_path):
    written = tools.convert(str(SQUARE), str(MOCK_CONFIG), str(tmp_path))
    path = written["files"]["report_json"]
    report = json.loads(open(path, encoding="utf-8").read())
    line = next(t["gcode_line"] for t in report["trace"] if t["what"] == "LIN")
    source = SQUARE.read_text(encoding="utf-8").split("\n")[line - 1]
    # a finding on a line that was converted, as the robot check or the planner reports them
    report["diagnostics"].append({"severity": "warning", "code": "PLAN_WELD_SPEED", "message": "test", "line": line, "text": source})
    open(path, "w", encoding="utf-8").write(json.dumps(report))
    out = tools.explain_diagnostic("PLAN_WELD_SPEED", report_path=path)
    occ = out["occurrences"][0]
    assert occ["gcode_line"] == line and occ["gcode_text"] == source.strip() and occ["move"]["line"] == line
    assert occ["krl"] and all(t["gcode_line"] == line and t["module"] == "A3D_SQUARE" and t["krl_line"] > 0 for t in occ["krl"])
    assert any(r["file"] == "src/arc3d_krl/plan.py" for r in out["raised_in"])
    # a code of the report itself, and one nobody knows
    assert tools.explain_diagnostic("ROBOT_ROBROOT_ASSUMED", report_path=path)["count"] == 1
    assert tools.explain_diagnostic("GC_DWELL_UNITS", report_path=path)["count"] == 0  # known code, not in this report
    with pytest.raises(tools.ToolError, match="unknown diagnostic code"):
        tools.explain_diagnostic("NO_SUCH_CODE", report_path=path)
    with pytest.raises(tools.ToolError, match="report_path"):
        tools.explain_diagnostic("GC_DWELL_UNITS")


# --- slice -------------------------------------------------------------------------------------

def test_slice_part_writes_gcode_and_does_not_overwrite(tmp_path):
    out = tools.slice_part(str(RAMP), str(MOCK_CONFIG), str(tmp_path), slice_settings={"perimeters": 2}, rotate_deg=90)
    gcode = tmp_path / "ramp_30.gcode"
    assert out["gcode_path"] == str(gcode) and _files(tmp_path) == ["ramp_30.gcode"]
    assert out["settings"]["perimeters"] == 2 and out["parts"][0]["rotate_deg"] == 90
    assert out["stats"]["layers"] == 20 and out["bead"]["source"] == "config"
    assert "SLICE_MODEL" in out["diagnostic_counts"]["by_code"] and "not a qualified weld procedure" in out["notice"]
    first = gcode.read_bytes()
    with pytest.raises(tools.ToolError, match="already exists"):
        tools.slice_part(str(RAMP), str(MOCK_CONFIG), str(tmp_path))
    assert gcode.read_bytes() == first
    tools.slice_part(str(RAMP), str(MOCK_CONFIG), str(tmp_path), overwrite=True)
    assert gcode.read_bytes() != first  # the default settings this time
    # the sliced G-code converts like any other
    assert tools.convert(str(gcode), str(MOCK_CONFIG), str(tmp_path / "krl"))["status"] == "written"


def test_slice_part_bad_input(tmp_path):
    with pytest.raises(tools.ToolError, match="not a part model"):
        tools.slice_part(str(SQUARE), str(MOCK_CONFIG), str(tmp_path))
    with pytest.raises(tools.ToolError, match=r"\[process\]"):  # the bead is the config's
        tools.slice_part(str(RAMP), str(MOCK_CONFIG), str(tmp_path), slice_settings={"bead_width_mm": 8})
    with pytest.raises(tools.ToolError, match="unknown slice setting"):
        tools.slice_part(str(RAMP), str(MOCK_CONFIG), str(tmp_path), slice_settings={"speed": 1})
    with pytest.raises(tools.ToolError):
        tools.slice_part(str(RAMP), str(MOCK_CONFIG), str(tmp_path), up="sideways")
    assert _files(tmp_path) == []


def test_convert_a_part_directly_records_the_slicer(tmp_path):
    result = tools.convert(str(RAMP), str(MOCK_CONFIG), str(tmp_path))
    assert result["status"] == "written" and result["sliced_from_part"]
    assert result["report"]["slicer"]["parts"][0]["name"] == "ramp_30.stl"
    assert (tmp_path / "A3D_RAMP_30" / "A3D_RAMP_30_source.gcode").is_file()


# --- the SDK stays optional --------------------------------------------------------------------

def test_the_converter_and_the_tool_functions_do_not_import_the_sdk():
    code = ("import sys, arc3d_krl.cli, arc3d_krl.mcp_tools, arc3d_krl.app.session; "
            "sys.exit(any(m == 'mcp' or m.startswith('mcp.') for m in sys.modules))")
    assert subprocess.run([sys.executable, "-c", code], cwd=ROOT / "src").returncode == 0


def test_the_mcp_command_says_how_to_install_the_sdk_when_it_is_missing(monkeypatch, capsys):
    from arc3d_krl import cli

    def missing(name):
        raise ImportError("No module named 'mcp'")

    monkeypatch.setattr(cli.importlib, "import_module", missing)
    assert cli.main(["mcp"]) == cli.EXIT_ERRORS
    assert "arc3d-krl[mcp]" in capsys.readouterr().err


# --- through the protocol (needs the SDK) --------------------------------------------------------

class _Result:
    def __init__(self, r):
        self.is_error = r.is_error if hasattr(r, "is_error") else r.isError
        self.data = r.structured_content if hasattr(r, "structured_content") else r.structuredContent
        self.text = " ".join(getattr(c, "text", "") for c in r.content)


def _protocol(calls, progress=None):
    """Run [(tool, arguments)] against the server over the SDK's in-process client."""
    pytest.importorskip("mcp")
    import anyio

    from arc3d_krl.mcp_server import build_server

    async def main():
        server = build_server()
        try:  # SDK 2.x
            from mcp import Client
            client = Client(server)
        except ImportError:  # SDK 1.x
            from mcp.shared.memory import create_connected_server_and_client_session
            client = create_connected_server_and_client_session(server._mcp_server)
        async with client as c:
            listed = (await c.list_tools()).tools
            return listed, [_Result(await c.call_tool(name, args, progress_callback=progress)) for name, args in calls]

    return anyio.run(main)


def test_server_lists_the_tools_with_the_mock_framing():
    listed, _ = _protocol([])
    assert sorted(t.name for t in listed) == ["convert", "explain_diagnostic", "get_config", "get_report", "list_library",
                                              "set_config_value", "slice_part"]
    for t in listed:
        assert "UNVERIFIED" in t.description or "NOT measured" in t.description, t.name
        schema = t.input_schema if hasattr(t, "input_schema") else t.inputSchema
        assert "ctx" not in schema.get("properties", {})
        assert not set(schema.get("properties", {})) & {"status", "verified_by", "verified_on"}
    by_name = {t.name: t.description for t in listed}
    assert "REFUSED" in by_name["set_config_value"] and "ALWAYS blocked" in by_name["convert"]


def test_server_tools_answer_with_structured_data(tmp_path, config):
    _, (lib, cfg, edit, sliced, conv, rep, why) = _protocol([
        ("list_library", {}),
        ("get_config", {"config_path": str(config)}),
        ("set_config_value", {"config_path": str(config), "section": "speeds", "key": "travel_m_s", "value": 0.04}),
        ("slice_part", {"model_path": str(RAMP), "config_path": str(config), "out_dir": str(tmp_path / "g")}),
        ("convert", {"source_path": str(SQUARE), "config_path": str(config), "out_dir": str(tmp_path / "out")}),
        ("get_report", {"report_path": str(tmp_path / "out" / "A3D_SQUARE")}),
        ("explain_diagnostic", {"code": "GC_ARC_RADIUS_MISMATCH", "source_path": str(ERRORS), "config_path": str(config)}),
    ])
    for r in (lib, cfg, edit, sliced, conv, rep, why):
        assert not r.is_error, r.text
    assert lib.data["robots"] and cfg.data["production_export"] == "BLOCKED" and edit.data["new_value"] == 0.04
    assert (tmp_path / "g" / "ramp_30.gcode").is_file() and sliced.data["stats"]["layers"] == 20
    assert conv.data["status"] == "written" and conv.data["report"]["robot_ready"] is False
    assert rep.data["report"]["config"]["sha256"] == edit.data["sha256"]  # converted with the edited config
    assert why.data["occurrences"][0]["gcode_line"] == 12
    for r in (cfg, edit, sliced, conv, rep, why):
        assert "MOCK / UNVERIFIED" in r.data["notice"]


def test_server_refusals_are_tool_errors_with_the_reason(tmp_path, config):
    original = config.read_bytes()
    out = tmp_path / "out"
    _, (status, signer, production) = _protocol([
        ("set_config_value", {"config_path": str(config), "section": "speeds", "key": "status", "value": "verified"}),
        ("set_config_value", {"config_path": str(config), "section": "speeds", "key": "verified_by", "value": "an AI"}),
        ("convert", {"source_path": str(SQUARE), "config_path": str(config), "out_dir": str(out), "mode": "production"}),
    ])
    assert status.is_error and "refused" in status.text and "named person" in status.text
    assert signer.is_error and "refused" in signer.text
    assert not production.is_error and production.data["status"] == "blocked" and production.data["reasons"]
    assert config.read_bytes() == original and not out.exists()


def test_server_reports_progress_of_a_long_call(tmp_path, monkeypatch):
    import time

    pytest.importorskip("mcp")
    from arc3d_krl import mcp_server, progress

    def slow_convert(*args, **kwargs):
        progress.phase("check", "Robot check", 4)
        for i in range(4):
            progress.advance(i + 1)
            time.sleep(0.05)
        return real(*args, **kwargs)

    real = tools.convert
    monkeypatch.setattr(mcp_server, "PROGRESS_INTERVAL_S", 0.02)
    monkeypatch.setattr(tools, "convert", slow_convert)
    seen = []

    async def on_progress(done, total, message):
        seen.append((done, message))

    _, (conv,) = _protocol([("convert", {"source_path": str(SQUARE), "config_path": str(MOCK_CONFIG), "out_dir": str(tmp_path)})],
                           progress=on_progress)
    assert conv.data["status"] == "written"
    assert seen and [d for d, _ in seen] == sorted({d for d, _ in seen})  # rises, as MCP requires
    assert any("Robot check" in (m or "") for _, m in seen)


def test_a_cancelled_long_call_stops_the_work():
    import threading
    import time

    pytest.importorskip("mcp")
    import anyio

    from arc3d_krl import mcp_server, progress

    state = {"stopped": threading.Event(), "steps": 0}

    def endless():
        try:
            while True:
                state["steps"] += 1
                progress.advance(state["steps"])  # where the planner reports, and a cancel lands
                time.sleep(0.01)
        except progress.Cancelled:
            state["stopped"].set()
            raise

    async def main():
        with anyio.move_on_after(0.2):
            await mcp_server._long(None, endless)

    anyio.run(main)
    assert state["stopped"].wait(5) and state["steps"] > 1
    deadline = time.monotonic() + 5  # the job ends just after the thread saw the cancel
    while progress.snapshot()["active"] and time.monotonic() < deadline:
        time.sleep(0.01)
    assert progress.snapshot() == {"active": False}
