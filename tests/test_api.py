import tomllib
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from arc3d_krl.app import toml_writer
from arc3d_krl.app.buffers import unpack_view
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session

from conftest import MOCK_CONFIG, SQUARE

TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}


class FakeDesktop:
    def __init__(self):
        self.revealed = []

    def dialog(self, kind, start_dir):
        return f"C:/picked/{kind}"

    def reveal(self, path):
        self.revealed.append(path)


@pytest.fixture
def client():
    return TestClient(create_app(Session(settings_path=None), TOKEN))


def test_ui_prefs_are_kept_in_the_settings_file(tmp_path):
    """Soo.exe serves the UI on a new port each launch, so the browser's own storage starts
    empty: the theme, panel height and so on are kept by the back end."""
    path = tmp_path / "settings.json"
    c = TestClient(create_app(Session(settings_path=path), TOKEN))
    assert c.get("/api/prefs", headers=H).json() == {"prefs": {}}
    r = c.put("/api/prefs", json={"prefs": {"arc3d.themeMode": "dark", "arc3d.panelHeight": "420"}}, headers=H)
    assert r.status_code == 200 and r.json()["prefs"]["arc3d.themeMode"] == "dark"
    c.put("/api/prefs", json={"prefs": {"arc3d.panelHeight": None}}, headers=H)
    again = TestClient(create_app(Session(settings_path=path), TOKEN))  # the next launch
    assert again.get("/api/prefs", headers=H).json() == {"prefs": {"arc3d.themeMode": "dark"}}
    for bad in ({"prefs": {"a b": "x"}}, {"prefs": {"k": 5}}, {"prefs": {"k": "x" * 3000}}, {"prefs": []}, {}):
        assert c.put("/api/prefs", json=bad, headers=H).status_code == 422
    assert c.get("/api/prefs").status_code == 401  # needs the token like everything else


def _view(client, response):
    """The session of a response with its tables and long texts read back (the moves, the robot
    samples, the KRL: docs/API.md "Binary view data"), as Session.view() made it."""
    return unpack_view(response.json(), lambda digest: client.get(f"/api/buffers/{digest}", headers=H).content)


def _load_square(client):
    r = client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H)
    assert r.status_code == 200
    return _view(client, r)


# --- security --------------------------------------------------------------------


def test_health_is_open_everything_else_needs_token(client):
    assert client.get("/api/health").json()["app"] == "arc3d-krl"
    assert client.get("/api/session").status_code == 401
    assert client.get("/api/session", headers={"X-Arc3d-Token": "nope"}).status_code == 401
    assert client.get("/api/session", headers=H).status_code == 200


def test_foreign_host_rejected(client):
    assert client.get("/api/health", headers={"Host": "evil.example"}).status_code == 400


# --- config ----------------------------------------------------------------------


def test_default_session_uses_mock_config(client):
    s = client.get("/api/session", headers=H).json()
    assert s["program"] is None
    cfg = s["config"]
    assert cfg["path"] is None and cfg["dirty"] is False
    names = [x["name"] for x in cfg["sections"]]
    assert names[:10] == ["markers", "tool", "load", "base", "work_frame", "orientation", "home", "speeds", "limits", "weld"]
    status = {x["name"]: x["status"] for x in cfg["sections"]}
    assert status["tool"] == "mock" and status["load"] == "unknown"
    assert cfg["gcode"]["assume_mm_if_no_units"] is False
    assert cfg["krl"]["max_motions_per_module"] == 5000


def test_section_edit_reanalyses_program(client):
    _load_square(client)
    body = {
        "status": "mock",
        "values": {"torch_axis": "+X", "frame": {"x": 301.5, "y": 0, "z": 0, "a": 0, "b": 0, "c": 0}},
        "note": "edited",
    }
    s = _view(client, client.put("/api/config/sections/tool", json=body, headers=H))
    assert s["config"]["dirty"] is True
    tool = next(x for x in s["config"]["sections"] if x["name"] == "tool")
    assert tool["values"]["frame"]["x"] == 301.5 and tool["note"] == "edited"
    src = s["program"]["krl"]["modules"][0]["src"]
    assert "$TOOL={X 301.500,Y 0.000,Z 0.000" in src


def test_invalid_edit_rejected_and_session_unchanged(client):
    before = client.get("/api/session", headers=H).json()["config"]["sha256"]
    # verified without a signature
    r = client.put(
        "/api/config/sections/base",
        json={"status": "verified", "values": {"frame": {"x": 0, "y": 0, "z": 0, "a": 0, "b": 0, "c": 0}}},
        headers=H,
    )
    assert r.status_code == 422
    assert r.json()["diagnostics"][0]["code"] == "CFG_VERIFIED_UNSIGNED"
    assert client.get("/api/session", headers=H).json()["config"]["sha256"] == before


def test_verified_section_with_signature(client):
    r = client.put(
        "/api/config/sections/base",
        json={
            "status": "verified",
            "values": {"frame": {"x": 0, "y": 0, "z": 0, "a": 0, "b": 0, "c": 0}},
            "verified_by": "J. Tester",
            "verified_on": "2026-10-21",
        },
        headers=H,
    )
    assert r.status_code == 200
    base = next(x for x in r.json()["config"]["sections"] if x["name"] == "base")
    assert base["status"] == "verified" and base["verified_on"] == "2026-10-21"


def test_bad_section_requests(client):
    assert client.put("/api/config/sections/nope", json={"status": "mock"}, headers=H).status_code == 404
    assert client.put("/api/config/sections/tool", json={"status": "maybe"}, headers=H).status_code == 422
    assert client.put("/api/config/settings", json={"gcode": {"bogus": 1}}, headers=H).status_code == 422


def test_settings_edit(client):
    s = client.put("/api/config/settings", json={"gcode": {"assume_mm_if_no_units": True}}, headers=H).json()
    assert s["config"]["gcode"]["assume_mm_if_no_units"] is True


def test_bead_motion_setting(client):
    assert client.get("/api/session", headers=H).json()["config"]["krl"]["bead_motion"] == "lin"
    s = client.put("/api/config/settings", json={"krl": {"bead_motion": "spline"}}, headers=H).json()
    assert s["config"]["krl"]["bead_motion"] == "spline"
    assert client.put("/api/config/settings", json={"krl": {"bead_motion": "spl"}}, headers=H).status_code == 422
    assert client.get("/api/session", headers=H).json()["config"]["krl"]["bead_motion"] == "spline"


def test_part_halt_setting(client):
    assert client.get("/api/session", headers=H).json()["config"]["krl"]["part_halt"] is True
    s = client.put("/api/config/settings", json={"krl": {"part_halt": False}}, headers=H).json()
    assert s["config"]["krl"]["part_halt"] is False
    assert client.put("/api/config/settings", json={"krl": {"part_halt": "no"}}, headers=H).status_code == 422


def test_weld_parameters_in_the_process_section(client):
    process = next(x for x in client.get("/api/session", headers=H).json()["config"]["sections"] if x["name"] == "process")
    body = {"status": process["status"], "note": process["note"],
            "values": {**process["values"], "wire_diameter_mm": 1.2, "wire_feed_m_min": 5, "job_number": 12}}
    r = client.put("/api/config/sections/process", json=body, headers=H)
    assert r.status_code == 200, r.text
    values = next(x for x in r.json()["config"]["sections"] if x["name"] == "process")["values"]
    assert (values["wire_diameter_mm"], values["wire_feed_m_min"], values["job_number"]) == (1.2, 5, 12)
    body["values"]["wire_feed_m_min"] = 5000
    assert client.put("/api/config/sections/process", json=body, headers=H).status_code == 422


def test_save_and_reopen(client, tmp_path):
    assert client.post("/api/config/save", json={}, headers=H).status_code == 422  # built-in config has no path
    target = tmp_path / "cell.toml"
    s = client.post("/api/config/save", json={"path": str(target)}, headers=H).json()
    assert s["config"]["path"] == str(target) and s["config"]["dirty"] is False
    # Unedited: the original text (with its comments) is saved as-is.
    assert target.read_text(encoding="utf-8") == MOCK_CONFIG.read_text(encoding="utf-8")
    # Edited: the change goes into the file's own text, its comments kept.
    client.put("/api/config/settings", json={"gcode": {"assume_mm_if_no_units": True}}, headers=H)
    s = client.post("/api/config/save", json={}, headers=H).json()
    saved = target.read_text(encoding="utf-8")
    assert saved.startswith("# ARC3D MOCK cell config") and "assume_mm_if_no_units = true" in saved
    assert s["config"]["dirty"] is False and s["config"]["gcode"]["assume_mm_if_no_units"] is True
    s2 = client.post("/api/config/open", json={"path": str(target)}, headers=H).json()
    assert s2["config"]["sha256"] == s["config"]["sha256"]
    assert client.post("/api/config/open", json={"path": str(tmp_path / "missing.toml")}, headers=H).status_code == 404


def test_toml_writer_roundtrip():
    data = tomllib.loads(MOCK_CONFIG.read_text(encoding="utf-8"))
    assert tomllib.loads(toml_writer.dumps(data)) == data


def test_toml_writer_update_keeps_comments_and_untouched_values():
    text = MOCK_CONFIG.read_text(encoding="utf-8")
    out = toml_writer.update(text, {"speeds": {**tomllib.loads(text)["speeds"], "travel_m_s": 0.25}})
    assert "# ARC3D MOCK cell config: EXAMPLE VALUES ONLY." in out
    assert "# false = a file without G20/G21 is an error (recommended)" in out
    assert tomllib.loads(out)["speeds"]["travel_m_s"] == 0.25
    # Only the changed line differs.
    changed = [(a, b) for a, b in zip(text.splitlines(), out.splitlines()) if a != b]
    assert len(changed) == 1 and changed[0][1].startswith("travel_m_s = 0.25")


def test_toml_writer_update_replaces_or_merges_a_section():
    text = '[krl]\n# keep me\nmax_motions_per_module = 5000\n\n[weld]\nstatus = "mock"\ninterface = "mock"\nnote = "x"\n'
    out = toml_writer.update(text, {"weld": {"status": "mock", "interface": "mock"}})
    assert "note" not in tomllib.loads(out)["weld"] and "# keep me" in out
    out = toml_writer.update(text, {"krl": {"max_motions_per_module": 8}}, merge=True)
    assert tomllib.loads(out)["krl"] == {"max_motions_per_module": 8}
    out = toml_writer.update(text, {"cell": {"status": "mock", "boxes": [{"name": "T", "min": [0, 0, 0], "max": [1, 1, 1]}]}})
    assert tomllib.loads(out)["cell"]["boxes"][0]["name"] == "T" and "[cell.boxes]" not in out


def test_toml_writer_rejects_unsupported():
    with pytest.raises(TypeError):
        toml_writer.dumps({"x": {"v": float("nan")}})
    with pytest.raises(TypeError):
        toml_writer.dumps({"x": {"v": object()}})


# --- program ---------------------------------------------------------------------


def test_program_text_square(client):
    p = _load_square(client)["program"]
    assert p["ok"] is True and p["stage_failed"] is None
    assert p["stats"]["moves"] == 7 and p["stats"]["beads"] == 1
    assert [m["deposit"] for m in p["moves"]].count(True) == 4
    assert "MOCK / PREVIEW" in p["krl"]["modules"][0]["src"]


def test_program_with_errors_is_not_an_http_error(client):
    text = "G21\nG90\nG0 X10 Y10 Z5\nM100\nG0 X20\nM101\n"
    r = client.post("/api/program/text", json={"name": "bad.gcode", "text": text}, headers=H)
    assert r.status_code == 200
    p = r.json()["program"]
    assert p["ok"] is False and p["stage_failed"] == "gcode" and p["krl"] is None
    err = next(d for d in p["diagnostics"] if d["severity"] == "error")
    assert err["line"] == 5 and err["code"] == "GC_RAPID_WHILE_DEPOSITING"


def test_program_open_by_path(client, tmp_path):
    s = client.post("/api/program/open", json={"path": str(SQUARE)}, headers=H).json()
    assert s["program"]["name"] == "square.gcode" and s["program"]["path"] == str(SQUARE)
    binary = tmp_path / "x.gcode"
    binary.write_bytes(b"\xff\xfe\x00junk")
    assert client.post("/api/program/open", json={"path": str(binary)}, headers=H).status_code == 422
    assert client.post("/api/program/open", json={"path": str(tmp_path / "nope.gcode")}, headers=H).status_code == 404


# --- export ----------------------------------------------------------------------


def test_export_mock(client, tmp_path):
    _load_square(client)
    r = client.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path)}, headers=H)
    assert r.status_code == 200, r.text
    body = r.json()
    assert body["status"] == "written"
    assert all(Path(f).exists() for f in body["files"])
    assert any(f.endswith("A3D_SQUARE.src") for f in body["files"])
    assert body["report"]["robot_ready"] is False


def test_export_production_blocked(client, tmp_path):
    _load_square(client)
    r = client.post("/api/export", json={"mode": "production", "out_dir": str(tmp_path / "o")}, headers=H)
    assert r.status_code == 409
    assert r.json()["status"] == "blocked" and r.json()["reasons"]
    assert not (tmp_path / "o").exists()


def test_export_refuses_errors_and_missing_program(client, tmp_path):
    assert client.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path)}, headers=H).status_code == 422
    client.post("/api/program/text", json={"name": "b.gcode", "text": "G21\nG90\nG0 X1 Y1 Z1\nM3\n"}, headers=H)
    r = client.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path / "o")}, headers=H)
    assert r.status_code == 422 and r.json()["status"] == "errors"
    assert not (tmp_path / "o").exists()


def test_export_bad_name(client, tmp_path):
    _load_square(client)
    r = client.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path), "name": "1bad name"}, headers=H)
    assert r.status_code == 422


# --- desktop services ----------------------------------------------------------------


def test_dialogs_need_desktop(client):
    assert client.post("/api/dialog", json={"kind": "open_gcode"}, headers=H).status_code == 501
    assert client.post("/api/reveal", json={"path": "C:/"}, headers=H).status_code == 501


def test_dialogs_with_desktop(tmp_path):
    desk = FakeDesktop()
    c = TestClient(create_app(Session(settings_path=None), TOKEN, desk))
    assert c.post("/api/dialog", json={"kind": "choose_folder"}, headers=H).json() == {"path": "C:/picked/choose_folder"}
    assert c.post("/api/dialog", json={"kind": "format_disk"}, headers=H).status_code == 422
    assert c.post("/api/reveal", json={"path": str(tmp_path)}, headers=H).status_code == 200
    assert desk.revealed == [tmp_path]
    assert c.get("/api/health").json()["desktop"] is True


def test_settings_persist(tmp_path):
    settings = tmp_path / "settings.json"
    cfg = tmp_path / "c.toml"
    cfg.write_text(MOCK_CONFIG.read_text(encoding="utf-8"), encoding="utf-8")
    s1 = Session(settings_path=settings)
    s1.open_config(cfg)
    s2 = Session(settings_path=settings)  # reopens the last config
    assert s2.config_path == cfg


# --- static front end ----------------------------------------------------------------


def test_serves_spa(tmp_path):
    (tmp_path / "assets").mkdir()
    (tmp_path / "index.html").write_text("<html>app</html>")
    (tmp_path / "assets" / "a.js").write_text("console.log(1)")
    c = TestClient(create_app(Session(settings_path=None), TOKEN, static_dir=tmp_path))
    assert c.get("/").text == "<html>app</html>"
    assert c.get("/some/route").text == "<html>app</html>"
    assert c.get("/assets/a.js").text == "console.log(1)"
    assert c.get("/api/nothing", headers=H).status_code == 404


# --- hardening (independent review) -----------------------------------------------------


def test_control_characters_rejected(client):
    _load_square(client)
    frame = {"x": 874.8, "y": -863.6, "z": 419.1, "a": 0, "b": 0, "c": 0}  # mock table base, reachable
    body = {"status": "verified", "values": {"frame": frame}, "verified_by": "Bob\r\n$OUT[7]=TRUE", "verified_on": "2026-10-21"}
    assert client.put("/api/config/sections/base", json=body, headers=H).status_code == 422
    body = {"status": "mock", "values": {"frame": frame}, "note": "ok\n$OUT[1]=TRUE"}
    r = client.put("/api/config/sections/base", json=body, headers=H)
    assert r.status_code == 200  # notes are flattened to one line, not rejected
    base = next(x for x in r.json()["config"]["sections"] if x["name"] == "base")
    assert base["note"] == "ok $OUT[1]=TRUE"
    r = client.post("/api/program/text", json={"name": "sq.gcode\r\n$OUT[8]=TRUE", "text": "G21\n"}, headers=H)
    assert r.status_code == 422
    src = _view(client, client.get("/api/session", headers=H))["program"]["krl"]["modules"][0]["src"]
    assert "$OUT" not in src


def test_editing_verified_values_needs_reverification(client):
    frame = {"x": 0, "y": 0, "z": 0, "a": 0, "b": 0, "c": 0}
    signed = {"verified_by": "J. Tester", "verified_on": "2026-10-21"}
    assert client.put("/api/config/sections/base", json={"status": "verified", "values": {"frame": frame}, **signed}, headers=H).status_code == 200
    moved = {**frame, "x": 5}
    r = client.put("/api/config/sections/base", json={"status": "verified", "values": {"frame": moved}, **signed}, headers=H)
    assert r.status_code == 422 and "new verification" in r.json()["detail"]
    # Same values (e.g. editing only the note) are fine; so is an explicit re-verification.
    assert client.put("/api/config/sections/base", json={"status": "verified", "values": {"frame": frame}, "note": "n", **signed}, headers=H).status_code == 200
    r = client.put(
        "/api/config/sections/base",
        json={"status": "verified", "values": {"frame": moved}, "reverify": True, **signed},
        headers=H,
    )
    assert r.status_code == 200
    # Downgrading to mock with new values is always allowed.
    assert client.put("/api/config/sections/base", json={"status": "mock", "values": {"frame": frame}}, headers=H).status_code == 200


def test_analysis_crash_does_not_break_session(client, monkeypatch):
    import arc3d_krl.app.session as session_mod

    def boom(*a, **k):
        raise RuntimeError("synthetic")

    monkeypatch.setattr(session_mod, "analyze", boom)
    r = client.post("/api/program/text", json={"name": "x.gcode", "text": "G21\n"}, headers=H)
    assert r.status_code == 200
    p = r.json()["program"]
    assert p["ok"] is False and p["krl"] is None and p["diagnostics"][0]["code"] == "INTERNAL"
    assert client.get("/api/session", headers=H).status_code == 200


def test_toml_writer_nested_values():
    data = {"cell": {"status": "mock", "boxes": [{"name": "Table", "min": [0.0, -1.5, 2], "max": [1, 2, 3]}]},
            "robot": {"joint_limits_deg": [[-170, 170], [-195, 40]], "dims": {"d1": 425.0}}}
    assert tomllib.loads(toml_writer.dumps(data)) == data


def test_served_notes_can_be_sent_back(client):
    """Multi-line notes in mock_cell.toml must survive a round trip through the editor."""
    sections = client.get("/api/session", headers=H).json()["config"]["sections"]
    for s in sections:
        if s["status"] == "unknown":
            continue
        body = {"status": s["status"], "values": s["values"], "note": s["note"]}
        r = client.put(f"/api/config/sections/{s['name']}", json=body, headers=H)
        assert r.status_code == 200, (s["name"], r.json())


def test_dialog_failure_is_reported_readably():
    class BrokenDesktop(FakeDesktop):
        def dialog(self, kind, start_dir):
            raise ValueError("bad filter")

    c = TestClient(create_app(Session(settings_path=None), TOKEN, BrokenDesktop()))
    r = c.post("/api/dialog", json={"kind": "open_gcode"}, headers=H)
    assert r.status_code == 500 and "file dialog could not open: bad filter" in r.json()["detail"]


def test_file_dialog_filters_are_valid_for_pywebview():
    """pywebview rejects some filter descriptions (e.g. 'G-code' with a hyphen) at runtime."""
    util = pytest.importorskip("webview.util")
    from arc3d_krl.app.desktop import FILE_FILTERS

    for kind, filters in FILE_FILTERS.items():
        for f in filters:
            util.parse_file_type(f)  # raises ValueError if pywebview would refuse it


def test_examples_are_listed_and_pass(client):
    lst = client.get("/api/examples", headers=H).json()["examples"]
    names = [e["name"] for e in lst]
    assert {"round_tube.gcode", "square_tube.gcode", "cone.gcode", "cone_point.gcode"} <= set(names)
    for name in ("round_tube.gcode", "cone_point.gcode"):
        text = client.get(f"/api/examples/{name}", headers=H).json()["text"]
        p = client.post("/api/program/text", json={"name": name, "text": text}, headers=H).json()["program"]
        assert p["ok"] and p["robot"]["status"] == "checked"  # the start screen's samples must work with the shipped config
    assert client.get("/api/examples/..%2Fconfig%2Fmock_cell.toml", headers=H).status_code == 404
    assert client.get("/api/examples/nope.gcode", headers=H).status_code == 404
    assert client.get("/api/examples").status_code == 401
