"""One bead size: the config's [process] bead is what the slicer plans with (layer height = bead
height) and what the robot check's as-built model uses. The step-over is a share of the width."""

import json

import pytest
from fastapi.testclient import TestClient

from arc3d_krl import slicer
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session

from test_slicer import BOX, H, TOKEN, _drop


def _client(tmp_path=None, saved=None) -> TestClient:
    path = None
    if tmp_path is not None:
        path = tmp_path / "settings.json"
        if saved is not None:
            path.write_text(json.dumps({"slice_settings": saved}), encoding="utf-8")
    return TestClient(create_app(Session(settings_path=path), TOKEN))


def _process(c: TestClient) -> dict:
    return next(s for s in c.get("/api/session", headers=H).json()["config"]["sections"] if s["name"] == "process")


def _put_process(c: TestClient, **values):
    sec = _process(c)
    body = {"status": sec["status"], "note": sec["note"], "values": {**sec["values"], **values}}
    return c.put("/api/config/sections/process", json=body, headers=H)


def test_step_over_is_a_share_of_the_bead_width():
    st = slicer.SliceSettings.for_bead(10.0, 2.0)
    assert st.step_over_pct == 70 and st.step_over_mm == 7.0
    assert st.to_dict()["step_over_mm"] == 7.0
    with pytest.raises(slicer.SliceError, match="step_over_pct"):
        st.updated({"step_over_mm": 4.2})  # derived, not a setting
    with pytest.raises(slicer.SliceError, match="exceed the bead width"):
        st.updated({"layer_height_mm": 12})


def test_bead_width_in_the_slicer_moves_the_step_over_and_writes_the_config():
    c = _client()
    s = _drop(c).json()
    assert s["plate"]["bead"] == {"source": "config", "config_status": "mock", "in_sync": True}
    before = s["plate"]["stats"]["weld_length_mm"]
    s = c.put("/api/plate/settings", json={"bead_width_mm": 10}, headers=H).json()
    st = s["plate"]["settings"]
    assert st["bead_width_mm"] == 10 and st["step_over_pct"] == 70 and st["step_over_mm"] == 7.0
    assert s["plate"]["stats"]["weld_length_mm"] < before  # wider spacing: less infill path
    # the robot check's as-built bead is the one just planned: the config's Bead size changed too
    proc = next(x for x in s["config"]["sections"] if x["name"] == "process")
    assert proc["values"]["bead_width_mm"] == 10 and proc["status"] == "mock" and proc["note"]
    assert s["config"]["dirty"] and s["plate"]["bead"]["in_sync"]
    assert "bead 10 x 2 mm" in s["program"]["checks"]["as_built_collisions"]


def test_step_over_percent_is_editable():
    c = _client()
    s = _drop(c).json()
    length = s["plate"]["stats"]["weld_length_mm"]
    s = c.put("/api/plate/settings", json={"step_over_pct": 100}, headers=H).json()
    assert s["plate"]["settings"]["step_over_mm"] == 6.0 and s["plate"]["stats"]["weld_length_mm"] < length
    assert c.put("/api/plate/settings", json={"step_over_pct": 10}, headers=H).status_code == 422


def test_config_bead_size_reslices_the_parts():
    c = _client()
    s = _drop(c).json()
    layers = s["plate"]["stats"]["layers"]
    r = _put_process(c, bead_width_mm=8.0, bead_height_mm=2.5)
    assert r.status_code == 200, r.text
    s = r.json()
    st = s["plate"]["settings"]
    assert (st["bead_width_mm"], st["layer_height_mm"], st["step_over_mm"]) == (8.0, 2.5, 5.6)
    assert s["plate"]["stats"]["layers"] == 4 != layers  # 10 mm box: layers follow the bead height
    assert "bead 8 x 2.5 mm" in s["program"]["checks"]["as_built_collisions"]


def test_layer_height_is_the_bead_height_both_ways():
    c = _client()
    _drop(c)
    s = c.put("/api/plate/settings", json={"layer_height_mm": 2.5}, headers=H).json()
    assert _process(c)["values"]["bead_height_mm"] == 2.5 and s["plate"]["stats"]["layers"] == 4
    s = _put_process(c, bead_height_mm=1.0).json()
    assert s["plate"]["settings"]["layer_height_mm"] == 1.0 and s["plate"]["stats"]["layers"] == 10


def test_a_new_part_uses_the_config_bead_not_a_remembered_one(tmp_path):
    # settings.json from an older session: a 10 mm bead and an absolute step-over
    c = _client(tmp_path, {"bead_width_mm": 10, "layer_height_mm": 3, "step_over_mm": 5, "perimeters": 2})
    st = _drop(c).json()["plate"]["settings"]
    assert (st["bead_width_mm"], st["layer_height_mm"]) == (6.0, 2.0)  # the mock config's [process]
    assert st["perimeters"] == 2 and st["step_over_pct"] == 50  # the rest is remembered; mm -> % of its width
    _put_process(c, bead_width_mm=7.0)
    st = _drop(c, name="b.stl").json()["plate"]["settings"]
    assert st["bead_width_mm"] == 7.0


def test_verified_bead_is_not_changed_from_the_slicer():
    c = _client()
    _drop(c)
    sec = _process(c)
    r = c.put("/api/config/sections/process", headers=H, json={
        "status": "verified", "verified_by": "test", "verified_on": "2026-10-23", "values": sec["values"]})
    assert r.status_code == 200, r.text
    r = c.put("/api/plate/settings", json={"bead_width_mm": 9}, headers=H)
    assert r.status_code == 422 and "verified" in r.json()["detail"]
    assert c.get("/api/session", headers=H).json()["plate"]["settings"]["bead_width_mm"] == 6.0
    assert c.put("/api/plate/settings", json={"perimeters": 2}, headers=H).status_code == 200  # other settings still work


def test_unknown_process_leaves_the_slicer_its_own_bead():
    c = _client()
    c.put("/api/config/sections/process", json={"status": "unknown", "values": {}}, headers=H)
    s = _drop(c).json()
    assert s["plate"]["bead"]["source"] == "slicer"
    s = c.put("/api/plate/settings", json={"bead_width_mm": 9}, headers=H).json()
    assert s["plate"]["settings"]["bead_width_mm"] == 9 and _process(c)["status"] == "unknown"
    assert s["program"]["checks"]["as_built_collisions"] == "NOT CHECKED ([process] is unknown)"


def test_a_config_bead_the_slicer_cannot_take_is_reported_not_hidden():
    c = _client()
    _drop(c)
    s = _put_process(c, bead_width_mm=60.0).json()  # the config takes up to 100 mm, the slicer 50
    assert s["plate"]["bead"]["in_sync"] is False and s["plate"]["settings"]["bead_width_mm"] == 6.0
    assert any(d["code"] == "SLICE_NOT_REDONE" for d in s["config"]["diagnostics"])
    assert _drop(c, name="b.stl").status_code == 422  # a new plate refuses it with the reason


def test_the_report_says_which_bead_was_used(tmp_path):
    c = _client()
    _drop(c)
    r = c.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path)}, headers=H)
    assert r.status_code == 200, r.text
    assert r.json()["report"]["slicer"]["bead"]["source"] == "config"
    md = (tmp_path / "A3D_PART" / "A3D_PART_report.md").read_text()
    assert "step-over 4.2 mm (70 % of the width)" in md and "Bead size from the config's Bead size" in md
