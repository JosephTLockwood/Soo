"""The robot at HOME before a program is loaded (SessionView.robot_preview)."""

import numpy as np
import pytest
from fastapi.testclient import TestClient

from arc3d_krl import robots
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session
from arc3d_krl.config import load_config, parse_config
from arc3d_krl.robot import forward, preview, robot_to_work

from conftest import MOCK_CONFIG, SQUARE, api_view

TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}


def _with_status(section: str, status: str) -> str:
    text = MOCK_CONFIG.read_text(encoding="utf-8")
    head, rest = text.split(f"[{section}]\n", 1)
    return head + f"[{section}]\n" + rest.replace('status = "mock"', f'status = "{status}"', 1)


def test_preview_is_the_robot_at_home_in_the_work_frame():
    cfg = load_config(MOCK_CONFIG)
    p = preview(cfg)
    assert p["status"] == "preview" and len(p["samples"]) == 1 and p["issues"] == []
    s = p["samples"][0]
    m = cfg.robot()
    assert s["joints"] == list(m.home_joints)
    # flange: the same FK as the check, put in the work frame like the program view's samples
    fk = forward(m.dims, np.array(m.home_joints))
    w = robot_to_work(cfg)
    rot, off = np.array(w.rotation), np.array([w.x, w.y, w.z])
    assert s["points"][4] == pytest.approx(list(fk.points[0, 4] @ rot.T + off), abs=0.01)
    # TCP: [tool] frame is in KUKA's $FLANGE convention (Z out); at HOME the flange X points along
    # ROBROOT +X, so the CAD's (107, 0, 306.6) $FLANGE is 306.6 forward and 107 below the flange
    tcp = np.array(s["points"][5]) - np.array(s["points"][4])
    assert list(tcp) == pytest.approx(list(rot @ np.array([306.6, 0.0, -107.0])), abs=0.01)
    assert p["model"]["mesh_base_url"] == f"/robot-assets/{m.catalog_id}/"
    assert p["model"]["torch_mesh_url"] == robots.torch_mesh_url(cfg.torch_model())
    assert [b["name"] for b in p["cell"]] == [b.name for b in cfg.cell_boxes()]
    assert p["work_volume"] == {"min": [-304.8, -457.2, 0.0], "max": [304.8, 457.2, 600.0]}


@pytest.mark.parametrize("section", ["robot", "base", "work_frame"])
def test_no_preview_without_robot_base_or_work_frame(section):
    assert preview(parse_config(_with_status(section, "unknown"))) is None


def test_preview_without_tool_cell_or_limits_still_shows_the_robot():
    text = _with_status("tool", "unknown")
    for s in ("cell", "limits"):
        text = text.replace(f"[{s}]\nstatus = \"mock\"", f"[{s}]\nstatus = \"unknown\"")
    p = preview(parse_config(text))
    s = p["samples"][0]
    assert s["points"][5] == s["points"][4]  # no TCP: the flange
    assert p["cell"] == [] and p["work_volume"] is None and p["model"]["torch_mesh_url"] is None


def test_session_view_carries_the_preview_and_follows_robot_changes():
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    s = client.get("/api/session", headers=H).json()
    assert s["program"] is None and s["robot_preview"]["model"]["name"] == "KR 6 R1840-2 arc HW"
    # choose another library robot without loading a program: the preview follows
    e = client.get("/api/robots/kr8_r1440_2_arc_hw", headers=H).json()
    values = {"name": e["name"], "source": e["source"], "catalog_id": e["id"], "dims": e["dims_mm"],
              "joint_limits_deg": e["joint_limits_deg"], "home_joints": [0, -90, 90, 0, 0, 0]}
    s = api_view(client, client.put("/api/config/sections/robot", json={"status": "mock", "values": values}, headers=H), H)
    p = s["robot_preview"]
    assert p["model"]["catalog_id"] == "kr8_r1440_2_arc_hw" and p["model"]["mesh_base_url"] == "/robot-assets/kr8_r1440_2_arc_hw/"
    # a shorter arm: the flange is nearer the base than the KR 6's
    assert p["samples"][0]["points"][4][0] - p["samples"][0]["points"][0][0] == pytest.approx(170 + 627 + 80, abs=0.01)
    s = client.put("/api/config/sections/base", json={"status": "unknown", "values": {}}, headers=H).json()
    assert s["robot_preview"] is None
    s = client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H).json()
    assert s["robot_preview"] is None and s["program"] is not None
