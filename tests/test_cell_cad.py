"""The cell's own robot and torch from the cell CAD (tools/import_cell_cad.py): the robot's
link meshes and chain, the torch library, [tool] torch_capsules and how the robot check uses them."""

import json
import math
import struct

import numpy as np
import pytest
from fastapi.testclient import TestClient

from arc3d_krl import robots
from arc3d_krl.analysis import analyze
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session
from arc3d_krl.config import parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.robot import clip_outside_sphere

from conftest import ARCS, MOCK_CONFIG, SQUARE, with_nominal_tcp, without_torch
from test_robot_library import _urdf_from_entry, imp

CELL = "kr6_r1840_2_arc_hw_cell"
TORCH = "fronius_mtb500i_w_r45_l209_h107"
TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}


def read_glb(path) -> dict[str, np.ndarray]:
    """Node name -> vertex positions (mm, node frame) of a library .glb (int16 quantized)."""
    data = path.read_bytes()
    assert data[:4] == b"glTF"
    jlen = struct.unpack_from("<I", data, 12)[0]
    gltf = json.loads(data[20 : 20 + jlen])
    binary = data[20 + jlen + 8 :]
    out = {}
    for node in gltf["nodes"]:
        if "children" not in node:
            continue
        child = gltf["nodes"][node["children"][0]]
        pts = []
        for prim in gltf["meshes"][child["mesh"]]["primitives"]:
            acc = gltf["accessors"][prim["attributes"]["POSITION"]]
            view = gltf["bufferViews"][acc["bufferView"]]
            raw = np.frombuffer(binary, dtype="<i2", count=acc["count"] * 4, offset=view["byteOffset"]).reshape(-1, 4)[:, :3]
            pts.append(raw * child["scale"][0] + np.array(child["translation"]))
        out[node["name"]] = np.concatenate(pts)
    return out


# --- the robot -----------------------------------------------------------------------------------


def test_cell_robot_links_are_the_cad_solids():
    e = robots.entry(CELL)
    src = e["mesh_source"]
    assert src["file"] == "KR_6_R1840-2_arc_HW_V01.step" and src["generated_by"] == "tools/import_cell_cad.py"
    # joint axes found on each solid (docs/cell_cad_findings.md section 8)
    assert src["link_bodies"] == {
        "base_link": ["Body8", "Body6", "Body7", "Body9"],
        "link_1": ["Body1"],
        "link_2": ["Body3"],
        "link_3": ["Body2"],
        "link_4": ["Body10"],
        "link_5": ["Body4"],
        "link_6": ["Body5"],
    }
    assert sorted(b for bodies in src["link_bodies"].values() for b in bodies) == sorted(f"Body{i}" for i in range(1, 11))
    assert robots.has_meshes(CELL) and robots.mesh_base_url(CELL) == f"/robot-assets/{CELL}/"
    # same format and budget as KUKA's models
    assert e["meshes"]["triangles"] <= imp.TRIANGLE_BUDGET and e["meshes"]["bytes"] < 400_000
    links = read_glb(robots.MESH_DIR / CELL / "visual.glb")
    assert list(links) == ["base_link"] + [f"link_{i}" for i in range(1, 7)]


def test_cell_robot_chain_is_soos_kinematics():
    e = robots.entry(CELL)
    kin = imp.derive(_urdf_from_entry(e))
    assert kin.dims_mm == e["dims_mm"] == {"d1": 425.0, "a1": 170.0, "a2": 810.0, "a3": 210.0, "d4": 837.0, "d6": 80.0}
    check = imp.validate(kin)
    assert check["passed"] and check == e["validation"]
    assert e["urdf"]["joint_map"] == [{"sign": 1, "offset_deg": 0}] * 6


def _posed(e, q_deg) -> dict[str, np.ndarray]:
    kin = imp.derive(_urdf_from_entry(e))
    frames, _ = imp.chain_frames(kin.chain, np.radians(q_deg))
    out = {}
    for name, pts in read_glb(robots.MESH_DIR / CELL / "visual.glb").items():
        T = frames[name]
        out[name] = pts @ T[:3, :3].T + T[:3, 3] * 1000.0
    return out


def test_cell_robot_meshes_line_up_at_home_and_follow_the_joints():
    e = robots.entry(CELL)
    tol = e["meshes"]["cell_mm"] + 1.0  # vertex clustering moves points up to ~one cell
    home = _posed(e, imp.HOME)
    allp = np.concatenate(list(home.values()))
    # the CAD robot's box (robot frame, HOME): docs/cell_cad_findings.md section 4
    assert np.allclose(allp.min(0), [-385.0, -254.2, 0.0], atol=tol + 7)
    assert np.allclose(allp.max(0), [1087.0, 191.4, 1559.2], atol=tol + 2)
    flange = home["link_6"]  # Body5: dia 72 cylinder on the A6 axis, face at x 1087
    assert np.allclose(flange.min(0), [1033.0, -36.0, 1409.0], atol=tol) and np.allclose(flange.max(0), [1087.0, 36.0, 1481.0], atol=tol)
    base = home["base_link"]
    assert abs(base[:, 2].min()) < tol  # base underside at ROBROOT z = 0

    # A1 = 90: everything but the base turns about Z; A5 = 90: the flange turns about the wrist centre
    q = np.array(imp.HOME)
    q[0] = 90.0
    turned = _posed(e, q)
    assert np.allclose(turned["base_link"], home["base_link"])
    a1 = np.radians(-90.0)  # KUKA A1 positive = clockwise from above (Soo JOINT_SIGN)
    R = np.array([[math.cos(a1), -math.sin(a1), 0], [math.sin(a1), math.cos(a1), 0], [0, 0, 1]])
    assert np.allclose(turned["link_3"], home["link_3"] @ R.T, atol=1e-6)
    q = np.array(imp.HOME)
    q[4] = 90.0
    bent = _posed(e, q)["link_6"]
    wrist = np.array([1007.0, 0.0, 1445.0])
    assert np.allclose(np.linalg.norm(bent - wrist, axis=1), np.linalg.norm(flange - wrist, axis=1), atol=1e-6)
    # A5 positive bends down: the flange (26..80 mm out along X at HOME) now hangs below the wrist centre
    assert bent[:, 2].min() < 1445.0 - 75.0 and bent[:, 0].max() < 1007.0 + 40.0


def test_forearm_capsules_hold_the_forearm_mesh(mock_cfg):
    """[robot] forearm_capsules hold every vertex of the cell robot's links 3 and 4, posed by the
    library chain, in any pose: the robot check's forearm is never smaller than the robot."""
    from arc3d_krl.robot import forward, forearm_segments

    e, m = robots.entry(CELL), mock_cfg.robot()
    rng = np.random.default_rng(7)
    lo, hi = np.array(m.joint_limits_deg).T
    for q in [imp.HOME] + list(rng.uniform(lo, hi, (12, 6))):
        posed = _posed(e, q)
        pts = np.concatenate([posed["link_3"], posed["link_4"]])
        out = np.full(len(pts), np.inf)
        for _, a, b, r, _ in forearm_segments(forward(m.dims, np.asarray(q, dtype=float)), m):
            ab = b[0] - a[0]
            t = np.clip((pts - a[0]) @ ab / (ab @ ab), 0.0, 1.0)
            out = np.minimum(out, np.linalg.norm(pts - (a[0] + t[:, None] * ab), axis=1) - r)
        assert out.max() <= 0.0, (q, out.max())


@pytest.mark.parametrize(
    "caps, message",
    [
        ("[]", "list of 1 to 4"),
        ('[{ name = "n", a = [0.0, 0.0, 0.0], b = [1.0, 0.0, 0.0] }]', "needs exactly name"),
        ('[{ name = "n", a = [0.0, 0.0, 0.0], b = [1.0, 0.0, 0.0], radius = 600.0 }]', "radius must be a number"),
        ('[{ name = "n", a = [0.0, 0.0, 0.0], b = [9000.0, 0.0, 0.0], radius = 5.0 }]', "within 3000 mm"),
    ],
)
def test_forearm_capsules_are_validated(mock_cfg, caps, message):
    import re

    text = re.sub(r"\nforearm_capsules = \[.*?\n\]\n", f"\nforearm_capsules = {caps}\n", mock_cfg.raw_text, flags=re.S)
    with pytest.raises(ConversionError) as err:
        parse_config(text)
    assert any(message in d.message for d in err.value.diagnostics), [d.message for d in err.value.diagnostics]


def test_importer_keeps_the_cell_meshes_while_the_dims_match():
    prev = robots.catalog()
    assert imp.cell_robot_entry(prev) == robots.entry(CELL)
    changed = json.loads(json.dumps(prev))
    next(r for r in changed["robots"] if r["id"] == CELL)["dims_mm"]["a2"] = 800.0
    e = imp.cell_robot_entry(changed)
    assert e["meshes"] is None and e["urdf"] is None and "re-run tools/import_cell_cad.py" in e["notes"][0]


# --- the torch -----------------------------------------------------------------------------------


def test_torch_library_entry():
    t = robots.torch_entry(TORCH)
    assert t["frame"] == "flange" and "NOT A MEASURED TCP" in t["status"]
    assert t["tcp_nominal"] == {"x": 306.6, "y": 0.0, "z": -107.0, "a": 0.0, "b": 45.0, "c": 0.0}  # internal flange frame
    assert t["tcp_kuka"] == {"x": 107.0, "y": 0.0, "z": 306.6, "a": 0.0, "b": -45.0, "c": 0.0}  # KUKA $FLANGE, as on the pendant
    assert t["wire"]["diameter_mm"] == 1.2 and t["wire"]["stickout_mm"] == 17.0
    assert t["catalogue_check"]["L_mm"] == 209.0 and t["catalogue_check"]["H_mm"] == 107.0
    # the contact tip ends flush with the nozzle; the wire tip is a stick-out beyond both
    assert t["contact_tip_front_in_flange"] == t["nozzle_front_in_flange"] == [294.58, 0.0, -94.98]
    tip = np.array([t["tcp_nominal"][k] for k in "xyz"])
    assert np.linalg.norm(tip - np.array(t["nozzle_front_in_flange"])) == pytest.approx(17.0, abs=0.01)
    assert [c["name"] for c in t["capsules"]] == ["body", "neck", "nozzle"]
    assert [c["radius"] for c in t["capsules"]] == [58.0, 36.0, 13.0]
    assert t["meshes"]["triangles"] <= 6000 and (robots.MESH_DIR / TORCH / "visual.glb").is_file()
    (pts,) = read_glb(robots.MESH_DIR / TORCH / "visual.glb").values()
    # internal flange frame: nothing beyond the wire tip, the neck bends to -Z (down at HOME, as in the cell CAD)
    assert pts[:, 0].max() <= 307.0 + 1 and pts[:, 2].min() >= -108.0 - 1 and pts[:, 2].min() < -100


def test_mock_config_carries_the_library_torch():
    cfg = parse_config(MOCK_CONFIG.read_text(encoding="utf-8"))
    t = robots.torch_entry(TORCH)
    assert cfg.torch_model() == TORCH
    assert [(c.name, list(c.a), list(c.b), c.radius) for c in cfg.torch_capsules()] == [
        (c["name"], c["a"], c["b"], c["radius"]) for c in t["capsules_kuka"]
    ]
    assert cfg.section("tool").status.value == "mock"
    # the shipped TCP is the CAD wire tip (nominal, not measured): no TCP/torch mismatch warning
    f = cfg.frame("tool")
    assert (f.x, f.y, f.z, f.a, f.b, f.c) == (107.0, 0.0, 306.6, 0.0, -45.0, 0.0)  # KUKA $FLANGE convention
    v = analyze(SQUARE.read_text(encoding="utf-8"), cfg, None, "square.gcode", None)
    assert v["ok"] and "ROBOT_TORCH_TCP" not in [d["code"] for d in v["diagnostics"]]
    # A = 0 holds the torch neck-down as in the CAD: valid, wrist ~14 deg from A5 = 0 (outside the 5 deg warning band)
    assert v["robot"]["summary"]["min_abs_a5_deg"] > 10


def test_torch_assets_are_public_and_traversal_safe():
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    r = client.get(f"/torch-assets/{TORCH}/visual.glb")
    assert r.status_code == 200 and r.content[:4] == b"glTF" and r.headers["content-type"] == "model/gltf-binary"
    for path in (
        f"/torch-assets/{TORCH}/../../catalog.json",
        f"/torch-assets/{TORCH}/..%2F..%2Ftorches.json",
        f"/torch-assets/{CELL}/visual.glb",  # a robot, not a torch
        "/torch-assets/nope/visual.glb",
        f"/torch-assets/{TORCH}/.hidden",
    ):
        assert client.get(path).status_code in (400, 404), path
    assert robots.torch_asset_path(TORCH, "../torches.json") is None


def test_program_view_names_the_torch_mesh(mock_cfg):
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_cfg, None, "square.gcode", None)
    assert v["robot"]["model"]["torch_mesh_url"] == f"/torch-assets/{TORCH}/visual.glb"
    assert v["robot"]["model"]["mesh_base_url"] == f"/robot-assets/{CELL}/"
    v = analyze(SQUARE.read_text(encoding="utf-8"), parse_config(without_torch(mock_cfg.raw_text)), None, "square.gcode", None)
    assert v["robot"]["model"]["torch_mesh_url"] is None


# --- [tool] torch_capsules: validation -----------------------------------------------------------


def _tool(extra: str) -> str:
    return '[tool]\nstatus = "mock"\ntorch_axis = "+X"\nframe = { x = 0.0, y = 0.0, z = 300.0, a = 0.0, b = 0.0, c = 0.0 }\n' + extra


@pytest.mark.parametrize(
    "extra, message",
    [
        ("torch_model = 3\n", "torch_model must be text"),
        ("torch_capsules = []\n", "list of 1 to 8"),
        ('torch_capsules = [{ name = "n", a = [0.0, 0.0, 0.0], b = [1.0, 0.0, 0.0] }]\n', "needs exactly name"),
        ('torch_capsules = [{ name = "n", a = [0.0, 0.0], b = [1.0, 0.0, 0.0], radius = 5.0 }]\n', "a and b must be [x,y,z]"),
        ('torch_capsules = [{ name = "n", a = [0.0, 0.0, 0.0], b = [1.0, 0.0, 0.0], radius = -1.0 }]\n', "radius must be a number"),
        ('torch_capsules = [{ name = "n", a = [0.0, 0.0, 0.0], b = [5000.0, 0.0, 0.0], radius = 5.0 }]\n', "within 2000 mm"),
        ('torch_capsules = [{ name = "n", a = [0.0, 0.0, 0.0], b = [1.0, 0.0, 0.0], radius = 5.0 }, '
         '{ name = "n", a = [0.0, 0.0, 0.0], b = [1.0, 0.0, 0.0], radius = 5.0 }]\n', "unique"),
        ("torch_capsule = 3\n", "unknown key 'torch_capsule'"),
    ],
)
def test_torch_capsules_are_validated(extra, message):
    with pytest.raises(ConversionError) as err:
        parse_config(_tool(extra))
    assert any(message in d.message for d in err.value.diagnostics), [d.message for d in err.value.diagnostics]


def test_unknown_torch_model_loads_with_a_warning():
    # e.g. an imported torch pack removed since, or a config from another PC (docs/PACKS.md)
    cfg = parse_config(_tool('torch_model = "nope"\n'))
    assert cfg.torch_model() == "nope" and any("not in the torch library" in d.message for d in cfg.warnings)


def test_torch_capsules_survive_a_tool_edit_in_the_app():
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    client.post("/api/config/open", json={"path": str(MOCK_CONFIG)}, headers=H)
    tool = next(s for s in client.get("/api/session", headers=H).json()["config"]["sections"] if s["name"] == "tool")
    values = {**tool["values"], "frame": {"x": 107.0, "y": 0.0, "z": 306.6, "a": 0.0, "b": -45.0, "c": 0.0}}
    r = client.put("/api/config/sections/tool", json={"status": "mock", "values": values}, headers=H)
    assert r.status_code == 200, r.text
    tool = next(s for s in r.json()["config"]["sections"] if s["name"] == "tool")
    assert tool["values"]["torch_capsules"] == robots.torch_entry(TORCH)["capsules_kuka"]
    assert tool["values"]["torch_model"] == TORCH


# --- the robot check with capsules -----------------------------------------------------------------


def test_clip_outside_sphere():
    a, b = np.array([[0.0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0]]), np.array([[100.0, 0, 0], [100, 0, 0], [10, 0, 0], [100, 0, 0]])
    c = np.array([[100.0, 0, 0], [50, 0, 0], [5, 0, 0], [50, 200, 0]])
    na, nb, ok = clip_outside_sphere(a, b, c, 40.0)
    assert ok.tolist() == [True, True, False, True]
    assert np.allclose(na[0], [0, 0, 0]) and np.allclose(nb[0], [60, 0, 0])  # end inside: cut back
    assert np.allclose(na[1], [0, 0, 0]) and np.allclose(nb[1], [10, 0, 0])  # middle inside: longer piece kept
    assert np.allclose(na[3], a[3]) and np.allclose(nb[3], b[3])  # sphere misses: unchanged


def _diag_codes(v):
    return [d["code"] for d in v["diagnostics"] if d["severity"] != "info"]


def test_tcp_and_capsules_must_agree(mock_cfg, nominal_torch_cfg):
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_cfg, None, "square.gcode", None)
    (w,) = [d for d in v["diagnostics"] if d["code"] == "ROBOT_TORCH_TCP"]
    assert w["severity"] == "warning" and "121 mm from the torch" in w["message"] and "nearest: neck" in w["message"]
    for path in (SQUARE, ARCS):  # TCP at the wire tip: clean, cell and as-built checks pass
        v = analyze(path.read_text(encoding="utf-8"), nominal_torch_cfg, None, path.name, None)
        assert v["ok"] and _diag_codes(v) == [], _diag_codes(v)
        assert v["checks"]["collisions"].startswith("passed") and v["checks"]["as_built_collisions"].startswith("passed")


def test_capsules_catch_what_the_centre_line_misses(nominal_torch_cfg):
    """A small box against the nozzle, on the side away from the straight flange -> TCP line
    the torch used to be checked as: inside the nozzle capsule, clear of that line. One pose
    only (a single move), so the box can't be swept by the torch on other moves."""
    text = "G21\nG90\nG0 X10 Y10 Z5\n"
    t = robots.torch_entry(TORCH)
    noz = next(c for c in t["capsules"] if c["name"] == "nozzle")
    a, b = np.array(noz["a"]), np.array(noz["b"])
    tcp_f = np.array([t["tcp_nominal"][k] for k in "xyz"])
    p = a + 0.3 * (b - a)  # on the nozzle axis, ~60 mm from the TCP (outside the 40 mm exclusion)
    on_line = tcp_f * np.clip(p @ tcp_f / (tcp_f @ tcp_f), 0, 1)
    away = (p - on_line) / np.linalg.norm(p - on_line)
    centre_f = p + 8.0 * away  # flange frame; box half size 4: 4..12 mm from the nozzle axis (r 13)
    assert np.linalg.norm(centre_f - on_line) - 4 * math.sqrt(3) > 10.0 + 4  # clear of line + margin

    v = analyze(text, nominal_torch_cfg, None, "sq", None)
    s = v["robot"]["samples"][0]
    flange, fx, fz = np.array(s["points"][4]), np.array(s["flange_x"]), np.array(s["flange_z"])
    R = np.column_stack([fx, np.cross(fz, fx), fz])  # flange frame in the work frame
    # work -> ROBROOT: [base] then [work_frame] are pure translations in the mock
    centre = flange + R @ centre_f + np.array([874.8 + 304.8, -863.6 + 457.2, 419.1])
    box = f'{{ name = "clamp", min = {(centre - 4).round(2).tolist()}, max = {(centre + 4).round(2).tolist()} }}'
    caps = nominal_torch_cfg.raw_text.replace("boxes = [\n", f"boxes = [\n  {box},\n")
    hit = analyze(text, parse_config(caps), None, "sq", None)
    col = [i for i in hit["robot"]["issues"] if i["kind"] == "collision"]
    # (the neck capsule, r 36, reaches over the nozzle's back end too and is checked first)
    assert col and col[0]["message"].startswith("collision: torch ") and "vs clamp" in col[0]["message"]
    line_only = analyze(text, parse_config(without_torch(caps)), None, "sq", None)
    assert not [i for i in line_only["robot"]["issues"] if i["kind"] == "collision"]


def test_capsule_torch_on_the_table_top(nominal_torch_cfg):
    # TCP at work Z = 0 (the table surface): the nozzle stays 17 mm up; the 40 mm around the TCP is excluded
    text = "G21\nG90\nG0 X100 Y100 Z20\nG1 Z0 F600\nM100\nG1 X150 F480\nM101\nG0 Z20\n"
    v = analyze(text, nominal_torch_cfg, None, "z0.gcode", None)
    assert v["ok"] and v["checks"]["collisions"].startswith("passed"), _diag_codes(v)
