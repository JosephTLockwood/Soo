"""Robot library: the importer's conversion check, the catalog, its API and choosing a robot."""

import importlib.util
import json
import math
import sys
import tomllib

import numpy as np
import pytest
from fastapi.testclient import TestClient

from arc3d_krl import robots
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session
from arc3d_krl.config import ROBOT_DIM_KEYS, RobotDims, parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.robot import forward

from conftest import MOCK_CONFIG, ROOT, SQUARE, api_view

TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}
ARC = "kr8_r1440_2_arc_hw"


def _importer():
    spec = importlib.util.spec_from_file_location("import_kuka_robots", ROOT / "tools" / "import_kuka_robots.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod  # dataclasses look their module up
    spec.loader.exec_module(mod)
    return mod


imp = _importer()


def _urdf_from_entry(e: dict):
    """The catalog's exported chain back as the importer's Urdf (offline: no download)."""
    u = e["urdf"]
    joints = [
        imp.Joint(
            name=j["name"],
            type="revolute" if j["axis"] else "fixed",
            parent=j["parent"],
            child=j["child"],
            origin=imp.Origin(tuple(v / 1000.0 for v in j["xyz_mm"]), tuple(j["rpy"])),
            axis=np.array(j["axis"] or [1.0, 0.0, 0.0]),
            lower=math.radians(lim[0]) if lim else None,
            upper=math.radians(lim[1]) if lim else None,
            velocity=math.radians(sp) if sp else None,
        )
        for j, lim, sp in zip(
            u["joints"],
            _per_joint(u["joints"], e["joint_limits_deg"]),
            _per_joint(u["joints"], e["max_speed_deg_s"] or [None] * 6),
        )
    ]
    # frame "base" (ROBROOT) hangs off the root link, as in the URDF
    rib = imp.transform(imp.rot_rpy(*u["root_in_base"]["rpy"]), np.array(u["root_in_base"]["xyz_mm"]) / 1000.0)
    bir = np.linalg.inv(rib)
    joints.append(imp.Joint("base_frame", "fixed", u["root"], "base", imp.Origin(tuple(bir[:3, 3]), imp.rpy_of(bir[:3, :3])), np.zeros(3)))
    links = {u["root"]: {"visual": None, "collision": None}} | {j.child: {"visual": None, "collision": None} for j in joints}
    return imp.Urdf(e["id"], links, joints)


def _per_joint(joints, values):
    it = iter(values)
    return [next(it) if j["axis"] else None for j in joints]


# --- importer: conversion and its validation -----------------------------------------------------


def test_kr8_arc_dims_derived_from_the_urdf_chain_and_validated():
    e = robots.entry(ARC)
    kin = imp.derive(_urdf_from_entry(e))
    # The values decoded by hand from the macro (d1 = 252 + 173, d4 = 108.6 + 518.4, d6 = 66.5 + 13.5).
    assert kin.dims_mm == {"d1": 425.0, "a1": 170.0, "a2": 610.0, "a3": 210.0, "d4": 627.0, "d6": 80.0}
    assert kin.dims_mm == e["dims_mm"]
    check = imp.validate(kin)
    assert check["passed"] and check["poses"] >= 200
    assert check["max_position_error_mm"] < 1e-6 and check["max_rotation_error_deg"] < 1e-4
    # A reversed joint (the A1 convention KUKA's kr210_r3100_ultra URDF uses) must fail it.
    assert not imp.validate(kin, signs=np.array([-1.0, 1, 1, 1, 1, 1]))["passed"]
    assert imp.diagnose_signs(kin) is None  # nothing to diagnose for a model that fits as is


def test_kr8_arc_limits_and_speeds_in_kuka_degrees():
    e = robots.entry(ARC)
    assert e["joint_limits_deg"] == [[-170, 170], [-185, 65], [-119, 181], [-165, 165], [-115, 140], [-350, 350]]
    assert e["max_speed_deg_s"] == [220.0, 210.0, 270.0, 430.0, 430.0, 628.571]
    assert e["name"] == "KR 8 R1440-2 arc HW" and e["reach_mm"] == 1440 and e["arc"] is True


def test_every_official_entry_reproduces_the_urdf_flange():
    official = [e for e in robots.catalog()["robots"] if e["official"]]
    assert len(official) >= 40
    for e in official:
        kin = imp.derive(_urdf_from_entry(e))
        assert kin.dims_mm == e["dims_mm"], e["id"]
        check = imp.validate(kin, seed=11)  # other random poses than the importer used
        assert check["passed"], (e["id"], check)
        assert e["validation"]["passed"] and e["validation"]["max_position_error_mm"] < imp.POS_TOL_MM


def test_models_that_do_not_fit_are_excluded_with_a_reason():
    excluded = {x["id"]: x["reason"] for x in robots.catalog()["excluded"]}
    assert "7 movable joints" in excluded["lbr_iiwa14_r820"]
    assert "A1 reversed" in excluded["kr210_r3100_ultra"]
    assert "sideways" in excluded["lbr_iico7_r900"]
    assert not set(excluded) & robots.ids()


def test_importer_parses_numeric_xacro_but_never_evaluates_code():
    assert imp.eval_number("-pi/2.0") == pytest.approx(-math.pi / 2)
    assert imp.eval_number("radians(175)") == pytest.approx(math.radians(175))
    for bad in ("__import__('os')", "pi.real", "radians(1, 2)", "open('x')", "robot_base_link", "2**10"):
        with pytest.raises(ValueError):
            imp.eval_number(bad)
    text = """<robot xmlns:xacro="http://www.ros.org/wiki/xacro"><xacro:macro name="m" params="prefix">
      <link name="${prefix}a"/><link name="${prefix}b"/>
      <joint name="${prefix}j" type="revolute"><parent link="${prefix}a"/><child link="${prefix}b"/>
        <origin xyz="0 0 0.1" rpy="${pi} 0 0"/><axis xyz="0 0 1"/><limit lower="${radians(-90)}" upper="1" velocity="2"/></joint>
      </xacro:macro></robot>"""
    u = imp.parse_macro(text, "pkg")
    assert u.joints[0].origin.rpy[0] == pytest.approx(math.pi) and u.joints[0].lower == pytest.approx(-math.pi / 2)
    with pytest.raises(imp.NotStandard):
        imp.parse_macro(text.replace("${pi}", "${os.system('x')}"), "pkg")


def test_display_names_and_rated_reach():
    assert imp.display_name("kr8_r1440_2_arc_hw") == "KR 8 R1440-2 arc HW"
    assert imp.display_name("kr210_r2700_extra") == "KR 210 R2700 extra"
    assert imp.display_name("lbr_iisy3_r760") == "LBR iisy 3 R760"
    assert imp.rated_reach_mm("kr210_r3300_2_k") == 3300


# --- catalog schema ----------------------------------------------------------------------------


def test_catalog_schema_and_every_entry_is_a_valid_robot_section():
    cat = robots.catalog()
    assert cat["source"]["commit"] == imp.COMMIT and "Apache-2.0" in cat["source"]["license"]
    assert (robots.CATALOG_DIR / "LICENSE").read_text(encoding="utf-8").lstrip().startswith("Apache License")
    ids = [e["id"] for e in cat["robots"]]
    assert len(ids) == len(set(ids))
    for e in cat["robots"]:
        assert set(e["dims_mm"]) == set(ROBOT_DIM_KEYS)
        assert len(e["joint_limits_deg"]) == 6 and all(lo < hi for lo, hi in e["joint_limits_deg"])
        assert e["max_speed_deg_s"] is None or (len(e["max_speed_deg_s"]) == 6 and min(e["max_speed_deg_s"]) > 0)
        assert isinstance(e["family"], str) and isinstance(e["name"], str) and e["source"]
        if e["official"]:
            assert e["source_url"].startswith(f"https://github.com/kuka-ros/kuka_robot_descriptions/blob/{imp.COMMIT}/")
            assert "NOT VERIFIED" in e["source"] and e["urdf"]["joint_map"] == [{"sign": 1, "offset_deg": 0}] * 6
        if e["meshes"]:
            path = robots.MESH_DIR / e["id"] / e["meshes"]["file"]
            assert path.is_file() and path.stat().st_size == e["meshes"]["bytes"]
            assert path.read_bytes()[:4] == b"glTF"
        # the same validator a hand-written [robot] goes through
        values = {"name": e["name"], "source": e["source"], "catalog_id": e["id"], "dims": e["dims_mm"],
                  "joint_limits_deg": e["joint_limits_deg"]}
        if e["max_speed_deg_s"]:
            values["max_speed_deg_s"] = e["max_speed_deg_s"]
        parse_config(_robot_toml(values))


def test_the_cells_own_robot_is_the_current_mock_values_and_says_so():
    e = robots.entry("kr6_r1840_2_arc_hw_cell")
    cfg = tomllib.loads(MOCK_CONFIG.read_text(encoding="utf-8"))["robot"]
    assert e["source"].startswith("Dims and meshes: cell CAD (KR_6_R1840-2_arc_HW_V01.step")
    assert e["source"].endswith("NOT VERIFIED on the cell")
    assert e["official"] is False and e["meshes"]["file"] == "visual.glb" and e["urdf"]["root"] == "base_link"
    assert robots.has_meshes(e["id"]) and cfg["catalog_id"] == e["id"]
    assert e["dims_mm"] == cfg["dims"] and e["joint_limits_deg"] == cfg["joint_limits_deg"]
    assert e["max_speed_deg_s"] == cfg.get("max_speed_deg_s")  # choosing it must not drop the config's speeds
    assert e["link_radius_mm"] == cfg["link_radius_mm"]


def test_kr6_datasheet_agrees_with_kukas_urdf_for_the_same_family():
    """Cross-check: the KR 6 R1840-2 arc HW datasheet (cell entry) and KUKA's URDF for the
    KR 8 R1440-2 arc HW give the same joint limits and speeds; A6 is 628 (datasheet,
    rounded) vs 628.571 deg/s (URDF 10.971 rad/s)."""
    cell, kr8 = robots.entry("kr6_r1840_2_arc_hw_cell"), robots.entry(ARC)
    assert cell["joint_limits_deg"] == kr8["joint_limits_deg"]
    assert np.allclose(cell["max_speed_deg_s"], kr8["max_speed_deg_s"], atol=1.0)
    # same base and wrist, longer arms
    assert [cell["dims_mm"][k] for k in ("d1", "a1", "a3", "d6")] == [kr8["dims_mm"][k] for k in ("d1", "a1", "a3", "d6")]


def test_link_radii_from_kukas_collision_meshes_are_plausible():
    """KR 8 R1440-2 arc HW radii (p95 of KUKA's collision-mesh vertices about Soo's capsule
    segments) against the KR 6 cell's CAD envelopes. Not all smaller: KUKA's collision meshes
    are hulls and the base hull includes the A1 motor housing 388 mm behind A1, so the base comes
    out 346 vs 236 mm although both robots share that base. They stay within a factor ~1.5."""
    kr8, cell = robots.entry(ARC)["link_radius_mm"], robots.entry("kr6_r1840_2_arc_hw_cell")["link_radius_mm"]
    assert set(kr8) == {"base", "upper_arm", "forearm", "wrist"}  # never a torch radius
    assert kr8 == {"base": 346.0, "upper_arm": 230.0, "forearm": 248.0, "wrist": 68.0}
    for link, r in kr8.items():
        assert 0.8 * cell[link] <= r <= 1.5 * cell[link], link
    for e in robots.catalog()["robots"]:
        r = e["link_radius_mm"]
        assert set(r) == {"base", "upper_arm", "forearm", "wrist"}, e["id"]
        assert all(20 <= v <= 1000 for v in r.values()), e["id"]
        assert r["wrist"] < min(r["base"], r["forearm"]), e["id"]
    a, b = np.zeros(3), np.array([0.0, 0.0, 100.0])
    pts = np.array([[30.0, 0, 50], [0, 0, 130], [0, 40, -30]])
    assert np.allclose(imp._segment_distance(pts, a, b), [30, 30, 50])
    assert "p95" in robots.catalog()["link_radius_method"]


def test_mesh_total_size_stays_small():
    total = sum(p.stat().st_size for p in robots.MESH_DIR.rglob("*") if p.is_file())
    assert total < 16_000_000  # keeps Soo.exe well under 60 MB


def _robot_toml(values: dict) -> str:
    from arc3d_krl.app import toml_writer

    return toml_writer.dumps({"robot": {"status": "mock", **values}})


def test_catalog_id_not_in_the_library_loads_with_a_warning():
    # a removed robot pack or a config from another PC still opens: stored values, no meshes
    cfg = parse_config(_robot_toml({"name": "x", "source": "y", "catalog_id": "kr9_nope", "dims": robots.entry(ARC)["dims_mm"],
                                    "joint_limits_deg": robots.entry(ARC)["joint_limits_deg"]}))
    assert "not in the robot library" in cfg.warnings[0].message and cfg.robot().catalog_id == "kr9_nope"
    assert robots.mesh_base_url("kr9_nope") is None
    with pytest.raises(ConversionError):
        parse_config(_robot_toml({"name": "x", "source": "y", "catalog_id": 7, "dims": robots.entry(ARC)["dims_mm"],
                                  "joint_limits_deg": robots.entry(ARC)["joint_limits_deg"]}))


# --- API -----------------------------------------------------------------------------------------


@pytest.fixture
def client():
    return TestClient(create_app(Session(settings_path=None), TOKEN))


def test_robot_list_and_entry(client):
    assert client.get("/api/robots").status_code == 401
    body = client.get("/api/robots", headers=H).json()
    assert body["source"]["commit"] == imp.COMMIT
    listed = {r["id"]: r for r in body["robots"]}
    assert listed[ARC] == {
        "id": ARC, "name": "KR 8 R1440-2 arc HW", "family": "KR CYBERTECH", "official": True, "arc": True,
        "reach_mm": 1440, "source": robots.entry(ARC)["source"], "has_meshes": True, "custom": False,
    }
    assert listed["kr6_r1840_2_arc_hw_cell"]["has_meshes"] is True  # from the cell CAD
    assert listed["kr560_r3100_2"]["has_meshes"] is False
    full = client.get(f"/api/robots/{ARC}", headers=H).json()
    assert full["mesh_base_url"] == f"/robot-assets/{ARC}/" and full["urdf"]["joints"][0]["name"] == "joint_1"
    assert client.get("/api/robots/kr9_nope", headers=H).status_code == 404


def test_robot_assets_are_public_and_traversal_safe(client):
    r = client.get(f"/robot-assets/{ARC}/visual.glb")  # no token: public data
    assert r.status_code == 200 and r.content[:4] == b"glTF"
    assert r.headers["content-type"] == "model/gltf-binary"
    secret = (robots.CATALOG_DIR / "__init__.py").read_bytes()
    for path in (
        f"/robot-assets/{ARC}/../../__init__.py",
        f"/robot-assets/{ARC}/..%2F..%2F__init__.py",
        f"/robot-assets/{ARC}/%2e%2e/%2e%2e/catalog.json",
        f"/robot-assets/{ARC}/..%5C..%5C__init__.py",
        f"/robot-assets/{ARC}/C:%5CWindows%5Cwin.ini",
        f"/robot-assets/{ARC}/%2Fetc%2Fpasswd",
        "/robot-assets/../src/arc3d_krl/robots/catalog.json",
        "/robot-assets/..%2F..%2Fconfig/mock_cell.toml",
        "/robot-assets/kr560_r3100_2/visual.glb",  # no meshes
        "/robot-assets/fronius_mtb500i_w_r45_l209_h107/visual.glb",  # a torch, not a robot
        "/robot-assets/kr9_nope/visual.glb",
        f"/robot-assets/{ARC}/.hidden",
        f"/robot-assets/{ARC}/",
    ):
        r = client.get(path)
        assert r.status_code in (400, 404), path
        assert r.content != secret and b"[robot]" not in r.content and b'"robots"' not in r.content, path
    assert robots.asset_path(ARC, "../catalog.json") is None
    assert robots.asset_path(ARC, "..\\catalog.json") is None


def _robot_section(client):
    return next(s for s in client.get("/api/session", headers=H).json()["config"]["sections"] if s["name"] == "robot")


def _choose(client, robot_id, **override):
    e = client.get(f"/api/robots/{robot_id}", headers=H).json()
    old = _robot_section(client)["values"]
    values = {"name": e["name"], "source": e["source"], "catalog_id": e["id"], "dims": e["dims_mm"],
              "joint_limits_deg": e["joint_limits_deg"], "home_joints": old["home_joints"],
              "wrist_singularity_deg": old["wrist_singularity_deg"], "wrist_warning_deg": old["wrist_warning_deg"]}
    if e["max_speed_deg_s"]:
        values["max_speed_deg_s"] = e["max_speed_deg_s"]
    if e["link_radius_mm"]:
        values["link_radius_mm"] = e["link_radius_mm"]
    values.update(override)
    return client.put("/api/config/sections/robot", json={"status": "mock", "values": values, "note": "from the library"}, headers=H)


def test_choosing_a_library_robot_enables_the_joint_speed_check(client):
    client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H)
    # a hand-entered robot without speeds: no speed check, no library link, no meshes
    hand = {k: v for k, v in _robot_section(client)["values"].items() if k not in ("max_speed_deg_s", "catalog_id")}
    r = client.put("/api/config/sections/robot", json={"status": "mock", "values": hand}, headers=H)
    before = r.json()["program"]
    assert before["checks"]["joint_speed"].startswith("NOT CHECKED")
    assert before["robot"]["model"]["catalog_id"] is None and before["robot"]["model"]["mesh_base_url"] is None

    r = _choose(client, "kr8_r2100_2_arc_hw")
    assert r.status_code == 200, r.text
    prog = api_view(client, r, H)["program"]
    model = prog["robot"]["model"]
    assert model["name"] == "KR 8 R2100-2 arc HW" and model["status"] == "mock"
    assert model["catalog_id"] == "kr8_r2100_2_arc_hw" and model["mesh_base_url"] == "/robot-assets/kr8_r2100_2_arc_hw/"
    assert model["max_speed_deg_s"] == robots.entry("kr8_r2100_2_arc_hw")["max_speed_deg_s"]
    assert not prog["checks"]["joint_speed"].startswith("NOT CHECKED")
    assert _robot_section(client)["values"]["catalog_id"] == "kr8_r2100_2_arc_hw"
    # the library's collision radii come along, and the torch is the [tool] capsules: no centre lines left
    assert not [d for d in prog["diagnostics"] if d["code"] == "ROBOT_LINK_RADIUS"]
    # the samples' flange matches the library's URDF chain (what the viewer draws)
    kin = imp.derive(_urdf_from_entry(robots.entry("kr8_r2100_2_arc_hw")))
    s = prog["robot"]["samples"][0]
    T = imp._flange_in_base(kin.chain, kin.base_in_root, np.radians(s["joints"]))
    assert np.allclose(forward(RobotDims(**model["dims_mm"]), np.array(s["joints"])).points[0, 4], T[:3, 3] * 1000, atol=1e-6)


def test_edited_dims_drop_the_meshes_and_unknown_ids_are_rejected(client):
    client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H)
    dims = dict(robots.entry("kr8_r2100_2_arc_hw")["dims_mm"], a2=990.0)
    r = _choose(client, "kr8_r2100_2_arc_hw", dims=dims)
    assert r.status_code == 200
    assert r.json()["program"]["robot"]["model"]["mesh_base_url"] is None  # meshes would not fit
    r = _choose(client, "kr8_r2100_2_arc_hw", catalog_id="kr9_nope")
    assert r.status_code == 422 and "not in the robot library" in json.dumps(r.json())
