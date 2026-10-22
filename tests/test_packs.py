"""Packs (docs/PACKS.md): the format on real data (export -> import), every validation
rejection, the library in the user's data dir, the API, the cell diff / apply and custom
robots / torches used like built-in ones."""

import importlib.util
import io
import json
import stat
import struct
import sys
import zipfile

import pytest
from fastapi.testclient import TestClient

from arc3d_krl import packs, robots
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session

from conftest import MOCK_CONFIG, ROOT, SQUARE

TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}
CELL_ROBOT = "kr6_r1840_2_arc_hw_cell"
TORCH = "fronius_mtb500i_w_r45_l209_h107"


def _tool():
    spec = importlib.util.spec_from_file_location("make_pack", ROOT / "tools" / "make_pack.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


make_pack = _tool()


@pytest.fixture(scope="module")
def exported(tmp_path_factory):
    """Soo's built-in robot, torch and [cell] boxes as packs (tools/make_pack.py export)."""
    out = tmp_path_factory.mktemp("packs")
    paths = make_pack.export(out, "_pack", MOCK_CONFIG)
    return {json.loads(zipfile.ZipFile(p).read("manifest.json"))["kind"]: p.read_bytes() for p in paths}


@pytest.fixture
def lib(tmp_path, monkeypatch):
    library = packs.Library(tmp_path / "library")
    monkeypatch.setattr(robots, "_custom", library)
    return library


@pytest.fixture
def client(tmp_path):
    session = Session(settings_path=None, library_dir=tmp_path / "library")
    yield TestClient(create_app(session, TOKEN))
    robots.use_custom_library(None)


def unzip(data: bytes) -> dict[str, bytes]:
    with zipfile.ZipFile(io.BytesIO(data)) as zf:
        return {n: zf.read(n) for n in zf.namelist()}


def manifest_of(data: bytes) -> dict:
    return json.loads(unzip(data)["manifest.json"])


def rebuild(data: bytes, change=None, files=None) -> bytes:
    """The pack with its manifest changed by `change(m)` and/or other files."""
    entries = unzip(data)
    m = json.loads(entries.pop("manifest.json"))
    if change:
        change(m)
    return packs.build_pack(m, entries if files is None else files)


def raw_zip(entries: list[tuple[zipfile.ZipInfo | str, bytes]]) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as zf:
        for info, blob in entries:
            zf.writestr(info, blob)
    return buf.getvalue()


def reasons(data: bytes) -> list[str]:
    with pytest.raises(packs.PackError) as exc:
        packs.read_pack(data)
    return exc.value.reasons


def glb(nodes=("cell",), extra: dict | None = None, binary=b"\0\0\0\0") -> bytes:
    gltf = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": list(range(len(nodes)))}],
            "nodes": [{"name": n} for n in nodes], "buffers": [{"byteLength": len(binary)}]} | (extra or {})
    js = json.dumps(gltf).encode()
    js += b" " * ((-len(js)) % 4)
    body = struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(binary), 0x004E4942) + binary
    return struct.pack("<III", 0x46546C67, 2, 12 + len(body)) + body


# --- round trip on real data ---------------------------------------------------------------------


def test_export_import_round_trip_robot(exported, lib):
    p = packs.read_pack(exported["robot"])
    assert p.kind == "robot" and p.id == CELL_ROBOT + "_pack"
    assert p.validation["passed"] and p.validation["poses"] == 204
    lib.install(p)
    src, got = robots.entry(CELL_ROBOT), robots.entry(p.id)
    for k in ("dims_mm", "joint_limits_deg", "max_speed_deg_s", "home_joints", "link_radius_mm", "urdf"):
        assert got[k] == src[k], k
    assert got["custom"] is True and got["official"] is False and got["family"] == src["family"]
    assert robots.has_meshes(p.id) and robots.mesh_base_url(p.id, src["dims_mm"]) == f"/robot-assets/{p.id}/"
    assert robots.asset_path(p.id, "visual.glb").read_bytes() == (robots.MESH_DIR / CELL_ROBOT / "visual.glb").read_bytes()
    assert p.id in robots.ids() and p.id not in robots.builtin_ids()
    assert any(s["id"] == p.id and s["custom"] for s in robots.summaries())


def test_export_import_round_trip_torch(exported, lib):
    p = packs.read_pack(exported["torch"])
    lib.install(p)
    src, got = robots.torch_entry(TORCH), robots.torch_entry(TORCH + "_pack")
    # the pack carries the KUKA $FLANGE values ([tool]); the internal-frame ones are derived from them
    assert manifest_of(exported["torch"])["torch"]["tcp"] == src["tcp_kuka"]
    assert got["tcp_kuka"] == src["tcp_kuka"] and got["capsules_kuka"] == src["capsules_kuka"]
    assert got["tcp_nominal"] == pytest.approx(src["tcp_nominal"], abs=1e-6)
    for a, b in zip(got["capsules"], src["capsules"]):
        assert a["a"] == pytest.approx(b["a"], abs=1e-6) and a["b"] == pytest.approx(b["b"], abs=1e-6) and a["radius"] == b["radius"]
    assert got["torch_axis"] == "+X" and got["custom"] is True
    url = robots.torch_mesh_url(p.id)
    assert url.startswith(f"/torch-assets/{p.id}/visual.glb?v=") and p.sha256[:12] in url
    listed = {t["id"]: t for t in robots.torch_list()}
    assert listed[TORCH]["custom"] is False and listed[p.id]["custom"] is True and listed[p.id]["official"] is False


def test_export_import_round_trip_cell(exported, lib):
    p = packs.read_pack(exported["cell"])
    lib.install(p)
    import tomllib

    boxes = tomllib.loads(MOCK_CONFIG.read_text(encoding="utf-8"))["cell"]["boxes"]
    assert robots.cell_entry(p.id)["boxes"] == boxes
    assert robots.cell_mesh_url(p.id) is None  # boxes only


def test_build_pack_is_deterministic(exported):
    m = manifest_of(exported["cell"])
    assert packs.build_pack(m, {}) == packs.build_pack(m, {})


# --- every rejection ----------------------------------------------------------------------------


@pytest.mark.parametrize(
    "name",
    ["../evil.glb", "/abs.glb", "C:/abs.glb", "a\\b.glb", "meshes/visual.glb", "sub/../visual.glb"],
)
def test_zip_slip_and_folders_are_rejected(exported, name):
    entries = unzip(exported["cell"])
    r = reasons(raw_zip([("manifest.json", entries["manifest.json"]), (name, glb())]))
    assert any("zip-slip" in x or "folders are not allowed" in x for x in r), r


def test_symlinks_rejected(exported):
    info = zipfile.ZipInfo("visual.glb")
    info.external_attr = (stat.S_IFLNK | 0o777) << 16
    r = reasons(raw_zip([("manifest.json", unzip(exported["cell"])["manifest.json"]), (info, b"/etc/passwd")]))
    assert any("symbolic links" in x for x in r)


def test_size_and_count_limits(exported, monkeypatch):
    assert "the limit is" in reasons(b"x" * (packs.MAX_PACK_BYTES + 1))[0]
    monkeypatch.setattr(packs, "MAX_MESH_BYTES", 1000)
    r = reasons(rebuild(exported["torch"]))
    assert any("visual.glb" in x and "limit" in x for x in r)
    monkeypatch.setattr(packs, "MAX_MESH_BYTES", 30 * 1024 * 1024)
    many = [("manifest.json", b"{}")] + [(f"m{i}.glb", glb()) for i in range(packs.MAX_FILES)]
    assert "the limit is" in reasons(raw_zip(many))[0]


def test_zip_bomb_ratio_rejected(exported):
    m = unzip(exported["cell"])["manifest.json"]
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("manifest.json", m)
        zf.writestr("bomb.glb", b"\0" * (20 * 1024 * 1024))
    assert any("zip bomb" in x for x in reasons(buf.getvalue()))


def test_nested_zip_and_other_files_rejected(exported):
    entries = unzip(exported["cell"])
    inner = raw_zip([("x.txt", b"x")])
    r = reasons(raw_zip([("manifest.json", entries["manifest.json"]), ("inner.glb", inner)]))
    assert any("nested zip" in x for x in r)
    r = reasons(raw_zip([("manifest.json", entries["manifest.json"]), ("inner.zip", inner), ("run.exe", b"MZ")]))
    assert sum("only manifest.json and .glb" in x for x in r) == 2
    assert "not a zip" in reasons(b"PK not really")[0]


def test_bad_json_nan_and_infinity_rejected(exported):
    for text in (b"{not json", b'{"format_version": NaN}', b'{"x": Infinity}', b'{"x": 1e999}', b"\xff\xfe"):
        r = reasons(raw_zip([("manifest.json", text)]))
        assert "not valid JSON" in r[0], (text, r)


def test_wrong_kind_unknown_keys_and_format_version(exported):
    assert "kind must be one of" in reasons(rebuild(exported["cell"], lambda m: m.update(kind="gripper")))[0]
    r = reasons(rebuild(exported["cell"], lambda m: m.update(kind="robot")))
    assert any("missing: robot" in x for x in r) and any("unknown key(s): cell" in x for x in r)
    r = reasons(rebuild(exported["cell"], lambda m: m.update(format_version=2, extra=1)))
    assert any("format_version must be 1" in x for x in r) and any("unknown key(s): extra" in x for x in r)
    r = reasons(rebuild(exported["cell"], lambda m: m.update(id="Bad Id!", name="two\nlines", created="yesterday")))
    assert any(x.startswith("id must be") for x in r) and any("line breaks" in x for x in r) and any("ISO date" in x for x in r)


def test_robot_values_validated_like_the_robot_section(exported):
    def bad_dims(m):
        m["robot"]["dims_mm"]["d1"] = -5

    assert any("d1, a2, d4 > 0" in x for x in reasons(rebuild(exported["robot"], bad_dims)))

    def bad_limits(m):
        m["robot"]["joint_limits_deg"][0] = [10, -10]
        m["robot"]["max_speed_deg_s"] = [1, 2]

    r = reasons(rebuild(exported["robot"], bad_limits))
    assert any("min < max" in x for x in r) and any("6 finite numbers" in x for x in r)

    def huge(m):
        m["robot"]["max_speed_deg_s"] = [99999] * 6

    assert any("<= 3600" in x for x in reasons(rebuild(exported["robot"], huge)))


def test_chain_mismatch_rejected(exported):
    def stretch(m):
        m["robot"]["dims_mm"]["a2"] += 5.0  # the meshes' chain still has the old upper arm

    r = reasons(rebuild(exported["robot"], stretch))
    assert any("does not match dims_mm" in x and "5.0 mm" in x for x in r), r

    def five_axes(m):
        m["robot"]["urdf"]["joints"][2]["axis"] = None

    assert any("5 movable joints" in x for x in reasons(rebuild(exported["robot"], five_axes)))


def test_glb_header_and_contents_checked(exported):
    def with_mesh(blob):
        def change(m):
            m["cell"]["mesh"] = {"file": "cell.glb"}

        return rebuild(exported["cell"], change, {"cell.glb": blob})

    packs.read_pack(with_mesh(glb()))  # a minimal valid GLB passes
    good = glb()
    assert "bad magic" in reasons(with_mesh(b"GLTF" + good[4:]))[0]
    assert "header says" in reasons(with_mesh(good + b"\0\0\0\0"))[0]
    assert "version 1" in reasons(with_mesh(good[:4] + struct.pack("<I", 1) + good[8:]))[0]
    assert "self-contained" in reasons(with_mesh(glb(extra={"buffers": [{"byteLength": 4, "uri": "http://x/b.bin"}]})))[0]
    assert "self-contained" in reasons(with_mesh(glb(extra={"images": [{"uri": "data:image/png;base64,AA"}]})))[0]
    assert "out of range" in reasons(with_mesh(glb(extra={"scenes": [{"nodes": [7]}]})))[0]


def test_mesh_nodes_must_fit_the_kind(exported):
    r = reasons(rebuild(exported["torch"], files={"visual.glb": glb(("not_torch",))}))
    assert any("named 'torch'" in x for x in r)
    r = reasons(rebuild(exported["robot"], files={"visual.glb": glb(("link_1", "gripper"))}))
    assert any("'gripper'" in x and "not links" in x for x in r)


def test_files_must_match_the_manifest(exported):
    assert any("missing: visual.glb" in x for x in reasons(rebuild(exported["torch"], files={})))
    r = reasons(rebuild(exported["cell"], files={"spare.glb": glb()}))
    assert any("not named in the manifest: spare.glb" in x for x in r)
    assert "manifest.json is missing" in reasons(raw_zip([("visual.glb", glb())]))[0]


def test_builtin_ids_refused(exported):
    r = reasons(rebuild(exported["robot"], lambda m: m.update(id=CELL_ROBOT)))
    assert "built-in" in r[0]
    r = reasons(rebuild(exported["cell"], lambda m: m.update(id=TORCH)))  # any kind: ids share the asset folders
    assert "built-in" in r[0]


def test_torch_and_cell_values_validated(exported):
    def bad_torch(m):
        m["torch"]["capsules"][0]["radius"] = -1
        m["torch"]["torch_axis"] = "+W"
        m["torch"]["tcp"]["x"] = 5000.0

    r = reasons(rebuild(exported["torch"], bad_torch))
    assert any("radius" in x for x in r) and any("torch_axis" in x for x in r) and any("2000 mm" in x for x in r)
    r = reasons(rebuild(exported["torch"], lambda m: m["torch"].update(flange_convention="x_out")))
    assert any("KUKA's $FLANGE" in x for x in r)

    r = reasons(rebuild(exported["cell"], lambda m: m["cell"]["boxes"][0]["min"].__setitem__(0, 99999.0)))
    assert any("min < max" in x for x in r)
    r = reasons(rebuild(exported["cell"], lambda m: m["cell"]["boxes"][1].update(name=m["cell"]["boxes"][2]["name"])))
    assert any("unique" in x for x in r)
    r = reasons(rebuild(exported["cell"], lambda m: m["cell"]["boxes"][1].update(min=[-1e6, -304.8, -469.9])))
    assert any("within +-100000 mm" in x for x in r)
    r = reasons(rebuild(exported["cell"], lambda m: m["cell"].update(frame="WORLD")))
    assert any("ROBROOT" in x for x in r)


# --- library ---------------------------------------------------------------------------------------


def test_library_replace_unchanged_remove_and_tamper(exported, lib, tmp_path):
    p = packs.read_pack(exported["cell"])
    _, how = lib.install(p, file_name="arc3d_cell_pack.soopack")
    assert how == "installed" and (tmp_path / "library" / "cell" / p.id / "manifest.json").is_file()
    assert lib.install(p)[1] == "unchanged"
    other = packs.read_pack(rebuild(exported["cell"], lambda m: m.update(name="Other cell")))
    with pytest.raises(packs.PackExists):
        lib.install(other)
    assert lib.install(other, replace=True)[1] == "replaced" and lib.get("cell", p.id).manifest["name"] == "Other cell"
    # a stored pack edited on disk is not used, and is listed with its reasons
    mf = tmp_path / "library" / "cell" / p.id / "manifest.json"
    mf.write_text(mf.read_text(encoding="utf-8").replace('"ROBROOT"', '"WORLD"'), encoding="utf-8")
    lib.invalidate()
    assert lib.get("cell", p.id) is None and "ROBROOT" in lib.problems[0]["reasons"][0]
    assert lib.remove("cell", p.id) is False  # not a valid pack: left for the user to inspect
    assert not list((tmp_path / "library").glob(".tmp-*"))


def test_default_library_dir_is_next_to_settings(monkeypatch, tmp_path):
    monkeypatch.setenv("APPDATA", str(tmp_path))
    from arc3d_krl.app.session import default_settings_path

    assert packs.default_library_dir() == tmp_path / "arc3d-krl" / "library"
    assert packs.default_library_dir().parent == default_settings_path().parent


# --- cell diff -----------------------------------------------------------------------------------


def test_cell_diff_matches_boxes_by_name():
    cur = [{"name": "table", "min": [0, 0, 0], "max": [1, 1, 1]}, {"name": "old", "min": [0, 0, 0], "max": [2, 2, 2]},
           {"name": "same", "min": [5, 5, 5], "max": [6, 6, 6]}]
    new = [{"name": "table", "min": [0, 0, 0], "max": [1, 1, 3]}, {"name": "fence", "min": [9, 9, 9], "max": [10, 10, 10]},
           {"name": "same", "min": [5.0, 5.0, 5.0], "max": [6.0, 6.0, 6.0]}]
    d = packs.cell_diff(cur, new)
    assert [b["name"] for b in d["added"]] == ["fence"] and [b["name"] for b in d["removed"]] == ["old"]
    assert d["changed"] == [{"name": "table", "from": {"min": [0.0, 0.0, 0.0], "max": [1.0, 1.0, 1.0]},
                             "to": {"min": [0.0, 0.0, 0.0], "max": [1.0, 1.0, 3.0]}}]
    assert [b["name"] for b in d["unchanged"]] == ["same"]
    assert packs.cell_diff(None, new)["added"] == [packs.cell_diff([], new)["added"][i] for i in range(3)]


# --- API -------------------------------------------------------------------------------------------


def _import(client, data: bytes, name="x.soopack", replace=False):
    q = f"?name={name}" + ("&replace=true" if replace else "")
    return client.post("/api/packs/import" + q, content=data, headers=H | {"Content-Type": "application/octet-stream"})


def test_api_import_upload_and_path_list_and_remove(client, exported, tmp_path):
    r = _import(client, exported["robot"], "kr6.soopack")
    assert r.status_code == 200, r.json()
    body = r.json()
    assert body["status"] == "installed" and body["kind"] == "robot" and body["pack"]["file_name"] == "kr6.soopack"
    assert (tmp_path / "library" / "robot" / body["id"] / "visual.glb").is_file()  # injected location
    path = tmp_path / "torch.soopack"
    path.write_bytes(exported["torch"])
    r = client.post("/api/packs/import", json={"path": str(path)}, headers=H)
    assert r.status_code == 200 and r.json()["kind"] == "torch"
    listed = client.get("/api/packs", headers=H).json()
    assert listed["library"] == str(tmp_path / "library")
    assert [p["id"] for p in listed["packs"]["robot"]] == [CELL_ROBOT + "_pack"] and listed["problems"] == []
    robots_ = {x["id"]: x for x in client.get("/api/robots", headers=H).json()["robots"]}
    assert robots_[CELL_ROBOT + "_pack"]["custom"] is True and robots_[CELL_ROBOT]["custom"] is False
    e = client.get(f"/api/robots/{CELL_ROBOT}_pack", headers=H).json()
    assert e["validation"]["passed"] and e["mesh_base_url"] == f"/robot-assets/{CELL_ROBOT}_pack/"
    torches = {t["id"]: t for t in client.get("/api/torches", headers=H).json()["torches"]}
    assert set(torches) == {TORCH, TORCH + "_pack"} and torches[TORCH + "_pack"]["mesh_url"]
    assert client.delete(f"/api/packs/torch/{TORCH}_pack", headers=H).json() == {}
    assert client.delete(f"/api/packs/torch/{TORCH}_pack", headers=H).status_code == 404
    assert client.delete("/api/packs/gripper/x", headers=H).status_code == 404
    assert client.delete(f"/api/packs/robot/{CELL_ROBOT}", headers=H).status_code == 404  # built-ins can't be removed


def test_api_rejections_are_readable_lists(client, exported):
    r = _import(client, rebuild(exported["robot"], lambda m: m["robot"]["dims_mm"].update(a2=900.0)))
    assert r.status_code == 422
    body = r.json()
    assert body["status"] == "invalid" and any("does not match dims_mm" in x for x in body["reasons"])
    r = _import(client, rebuild(exported["robot"], lambda m: m.update(id=CELL_ROBOT)))
    assert r.status_code == 422 and "built-in" in r.json()["reasons"][0]
    assert _import(client, b"").status_code == 422
    assert client.post("/api/packs/import", json={"path": "C:/nope/x.soopack"}, headers=H).status_code == 404
    assert client.post("/api/packs/import", content=b"x", headers={"Content-Type": "application/octet-stream"}).status_code == 401


def test_api_same_id_needs_replace(client, exported):
    assert _import(client, exported["cell"]).json()["status"] == "installed"
    assert _import(client, exported["cell"]).json()["status"] == "unchanged"  # the same file again
    other = rebuild(exported["cell"], lambda m: m.update(name="Cell v2"))
    r = _import(client, other)
    assert r.status_code == 409 and r.json()["status"] == "exists" and r.json()["existing"]["name"] == "ARC3D cell boxes"
    assert r.json()["incoming"]["name"] == "Cell v2"
    r = _import(client, other, replace=True)
    assert r.status_code == 200 and r.json()["status"] == "replaced"


def test_api_custom_robot_is_chosen_like_a_builtin_and_checked(client, exported):
    _import(client, exported["robot"])
    e = client.get(f"/api/robots/{CELL_ROBOT}_pack", headers=H).json()
    values = {"name": e["name"], "source": e["source"], "catalog_id": e["id"], "dims": e["dims_mm"],
              "joint_limits_deg": e["joint_limits_deg"], "max_speed_deg_s": e["max_speed_deg_s"],
              "home_joints": e["home_joints"], "link_radius_mm": e["link_radius_mm"]}
    r = client.put("/api/config/sections/robot", json={"status": "mock", "values": values, "note": "custom"}, headers=H)
    assert r.status_code == 200, r.json()
    s = client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H).json()
    model = s["program"]["robot"]["model"]
    assert s["program"]["robot"]["status"] == "checked" and model["status"] == "mock"
    assert model["catalog_id"] == e["id"] and model["mesh_base_url"] == f"/robot-assets/{e['id']}/"
    # in use: refused until another robot is chosen
    r = client.delete(f"/api/packs/robot/{e['id']}", headers=H)
    assert r.status_code == 409 and "catalog_id" in r.json()["detail"]


def test_api_custom_torch_fills_tool(client, exported):
    _import(client, exported["torch"])
    t = {x["id"]: x for x in client.get("/api/torches", headers=H).json()["torches"]}[TORCH + "_pack"]
    tool = client.get("/api/session", headers=H).json()["config"]["sections"]
    tool = next(s for s in tool if s["name"] == "tool")
    values = {**tool["values"], "torch_model": t["id"], "torch_capsules": t["capsules_kuka"], "frame": t["tcp_kuka"],
              "flange_convention": "kuka"}
    r = client.put("/api/config/sections/tool", json={"status": "mock", "values": values, "note": "pack"}, headers=H)
    assert r.status_code == 200, r.json()
    s = client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H).json()
    assert s["program"]["robot"]["model"]["torch_mesh_url"] == t["mesh_url"]


def test_api_cell_import_returns_a_diff_and_apply_writes_cell(client, exported):
    before = client.get("/api/config/toml", headers=H).json()["text"]
    changed = rebuild(exported["cell"], lambda m: (m["cell"]["boxes"][0]["max"].__setitem__(2, 500.0),
                                                   m["cell"]["boxes"].pop(), m["cell"]["boxes"].append(
                                                       {"name": "Fence", "min": [-2000, -2000, -600], "max": [2000, -1900, 2000]})))
    r = _import(client, changed)
    assert r.status_code == 200
    d = r.json()["diff"]
    assert [b["name"] for b in d["added"]] == ["Fence"] and [b["name"] for b in d["removed"]] == ["Pallet / floor"]
    assert d["changed"][0]["name"] == "Weld table (top + legs)" and d["changed"][0]["to"]["max"][2] == 500.0
    assert len(d["unchanged"]) == 2 and r.json()["current"] == {"status": "mock", "pack_id": None}
    assert client.get("/api/config/toml", headers=H).json()["text"] == before  # NOT applied
    r = client.post("/api/cell/apply-pack", json={"id": "arc3d_cell_pack"}, headers=H)
    assert r.status_code == 200
    cell = next(s for s in r.json()["config"]["sections"] if s["name"] == "cell")
    assert cell["status"] == "mock" and cell["values"]["pack_id"] == "arc3d_cell_pack"
    assert [b["name"] for b in cell["values"]["boxes"]][-1] == "Fence"
    assert "ARC3D cell boxes" in cell["note"] and "NOT VERIFIED" in cell["note"]
    assert client.post("/api/cell/apply-pack", json={"id": "nope"}, headers=H).status_code == 404
    assert client.delete("/api/packs/cell/arc3d_cell_pack", headers=H).status_code == 409  # in use


def test_cell_mesh_is_served_and_drawn(client, exported):
    def with_mesh(m):
        m["cell"]["mesh"] = {"file": "cell.glb"}

    _import(client, rebuild(exported["cell"], with_mesh, {"cell.glb": glb()}))
    s = client.post("/api/cell/apply-pack", json={"id": "arc3d_cell_pack"}, headers=H).json()
    s = client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H).json()
    url = s["program"]["robot"]["cell_mesh_url"]
    assert url.startswith("/cell-assets/arc3d_cell_pack/cell.glb?v=")
    r = client.get(url.split("?")[0])
    assert r.status_code == 200 and r.content == glb() and r.headers["cache-control"] == "no-cache"


@pytest.mark.parametrize(
    "path",
    [
        "/robot-assets/{id}/../../../manifest.json",
        "/robot-assets/{id}/..%2fmanifest.json",
        "/robot-assets/{id}/%2e%2e/installed.json",
        "/robot-assets/{id}/.hidden",
        "/robot-assets/{id}/manifest.json",  # only meshes are served
        "/robot-assets/{id}/installed.json",
        "/robot-assets/{id}/sub/visual.glb",
        "/robot-assets/{id}/..",
        "/torch-assets/{id}/visual.glb",  # a robot id on the torch route
        "/cell-assets/{id}/visual.glb",
        "/robot-assets/nope/visual.glb",
    ],
)
def test_custom_asset_traversal(client, exported, path):
    pid = _import(client, exported["robot"]).json()["id"]
    assert client.get(f"/robot-assets/{pid}/visual.glb").status_code == 200
    assert client.get(path.format(id=pid)).status_code == 404


def test_no_library_and_dialog_kind(tmp_path):
    from test_api import FakeDesktop

    c = TestClient(create_app(Session(settings_path=None), TOKEN, FakeDesktop()))
    assert c.post("/api/packs/import", content=b"x", headers=H | {"Content-Type": "application/octet-stream"}).status_code == 501
    assert c.get("/api/packs", headers=H).json()["library"] is None
    assert c.post("/api/dialog", json={"kind": "open_pack"}, headers=H).json() == {"path": "C:/picked/open_pack"}


def test_removed_pack_still_loads_with_a_warning(client, exported, tmp_path):
    """A saved config naming a robot / cell pack that is no longer imported opens with its stored
    values and a warning (no meshes); choosing an unknown id is still refused."""
    _import(client, exported["robot"])
    _import(client, exported["cell"])
    rid = CELL_ROBOT + "_pack"
    e = client.get(f"/api/robots/{rid}", headers=H).json()
    values = {"name": e["name"], "source": e["source"], "catalog_id": rid, "dims": e["dims_mm"],
              "joint_limits_deg": e["joint_limits_deg"]}
    assert client.put("/api/config/sections/robot", json={"status": "mock", "values": values}, headers=H).status_code == 200
    assert client.post("/api/cell/apply-pack", json={"id": "arc3d_cell_pack"}, headers=H).status_code == 200
    saved = tmp_path / "uses_packs.toml"
    assert client.post("/api/config/save", json={"path": str(saved)}, headers=H).status_code == 200
    # another session (as on another PC) without those packs
    other = TestClient(create_app(Session(settings_path=None, library_dir=tmp_path / "empty"), TOKEN))
    r = other.post("/api/config/open", json={"path": str(saved)}, headers=H)
    assert r.status_code == 200, r.json()
    diags = r.json()["config"]["diagnostics"]
    assert {d["severity"] for d in diags} == {"warning"} and len(diags) == 2
    assert any("catalog_id" in d["message"] and "Import its pack" in d["message"] for d in diags)
    s = other.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H).json()
    robot = s["program"]["robot"]
    assert robot["model"]["catalog_id"] == rid and robot["model"]["mesh_base_url"] is None
    assert robot["cell_mesh_url"] is None and robot["status"] == "checked"
    # editing the section keeps working; choosing a different unknown id does not
    r = other.put("/api/config/sections/robot", json={"status": "mock", "values": values, "note": "kept"}, headers=H)
    assert r.status_code == 200
    r = other.put("/api/config/sections/robot", json={"status": "mock", "values": {**values, "catalog_id": "nope"}}, headers=H)
    assert r.status_code == 422 and "not in the robot library" in r.json()["detail"]
