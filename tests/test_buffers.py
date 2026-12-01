"""The session view's large parts as content-addressed buffers (app/buffers.py, docs/API.md
"Binary view data")."""
import base64
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from arc3d_krl.app import buffers
from arc3d_krl.app.buffers import BufferStore, unpack_view
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session

ROOT = Path(__file__).resolve().parents[1]
TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}
VASE = ROOT / "tests" / "data" / "vase_layers_1-3.gcode"  # 1,400 moves with a tool axis each
ERRORS = ROOT / "examples" / "errors.gcode"


@pytest.fixture
def client():
    return TestClient(create_app(Session(settings_path=None), TOKEN))


def fetcher(client):
    def fetch(digest: str) -> bytes:
        r = client.get(f"/api/buffers/{digest}", headers=H)
        assert r.status_code == 200, (digest, r.status_code)
        return r.content
    return fetch


def refs(node):
    """Every buffer descriptor in a packed view."""
    if isinstance(node, dict):
        if "dtype" in node and "bytes" in node:
            yield node
        else:
            for v in node.values():
                yield from refs(v)
    elif isinstance(node, list):
        for v in node:
            yield from refs(v)


@pytest.mark.parametrize("path", [VASE, ERRORS, ROOT / "examples" / "square.gcode"], ids=lambda p: p.stem)
def test_a_packed_view_reads_back_as_the_session_made_it(path):
    """Nothing is rounded or converted on the way: unpacking gives Session.view() again."""
    session = Session(settings_path=None)
    session.set_program(path.name, path.read_text(encoding="utf-8"))
    view = session.view()
    store = BufferStore()
    packed = json.loads(json.dumps(store.pack_view(view), allow_nan=False))
    assert unpack_view(packed, store.get) == view
    assert "moves" in view["program"] and isinstance(view["program"]["moves"], list)  # the view itself is untouched


def test_the_response_names_buffers_and_the_endpoint_serves_them(client):
    r = client.post("/api/program/open", json={"path": str(VASE)}, headers=H)
    assert r.status_code == 200
    packed = r.json()
    moves = packed["program"]["moves"]
    n = moves["rows"]
    assert n == packed["program"]["stats"]["moves"] > 1000
    end = moves["columns"]["end"]
    assert end["dtype"] == "f64" and end["shape"] == [n, 3] and end["bytes"] == n * 24
    assert moves["columns"]["line"]["dtype"] == "i32"
    assert moves["columns"]["deposit"]["dtype"] == "u8" and moves["columns"]["deposit"]["flag"] is True
    assert moves["columns"]["kind"]["values"] == ["linear", "rapid"]
    # the big parts are named, not carried: the JSON is a small fraction of the data
    assert len(r.content) < 0.05 * sum(d["bytes"] for d in refs(packed))
    b = client.get(f"/api/buffers/{end['hash']}", headers=H)
    assert b.status_code == 200 and b.headers["content-type"] == "application/octet-stream"
    assert b.headers["cache-control"] == "no-store"  # the app holds them in memory; nothing goes to a disk cache
    assert hashlib.sha256(b.content).hexdigest() == end["hash"] and len(b.content) == end["bytes"]
    session_view = unpack_view(packed, fetcher(client))
    xyz = np.frombuffer(b.content, dtype="<f8").reshape(n, 3)
    assert xyz.tolist() == [m["end"] for m in session_view["program"]["moves"]]
    # text: the G-code and the KRL modules
    assert packed["program"]["text"]["dtype"] == "utf8"
    assert session_view["program"]["text"] == VASE.read_text(encoding="utf-8")
    assert "MOCK / PREVIEW" in session_view["program"]["krl"]["modules"][0]["src"]


def test_buffers_need_the_token_and_a_known_hash(client):
    packed = client.post("/api/program/open", json={"path": str(VASE)}, headers=H).json()
    digest = packed["program"]["moves"]["columns"]["end"]["hash"]
    assert client.get(f"/api/buffers/{digest}").status_code == 401
    assert client.get("/api/buffers/" + "0" * 64, headers=H).status_code == 404
    assert client.get("/api/buffers/..%2F..%2Fconfig", headers=H).status_code == 404


def test_an_unchanged_view_names_the_same_buffers(client, tmp_path):
    """A save changes the config's path and nothing of the program: the same view id and hashes,
    so a client that holds them fetches nothing."""
    first = client.post("/api/program/open", json={"path": str(VASE)}, headers=H).json()
    saved = client.post("/api/config/save", json={"path": str(tmp_path / "cell.toml")}, headers=H)
    again = saved.json()
    assert again["config"]["path"] != first["config"]["path"]
    assert again["program"] == first["program"] and again["program"]["view_id"]
    assert len(saved.content) < 100_000
    # an edit that re-analyses the program changes the view id; what did not change keeps its hash
    body = {"status": "mock", "values": {"weld_min_m_s": 0.001, "weld_max_m_s": 0.02, "travel_m_s": 0.05,
                                         "travel_max_m_s": 0.2}, "note": "", "verified_by": None, "verified_on": None}
    edited = client.put("/api/config/sections/speeds", json=body, headers=H)
    assert edited.status_code == 200, edited.text
    after = edited.json()["program"]
    assert after["view_id"] != first["program"]["view_id"]
    assert after["moves"]["columns"]["end"] == first["program"]["moves"]["columns"]["end"]
    assert after["text"] == first["program"]["text"]


def test_the_store_keeps_the_buffers_of_the_last_two_views_only(client):
    store: BufferStore = client.app.state.buffers
    a = client.post("/api/program/open", json={"path": str(VASE)}, headers=H).json()
    held = {d["hash"] for d in refs(a) if "hash" in d}
    assert held and store.hashes() == held
    size = store.nbytes()
    for _ in range(3):  # the same view again and again holds nothing more
        client.get("/api/session", headers=H)
    assert store.hashes() == held and store.nbytes() == size
    b = client.post("/api/program/text", json={"name": "errors.gcode", "text": ERRORS.read_text()}, headers=H).json()
    assert held <= store.hashes()  # a client may still be fetching the view before
    c = client.post("/api/program/open", json={"path": str(ROOT / "examples" / "cone.gcode")}, headers=H).json()
    now = {d["hash"] for d in refs(b) if "hash" in d} | {d["hash"] for d in refs(c) if "hash" in d}
    assert store.hashes() == now and not (held - now) & store.hashes()
    gone = next(iter(held - now))
    assert client.get(f"/api/buffers/{gone}", headers=H).status_code == 404


def test_small_buffers_travel_inline(client):
    packed = client.post("/api/program/open", json={"path": str(ROOT / "examples" / "square.gcode")}, headers=H).json()
    p = packed["program"]
    assert isinstance(p["text"], str)  # a short text stays text
    col = p["moves"]["columns"]["line"]
    assert "hash" not in col and len(base64.b64decode(col["b64"])) == col["bytes"] == 4 * p["moves"]["rows"]
    view = unpack_view(packed, fetcher(client))
    assert [m["line"] for m in view["program"]["moves"]] == np.frombuffer(base64.b64decode(col["b64"]), "<i4").tolist()
    assert view["robot_preview"]["samples"][0]["ok"] is True


def test_home_samples_travel_as_a_column(client):
    """[krl] home_at_start / home_at_end: the robot check's samples of the way from and to HOME
    carry "home" (tests/test_home.py); the other samples do not have the key."""
    home = {"status": "mock", "note": "test", "values": {"axes": {"a1": 0.0, "a2": -90.0, "a3": 90.0, "a4": 0.0, "a5": 45.0, "a6": 0.0}}}
    assert client.put("/api/config/sections/home", json=home, headers=H).status_code == 200
    r = client.put("/api/config/settings", json={"krl": {"home_at_start": True, "home_at_end": True}}, headers=H)
    assert r.status_code == 200, r.text
    r = client.post("/api/program/open", json={"path": str(ROOT / "examples" / "square.gcode")}, headers=H)
    packed = r.json()
    col = packed["program"]["robot"]["samples"]["columns"]["home"]
    assert col["values"] == ["end", "start"] and col["optional"] is True and col["dtype"] == "u8"
    view = unpack_view(packed, fetcher(client))
    samples = view["program"]["robot"]["samples"]
    assert samples[0]["home"] == "start" and samples[-1]["home"] == "end"
    assert samples[0]["joints"] == [0.0, -90.0, 90.0, 0.0, 45.0, 0.0]
    on_path = [s for s in samples if "home" not in s]
    assert on_path and len(on_path) < len(samples)
    assert view == client.app.state.session.view()


def test_a_trace_over_more_than_255_modules_keeps_every_module():
    """A text column with more distinct values than a byte of codes holds takes two bytes. The
    planner stops at 99 part modules today (PLAN_TOO_MANY_PARTS), so no program gets here; the
    table must not depend on that."""
    trace = [{"module": f"A3D_P{i:03d}", "krl_line": 7, "gcode_line": i + 1, "what": "LIN"} for i in range(300)]
    used: dict[str, bytes] = {}
    table = json.loads(json.dumps(buffers._table(trace, used)))
    col = table["columns"]["module"]
    assert col["dtype"] == "u16" and col["bytes"] == 600 and len(col["values"]) == 300
    fetch = lambda ref_hash: used[ref_hash]  # noqa: E731
    assert buffers.unpack_table(table, fetch) == trace
    codes = np.frombuffer(buffers.ref_bytes(col, fetch), dtype="<u2")
    assert codes.tolist() == list(range(1, 301))  # module 256 is code 256, not 0


def test_columns_take_the_first_exact_form():
    used: dict[str, bytes] = {}
    col = lambda values: buffers._column(values, used)  # noqa: E731
    assert col([None, None]) == {"null": True}
    assert col([True, None, False])["flag"] is True
    assert col([1, None, 3])["dtype"] == "i32"
    assert col([1, 2.5, None])["dtype"] == "f64"
    assert col(["b", "a", None, "b"])["values"] == ["a", "b"]
    names = [f"m{i:05d}" for i in range(255)]
    assert col(names)["dtype"] == "u8" and col(names + ["x"])["dtype"] == "u16"  # codes 1..255 fit a byte
    wide = col(names + ["x", None])
    assert buffers.unpack_column(wide, 257, used.__getitem__) == names + ["x", None]
    assert col([[1, 2.0], None, [3, 4]])["shape"] == [3, 2]
    assert col([[[1, 2], [3, 4]]])["shape"] == [1, 2, 2]
    # what a typed column cannot hold exactly stays JSON
    for values in ([1, 2**40], [1, "a"], [[1, 2], [3]], [[1, True]], [[1, None]], [[]], [{"a": 1}], [1.0, float("inf")],
                   [str(i) for i in range(buffers.MAX_ENUM + 1)], [[1, [2]], [3, [4]]]):
        assert col(values) == {"json": values}, values


def test_a_key_only_some_records_have_is_optional():
    """The robot samples of a regrip carry "regrip"; the others do not have the key at all."""
    records = [{"move": 0, "ok": True}, {"move": 0, "ok": False, "regrip": "ptp"}, {"move": 1, "ok": True, "extra": [1.5, 2.5]}]
    used: dict[str, bytes] = {}
    table = buffers._table(records, used)
    assert table["rows"] == 3 and table["columns"]["regrip"]["optional"] is True
    assert "optional" not in table["columns"]["move"]
    assert buffers.unpack_table(json.loads(json.dumps(table)), used.__getitem__) == records
    assert buffers._table([], used) == {"rows": 0, "columns": {}}
