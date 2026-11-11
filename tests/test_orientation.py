"""Suggest orientation: score each up axis and turn by unsupported area (slicer.suggest_orientation)."""

import pytest
from fastapi.testclient import TestClient

from arc3d_krl import slicer
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session

from test_slicer import BOX, box_tris, stl_binary

TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}

# A mushroom: a 10 x 10 x 30 stem under a 60 x 60 x 6 cap. Built +Z up the cap hangs out all
# round with nothing under it; on its side the stem sticks out sideways; upside down (-Z up)
# the cap is on the table and the stem grows straight up from it.
T_PART = stl_binary(box_tris(-5, -5, 0, 5, 5, 30) + box_tris(-30, -30, 30, 30, 30, 36))


def part_of(data: bytes, name="t.stl") -> slicer.Part:
    plate = slicer.Plate(slicer.SliceSettings())
    return plate.add(name, data)


def test_upside_down_mushroom_needs_no_support():
    ranked = slicer.suggest_orientation(part_of(T_PART), slicer.SliceSettings())
    best = ranked[0]
    assert best["up"] == "-Z" and best["unsupported_mm2"] == 0 and best["overhang_layers"] == 0
    as_drawn = next(c for c in ranked if c["current"])
    assert as_drawn["up"] == "+Z" and as_drawn["unsupported_mm2"] > 3000  # the cap: 60 x 60 less the stem
    assert as_drawn["first_overhang_layer"] == 16  # the first layer above the stem (Z 30-32)
    assert [c["rank"] for c in ranked] == list(range(1, len(ranked) + 1))


def test_the_score_is_what_the_slicer_flags():
    """The profile measures exactly what SLICE_OVERHANG reports per layer."""
    part = part_of(T_PART)
    prof = slicer.overhang_profile(part.placed(), part.mesh.faces, slicer.SliceSettings())
    plate = slicer.Plate(slicer.SliceSettings(), [part])
    _, findings, _ = slicer.slice_plate(plate)
    flagged = {f.layer: f.value for f in findings if f.code == "SLICE_OVERHANG"}
    assert flagged and {i: a for i, a in enumerate(prof) if a > 0} == pytest.approx(flagged)


def test_turns_do_not_change_overhang_but_decide_the_fit():
    long_bar = stl_binary(box_tris(0, 0, 0, 700, 20, 10))  # longer than the 609.6 mm the table spans in X
    volume = ((-304.8, -457.2, 0.0), (304.8, 457.2, 400.0))
    ranked = slicer.suggest_orientation(part_of(long_bar), slicer.SliceSettings(), volume)
    flat = [c for c in ranked if c["up"] == "+Z"]
    assert {c["unsupported_mm2"] for c in flat} == {0}
    assert {c["rotate_deg"]: c["fits"] for c in flat} == {0.0: False, 45.0: True, 90.0: True, 135.0: True}
    assert ranked[0]["up"] == "+Z" and ranked[0]["fits"] and ranked[0]["rotate_deg"] == 90.0  # smallest footprint
    assert all(c["fits"] is False for c in ranked if c["up"] in ("+X", "-X"))  # 700 mm tall: above Z 400


def test_current_orientation_wins_a_tie_and_a_fitting_part_beats_one_that_does_not():
    volume = ((-304.8, -457.2, 0.0), (304.8, 457.2, 400.0))
    part = part_of(stl_binary(box_tris(0, 0, 0, 500, 20, 10)))  # fits along Y (914 mm) and along X (609 mm)
    part.rotate_deg = 90.0
    ranked = slicer.suggest_orientation(part, slicer.SliceSettings(), volume)
    assert ranked[0]["current"] and ranked[0]["up"] == "+Z" and ranked[0]["rotate_deg"] == 90.0
    assert all(c["fits"] is False for c in ranked if c["up"] in ("+X", "-X"))  # 500 mm tall: above Z 400
    first_misfit = next(i for i, c in enumerate(ranked) if c["fits"] is False)
    assert all(c["fits"] is False for c in ranked[first_misfit:])


def test_an_odd_current_turn_is_scored_too():
    part = part_of(BOX)
    part.rotate_deg = 30.0
    ranked = slicer.suggest_orientation(part, slicer.SliceSettings())
    assert any(c["current"] and c["rotate_deg"] == 30.0 for c in ranked)
    assert all(c["fits"] is None for c in ranked)  # no volume given: not checked


def test_suggest_orientation_api():
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    s = client.post("/api/model/import?name=t.stl&mode=replace", content=T_PART,
                    headers={**H, "content-type": "application/octet-stream"}).json()
    pid = s["plate"]["parts"][0]["id"]
    r = client.post(f"/api/plate/parts/{pid}/suggest-orientation", headers=H)
    assert r.status_code == 200, r.text
    body = r.json()
    assert body["volume_checked"] and body["candidates"][0]["up"] == "-Z"
    # nothing was applied
    assert client.get("/api/session", headers=H).json()["plate"]["parts"][0]["up"] == "+Z"
    s = client.put(f"/api/plate/parts/{pid}", json={"up": "-Z"}, headers=H).json()
    assert not any(d["code"] == "SLICE_OVERHANG" for d in s["program"]["diagnostics"])
    assert client.post("/api/plate/parts/nope/suggest-orientation", headers=H).status_code == 404


def test_suggest_orientation_in_worker_processes_ranks_the_same(monkeypatch):
    """Big meshes score the six up axes in six processes: same candidates, same order."""
    part = part_of(T_PART)
    volume = ((-300.0, -300.0, 0.0), (300.0, 300.0, 400.0))
    serial = slicer.suggest_orientation(part, slicer.SliceSettings(), volume)
    monkeypatch.setattr(slicer, "SUGGEST_PARALLEL_ABOVE", 0)
    assert slicer.suggest_orientation(part, slicer.SliceSettings(), volume) == serial


def test_an_orientation_standing_on_a_tip_ranks_below_one_that_has_a_first_layer():
    """A square pyramid on a small block. On the block (+Z up) the layers shrink: no overhang, and
    a first layer to weld. On its tip (-Z up) the first layer is a point no bead fits, and the
    part cannot start, however the overhangs above it score: it ranks below every candidate with
    a weldable first layer. (The Utah teapot was suggested standing on its spout tip.)"""
    import numpy as np

    apex, b = np.array([0.0, 0.0, 44.0]), 20.0
    base = [np.array(c, dtype=float) for c in ((-b, -b, 4), (b, -b, 4), (b, b, 4), (-b, b, 4))]
    pyramid = [(base[i], base[(i + 1) % 4], apex) for i in range(4)] + [(base[0], base[2], base[1]), (base[0], base[3], base[2])]
    part = part_of(stl_binary(box_tris(-b, -b, 0, b, b, 4) + pyramid))
    ranked = slicer.suggest_orientation(part, slicer.SliceSettings())
    on_tip = [c for c in ranked if c["up"] == "-Z"]
    assert on_tip and all(not c["starts"] and c["first_layer_mm2"] < 9 for c in on_tip)
    assert ranked[0]["up"] == "+Z" and ranked[0]["starts"] and ranked[0]["first_layer_mm2"] == pytest.approx(1600, rel=0.01)
    started = [c["starts"] for c in ranked]
    assert started == sorted(started, reverse=True)  # every candidate that can start, before any that cannot
