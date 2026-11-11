"""Slicer: STEP/STL part -> planar WAAM layers -> G-code the converter reads (slicer.py)."""

import hashlib
import math
import re
import struct
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from arc3d_krl import slicer
from arc3d_krl.analysis import analyze
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session
from arc3d_krl.config import load_config

from conftest import MOCK_CONFIG, SQUARE

TOKEN = "test-token"
H = {"X-Arc3d-Token": TOKEN}


# --- test models -----------------------------------------------------------------------


def box_tris(x0, y0, z0, x1, y1, z1):
    """12 outward triangles of an axis-aligned box."""
    c = np.array([[x, y, z] for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)], dtype=float)
    quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    return [t for a, b, cc, d in quads for t in ((c[a], c[b], c[cc]), (c[a], c[cc], c[d]))]


def tube_tris(r_out, r_in, h, n=48, r_out_top=None, r_in_top=None):
    """A ring-section tube (or, with top radii, a cone shell), outward triangles."""
    rt_o = r_out if r_out_top is None else r_out_top
    rt_i = r_in if r_in_top is None else r_in_top
    tris = []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n

        def p(r, a, z):
            return np.array([r * math.cos(a), r * math.sin(a), z])

        ob0, ob1, ot0, ot1 = p(r_out, a0, 0), p(r_out, a1, 0), p(rt_o, a0, h), p(rt_o, a1, h)
        ib0, ib1, it0, it1 = p(r_in, a0, 0), p(r_in, a1, 0), p(rt_i, a0, h), p(rt_i, a1, h)
        tris += [(ob0, ob1, ot1), (ob0, ot1, ot0)]  # outside wall
        tris += [(ib0, it1, ib1), (ib0, it0, it1)]  # inside wall, facing the axis
        tris += [(ot0, ot1, it1), (ot0, it1, it0)]  # top
        tris += [(ob0, ib1, ob1), (ob0, ib0, ib1)]  # bottom
    return tris


def stl_binary(tris) -> bytes:
    out = bytearray(80) + struct.pack("<I", len(tris))
    for t in tris:
        out += struct.pack("<3f", 0, 0, 0) + b"".join(struct.pack("<3f", *v) for v in t) + b"\0\0"
    return bytes(out)


def stl_ascii(tris) -> bytes:
    lines = ["solid t"]
    for t in tris:
        lines += ["facet normal 0 0 0", "outer loop", *[f"vertex {v[0]} {v[1]} {v[2]}" for v in t],
                  "endloop", "endfacet"]
    return ("\n".join(lines + ["endsolid t"]) + "\n").encode()


BOX = stl_binary(box_tris(0, 0, 0, 60, 40, 10))


def sliced(data: bytes, name="part.stl", **settings) -> slicer.SliceResult:
    plate = slicer.Plate(slicer.SliceSettings().updated(settings) if settings else slicer.SliceSettings())
    plate.add(name, data)
    return slicer.run(plate)


def codes(result) -> set[str]:
    return {d.code for d in result.diagnostics}


def g1_points(text):
    return [(float(m[1]), float(m[2])) for m in re.finditer(r"^G1 X(\S+) Y(\S+)", text, re.MULTILINE)]


# --- reading models --------------------------------------------------------------------


def test_binary_and_ascii_stl_read_the_same_closed_box():
    a = slicer.load_model("a.stl", BOX)
    b = slicer.load_model("b.stl", stl_ascii(box_tris(0, 0, 0, 60, 40, 10)))
    for m in (a, b):
        assert len(m.vertices) == 8 and len(m.faces) == 12 and m.bodies == 1
        assert np.allclose(m.bounds()[1] - m.bounds()[0], [60, 40, 10])
        assert m.notes == ("STL files have no unit: read as mm",)


def test_inside_out_mesh_is_turned_outward():
    flipped = stl_binary([t[::-1] for t in box_tris(0, 0, 0, 60, 40, 10)])
    assert sliced(flipped).text.split("\n")[5:] == sliced(BOX).text.split("\n")[5:]


def test_mixed_up_faces_are_made_consistent():
    tris = box_tris(0, 0, 0, 60, 40, 10)
    mixed = stl_binary([t[::-1] if i % 3 == 0 else t for i, t in enumerate(tris)])  # the slow path
    assert sliced(mixed).text.split("\n")[5:] == sliced(BOX).text.split("\n")[5:]


def test_separate_bodies_are_counted():
    two = slicer.load_model("two.stl", stl_binary(box_tris(0, 0, 0, 10, 10, 10) + box_tris(20, 0, 0, 30, 10, 10)))
    assert two.bodies == 2


@pytest.mark.parametrize("data, why", [
    (b"", "empty"),
    (b"hello world, no triangles here", "not a valid STL"),
    (stl_binary(box_tris(0, 0, 0, 6000, 10, 10)), "nothing over 5 m"),
])
def test_bad_stl_is_refused_with_a_reason(data, why):
    with pytest.raises(slicer.SliceError, match=why):
        slicer.load_model("x.stl", data)


def test_only_model_suffixes_and_real_step_headers():
    with pytest.raises(slicer.SliceError, match="not a model file"):
        slicer.load_model("x.gcode", BOX)
    with pytest.raises(slicer.SliceError, match="not a STEP file"):
        slicer.load_model("x.step", b"solid nonsense")


def test_open_mesh_is_reported():
    r = sliced(stl_binary(box_tris(0, 0, 0, 60, 40, 10)[:-2]))  # one side missing
    notes = [d.message for d in r.diagnostics if d.code == "SLICE_MODEL"]
    assert any("not closed" in n for n in notes)


# --- slicing ---------------------------------------------------------------------------


def test_box_slices_into_layers_the_converter_accepts():
    r = sliced(BOX)
    assert r.name == "part.gcode"
    assert r.stats["layers"] == 5 and r.stats["printed_height_mm"] == 10
    text = r.text
    assert text.count("M100") == text.count("M101") == r.stats["beads"]
    zs = sorted({float(z) for z in re.findall(r"^G1 Z(\S+) F", text, re.MULTILINE)})
    assert zs == [2, 4, 6, 8, 10]
    # Every bead centre stays half a bead inside the part, which is centred on the origin.
    pts = np.array(g1_points(text))
    assert (np.abs(pts[:, 0]) <= 30 - 3 + 0.01).all() and (np.abs(pts[:, 1]) <= 20 - 3 + 0.01).all()
    view = analyze(text, load_config(MOCK_CONFIG), None, r.name, None)
    assert view["ok"], [d for d in view["diagnostics"] if d["severity"] == "error"]
    assert not {"SLICE_NOT_DEPOSITED", "SLICE_OVERHANG"} & codes(r)


def test_settings_change_the_toolpath():
    plain = sliced(BOX)
    no_infill = sliced(BOX, infill=False, perimeters=2)
    assert no_infill.stats["beads"] == 10  # two closed loops a layer
    assert no_infill.stats["weld_length_mm"] < plain.stats["weld_length_mm"]
    assert "F300" in sliced(BOX, weld_feed_mm_min=300).text


def test_seams_move_round_the_part():
    r = sliced(BOX, infill=False)
    starts = re.findall(r"^G0 X(\S+) Y(\S+)", r.text, re.MULTILINE)
    assert len(set(starts)) > 2  # not every layer starts at the same corner


@pytest.mark.parametrize("tris", [box_tris(0, 0, 0, 60, 40, 80), box_tris(0, 0, 0, 60, 20, 80) + box_tris(0, 20, 0, 20, 60, 80)],
                         ids=["box", "L"])
def test_loops_start_on_a_straight_side_and_never_twice_at_one_place(tris):
    """A loop starts where the ray from the island's centre, 37 deg further round each layer,
    crosses it. Before, it started at the point nearest to a seam outside the part: a corner for
    most directions (20 of 40 layers on this box, each corner 5-7 times)."""
    plate = slicer.Plate(slicer.SliceSettings())
    plate.add("p.stl", stl_binary(tris))
    layers, _, _ = slicer.slice_plate(plate)
    loops = [b.pts for L in layers for b in L.beads if b.closed and b.kind == "perimeter"]
    assert len(loops) == 40

    def turn(pts):  # deg the loop turns at its start point
        u, v = pts[0] - pts[-2], pts[1] - pts[0]
        return abs(math.degrees(math.atan2(u[0] * v[1] - u[1] * v[0], u @ v)))

    assert sum(turn(p) > 20 for p in loops) <= 1
    assert len({tuple(np.round(p[0], 0)) for p in loops}) >= 39


def test_thin_tube_wall_is_one_centre_line_bead():
    r = sliced(stl_binary(tube_tris(42, 38, 20)))  # 4 mm wall, 6 mm bead
    assert "SLICE_THIN_WALL" in codes(r)
    assert r.stats["beads"] == 10  # one loop a layer
    radii = np.hypot(*np.array(g1_points(r.text)).T)
    assert np.allclose(radii, 40, atol=0.5)


def fill_ratio(result, area_mm2, perimeter_mm, layers, w=6.0, s=4.2):
    """Bead material laid against what the section holds. A bead in a field fills s x h per mm;
    a section holds its area less (w - s) / 2 per mm of edge (the outer flank of an edge bead)."""
    return result.stats["weld_length_mm"] * s / layers / (area_mm2 - (w - s) / 2 * perimeter_mm)


@pytest.mark.parametrize("t", [6.5, 7.0, 8.0])
def test_wall_a_little_thicker_than_the_bead_is_one_centre_line_bead(t):
    """6 mm bead, 4.2 mm step-over. Two perimeter beads (one per face) lay 2 x 4.2 of width on
    a wall that holds t - 1.8: 79 % too much at 6.5 mm, 35 % at 8 (before, with no finding). One
    bead on the centre line is the nearer fit up to w + s/2 = 8.1 mm, and what it leaves at the
    faces is reported."""
    r = sliced(stl_binary(tube_tris(40, 40 - t, 20)))
    assert r.stats["beads"] == 10 and "SLICE_ONE_BEAD_WALL" in codes(r)  # one loop a layer
    radii = np.hypot(*np.array(g1_points(r.text)).T)
    assert np.allclose(radii, 40 - t / 2, atol=0.3)  # on the centre line
    ring_area, ring_edge = math.pi * (40**2 - (40 - t) ** 2), 2 * math.pi * (80 - t)
    assert 0.6 < fill_ratio(r, ring_area, ring_edge, 10) < 1.0
    if t >= 7:  # 0.5 mm and more left bare at each face
        assert "SLICE_NOT_DEPOSITED" in codes(r)

    r = sliced(stl_binary(box_tris(0, 0, 0, 80, t, 20)))  # a straight wall
    assert r.stats["beads"] == 10 and "SLICE_ONE_BEAD_WALL" in codes(r)
    pts = np.array([(float(m[1]), float(m[2])) for m in re.finditer(r"^G[01] X(\S+) Y(\S+)", r.text, re.MULTILINE)])
    # the part sits centred on the plate: the bead runs along Y 0, half way between the faces,
    # from 0.4 t inside one end to 0.4 t inside the other
    assert np.abs(pts[:, 1]).max() < 0.05
    assert pts[:, 0].min() == pytest.approx(-40 + 0.4 * t, abs=0.3) and pts[:, 0].max() == pytest.approx(40 - 0.4 * t, abs=0.3)


@pytest.mark.parametrize("t", [8.5, 10.2, 12.0])
def test_wall_of_two_beads_keeps_its_two_perimeters(t):
    r = sliced(stl_binary(tube_tris(40, 40 - t, 20)))
    assert r.stats["beads"] == 20 and "SLICE_ONE_BEAD_WALL" not in codes(r)
    ring_area, ring_edge = math.pi * (40**2 - (40 - t) ** 2), 2 * math.pi * (80 - t)
    assert 0.8 < fill_ratio(r, ring_area, ring_edge, 10) < 1.3


def test_bodies_that_touch_are_sliced_as_their_union():
    """An STL of several solids sharing faces and edges (a bridge: two piers and a deck; an L of two
    boxes): at the shared edges the cut has several segments per mesh edge. Before, those chains
    broke and the whole section was dropped (SLICE_OPEN_SECTION, nothing welded)."""
    tris = box_tris(-60, -10, 0, -40, 10, 60) + box_tris(40, -10, 0, 60, 10, 60) + box_tris(-60, -10, 60, 60, 10, 70)
    mesh = slicer.load_model("bridge.stl", stl_binary(tris))
    for z, area in ((30.0, 2 * 20 * 20), (65.0, 120 * 20)):
        loops, broken, _ = slicer.section(mesh.vertices, mesh.faces, z)
        region = slicer._bool([slicer._to_int(lp) for lp in loops], None, slicer.pyclipper.CT_UNION)
        assert broken == 0 and slicer._area_mm2(region) == pytest.approx(area, rel=1e-3)
    lying = slicer.Plate(slicer.SliceSettings())
    lying.add_mesh("bridge.stl", "x", mesh).update({"up": "+Y"})  # the faces the bodies share now stand upright
    r = slicer.run(lying)
    assert "SLICE_OPEN_SECTION" not in codes(r) and r.stats["beads"] > 0


def test_a_mesh_with_a_hole_is_closed_across_the_gap_not_dropped():
    """A box with one side face missing: every section is an open outline of three sides. Before,
    an open outline was left out, and with it the whole layer: nothing was welded there and the
    next layers started in the air (the Stanford bunny lost 20 of its 75 layers that way). Now
    the outline is closed straight across (here: exactly the missing side) and the finding says
    how wide the gap was."""
    tris = box_tris(0, 0, 0, 40, 30, 20)
    open_box = [t for t in tris if not all(abs(v[0] - 40) < 1e-9 for v in t)]  # without the face at X = 40
    assert len(open_box) == 10
    v = np.array([c for t in open_box for c in t], dtype=float)
    f = np.arange(len(v)).reshape(-1, 3)
    v, inverse = np.unique(v, axis=0, return_inverse=True)
    f = inverse.reshape(-1)[f]
    loops, broken, gap = slicer.section(v, f, 7.0)
    region = slicer._bool([slicer._to_int(lp) for lp in loops], None, slicer.pyclipper.CT_UNION)
    assert broken == 1 and gap == pytest.approx(30.0) and slicer._area_mm2(region) == pytest.approx(1200.0, rel=1e-3)
    # an outline cut by two holes: its two pieces join back in order
    two = [t for t in tris if not all(abs(v[0] - 40) < 1e-9 for v in t) and not all(abs(v[0]) < 1e-9 for v in t)]
    v = np.array([c for t in two for c in t], dtype=float)
    v, inverse = np.unique(v, axis=0, return_inverse=True)
    f = inverse.reshape(-1)[np.arange(len(inverse.reshape(-1))).reshape(-1, 3)]
    loops, broken, gap = slicer.section(v, f, 7.0)
    region = slicer._bool([slicer._to_int(lp) for lp in loops], None, slicer.pyclipper.CT_UNION)
    assert broken == 2 and gap == pytest.approx(30.0) and slicer._area_mm2(region) == pytest.approx(1200.0, rel=1e-3)
    # through the slicer: beads on every layer, and the warning
    r = sliced(stl_binary(open_box))
    assert "SLICE_OPEN_SECTION" in codes(r) and "SLICE_EMPTY_LAYER" not in codes(r)
    assert any("gaps of up to 30.0 mm" in d.message for d in r.diagnostics)
    assert not [ln for ln in r.text.splitlines() if ln.startswith("; layer ") and ln.endswith(", 0 bead(s)")]


def test_a_neck_thinner_than_any_bead_is_still_welded():
    """A part whose whole section in a layer is tiny (a 2.5 mm neck between two blocks): under
    the noise threshold for uncovered area, so it got no bead, and the block above was welded
    onto nothing. A part's only island always gets its short bead."""
    tris = box_tris(-15, -15, 0, 15, 15, 10) + box_tris(-1.25, -1.25, 10, 1.25, 1.25, 14) + box_tris(-15, -15, 14, 15, 15, 24)
    r = sliced(stl_binary(tris))
    empty = [ln for ln in r.text.splitlines() if ln.startswith("; layer ") and ln.endswith(", 0 bead(s)")]
    assert not empty and "SLICE_DOT" in codes(r) and "SLICE_EMPTY_LAYER" not in codes(r)


def test_a_layer_without_beads_under_more_of_the_part_is_reported():
    """Two blocks with a gap between them (nothing to slice in the gap): the layers there have
    no bead and the finding says how far above the last deposit the next beads are."""
    tris = box_tris(-15, -15, 0, 15, 15, 10) + box_tris(-15, -15, 14, 15, 15, 24)
    r = sliced(stl_binary(tris))
    hit = [d for d in r.diagnostics if d.code == "SLICE_EMPTY_LAYER"]
    assert len(hit) == 1 and "4 mm above the last deposit" in hit[0].message and hit[0].severity.value == "warning"
    assert "SLICE_EMPTY_LAYER" not in codes(sliced(BOX))


def test_a_cut_through_mesh_vertices_keeps_the_layer():
    """A cut plane that passes exactly through mesh vertices (a shoulder, a horizontal edge, the
    top face) gives the same section as one a hair away. Before, the segment's direction was taken
    from its two end points, which coincide at such a vertex; the chain broke and the layer was
    dropped (a stepped block with its shoulder at a cut height lost that layer in mid-part)."""
    tris = box_tris(-10, -10, 0, 10, 10, 5) + box_tris(-5, -5, 5, 5, 5, 10)
    mesh = slicer.load_model("step.stl", stl_binary(tris))
    # a vertex on the plane counts as above it, so the cut at the shoulder is the one just below
    for z, area in ((5.0, 400.0), (5.0 + 1e-6, 100.0), (2.5, 400.0), (7.5, 100.0), (10.0, 100.0)):
        loops, broken, _ = slicer.section(mesh.vertices, mesh.faces, z)
        region = slicer._bool([slicer._to_int(lp) for lp in loops], None, slicer.pyclipper.CT_UNION)
        assert broken == 0 and slicer._area_mm2(region) == pytest.approx(area, rel=1e-3), z
    # every vertex height of a faceted sphere: the same section as a hair below it
    import trimesh
    ball = trimesh.creation.icosphere(subdivisions=3, radius=50.0)
    v, f = np.asarray(ball.vertices, dtype=float), np.asarray(ball.faces)

    def area_at(z):
        loops, broken, _ = slicer.section(v, f, float(z))
        assert broken == 0, z
        return slicer._area_mm2(slicer._bool([slicer._to_int(lp) for lp in loops], None, slicer.pyclipper.CT_UNION))

    for z in np.unique(v[:, 2])[1:]:
        assert area_at(z) == pytest.approx(area_at(z - 1e-6), rel=1e-3, abs=0.5), z
    # a layer whose cut falls on a shoulder is welded, not skipped
    r = sliced(stl_binary(box_tris(-30, -30, 0, 30, 30, 5) + box_tris(-15, -15, 5, 15, 15, 12)))
    assert "SLICE_OPEN_SECTION" not in codes(r)


def test_a_pin_narrower_than_the_bead_is_one_short_bead_per_layer():
    """A 3 x 5 mm pin with a 6 mm bead: no loop or strip fits, so each layer welds one short bead
    through its centre along its long side, as long as deposits its volume (15 mm2 / 6 mm = 2.5 mm),
    torch vertical. Before, the pin got no bead at all."""
    r = sliced(stl_binary(box_tris(-1.5, -2.5, 0, 1.5, 2.5, 20)))
    assert "SLICE_DOT" in codes(r) and "SLICE_NOT_DEPOSITED" not in codes(r)
    assert r.stats["beads"] == 10 and r.stats["weld_length_mm"] == pytest.approx(10 * 2.5, abs=0.05)
    pts = np.array(g1_points(r.text))
    assert np.allclose(pts[:, 0], 0, atol=0.01) and np.allclose(np.abs(pts[:, 1]), 1.25, atol=0.01)
    assert "TX" not in r.text  # vertical torch
    view = analyze(r.text, load_config(MOCK_CONFIG), None, r.name, None)
    assert view["ok"], [d for d in view["diagnostics"] if d["severity"] == "error"]


def test_a_sliver_under_a_quarter_bead_is_still_left_out():
    r = sliced(stl_binary(box_tris(-1, -2, 0, 1, 2, 20)))  # 8 mm2 < 0.25 x 6^2
    assert r.stats["beads"] == 0 and "SLICE_DOT" not in codes(r)


def test_overhang_is_flagged_at_its_layers():
    # A cone shell that flares out 45 deg: nothing below the outer edge to weld onto.
    r = sliced(stl_binary(tube_tris(30, 20, 20, r_out_top=50, r_in_top=40)))
    d = next(d for d in r.diagnostics if d.code == "SLICE_OVERHANG")
    assert d.severity.value == "warning" and d.source is not None
    assert d.source.text.startswith("; layer 2 of 10")


def test_features_too_small_are_reported_not_dropped_silently():
    r = sliced(stl_binary(box_tris(0, 0, 0, 60, 40, 4) + box_tris(100, 0, 0, 102, 2, 4)))
    assert "SLICE_NOT_DEPOSITED" in codes(r)


def test_settings_are_validated():
    with pytest.raises(slicer.SliceError, match="step-over"):
        slicer.SliceSettings().updated({"step_over_pct": 110})
    with pytest.raises(slicer.SliceError, match="unknown"):
        slicer.SliceSettings().updated({"speed": 1})
    with pytest.raises(slicer.SliceError, match="whole number"):
        slicer.SliceSettings().updated({"perimeters": 1.5})
    with pytest.raises(slicer.SliceError, match="nothing would be deposited"):
        slicer.SliceSettings().updated({"perimeters": 0, "infill": False})


# --- the plate -------------------------------------------------------------------------


def test_added_parts_sit_side_by_side_and_slice_together():
    plate = slicer.Plate(slicer.SliceSettings())
    a = plate.add("a.stl", BOX)
    b = plate.add("b.stl", BOX)
    assert a.footprint()[2] + slicer.PLACE_GAP_MM == pytest.approx(b.footprint()[0], abs=0.1)
    r = slicer.run(plate)
    assert r.name == "a_plus1.gcode"
    assert r.stats["beads"] == 2 * sliced(BOX).stats["beads"]


def test_up_axis_and_turn():
    plate = slicer.Plate(slicer.SliceSettings())
    p = plate.add("tall.stl", stl_binary(box_tris(0, 0, 0, 10, 20, 30)))
    assert p.footprint()[4] == pytest.approx(30)
    p.update({"up": "+Y"})
    assert p.footprint()[4] == pytest.approx(20)
    p.update({"up": "-X", "rotate_deg": 90, "x_mm": 100, "y_mm": -50})
    x0, y0, x1, y1, h = p.footprint()
    assert h == pytest.approx(10) and (x0 + x1) / 2 == pytest.approx(100) and (y0 + y1) / 2 == pytest.approx(-50)
    with pytest.raises(slicer.SliceError):
        p.update({"up": "Z"})


# --- STEP (fixtures in tests/data, written once with gmsh) ---------------------------------

DATA = Path(__file__).parent / "data"


@pytest.fixture(scope="module")
def step_block():
    """A 50 x 30 x 8 block with a 6 mm hole through it."""
    return (DATA / "block.step").read_bytes()


def test_step_is_read_in_mm_and_sliced(step_block):
    m = slicer.load_model("block.step", step_block)
    assert m.bodies == 1
    assert np.allclose(m.bounds()[1] - m.bounds()[0], [50, 30, 8], atol=1e-6)
    plate = slicer.Plate(slicer.SliceSettings())
    plate.add_mesh("block.step", "0" * 64, m)
    r = slicer.run(plate)
    assert r.stats["layers"] == 4
    radii = np.hypot(*np.array(g1_points(r.text)).T)
    assert radii.min() >= 6 + 3 - 0.2  # the hole's perimeter keeps half a bead off its edge


def test_broken_step_is_an_error_not_a_crash():
    with pytest.raises(slicer.SliceError):
        slicer.load_model("bad.step", b"ISO-10303-21;\nHEADER;\nthis is not step\n")


# --- app -----------------------------------------------------------------------------------


@pytest.fixture
def client():
    return TestClient(create_app(Session(settings_path=None), TOKEN))


def _drop(client, data=BOX, name="part.stl", mode="replace"):
    return client.post(f"/api/model/import?name={name}&mode={mode}", content=data,
                       headers={**H, "content-type": "application/octet-stream"})


def test_dropping_a_model_makes_it_the_program(client):
    r = _drop(client)
    assert r.status_code == 200, r.text
    s = r.json()
    assert s["program"]["name"] == "part.gcode" and s["program"]["ok"]
    assert s["plate"]["parts"][0]["name"] == "part.stl"
    assert s["plate"]["parts"][0]["size_mm"] == pytest.approx([60, 40, 10])
    assert s["plate"]["settings"]["bead_width_mm"] == 6.0  # the mock config's [process] bead
    assert any(d["stage"] == "slice" for d in s["program"]["diagnostics"])


def test_add_or_replace(client):
    _drop(client, name="a.stl")
    s = _drop(client, name="b.stl", mode="add").json()
    assert [p["name"] for p in s["plate"]["parts"]] == ["a.stl", "b.stl"]
    s = _drop(client, name="c.stl", mode="replace").json()
    assert [p["name"] for p in s["plate"]["parts"]] == ["c.stl"]


def test_plate_edits_reslice(client):
    s = _drop(client).json()
    pid = s["plate"]["parts"][0]["id"]
    s = client.put("/api/plate/settings", json={"perimeters": 2, "infill": False}, headers=H).json()
    assert s["plate"]["stats"]["beads"] == 10
    s = client.put(f"/api/plate/parts/{pid}", json={"x_mm": 50}, headers=H).json()
    assert s["plate"]["parts"][0]["x_mm"] == 50
    bad = client.put("/api/plate/settings", json={"layer_height_mm": -1}, headers=H)
    assert bad.status_code == 422 and "layer height" in bad.json()["detail"]
    assert client.get("/api/session", headers=H).json()["plate"]["settings"]["perimeters"] == 2  # unchanged
    s = client.delete(f"/api/plate/parts/{pid}", headers=H).json()
    assert s["plate"] is None and s["program"] is None


def test_bad_model_keeps_the_current_program(client):
    _drop(client)
    r = _drop(client, data=b"junk", name="x.stl", mode="add")
    assert r.status_code == 422 and "STL" in r.json()["detail"]
    assert len(client.get("/api/session", headers=H).json()["plate"]["parts"]) == 1


def test_gcode_replaces_the_plate(client):
    _drop(client)
    s = client.post("/api/program/text", json={"name": "square.gcode", "text": SQUARE.read_text()}, headers=H).json()
    assert s["plate"] is None and s["program"]["name"] == "square.gcode"


def test_export_keeps_the_generated_gcode_and_slicer_record(client, tmp_path):
    _drop(client)
    r = client.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path)}, headers=H)
    assert r.status_code == 200, r.text
    out = tmp_path / "A3D_PART"
    src = (out / "A3D_PART_source.gcode").read_text()
    assert src.startswith("; Soo slicer")
    assert r.json()["report"]["slicer"]["parts"][0]["name"] == "part.stl"
    assert "Made from CAD by the Soo slicer" in (out / "A3D_PART_report.md").read_text()
    # G-code from a file: no source copy
    client.post("/api/program/text", json={"name": "part.gcode", "text": SQUARE.read_text()}, headers=H)
    client.post("/api/export", json={"mode": "mock", "out_dir": str(tmp_path)}, headers=H)
    assert not (out / "A3D_PART_source.gcode").exists()


@pytest.fixture(scope="module")
def step_curvy():
    """Many curved faces (holes, spheres, a torus): the kind of part a multi-threaded mesher
    triangulates differently each run."""
    return (DATA / "curvy.step").read_bytes()


def test_step_slices_the_same_every_time(step_curvy):
    """OpenCASCADE meshes with one thread: the same STEP gives the same mesh and the same G-code."""
    texts = []
    for _ in range(3):
        plate = slicer.Plate(slicer.SliceSettings())
        plate.add_mesh("curvy.step", "0" * 64, slicer.load_model("curvy.step", step_curvy))
        texts.append(slicer.run(plate).text)
    shas = {hashlib.sha256(t.encode()).hexdigest() for t in texts}
    assert len(shas) == 1


def test_a_step_reader_that_dies_is_an_error_at_once(monkeypatch):
    """A crash in OpenCASCADE (the reader process dies without an answer) is reported straight
    away, not after the STEP time limit."""
    import time

    monkeypatch.setattr(slicer, "_step_worker", _die)
    t = time.monotonic()
    with pytest.raises(slicer.SliceError, match="stopped without an answer"):
        slicer._mesh_step(b"ISO-10303-21;\n")
    assert time.monotonic() - t < 30


def _die(path, conn):  # module level: the reader runs in a spawned process
    import os

    os._exit(3)


def _simplify_keep_reference(pts, tol):
    """Douglas-Peucker one interval at a time (the slicer's version before 2026-10-25)."""
    if len(pts) < 3:
        return np.ones(len(pts), dtype=bool)
    keep = np.zeros(len(pts), dtype=bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = pts[i], pts[j]
        ab = b - a
        L = math.hypot(*ab)
        seg = pts[i + 1:j] - a
        dist = np.abs(ab[0] * seg[:, 1] - ab[1] * seg[:, 0]) / L if L > 1e-12 else np.hypot(seg[:, 0], seg[:, 1])
        k = int(np.argmax(dist))
        if dist[k] > tol:
            m = i + 1 + k
            keep[m] = True
            stack += [(i, m), (m, j)]
    return keep


def test_simplify_keeps_the_same_points_as_one_interval_at_a_time():
    rng = np.random.default_rng(7)
    cases = [np.zeros((0, 2)), np.zeros((2, 2)), np.array([[0, 0], [1, 1e-3], [2, 0]]),
             np.array([[0, 0], [1, 1], [2, 0], [3, 1], [4, 0.0]]),  # ties: the first maximum splits
             np.array([[0, 0], [1, 0], [1, 1], [0, 1], [0, 0.0]])]  # closed: zero-length chord
    for n in (3, 10, 200, 3000):
        walk = np.cumsum(rng.normal(scale=0.05, size=(n, 2)), axis=0)
        cases += [walk, np.vstack([walk, walk[:1]])]
        t = np.linspace(0, 2 * math.pi, n)
        circle = np.c_[50 * np.cos(t), 50 * np.sin(t)]
        cases += [circle, np.round(circle, 1)]  # rounded: many equal distances
    for pts in cases:
        for tol in (0.0, slicer.SIMPLIFY_MM, 0.5, 100.0):
            assert np.array_equal(slicer._simplify_keep(pts, tol), _simplify_keep_reference(pts, tol)), (len(pts), tol)
    # several polylines in one call (section() simplifies all the loops of a layer at once)
    many = [c for c in cases if len(c) >= 2]
    sizes = np.array([len(c) for c in many])
    ends = np.cumsum(sizes)
    keep = slicer._simplify_keep(np.vstack(many), slicer.SIMPLIFY_MM, ends - sizes, ends - 1)
    for c, k in zip(many, np.split(keep, ends[:-1])):
        assert np.array_equal(k, _simplify_keep_reference(c, slicer.SIMPLIFY_MM))
