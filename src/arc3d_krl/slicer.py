"""CAD part -> planar WAAM layers -> G-code that the rest of Soo reads.

Soo's input is G-code. This module makes that G-code itself from a part model, so a STEP or
STL can be dropped into the app without a separate CAM / slicer program:

    model (STEP via cascadio/OpenCASCADE, or STL via trimesh) -> triangle mesh -> placed on the table
    -> planar sections at mid-bead height -> beads (perimeter loops, zig-zag infill)
    -> G-code in the dialect of tools/make_test_parts.py (G21 G90 G17, G0/G1, M100/M101)

The output then goes through exactly the same parser, checks and KRL export as a file
from NX. Weld state stays explicit: every bead is written between its own M100 and M101.

Units: STEP files carry their unit and OpenCASCADE converts to mm. STL has no unit and is
read as mm (the import says so). Lengths below are mm, angles degrees.

What this is NOT: a qualified weld procedure. Layer height, bead width, step-over and speed
are settings with example defaults (the [process] bead of the config). Problems the
slicer can see (overhangs, features thinner than a bead, open meshes) are diagnostics that
point at the layer's line in the generated G-code; nothing is dropped silently.

STEP files are untrusted data. They are read by OpenCASCADE in a separate process with a time
limit, so a file that crashes or hangs OpenCASCADE cannot take the app with it.
"""

from __future__ import annotations

import hashlib
import io
import math
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
import re
import tempfile
import time
from dataclasses import asdict, dataclass, field, fields, replace
from pathlib import Path
from typing import Any

import numpy as np
import pyclipper
import shapely
import trimesh

from . import progress
from .diagnostics import Diagnostic, Severity, SourceRef

MODEL_SUFFIXES = (".step", ".stp", ".stl")
MAX_MODEL_BYTES = 200 * 1024 * 1024
MAX_TRIANGLES = 3_000_000
MAX_LAYERS = 2000
MAX_PARTS = 20
MAX_NESTING_BODIES = 200  # pieces tested for being a void inside another (one ray per piece, every face)
MAX_RINGS = 500  # inward rings per island when closing a roof
STEP_TIMEOUT_S = 180.0
STEP_CHORD_MM = 0.1  # how far the STEP's triangles may stray from its curved faces
_STEP_SOLID = re.compile(rb"MANIFOLD_SOLID_BREP|BREP_WITH_VOIDS|FACETED_BREP")
UP_AXES = ("+Z", "-Z", "+Y", "-Y", "+X", "-X")

SCALE = 1000.0  # pyclipper works in integers: 1 unit = 1 um
ARC_TOL_MM = 0.05  # chord error of rounded offset corners
SIMPLIFY_MM = 0.05  # polyline simplification tolerance for the written G-code
SLIVER_MM = 0.5  # uncovered / overhanging areas thinner than this are ignored
DESCENT_F = 1200.0  # mm/min, the short G1 descent onto a bead start (as the test parts)
LIFT_MM = 5.0  # travel clearance above everything deposited so far
END_LIFT_MM = 25.0
PLACE_GAP_MM = 20.0  # gap between parts when a part is added to the plate
RUN_GAP = 3  # diagnostics: layer runs with gaps up to this many layers are reported as one


class SliceError(ValueError):
    """A model or setting that cannot be sliced. The message says why."""


# --- settings ------------------------------------------------------------------------


@dataclass(frozen=True)
class SliceSettings:
    layer_height_mm: float = 2.0
    bead_width_mm: float = 6.0
    step_over_pct: float = 70.0  # centre-to-centre distance of neighbouring beads in one layer, % of the bead width
    perimeters: int = 1
    infill: bool = True
    infill_angle_deg: float = 0.0  # raster direction of layer 1; it turns 90 deg every layer
    weld_feed_mm_min: float = 480.0
    max_overhang_deg: float = 30.0  # steeper overhangs than this from vertical are flagged
    seam_step_deg: float = 37.0  # loop starts move round the part by this much per layer
    tilt_torch: bool = True  # tilt into overhangs when the config's [deposition] is usable

    @staticmethod
    def for_bead(width_mm: float, height_mm: float) -> SliceSettings:
        """Defaults that follow the config's [process] bead (layer height = bead height)."""
        return SliceSettings(layer_height_mm=height_mm, bead_width_mm=width_mm)

    @property
    def step_over_mm(self) -> float:
        """The step-over follows the bead width: a share of it, never a fixed distance."""
        return round(self.bead_width_mm * self.step_over_pct / 100, 3)

    def updated(self, changes: dict[str, Any]) -> SliceSettings:
        names = {f.name: f for f in fields(self)}
        if "step_over_mm" in changes:
            raise SliceError("step_over_mm follows the bead width; set step_over_pct (% of the bead width) instead")
        unknown = sorted(set(changes) - set(names))
        if unknown:
            raise SliceError(f"unknown slice setting(s): {', '.join(unknown)}")
        out: dict[str, Any] = {}
        for k, v in changes.items():
            want = names[k].type
            if want == "bool":
                if not isinstance(v, bool):
                    raise SliceError(f"{k} must be true or false")
            elif want == "int":
                if isinstance(v, bool) or not isinstance(v, (int, float)) or v != int(v):
                    raise SliceError(f"{k} must be a whole number")
                v = int(v)
            else:
                if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                    raise SliceError(f"{k} must be a number")
                v = float(v)
            out[k] = v
        new = replace(self, **out)
        new.validate()
        return new

    def validate(self) -> None:
        bad = []
        if not 0.2 <= self.layer_height_mm <= 20:
            bad.append("layer height must be 0.2 to 20 mm")
        if not 0.5 <= self.bead_width_mm <= 50:
            bad.append("bead width must be 0.5 to 50 mm")
        elif self.layer_height_mm > self.bead_width_mm:
            bad.append("layer height (the bead height) may not exceed the bead width")
        if not 20 <= self.step_over_pct <= 100:
            bad.append("step-over must be 20 to 100 % of the bead width")
        if not 0 <= self.perimeters <= 20:
            bad.append("perimeters must be 0 to 20")
        if self.perimeters == 0 and not self.infill:
            bad.append("with 0 perimeters, infill must be on (nothing would be deposited)")
        if not 1 <= self.weld_feed_mm_min <= 20000:
            bad.append("weld speed must be 1 to 20000 mm/min")
        if not 0 <= self.max_overhang_deg <= 80:
            bad.append("max overhang must be 0 to 80 deg")
        if not -360 <= self.infill_angle_deg <= 360 or not -360 <= self.seam_step_deg <= 360:
            bad.append("angles must be -360 to 360 deg")
        if bad:
            raise SliceError("; ".join(bad))

    def to_dict(self) -> dict[str, Any]:
        return {**asdict(self), "step_over_mm": self.step_over_mm}  # step_over_mm: derived, for display


# --- mesh ------------------------------------------------------------------------------


@dataclass(frozen=True)
class Mesh:
    vertices: np.ndarray  # (n, 3) float64, mm
    faces: np.ndarray  # (m, 3) int64, outward-facing (counter-clockwise seen from outside)
    bodies: int  # connected closed pieces
    notes: tuple[str, ...] = ()  # what the reader had to assume or repair

    def bounds(self) -> tuple[np.ndarray, np.ndarray]:
        return self.vertices.min(axis=0), self.vertices.max(axis=0)


def load_model(name: str, data: bytes) -> Mesh:
    """Read a STEP/STP or STL file's bytes into an outward-oriented triangle mesh (mm)."""
    suffix = Path(name).suffix.lower()
    if suffix not in MODEL_SUFFIXES:
        raise SliceError(f"{name}: not a model file; Soo slices .step, .stp and .stl")
    if len(data) > MAX_MODEL_BYTES:
        raise SliceError(f"{name} is {len(data) / 1e6:.0f} MB; the limit is {MAX_MODEL_BYTES / 1e6:.0f} MB")
    if not data:
        raise SliceError(f"{name} is empty")
    progress.phase("read", f"Reading {Path(name).name}")
    if suffix == ".stl":
        try:
            tm = trimesh.load_mesh(io.BytesIO(data), file_type="stl", process=False)
        except Exception as exc:  # trimesh raises many kinds on junk
            raise SliceError(f"not a valid STL: {exc}") from None
        if not isinstance(tm, trimesh.Trimesh) or len(tm.faces) == 0:
            raise SliceError("not a valid STL: no triangles in it")
        notes = ["STL files have no unit: read as mm"]
    else:
        if not data.lstrip()[:13].upper().startswith(b"ISO-10303-21"):
            raise SliceError(f"{name} is not a STEP file (it does not start with ISO-10303-21)")
        if not _STEP_SOLID.search(data):
            raise SliceError("the STEP has no solid bodies (only surfaces or curves); Soo slices closed solids")
        v, f = _mesh_step(data)
        tm = trimesh.Trimesh(v, f, process=False)
        notes = []
    if len(tm.faces) > MAX_TRIANGLES:
        raise SliceError(f"{name}: {len(tm.faces):,} triangles; the limit is {MAX_TRIANGLES:,}")
    if not np.isfinite(tm.vertices).all():
        raise SliceError(f"{name}: the model has coordinates that are not numbers")
    # Weld corners closer than 0.1 um (STL stores every triangle's corners separately; a STEP's
    # faces are meshed apart) and drop triangles that collapse to a line or point.
    tm.merge_vertices(digits_vertex=4)
    tm.update_faces(tm.nondegenerate_faces())
    tm.remove_unreferenced_vertices()
    if len(tm.faces) == 0:
        raise SliceError(f"{name}: no triangles; the model has no closed solid to slice")
    size = tm.extents
    if (size > 5000).any():
        raise SliceError(f"{name} is {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm; nothing over 5 m fits the cell"
                         " (an STL in inch or m would need scaling first)")
    f, bodies, more = _orient(tm)
    return Mesh(np.asarray(tm.vertices, dtype=np.float64), f, bodies, tuple(notes + more))


def _orient(tm: trimesh.Trimesh) -> tuple[np.ndarray, int, list[str]]:
    """Make every connected piece consistently and outwardly oriented. Returns the faces,
    the number of pieces and notes on anything not watertight."""
    notes: list[str] = []
    _, counts = np.unique(tm.edges_sorted, axis=0, return_counts=True)
    if (counts == 1).any():
        notes.append(f"the mesh is not closed: {int((counts == 1).sum())} edges have only one face; sections there"
                     " may be incomplete")
    if (counts > 2).any():
        notes.append(f"the mesh is not manifold: {int((counts > 2).sum())} edges are shared by more than two faces")
    trimesh.repair.fix_winding(tm)  # neighbours agree, piece by piece
    if not tm.is_winding_consistent:
        notes.append("the mesh is not orientable (inside and outside are mixed); sections may be wrong")
    comp = trimesh.graph.connected_component_labels(tm.face_adjacency, node_count=len(tm.faces))
    bodies = int(comp.max()) + 1
    v = np.asarray(tm.vertices, dtype=np.float64)
    return _outward(v, np.asarray(tm.faces, dtype=np.int64), comp, bodies), bodies, notes


def _outward(v: np.ndarray, f: np.ndarray, comp: np.ndarray, bodies: int) -> np.ndarray:
    """Make every piece face away from the material: a piece inside an odd number of other
    pieces is the wall of a void (a hollow part's cavity) and must enclose negative volume;
    any other piece positive. A piece the wrong way round is turned."""
    f = f.copy()
    p0, p1, p2 = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    vol = np.einsum("ij,ij->i", p0, np.cross(p1, p2)) / 6.0
    comp_vol = np.bincount(comp, weights=vol, minlength=bodies)
    cavity = _enclosed(v, f, comp, bodies) if 1 < bodies <= MAX_NESTING_BODIES else np.zeros(bodies, dtype=bool)
    wrong = (comp_vol < 0) != cavity
    f[wrong[comp]] = f[wrong[comp]][:, ::-1]
    return f


def _enclosed(v: np.ndarray, f: np.ndarray, comp: np.ndarray, bodies: int) -> np.ndarray:
    """For each piece: is it inside an odd number of the other pieces? A ray straight up from
    one of its vertices (nudged off the mesh's edges) counts the other pieces' faces it crosses."""
    xy = v[f][:, :, :2]
    z = v[f][:, :, 2]
    d = (xy[:, 1, 1] - xy[:, 2, 1]) * (xy[:, 0, 0] - xy[:, 2, 0]) + (xy[:, 2, 0] - xy[:, 1, 0]) * (xy[:, 0, 1] - xy[:, 2, 1])
    ok = np.abs(d) > 1e-12  # faces seen edge-on from above cannot be crossed by a vertical ray
    first = np.zeros(bodies, dtype=np.int64)
    first[comp[::-1]] = np.arange(len(f))[::-1]  # a face of each piece
    out = np.zeros(bodies, dtype=bool)
    for c in range(bodies):
        o = v[f[first[c], 0]] + np.array([1.234567e-4, 2.345678e-4, 0.0])
        sel = ok & (comp != c)
        a, zz, dd = xy[sel], z[sel], d[sel]
        l1 = ((a[:, 1, 1] - a[:, 2, 1]) * (o[0] - a[:, 2, 0]) + (a[:, 2, 0] - a[:, 1, 0]) * (o[1] - a[:, 2, 1])) / dd
        l2 = ((a[:, 2, 1] - a[:, 0, 1]) * (o[0] - a[:, 2, 0]) + (a[:, 0, 0] - a[:, 2, 0]) * (o[1] - a[:, 2, 1])) / dd
        l3 = 1.0 - l1 - l2
        inside = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
        hit_z = l1 * zz[:, 0] + l2 * zz[:, 1] + l3 * zz[:, 2]
        crossed = comp[sel][inside & (hit_z > o[2])]
        # odd crossings of one other piece = inside it; inside an odd number of pieces = a void
        out[c] = int((np.bincount(crossed, minlength=bodies) % 2).sum()) % 2 == 1
    return out


def _step_worker(path: str, conn) -> None:  # runs in a child process
    try:
        import cascadio

        # OpenCASCADE's own tessellation, written as GLB (metres; the tolerances are in mm).
        # Coarse but faithful: a bead is millimetres wide, so 0.1 mm chord error is plenty. One
        # thread, so the same STEP gives the same mesh and G-code every time (the 7 MB vase: 3.5 s).
        glb = str(Path(path).with_suffix(".glb"))
        status = cascadio.step_to_glb(path, glb, tol_linear=STEP_CHORD_MM, tol_angular=0.5,
                                      use_parallel=False)
        if status != 0 or not Path(glb).is_file():
            conn.send(("error", "OpenCASCADE could not read the STEP (the file may be damaged)"))
            return
        tm = trimesh.load(glb, force="mesh", process=False)
        conn.send(("ok", np.asarray(tm.vertices, dtype=np.float64) * 1000.0, np.asarray(tm.faces, dtype=np.int64)))
    except ImportError:
        conn.send(("error", "STEP import needs cascadio (pip install cascadio); STL files work without it"))
    except Exception as exc:  # report, never crash the parent
        conn.send(("error", f"OpenCASCADE could not read the STEP: {type(exc).__name__}: {exc}"))
    finally:
        conn.close()


def _mesh_step(data: bytes) -> tuple[np.ndarray, np.ndarray]:
    ctx = multiprocessing.get_context("spawn")
    with tempfile.TemporaryDirectory(prefix="soo_step_") as tmp:
        path = Path(tmp) / "part.step"
        path.write_bytes(data)
        parent, child = ctx.Pipe(duplex=False)
        proc = ctx.Process(target=_step_worker, args=(str(path), child), daemon=True)
        proc.start()
        child.close()
        try:
            # Wait for the answer, but notice at once when the reader dies without one (a crash in
            # OpenCASCADE): that is an error now, not after STEP_TIMEOUT_S.
            deadline = time.monotonic() + STEP_TIMEOUT_S
            while not parent.poll(0.25):
                if not proc.is_alive() and not parent.poll(0.25):
                    raise SliceError("the STEP reader stopped without an answer (the file may be damaged)")
                if time.monotonic() > deadline:
                    raise SliceError(f"reading the STEP took longer than {STEP_TIMEOUT_S:.0f} s; stopped")
            try:
                msg = parent.recv()
            except EOFError:
                raise SliceError("the STEP reader stopped without an answer (the file may be damaged)") from None
        finally:
            if proc.is_alive():
                proc.kill()
            proc.join(5)
            parent.close()
    if msg[0] != "ok":
        raise SliceError(msg[1])
    return msg[1], msg[2]


# --- the plate: parts placed on the table -------------------------------------------------


def _up_matrix(up: str) -> np.ndarray:
    """Rotation that turns the model's `up` axis into +Z (proper rotations only)."""
    return {
        "+Z": np.eye(3),
        "-Z": np.diag([1.0, -1.0, -1.0]),
        "+Y": np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]]),
        "-Y": np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]]),
        "+X": np.array([[0.0, 0, -1], [0, 1, 0], [1, 0, 0]]),
        "-X": np.array([[0.0, 0, 1], [0, 1, 0], [-1, 0, 0]]),
    }[up]


@dataclass
class Part:
    id: str
    name: str
    sha256: str
    mesh: Mesh
    up: str = "+Z"
    rotate_deg: float = 0.0  # about the vertical, after `up`
    x_mm: float = 0.0  # centre of the footprint in the G-code frame
    y_mm: float = 0.0

    def placed(self) -> np.ndarray:
        """Vertices on the table: `up` to +Z, turned, bottom at Z 0, footprint centred on (x, y)."""
        a = math.radians(self.rotate_deg)
        rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        v = self.mesh.vertices @ (rz @ _up_matrix(self.up)).T
        lo, hi = v.min(axis=0), v.max(axis=0)
        return v - np.array([(lo[0] + hi[0]) / 2 - self.x_mm, (lo[1] + hi[1]) / 2 - self.y_mm, lo[2]])

    def footprint(self) -> tuple[float, float, float, float, float]:
        v = self.placed()
        lo, hi = v.min(axis=0), v.max(axis=0)
        return float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1]), float(hi[2])

    def view(self) -> dict[str, Any]:
        x0, y0, x1, y1, h = self.footprint()
        return {"id": self.id, "name": self.name, "sha256": self.sha256, "up": self.up, "rotate_deg": self.rotate_deg,
                "x_mm": self.x_mm, "y_mm": self.y_mm, "size_mm": [x1 - x0, y1 - y0, h],
                "triangles": int(len(self.mesh.faces)), "bodies": self.mesh.bodies, "notes": list(self.mesh.notes)}

    def update(self, changes: dict[str, Any]) -> None:
        allowed = {"up", "rotate_deg", "x_mm", "y_mm"}
        unknown = sorted(set(changes) - allowed)
        if unknown:
            raise SliceError(f"unknown part setting(s): {', '.join(unknown)}")
        if "up" in changes and changes["up"] not in UP_AXES:
            raise SliceError(f"up must be one of {', '.join(UP_AXES)}")
        for k in ("rotate_deg", "x_mm", "y_mm"):
            if k in changes:
                v = changes[k]
                if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 5000:
                    raise SliceError(f"{k} must be a number within +-5000")
        for k, v in changes.items():
            setattr(self, k, v if k == "up" else float(v))


@dataclass
class Plate:
    settings: SliceSettings
    parts: list[Part] = field(default_factory=list)
    _next: int = 1

    def add(self, name: str, data: bytes) -> Part:
        return self.add_mesh(name, hashlib.sha256(data).hexdigest(), load_model(name, data))

    def add_mesh(self, name: str, sha256: str, mesh: Mesh) -> Part:
        if len(self.parts) >= MAX_PARTS:
            raise SliceError(f"the plate already has {MAX_PARTS} parts")
        part = Part(f"p{self._next}", name, sha256, mesh)
        self._next += 1
        if self.parts:  # to the right of everything already on the plate, same Y centre
            right = max(p.footprint()[2] for p in self.parts)
            x0, _, x1, _, _ = part.footprint()
            part.x_mm = round(right + PLACE_GAP_MM + (x1 - x0) / 2, 1)
            part.y_mm = self.parts[0].y_mm
        self.parts.append(part)
        return part

    def part(self, part_id: str) -> Part:
        for p in self.parts:
            if p.id == part_id:
                return p
        raise SliceError(f"no part {part_id!r} on the plate")

    def remove(self, part_id: str) -> None:
        self.parts.remove(self.part(part_id))

    def program_name(self) -> str:
        stem = Path(self.parts[0].name).stem if self.parts else "plate"
        return f"{stem}.gcode" if len(self.parts) <= 1 else f"{stem}_plus{len(self.parts) - 1}.gcode"


# --- polygons ------------------------------------------------------------------------------


def _to_int(pts: np.ndarray) -> list[tuple[int, int]]:
    return [tuple(p) for p in np.round(pts * SCALE).astype(np.int64).tolist()]


def _to_mm(path) -> np.ndarray:
    return np.asarray(path, dtype=np.float64) / SCALE


def _offset(paths, delta_mm: float, kind=pyclipper.ET_CLOSEDPOLYGON) -> list:
    if not paths:
        return []
    pco = pyclipper.PyclipperOffset(arc_tolerance=ARC_TOL_MM * SCALE)
    pco.AddPaths(paths, pyclipper.JT_ROUND, kind)
    return pco.Execute(delta_mm * SCALE)


def _bool(subject, clip, op) -> list:
    if not subject:
        return []
    pc = pyclipper.Pyclipper()
    pc.AddPaths(subject, pyclipper.PT_SUBJECT, True)
    if clip:
        pc.AddPaths(clip, pyclipper.PT_CLIP, True)
    return pc.Execute(op, pyclipper.PFT_NONZERO, pyclipper.PFT_NONZERO)


def _area_mm2(paths) -> float:
    return sum(pyclipper.Area(p) for p in paths) / SCALE**2


def _open_area(paths) -> float:
    """Area left after removing everything thinner than SLIVER_MM."""
    return _area_mm2(_offset(_offset(paths, -SLIVER_MM / 2), SLIVER_MM / 2))


def _islands(paths) -> list[list]:
    """Union the section loops (non-zero) and split into islands: [outer, *holes]."""
    if not paths:
        return []
    pc = pyclipper.Pyclipper()
    pc.AddPaths(paths, pyclipper.PT_SUBJECT, True)
    tree = pc.Execute2(pyclipper.CT_UNION, pyclipper.PFT_NONZERO, pyclipper.PFT_NONZERO)
    out: list[list] = []

    def walk(node) -> None:
        for outer in node.Childs:
            out.append([outer.Contour, *[h.Contour for h in outer.Childs]])
            for hole in outer.Childs:
                walk(hole)

    walk(tree)
    return out


def section(v: np.ndarray, f: np.ndarray, z: float, fz_range: tuple[np.ndarray, np.ndarray] | None = None
            ) -> tuple[list[np.ndarray], int, float]:
    """Closed XY loops where the plane at height z cuts an outward-oriented mesh, outer
    boundaries counter-clockwise, simplified to SIMPLIFY_MM. Where the mesh has a hole the cut
    is an open outline: it is closed straight across the gap (each open end joined to the
    nearest open start). Returns (loops, open outlines closed that way, the widest gap bridged
    in mm). fz_range: each face's (min z, max z), when slicing many layers."""
    if fz_range is None:
        fz = v[:, 2][f]
        fz_range = (fz.min(axis=1), fz.max(axis=1))
    cand = f[(fz_range[0] < z) & (fz_range[1] >= z)]
    if not len(cand):
        return [], 0, 0.0
    # A vertex exactly on the plane counts as above (as if nudged up), so every cut triangle has
    # one corner alone on its side and exactly two cut edges.
    above = v[:, 2] >= z
    s = above[cand]
    cand = cand[s.any(axis=1) & ~s.all(axis=1)]
    s = above[cand]
    # The segment's direction comes from the triangle's winding, not from its two end points: with
    # a vertex on the plane they can coincide, and a direction taken from them is arbitrary (the
    # chain broke and the whole loop, often the whole layer, was dropped). Material on the left:
    # with the lone corner k above, the cut runs from edge k (k -> k+1) to edge k-1 (k-1 -> k);
    # with it below, the other way.
    lone_above = s.sum(axis=1) == 1
    lone = np.where(lone_above, s.argmax(axis=1), s.argmin(axis=1))
    before = (lone + 2) % 3
    pick = np.where(lone_above[:, None], np.stack([lone, before], axis=1), np.stack([before, lone], axis=1))
    rows = np.arange(len(cand))[:, None]
    ia, ib = cand[rows, pick], cand[rows, (pick + 1) % 3]  # (k, 2) end vertices of the two cut edges
    za, zb = v[ia, 2], v[ib, 2]
    t = (z - za) / (zb - za)
    pts = v[ia, :2] + t[..., None] * (v[ib, :2] - v[ia, :2])  # (k, 2, 2)
    n = len(v)
    keys = np.minimum(ia, ib) * n + np.maximum(ia, ib)
    # Segments leaving each mesh edge. A manifold mesh has one per edge; where bodies of one mesh
    # touch (an STL of several solids sharing faces or edges) an edge has several. Every body's cut
    # is closed, so each edge has as many segments arriving as leaving, and any way of chaining
    # them into closed loops gives the same winding number everywhere: the non-zero union the
    # caller takes is the union of the bodies whichever segment a chain picks at such an edge.
    start: dict[int, list[int]] = {}
    for i, k in enumerate(keys[:, 0].tolist()):
        start.setdefault(k, []).append(i)
    ends = keys[:, 1].tolist()
    used = np.zeros(len(keys), dtype=bool)
    chains: list[np.ndarray] = []
    open_from: dict[int, list[int]] = {}  # open outlines (segment indices), by the mesh edge they start on

    def leaving(key: int) -> int | None:
        nxt = start.get(key)
        while nxt and used[nxt[-1]]:
            nxt.pop()
        return nxt.pop() if nxt else None

    for i in range(len(keys)):
        if used[i]:
            continue
        chain = [i]
        used[i] = True
        home = int(keys[i, 0])
        closed = ends[i] == home
        while not closed:
            j = leaving(ends[chain[-1]])
            if j is None:
                break
            used[j] = True
            chain.append(j)
            closed = ends[j] == home
        if not closed:
            # Stuck at a hole in the mesh. A walk that began in the middle of an open outline
            # ends where an earlier one began: one outline, joined here.
            chain += open_from.pop(ends[chain[-1]], [])
            open_from[home] = chain
            continue
        chains.append(np.vstack([pts[chain, 0], pts[chain[0], 0]]))
    # Open outlines: every open end goes straight to the nearest open start (its own closes the
    # loop). The segments keep their direction (material on the left), so the pieces of one
    # outline cut by several holes join back in order.
    broken, gap = len(open_from), 0.0
    todo = [np.vstack([pts[c, 0], pts[c[-1], 1]]) for c in open_from.values()]
    while todo:
        line = todo.pop(0)
        while True:
            d_own = float(np.hypot(*(line[0] - line[-1])))
            d_other = [float(np.hypot(*(o[0] - line[-1]))) for o in todo]
            k = int(np.argmin(d_other)) if d_other else -1
            if k < 0 or d_own <= d_other[k]:
                gap = max(gap, d_own)
                chains.append(np.vstack([line, line[:1]]))
                break
            gap = max(gap, d_other[k])
            line = np.vstack([line, todo.pop(k)])
    # A fine mesh cuts into thousands of tiny segments: simplify here, before any polygon work
    # (all the loops of the layer in one go).
    if not chains:
        return [], broken, gap
    sizes = np.array([len(c) for c in chains])
    ends = np.cumsum(sizes)
    keep = _simplify_keep(np.vstack(chains), SIMPLIFY_MM, ends - sizes, ends - 1)
    loops = [c[k][:-1] for c, k in zip(chains, np.split(keep, ends[:-1]))]
    return [loop for loop in loops if len(loop) >= 3], broken, gap


def _length(pts: np.ndarray) -> float:
    return float(np.hypot(*np.diff(pts, axis=0).T).sum())


def _simplify(pts: np.ndarray, tol: float) -> np.ndarray:
    """Douglas-Peucker on an open polyline (keeps both ends)."""
    return pts[_simplify_keep(pts, tol)]


def _simplify_keep(pts: np.ndarray, tol: float, starts: np.ndarray | None = None,
                   stops: np.ndarray | None = None) -> np.ndarray:
    """The points _simplify keeps, as a mask. starts/stops: several polylines in one array, the
    first and last point of each (default: one polyline, all of pts).

    Douglas-Peucker splits an interval at its interior point furthest from the chord (the first
    such point on a tie) while that is more than tol away. Intervals never affect each other, so
    all the intervals of one level are split at once with array operations (one level per pass,
    not one interval: a fine STEP mesh cuts into loops of thousands of points, and the vase's
    orientation scoring spent 13 of 22 s in a loop over intervals). Every distance is computed
    with the same float operations as the one-interval-at-a-time version, so the result is
    identical (tests/test_slicer.py compares the two)."""
    n = len(pts)
    if starts is None:
        if n < 3:
            return np.ones(n, dtype=bool)
        starts, stops = np.array([0]), np.array([n - 1])
    keep = np.zeros(n, dtype=bool)
    keep[starts] = keep[stops] = True
    lo, hi = np.asarray(starts), np.asarray(stops)
    while True:
        inner = hi - lo - 1
        has = inner > 0
        lo, hi, inner = lo[has], hi[has], inner[has]
        if not lo.size:
            return keep
        owner = np.repeat(np.arange(lo.size), inner)  # interval of each interior point
        first = np.cumsum(inner) - inner  # where each interval's points start in the flat arrays
        idx = lo[owner] + 1 + np.arange(int(inner.sum())) - first[owner]
        ab = pts[hi] - pts[lo]
        length = np.array([math.hypot(x, y) for x, y in ab.tolist()])
        seg = pts[idx] - pts[lo][owner]
        ab_o, len_o = ab[owner], length[owner]
        line = len_o > 1e-12
        dist = np.hypot(seg[:, 0], seg[:, 1])
        dist[line] = np.abs(ab_o[line, 0] * seg[line, 1] - ab_o[line, 1] * seg[line, 0]) / len_o[line]
        far = np.maximum.reduceat(dist, first)
        at_max = np.flatnonzero(dist == far[owner])
        _, head = np.unique(owner[at_max], return_index=True)  # the first point at each maximum
        split = idx[at_max[head]]
        go = far > tol
        keep[split[go]] = True
        lo, hi = np.concatenate([lo[go], split[go]]), np.concatenate([split[go], hi[go]])


# --- beads ---------------------------------------------------------------------------------


@dataclass
class Bead:
    pts: np.ndarray  # (k, 2) mm; closed loops repeat the first point at the end
    closed: bool
    kind: str  # "perimeter", "wall", "infill", "ring" (inward rings closing a roof / bridge), "dot" (_dot)
    part: str = ""
    # Torch orientation (_orient_layer), one row per point, or None = the vertical torch:
    axes: np.ndarray | None = None  # (k, 3) tool axis in the G-code frame (orientation.py)
    alpha: np.ndarray | None = None  # (k,) overhang: growth direction from vertical, deg; NaN = no support
    limit: np.ndarray | None = None  # (k,) [deposition] overhang limit of each point's weld position, deg


def _loop_from(path, seam: np.ndarray, origin: np.ndarray | None = None) -> np.ndarray:
    """The closed loop `path` starting (and ending) where the ray from `origin` towards `seam`
    last crosses it: a point inside an edge, wherever the ray happens to fall. Without an origin,
    at its point nearest to `seam`. (The nearest point to a
    seam outside a polygon is a vertex for most directions: on a box, half of all loops started
    at a corner, each corner 5-7 times in 40 layers. Measured 2026-11-10.)"""
    pts = _to_mm(path)
    a, b = pts, np.roll(pts, -1, axis=0)
    ab = b - a
    k, start = -1, None
    if origin is not None:
        d, oa = seam - origin, a - origin
        den = d[0] * ab[:, 1] - d[1] * ab[:, 0]
        ok = np.abs(den) > 1e-12
        den = np.where(ok, den, 1.0)
        u = (oa[:, 0] * ab[:, 1] - oa[:, 1] * ab[:, 0]) / den  # along the ray
        v = (oa[:, 0] * d[1] - oa[:, 1] * d[0]) / den  # along the edge
        ok &= (u >= 0) & (v >= 0) & (v <= 1)
        if ok.any():
            k = int(np.argmax(np.where(ok, u, -np.inf)))
            start = a[k] + v[k] * ab[k]
        else:
            # The ray misses (the centre lies outside the loop, in the notch of an L): the same
            # share of the way round the loop as the ray's direction is of a full turn.
            seg = np.hypot(*ab.T)
            along = (math.atan2(d[1], d[0]) % (2 * math.pi)) / (2 * math.pi) * seg.sum()
            cum = np.concatenate([[0.0], np.cumsum(seg)])
            k = min(int(np.searchsorted(cum, along, "right")) - 1, len(seg) - 1)
            start = a[k] + (along - cum[k]) / max(seg[k], 1e-12) * ab[k]
    if start is None:
        t = np.clip(((seam - a) * ab).sum(axis=1) / np.maximum((ab * ab).sum(axis=1), 1e-12), 0.0, 1.0)
        near = a + t[:, None] * ab
        k = int(np.argmin(((near - seam) ** 2).sum(axis=1)))
        start = near[k]
    pts = np.roll(pts, -(k + 1), axis=0)  # pts[-1] is the edge's start, pts[0] its end
    if np.allclose(start, pts[0], atol=1e-6):
        return np.vstack([pts, pts[:1]])
    if np.allclose(start, pts[-1], atol=1e-6):
        pts = np.roll(pts, 1, axis=0)
        return np.vstack([pts, pts[:1]])
    return np.vstack([start, pts, start])


def _infill(region: list, step: float, angle_deg: float) -> list[np.ndarray]:
    """Zig-zag raster of bead centre lines `step` apart, clipped to `region` (integer
    paths). Neighbouring rows are joined where the joint stays inside the region."""
    if not region:
        return []
    a = math.radians(angle_deg)
    c, sn = math.cos(a), math.sin(a)
    rot = np.array([[c, sn], [-sn, c]])  # world -> raster frame (rows along raster X)
    inv = rot.T
    reg = [_to_int(_to_mm(p) @ rot.T) for p in region]
    allp = np.vstack([_to_mm(p) for p in reg])
    y0, y1 = allp[:, 1].min(), allp[:, 1].max()
    x0, x1 = allp[:, 0].min() - 1, allp[:, 0].max() + 1
    rows = int((y1 - y0) // step)
    first = y0 + ((y1 - y0) - rows * step) / 2
    ys = [first + i * step for i in range(rows + 1)]
    lines = [_to_int(np.array([[x0, y], [x1, y]])) for y in ys]
    pc = pyclipper.Pyclipper()
    pc.AddPaths(lines, pyclipper.PT_SUBJECT, False)
    pc.AddPaths(reg, pyclipper.PT_CLIP, True)
    segs = pyclipper.OpenPathsFromPolyTree(pc.Execute2(pyclipper.CT_INTERSECTION, pyclipper.PFT_NONZERO,
                                                          pyclipper.PFT_NONZERO))
    by_row: dict[int, list[np.ndarray]] = {}
    for sgm in segs:
        p = _to_mm(sgm)
        if len(p) < 2 or math.hypot(*(p[-1] - p[0])) < 1e-3:
            continue
        p = p[[0, -1]]
        if p[0, 0] > p[1, 0]:
            p = p[::-1]
        by_row.setdefault(int(round((p[0, 1] - first) / step)), []).append(p)
    for r in by_row.values():
        r.sort(key=lambda q: q[0, 0])
    grown = _offset(reg, 0.05 * step)  # joints may run along the region's edge

    def inside(p: np.ndarray, q: np.ndarray) -> bool:
        pc2 = pyclipper.Pyclipper()
        pc2.AddPath(_to_int(np.array([p, q])), pyclipper.PT_SUBJECT, False)
        pc2.AddPaths(grown, pyclipper.PT_CLIP, True)
        got = pyclipper.OpenPathsFromPolyTree(pc2.Execute2(pyclipper.CT_INTERSECTION, pyclipper.PFT_NONZERO,
                                                           pyclipper.PFT_NONZERO))
        length = sum(math.hypot(*(_to_mm(g)[-1] - _to_mm(g)[0])) for g in got if len(g) >= 2)
        return length >= math.hypot(*(q - p)) - 0.01

    paths: list[np.ndarray] = []
    while by_row:
        r = min(by_row)
        seg = by_row[r].pop(0)
        if not by_row[r]:
            del by_row[r]
        path = [seg[0], seg[1]]
        while (r + 1) in by_row:
            end = path[-1]
            best = None
            for idx, cand in enumerate(by_row[r + 1]):
                for flip in (False, True):
                    q = cand[::-1] if flip else cand
                    d = math.hypot(*(q[0] - end))
                    if d <= 2.5 * step and (best is None or d < best[0]):
                        best = (d, idx, q)
            if best is None or not inside(end, best[2][0]):
                break
            by_row[r + 1].pop(best[1])
            if not by_row[r + 1]:
                del by_row[r + 1]
            path += [best[2][0], best[2][1]]
            r += 1
        paths.append(np.array(path) @ inv.T)
    return paths


def _cover(beads: list[Bead], w: float) -> list:
    """The footprint of the beads (each `w` wide) as integer paths."""
    out: list = []
    for b in beads:
        out += _offset([_to_int(b.pts)], w / 2, pyclipper.ET_CLOSEDLINE if b.closed else pyclipper.ET_OPENROUND)
    return out


def _thin_beads(left: list, w: float, seam: np.ndarray, t_max: float | None = None,
                origin: np.ndarray | None = None) -> tuple[list[Bead], float]:
    """Centre-line beads for the strips of `left` (what the other beads leave) that are
    thinner than a bead (than `t_max`, when given): rings get a closed loop, strips an open
    bead end to end. Returns the beads and the thinnest strip's thickness."""
    beads: list[Bead] = []
    t_min = math.inf
    t_max = w if t_max is None else t_max
    for comp in _islands(_offset(_offset(left, -SLIVER_MM / 2), SLIVER_MM / 2)):
        area = _area_mm2(comp)
        perim = sum(_length(np.vstack([_to_mm(p), _to_mm(p)[:1]])) for p in comp)
        if perim <= 0 or area < 0.25 * w * w:
            continue
        # Mean thickness. A ring (two edges, no ends): area = t x length, perimeter = 2 x length.
        # A strip has its two ends in the perimeter too: for a rectangle L x t, P = 2 (L + t) and
        # A = L t, so t = (P - sqrt(P^2 - 16 A)) / 4 (2A/P reads an 80 x 8 wall as 7.3).
        t = 2 * area / perim if len(comp) > 1 else (perim - math.sqrt(max(perim * perim - 16 * area, 0.0))) / 4
        if not 0.15 * w <= t < t_max or perim / 2 < 2 * w:
            continue
        # The core: what is left 0.4 t in from every edge, a band 0.2 t wide round the centre line.
        for core in _islands(_offset(comp, -0.4 * t)):
            if len(core[0]) < 3:
                continue
            if len(core) > 1:  # a ring: the middle of the core, 0.1 t in from its outer edge
                mid = [p for p in _offset([core[0]], -0.1 * t) if len(p) >= 3]
                beads.append(Bead(_loop_from(mid[0] if len(mid) == 1 else core[0], seam, origin), True, "wall"))
            else:  # a strip: between the two sides of its core, from one far end to the other
                pts = _to_mm(core[0])
                a = int(np.argmax(((pts - pts[0]) ** 2).sum(axis=1)))
                b = int(np.argmax(((pts - pts[a]) ** 2).sum(axis=1)))
                pts = np.roll(pts, -a, axis=0)
                b = (b - a) % len(pts)
                one, other = pts[:b + 1], np.vstack([pts[b:], pts[:1]])[::-1]  # both from end a to end b
                side = _midline(one, other, 0.2 * t)
                if _length(side) < w:
                    continue
                beads.append(Bead(side, False, "wall"))
            t_min = min(t_min, t)
    return beads, t_min


def _midline(one: np.ndarray, other: np.ndarray, across: float) -> np.ndarray:
    """The line half way between the two sides of a thin band (both given from the same end to
    the same other end, the band about `across` wide). Each point of one side is paired with
    the nearest point of the other. At the two ends the sides run into each other and the
    pairs collapse into the corner: those are dropped and the line runs straight on to where
    the band ends."""
    if _length(one) > _length(other):
        one, other = other, one
    one, _ = _resample(one, max(across / 2, 0.1))
    near = _nearest_on(other, one)
    gap = np.hypot(*(one - near).T)
    keep = gap >= 0.75 * np.median(gap)
    if keep.sum() < 2:
        return (one + near) / 2
    mid = ((one + near) / 2)[keep]
    ends = []
    for end, inner, corner in ((mid[0], mid[1], one[0]), (mid[-1], mid[-2], one[-1])):
        u = end - inner
        n = math.hypot(*u)
        ends.append(end + u / n * max(0.0, float((corner - end) @ u) / n) if n > 0 else end)
    return _simplify(np.vstack([ends[0], mid[1:-1], ends[1]]), 0.01)


def _nearest_on(line: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """For every point of `pts`, the nearest point on the open polyline `line`."""
    if len(line) < 2:
        return np.repeat(line[:1], len(pts), axis=0)
    a, ab = line[:-1], line[1:] - line[:-1]
    t = np.clip(((pts[:, None, :] - a[None]) * ab[None]).sum(axis=2) / np.maximum((ab * ab).sum(axis=1), 1e-12)[None], 0.0, 1.0)
    near = a[None] + t[:, :, None] * ab[None]
    k = ((near - pts[:, None, :]) ** 2).sum(axis=2).argmin(axis=1)
    return near[np.arange(len(pts)), k]


def _dot(island: list, w: float, whole: bool = False) -> Bead | None:
    """One short bead for an island no bead pattern fits in (narrower than the bead all round):
    through its centre along its long axis, as long as deposits the island's volume. A bead of
    width w deposits w x h per mm of travel and the island needs area x h, so the length is
    area / w (a 6 mm pillar with a 6 mm bead: 4.7 mm). None for slivers under 0.25 w^2, the
    slicer's noise threshold for uncovered area, unless the island is the `whole` section in
    this layer of a part with beads below (a neck, a tip): left out, what is above it would be
    welded onto nothing."""
    area = _area_mm2(island)
    if area < 0.25 * w * w and not whole:
        return None
    poly = shapely.Polygon(_to_mm(island[0]), [_to_mm(h) for h in island[1:]])
    c = np.array(poly.centroid.coords[0])
    pts = _to_mm(island[0]) - c
    _, _, vt = np.linalg.svd(pts, full_matrices=False)  # vt[0]: the outline's long axis
    half = vt[0] * area / w / 2
    return Bead(np.array([c - half, c + half]), False, "dot")


@dataclass
class Layer:
    index: int  # 0-based
    z: float  # torch height for this layer (top of the bead)
    beads: list[Bead]
    region: list = field(default_factory=list)  # the model's section (integer paths, all parts)


@dataclass
class Finding:
    code: str
    severity: Severity
    layer: int  # 0-based
    part: str
    value: float
    message: str  # with {layers} and {value} placeholders


def _plan_layer(islands: list[list], st: SliceSettings, layer: int, part: str, findings: list[Finding],
                rings: list[bool] | None = None, started: bool = False) -> list[Bead]:
    """Beads for one layer's islands. rings[i]: island i closes over open space (a roof or a
    bridge), so it is filled with concentric rings from its edge inward instead of zig-zag
    infill: each ring is welded onto the side of the one before it. started: the part has beads
    in a layer below (a tiny section is then a neck or a tip of it, not a part too small to weld)."""
    w, s = st.bead_width_mm, st.step_over_mm
    beads: list[Bead] = []
    ang = math.radians(layer * st.seam_step_deg)
    direction = np.array([math.cos(ang), math.sin(ang)])
    for n_isl, isl in enumerate(islands):
        pts = _to_mm(isl[0])
        centre = pts.mean(axis=0)
        reach = float(np.ptp(pts, axis=0).max()) + 1.0
        seam = centre + direction * reach
        mine: list[Bead] = []
        ringed = bool(rings and rings[n_isl])
        # A wall nowhere thicker than a bead and half a step-over gets one bead on its centre line.
        # An edge bead fills s/2 beyond its centre on the inner side and w/2 on the outer, so n
        # beads s apart fill a wall of w + (n - 1) s, and a wall t thick needs t - (w - s) of
        # bead-in-a-field width (s each). Two perimeter beads (one per side) lay 2 s whatever
        # the wall: up to 79 % too much at t just over w (measured on tubes and straight walls,
        # 2026-11-10). One bead lays s. The two errors are equal at t - (w - s) = 1.5 s, that is
        # t = w + s/2: below it one bead is the nearer fit. What it leaves at the faces is
        # reported (SLICE_NOT_DEPOSITED).
        one_t = math.inf
        if st.perimeters > 0 and not ringed and not [p for p in _offset(isl, -(w / 2 + s / 4)) if len(p) >= 3]:
            one, one_t = _thin_beads(isl, w, seam, w + s / 2, centre)
            mine += one
            if one and one_t >= w:
                findings.append(Finding("SLICE_ONE_BEAD_WALL", Severity.INFO, layer, part, one_t,
                                        "Layers {layers}: walls up to about {value:.1f} mm thick, between one bead and "
                                        "two side by side, are written as one bead on their centre line (the deposit "
                                        "is narrower than the model; two beads would lay more than the wall holds)"))
        k = 0
        while one_t == math.inf and (k < st.perimeters or (ringed and k < MAX_RINGS)):
            paths = [p for p in _offset(isl, -(w / 2 + k * s)) if len(p) >= 3]
            if not paths:
                break
            kind = "perimeter" if k < st.perimeters else "ring"
            mine += [Bead(_loop_from(path, seam, centre), True, kind) for path in paths]
            k += 1
        if st.infill and not ringed and one_t == math.inf:
            inset = w / 2 if st.perimeters == 0 else w / 2 + (st.perimeters - 1) * s + s
            region = _offset(isl, -inset)
            angle = st.infill_angle_deg + (90.0 if layer % 2 else 0.0)
            mine += [Bead(p, False, "infill") for p in _infill(region, s, angle)]
        # Walls and strips thinner than a bead get one bead on their centre line.
        t_min = one_t if one_t < w else math.inf
        thin_any = one_t < w
        # (a one-bead wall thicker than the bead: what the bead leaves at its two faces is not a strip of its own)
        reach = w if one_t == math.inf or one_t < w else w + s / 2
        for _ in range(3):  # branches of a thin outline are picked up on later passes
            thin, t = _thin_beads(_bool(isl, _cover(mine, reach), pyclipper.CT_DIFFERENCE), w, seam, origin=centre)
            if not thin:
                break
            mine += thin
            thin_any = True
            t_min = min(t_min, t)
        if thin_any:
            findings.append(Finding("SLICE_THIN_WALL", Severity.INFO, layer, part, t_min,
                                    "Layers {layers}: walls down to about {value:.1f} mm thick, thinner than the bead, "
                                    "are written as one bead on their centre line (the deposit is wider than the model)"))
        if not mine:  # narrower than the bead all round (a pin, a strut): one short bead
            dot = _dot(isl, w, whole=started and len(islands) == 1)
            if dot is not None:
                mine.append(dot)
                findings.append(Finding("SLICE_DOT", Severity.INFO, layer, part, _area_mm2(isl),
                                        "Layers {layers}: features down to {value:.0f} mm2, too small for any bead "
                                        "pattern, are welded as one short bead each, as long as deposits their volume, "
                                        "torch vertical (the deposit is wider than the model)"))
        missed = _open_area(_bool(isl, _cover(mine, w), pyclipper.CT_DIFFERENCE))
        if missed > 0.25 * w * w or (not mine and missed > 0):  # a whole feature with no bead always counts
            findings.append(Finding("SLICE_NOT_DEPOSITED", Severity.WARNING, layer, part, missed,
                                    "Layers {layers}: up to {value:.0f} mm2 of the model per layer is not covered by "
                                    "any bead (features too small or too thin for the bead, or gaps between beads)"))
        beads += mine
    return beads


# --- torch orientation: tilt into overhangs ([deposition]) -----------------------------------

ORIENT_SAMPLE_MM = 2.0  # bead points are evaluated this far apart
# A resampled point is written when the tool axis turned this much since the last one. Between
# written points the controller interpolates the orientation; on a wall tilted 15-45 deg, 5 deg
# apart keeps it within 0.2 deg of the intended axis (1.5 deg: 0.02). The robot check samples the
# orientation every 5 deg too (robot.ORI_SAMPLE_DEG).
ORIENT_KEEP_DEG = 5.0
TILT_MIN_DEG = 0.5  # a bead tilted less than this everywhere (and no lead/lag) keeps the vertical torch
# A cantilever up to this fraction of the bead width is placement noise (sections simplified a little
# differently from layer to layer, chords of curves), not an overhang.
CANT_TOLERANCE = 0.1
# Weld position from the torch tilt (deg from vertical), a classification, not a machine value:
# PA flat below 30, horizontal (PB/PC) up to 100, overhead (PD/PE) beyond; vertical-up (PF) when
# the travel climbs more than 45 deg (never with planar layers).
FLAT_BELOW_DEG = 30.0
OVERHEAD_ABOVE_DEG = 100.0
VERTICAL_TRAVEL_DEG = 45.0
MAX_BEAD_FLAGS = 100  # per kind; then one summary diagnostic


def weld_position(tilt_deg: float, travel_slope_deg: float = 0.0) -> str:
    if travel_slope_deg > VERTICAL_TRAVEL_DEG:
        return "vertical_up"
    if tilt_deg < FLAT_BELOW_DEG:
        return "flat"
    return "horizontal" if tilt_deg <= OVERHEAD_ABOVE_DEG else "overhead"


@dataclass
class _Boundary:
    """Closed integer paths in mm, indexed for distance queries: the segments a-b in an STRtree
    and each ring as a prepared polygon (inside = inside an odd number of rings, as clipper's
    output nests holes in outers)."""

    a: np.ndarray
    b: np.ndarray
    tree: shapely.STRtree
    rings: list


def _edges(paths) -> _Boundary | None:
    if not paths:
        return None
    mm = [_to_mm(p) for p in paths]
    a = np.vstack(mm)
    b = np.vstack([np.roll(p, -1, axis=0) for p in mm])
    rings = [shapely.Polygon(p) for p in mm if len(p) >= 3]
    shapely.prepare(rings)
    return _Boundary(a, b, shapely.STRtree(shapely.linestrings(np.stack([a, b], axis=1))), rings)


def _signed_distance(pts: np.ndarray, edges: _Boundary | None) -> tuple[np.ndarray, np.ndarray]:
    """Signed distance (mm, + outside) from points (P,2) to the region bounded by `edges`, and
    the nearest boundary point of each."""
    n = len(pts)
    if edges is None or not n:
        return np.full(n, np.inf), np.zeros((n, 2))
    (_, k) = edges.tree.query_nearest(shapely.points(pts), all_matches=False)
    a, ab = edges.a[k], edges.b[k] - edges.a[k]
    t = np.clip(((pts - a) * ab).sum(axis=1) / np.maximum((ab * ab).sum(axis=1), 1e-18), 0.0, 1.0)
    near = a + t[:, None] * ab
    dist = np.hypot(*(pts - near).T)
    inside = np.zeros(n, dtype=bool)
    for ring in edges.rings:
        inside ^= shapely.contains_xy(ring, pts[:, 0], pts[:, 1])
    return np.where(inside, -dist, dist), near


def _resample(pts: np.ndarray, step: float) -> tuple[np.ndarray, np.ndarray]:
    """Points along the polyline at most `step` apart, every original vertex kept. Returns the
    points and a mask of the original vertices."""
    out, vertex = [pts[:1]], [True]
    for p, q in zip(pts[:-1], pts[1:]):
        n = max(1, math.ceil(math.hypot(*(q - p)) / step - 1e-9))
        t = np.arange(1, n + 1)[:, None] / n
        out.append(p + t * (q - p))
        vertex += [False] * (n - 1) + [True]
    return np.vstack(out), np.array(vertex)


def _most_tilted(values: np.ndarray, tilt: np.ndarray, s: np.ndarray, half: float, closed: bool) -> np.ndarray:
    """For every point, the row of `values` of the point with the largest `tilt` within +-half of
    arc length (wrapping on a loop); the nearest one where several tilt alike."""
    n = len(values)
    if n < 3 or half <= 0:
        return values
    total = s[-1]
    if closed and total > 0:  # first and last points are the same
        vals, key = np.vstack([values[:-1]] * 3), np.tile(tilt[:-1], 3)
        ss = np.concatenate([s[:-1] - total, s[:-1], s[:-1] + total])
    else:
        vals, key, ss = values, tilt, s
    lo = np.searchsorted(ss, s - half, "left")
    hi = np.searchsorted(ss, s + half, "right")
    best = np.searchsorted(ss, s, "left")
    for d in range(int((hi - lo).max())):
        j = np.minimum(lo + d, len(vals) - 1)
        nearer = np.abs(ss[j] - s) < np.abs(ss[best] - s)
        take = (lo + d < hi) & ((key[j] > key[best] + 1e-12) | ((np.abs(key[j] - key[best]) <= 1e-12) & nearer))
        best = np.where(take, j, best)
    return vals[best]


def _smooth(values: np.ndarray, s: np.ndarray, half: float, closed: bool) -> np.ndarray:
    """Moving average of rows of `values` over arc length s within +-half (wrapping on a loop)."""
    if len(values) < 3 or half <= 0:
        return values
    total = s[-1]
    if closed and total > 0:  # first and last points are the same: average across the seam
        vals = np.vstack([values[:-1]] * 3)
        ss = np.concatenate([s[:-1] - total, s[:-1], s[:-1] + total])
    else:
        vals, ss = values, s
    csum = np.vstack([np.zeros(values.shape[1]), np.cumsum(vals, axis=0)])
    lo = np.searchsorted(ss, s - half, "left")
    hi = np.searchsorted(ss, s + half, "right")
    return (csum[hi] - csum[lo]) / np.maximum(hi - lo, 1)[:, None]


@dataclass
class BeadFlag:
    bead: Bead
    layer: int
    code: str
    message: str


def _support(beads: list[Bead], w: float) -> list:
    """What a layer's beads give the next one to weld onto: their footprint, closed by half a bead
    width, so the small gaps between neighbouring beads (and between infill and perimeter) count
    as bridged; open space wider than a bead stays open."""
    if not beads:
        return []
    return _offset(_offset(_bool(_cover(beads, w), None, pyclipper.CT_UNION), w / 2), -w / 2)


def _overhang_zone(region: list, below_region: list, w: float) -> list:
    """Where the model itself reaches out beyond its section one layer down (by more than the
    placement tolerance): the only places a bead can overhang. Elsewhere a bead that differs from
    the one below (thin-wall beads, alternating infill) is a bead-plan matter, which
    SLICE_NOT_DEPOSITED / SLICE_THIN_WALL report; tilting the torch would not help there."""
    return _offset(_offset(_bool(region, _offset(below_region, CANT_TOLERANCE * w), pyclipper.CT_DIFFERENCE),
                           -SLIVER_MM / 2), SLIVER_MM / 2)


@dataclass(frozen=True)
class _Measure:
    """Stands in for [deposition] when it is unknown or tilt is off: no tilt, no limits, no flags."""

    max_tilt_deg: float = 0.0
    lead_lag_deg: float = 0.0
    overhang_limit_deg: dict = field(default_factory=lambda: {p: 90.0 for p in ("flat", "horizontal", "vertical_up",
                                                                                "overhead")})
    status: Any = None  # falsy: the limits are not real, Bead.limit stays None


_MEASURE_ONLY = _Measure()


def _target_tilt(alpha: np.ndarray, dep) -> np.ndarray:
    """Torch tilt (deg) aimed for at overhang alpha. The vertical torch first: up to the flat
    position's limit it welds the overhang as it is (gravity-aligned GMAW manages about 25 deg on a
    KR6 cell, Penney & Hamel, SFF 2019), so it stays vertical. Past that limit it tilts along the
    growth direction, at most max_tilt_deg, and at least into the horizontal posture
    (FLAT_BELOW_DEG + 1, if max_tilt allows), so the horizontal limit applies; tilting a degree or
    two less would leave the bead in the flat position, judged by the flat limit."""
    lim = dep.overhang_limit_deg
    past_flat = alpha > lim["flat"]
    tilt = np.where(past_flat, np.minimum(alpha, dep.max_tilt_deg), 0.0)
    return np.where(past_flat & (tilt < FLAT_BELOW_DEG + 1.0), min(FLAT_BELOW_DEG + 1.0, dep.max_tilt_deg), tilt)


def _side_directions(pts: np.ndarray, out_dir: np.ndarray, closed: bool, w: float) -> tuple[np.ndarray, np.ndarray | None]:
    """The direction a wall bead leans out over its overhang: across the bead's path (its tangent
    smoothed over +-w along the bead), on the side the nearest-edge directions `out_dir` point to
    taken over the whole bead. The nearest point of the jagged support edge jumps from point to
    point; the path turns only as much as the part does (a circle of radius r: 1/r rad per mm).
    Zero where out_dir is zero (nothing overhangs there); out_dir where the path has no direction.
    Also returns the side per point (+1 / -1 of the across-path direction, 0 where nothing
    overhangs), or None where the path has no direction somewhere."""
    seg = np.diff(pts, axis=0)
    if not len(seg) or not np.abs(out_dir).any():
        return out_dir, None
    unit = seg / np.maximum(np.hypot(seg[:, 0], seg[:, 1]), 1e-12)[:, None]
    tang = np.zeros_like(pts)
    tang[:-1] += unit
    tang[1:] += unit
    if closed:  # the first and last point are the same: both see the segments on either side
        tang[0] += unit[-1]
        tang[-1] += unit[0]
    s = np.concatenate([[0.0], np.cumsum(np.hypot(seg[:, 0], seg[:, 1]))])
    tang = _smooth(tang, s, w, closed)
    size = np.hypot(tang[:, 0], tang[:, 1])
    perp = np.column_stack([-tang[:, 1], tang[:, 0]]) / np.maximum(size, 1e-12)[:, None]
    # Which side of the path: the side the nearest-edge directions point to near each point (their
    # part across the path, averaged over +-w, so one jagged edge point does not flip it). Not one
    # side for the whole bead: the single bead of a thin wall that leans (a leaning tube) overhangs
    # on its left along one half and on its right along the other, and one side for all of it
    # leaned the torch into the wall on half the loop.
    has = np.abs(out_dir).sum(axis=1) > 0
    across = _smooth((perp * out_dir).sum(axis=1)[:, None], s, w, closed)[:, 0]
    whole = 1.0 if (perp * out_dir).sum() >= 0 else -1.0
    side = np.where(np.abs(across) > 1e-9, np.sign(across), whole)
    return (np.where((has & (size > 1e-6))[:, None], side[:, None] * perp, out_dir),
            np.where(has, side, 0.0) if (size > 1e-6).all() else None)


# Every other tilted closed loop runs the other way (_orient_layer). A torch tilted outward all round
# a loop turns once about the vertical per lap; laps all one way wind the wrist (A6) up by a turn
# per loop, past its limits within a few loops (the 30 deg cone: A6 out after two layers). Back and
# forth unwinds it. Loops the torch welds vertical are left as they are: nothing winds there.
ALTERNATE_TILTED_LOOPS = True


def _orient_layer(beads: list[Bead], below: list, zone: list | None, layer: int, st: SliceSettings, dep,
                  flags: list[BeadFlag], laps: list[int] | None = None) -> None:
    """Tool axis per bead point for one layer (beads in welding order), and a flag for every
    bead deposited beyond the [deposition] overhang limit of its weld position.

    The support of a bead point is material already deposited: the footprint of the layer
    below's beads (`below`) and the beads welded earlier in this layer. Overhang alpha is the
    growth direction from vertical: atan(cantilever / layer height), the cantilever being how
    far the bead centre lies outward of the support's edge (0 on a vertical wall); 90 deg when
    the bead only touches the side of an earlier bead of this layer; NaN when it touches
    nothing. Only points whose bead reaches into `zone` (_overhang_zone; None on the first
    layer) can overhang at all. A wall bead's torch tilts across its path towards the open side
    (_side_directions) by min(alpha, max_tilt_deg), ramped in over two bead widths before the overhang; an infill bead's stays
    vertical (it is measured and flagged all the same); lead/lag then turns it along the travel.
    Tilting does not remove gravity: alpha is checked against the limit of the weld position
    the torch ends up in. laps: tilted closed loops so far (ALTERNATE_TILTED_LOOPS), counted on."""
    w, h = st.bead_width_mm, st.layer_height_mm
    max_tilt, lead = dep.max_tilt_deg, math.radians(dep.lead_lag_deg)
    below_edges = _edges(below)
    zone_edges = _edges(zone) if zone else None
    side_paths: list = []
    for bead in beads:
        # The bead's path simplified as the G-code of a vertical-torch bead is (offsets leave points
        # hundredths of a mm apart); the tilt then adds points where the tool axis turns.
        pts, vertex = _resample(_simplify(bead.pts, SIMPLIFY_MM), ORIENT_SAMPLE_MM)
        n = len(pts)
        alpha = np.zeros(n)
        out_dir = np.zeros((n, 2))
        side: np.ndarray | None = None  # which side of the path each point leans to (_side_directions)
        if zone_edges is not None:
            dz, _ = _signed_distance(pts, zone_edges)
            reaches = dz < w / 2  # the bead's footprint reaches into the model's overhang
        else:
            reaches = np.zeros(n, dtype=bool)
        if reaches.any():
            d, near = _signed_distance(pts, below_edges)
            cant = d + w / 2
            cant = np.where(cant > CANT_TOLERANCE * w, cant, 0.0)
            off = pts - near
            length = np.maximum(np.hypot(off[:, 0], off[:, 1]), 1e-9)[:, None]
            out_dir = np.where(d[:, None] >= 0, off / length, -off / length)
            alpha = np.where(reaches, np.degrees(np.arctan2(np.maximum(cant, 0.0), h)), 0.0)
            hanging = reaches & (cant >= w)  # no overlap with the layer below
            if hanging.any():
                alpha[hanging] = np.nan
                if side_paths:
                    ds, ns = _signed_distance(pts[hanging], _edges(_bool(side_paths, None, pyclipper.CT_UNION)))
                    touch = ds < w / 2
                    idx = np.flatnonzero(hanging)[touch]
                    alpha[idx] = 90.0
                    so = pts[idx] - ns[touch]
                    out_dir[idx] = so / np.maximum(np.hypot(so[:, 0], so[:, 1]), 1e-9)[:, None]
            out_dir, side = _side_directions(pts, out_dir, bead.closed, w)
        target = np.radians(_target_tilt(np.nan_to_num(alpha, nan=90.0), dep))
        if bead.kind in ("infill", "dot"):
            # Infill rows are welded onto the layer below; only walls (perimeters, thin walls, the
            # rings that close a roof) lean out over open space. Tilting a row towards its nearest
            # edge swung the torch round within millimetres. The overhang is still measured and
            # judged against the vertical torch's limit (_flag).
            target = np.zeros(n)
        axes = np.column_stack([np.sin(target)[:, None] * out_dir, np.cos(target)])
        seg = np.diff(pts, axis=0)
        s = np.concatenate([[0.0], np.cumsum(np.hypot(seg[:, 0], seg[:, 1]))])
        # The torch turns in gradually: it starts tilting two bead widths before the overhang does
        # and is at the full tilt where the overhang starts. Each point first takes the most tilted
        # axis within one bead width of it, then the average over one bead width either side: a
        # straight ramp with no step, and no point less tilted than it needs (the tilt is still
        # the larger of the average's and the point's own, for where the direction turns within
        # the window). Averaging the axes alone ramped up to half the tilt and then stepped to
        # the full one at the edge of the overhang: 20 deg and more between two points 2 mm
        # apart, hundreds of times a part (measured on the corpus, 2026-11-10).
        smooth = _smooth(_most_tilted(axes, target, s, w, bead.closed), s, w, bead.closed)
        horiz = np.hypot(smooth[:, 0], smooth[:, 1])
        direction = np.where(horiz[:, None] > 1e-9, smooth[:, :2] / np.maximum(horiz, 1e-12)[:, None], out_dir)
        tilt = np.maximum(np.arctan2(horiz, smooth[:, 2]), target)
        if side is not None and (side > 0).any() and (side < 0).any():
            # The open side changes along this bead (a thin wall whose contour crosses the one
            # below: it leans out on one side, then on the other). There the torch has to pass
            # through vertical: full tilt on both sides of the change flipped it by up to 90 deg
            # between two points. The tilt as a signed amount across the path, ramped the same
            # way, passes through zero where the side changes and keeps its value elsewhere; the
            # torch never tilts more than that.
            signed = target * side
            signed = _smooth(_most_tilted(signed[:, None], target, s, w, bead.closed), s, w, bead.closed)[:, 0]
            tilt = np.minimum(tilt, np.abs(signed))
        axes = np.column_stack([np.sin(tilt)[:, None] * direction, np.cos(tilt)])
        if laps is not None and ALTERNATE_TILTED_LOOPS and bead.closed and math.degrees(float(tilt.max())) >= TILT_MIN_DEG:
            if laps[0] % 2:  # the other way round, from the same start (a loop repeats it at the end)
                pts, vertex, alpha, axes = pts[::-1], vertex[::-1], alpha[::-1], axes[::-1]
                seg = np.diff(pts, axis=0)
            laps[0] += 1
        if lead:
            # The travel direction at each point. A point's axis is where the torch is at the END of
            # the move that arrives there, and the controller turns it evenly along the move: so
            # a point between two moves gets the direction half way between them (on a curve, the
            # tangent; at a corner, the torch turns through it), not the direction of the move
            # that leaves it (with that, every move ended leaning along the next one: across the
            # travel at a square corner).
            unit = seg / np.maximum(np.hypot(*seg.T), 1e-12)[:, None] if len(seg) else np.array([[1.0, 0.0]])
            tang = np.zeros((n, 3))
            tang[0, :2], tang[-1, :2] = unit[0], unit[-1]
            if n > 2:
                both = unit[:-1] + unit[1:]
                back = np.hypot(*both.T) < 1e-6  # straight back on itself: the way it leaves
                tang[1:-1, :2] = np.where(back[:, None], unit[1:], both)
            tang /= np.maximum(np.linalg.norm(tang, axis=1), 1e-12)[:, None]
            axes /= np.maximum(np.linalg.norm(axes, axis=1), 1e-12)[:, None]
            perp = tang - (tang * axes).sum(axis=1)[:, None] * axes
            perp /= np.maximum(np.linalg.norm(perp, axis=1), 1e-12)[:, None]
            axes = math.cos(lead) * axes - math.sin(lead) * perp  # push: the wire leans ahead
        axes /= np.maximum(np.linalg.norm(axes, axis=1), 1e-12)[:, None]
        final_tilt = np.degrees(np.arccos(np.clip(axes[:, 2], -1.0, 1.0)))
        _flag(bead, layer, alpha, final_tilt, dep, flags)
        side_paths += _cover([bead], w)
        limit = np.array([dep.overhang_limit_deg[weld_position(t)] for t in final_tilt]) if dep.status else None
        bead.alpha = alpha[vertex]
        bead.limit = None if limit is None else limit[vertex]
        if final_tilt.max() < TILT_MIN_DEG and not lead:
            continue  # the vertical torch: the bead is written as before
        keep = vertex.copy()
        last = 0
        for i in range(1, n):
            if keep[i] or math.degrees(math.acos(min(1.0, float(axes[i] @ axes[last])))) >= ORIENT_KEEP_DEG:
                keep[i], last = True, i
        bead.pts, bead.axes, bead.alpha = pts[keep], axes[keep], alpha[keep]
        bead.limit = None if limit is None else limit[keep]


def _flag(bead: Bead, layer: int, alpha: np.ndarray, tilt: np.ndarray, dep, flags: list[BeadFlag]) -> None:
    lim = dep.overhang_limit_deg
    loose = np.isnan(alpha)
    if loose.any():
        flags.append(BeadFlag(bead, layer, "SLICE_NO_SUPPORT",
                              f"about {int(loose.sum()) * ORIENT_SAMPLE_MM:.0f} mm of this bead touch nothing already "
                              "deposited (no layer below, no earlier bead beside it): there is nothing to weld onto. It "
                              "needs support, another build direction or a positioner"))
    pos = [weld_position(t) for t in tilt]
    excess = [(a - lim[p], a, p, t) for a, p, t in zip(alpha, pos, tilt) if not math.isnan(a) and a > lim[p]]
    if excess:
        _, a, p, t = max(excess)
        name = p.replace("_", "-")
        flags.append(BeadFlag(bead, layer, "SLICE_BEAD_OVERHANG",
                              f"deposits up to {a:.0f} deg from vertical in the {name} position (torch tilted {t:.0f} "
                              f"deg), beyond the [deposition] limit of {lim[p]:g} deg for {name}, over about "
                              f"{len(excess) * ORIENT_SAMPLE_MM:.0f} mm. Tilting the torch does not remove gravity: this "
                              "needs support, another build direction or a positioner that keeps the pool flat"))


def slice_plate(plate: Plate, deposition=None) -> tuple[list[Layer], list[Finding | BeadFlag], dict[str, Any]]:
    """Layers of beads. deposition: the config's [deposition] (config.Deposition) when usable and
    the settings' tilt_torch is on: the torch then tilts into overhangs (_orient_layer), islands
    that close over open space are filled with inward rings, and every bead beyond its weld
    position's overhang limit is flagged (BeadFlag) instead of the per-layer SLICE_OVERHANG area."""
    st = plate.settings
    st.validate()
    if not plate.parts:
        raise SliceError("the plate is empty")
    placed = [(p, p.placed()) for p in plate.parts]
    fz_ranges = {}
    for part, v in placed:
        fz = v[:, 2][part.mesh.faces]
        fz_ranges[part.id] = (fz.min(axis=1), fz.max(axis=1))
    height = max(float(v[:, 2].max()) for _, v in placed)
    h = st.layer_height_mm
    n_layers = max(1, int(round(height / h)))
    if n_layers > MAX_LAYERS:
        raise SliceError(f"{n_layers} layers of {h:g} mm; the limit is {MAX_LAYERS}")
    findings: list[Finding | BeadFlag] = []
    layers: list[Layer] = []
    prev: dict[str, list] = {}
    welded: set[str] = set()  # parts with a bead so far
    reach = h * math.tan(math.radians(st.max_overhang_deg))
    tilting = deposition is not None and st.tilt_torch
    w = st.bead_width_mm
    progress.phase("slice", "Slicing layers", n_layers)
    for i in range(n_layers):
        progress.advance(i)
        z_cut = (i + 0.5) * h
        beads: list[Bead] = []
        layer_region: list = []
        for part, v in placed:
            loops, broken, gap = section(v, part.mesh.faces, z_cut, fz_ranges[part.id])
            if broken:
                findings.append(Finding("SLICE_OPEN_SECTION", Severity.WARNING, i, part.name, gap,
                                        "Layers {layers}: the mesh has holes there. The open outlines of the section "
                                        "were closed straight across, over gaps of up to {value:.1f} mm: check these "
                                        "layers in the preview, or repair the model"))
            region_paths = _bool([_to_int(lp) for lp in loops], None, pyclipper.CT_UNION)
            islands = _islands(region_paths)
            below = prev.get(part.id)
            if below is not None and region_paths and not tilting:
                over = _unsupported_mm2(region_paths, below, reach)
                if over > 0.25 * st.bead_width_mm ** 2:
                    findings.append(Finding("SLICE_OVERHANG", Severity.WARNING, i, part.name, over,
                                            f"Layers {{layers}}: up to {{value:.0f}} mm2 overhangs the layer below by "
                                            f"more than {st.max_overhang_deg:g} deg; there is nothing to weld onto"))
            prev[part.id] = region_paths
            layer_region += region_paths
            rings = None
            if tilting and below is not None:
                # The model reaches out over open space more than a bead width beyond its section
                # below (a roof, a bridge): a leaning perimeter cannot get there, so the island
                # closes inward ring by ring. (Infill switched off leaves no such space: the model
                # has material below there.)
                grown = _offset(below, w)
                rings = [_open_area(_bool(isl, grown, pyclipper.CT_DIFFERENCE)) > 0.25 * w * w for isl in islands]
            mine = _plan_layer(islands, st, i, part.name, findings, rings, started=part.id in welded)
            if mine:
                welded.add(part.id)
            for b in mine:
                b.part = part.name
            beads += mine
        layers.append(Layer(i, (i + 1) * h, beads, layer_region))
    # A layer without a single bead under layers that have some: what comes next is welded
    # above the last deposit, over a gap.
    last = max((L.index for L in layers if L.beads), default=-1)
    run = 0
    for L in layers[:last + 1]:
        run = 0 if L.beads else run + 1
        if run:
            findings.append(Finding("SLICE_EMPTY_LAYER", Severity.WARNING, L.index, "", run * h,
                                    "Layers {layers}: no bead at all, with more of the part above: the next beads "
                                    "are welded up to {value:g} mm above the last deposit"))
    _order(layers)
    # The overhang of every bead point is measured either way (the viewer's heat map); the torch
    # tilts and beads are flagged only with a usable [deposition] and tilt_torch on.
    measure = deposition if tilting else _MEASURE_ONLY
    below_cover: list = []
    laps = [0]
    progress.phase("slice", "Tilting the torch into overhangs" if tilting else "Measuring overhangs", len(layers))
    for k, L in enumerate(layers):
        progress.advance(k)
        zone = _overhang_zone(L.region, layers[k - 1].region, w) if k else None
        _orient_layer(L.beads, below_cover, zone, L.index, st, measure, findings if tilting else [], laps)  # type: ignore[arg-type]
        below_cover = _support(L.beads, w)
    tilted = [b for L in layers for b in L.beads if b.axes is not None]
    stats = {"layers": n_layers, "height_mm": height, "printed_height_mm": n_layers * h,
             "beads": sum(len(L.beads) for L in layers),
             "weld_length_mm": sum(_length(b.pts) for L in layers for b in L.beads),
             # "tilt": the torch follows overhangs per [deposition]; "vertical": constant torch
             "torch": "tilt" if tilting else "vertical",
             "tilted_beads": len(tilted),
             "max_tilt_deg": round(max((float(np.degrees(np.arccos(np.clip(b.axes[:, 2], -1, 1))).max())
                                        for b in tilted), default=0.0), 2),
             "flagged_beads": len({id(f.bead) for f in findings if isinstance(f, BeadFlag)})}
    if abs(n_layers * h - height) > 0.25 * h:
        findings.append(Finding("SLICE_HEIGHT", Severity.INFO, n_layers - 1, "", n_layers * h,
                                f"The model is {height:.2f} mm tall; {n_layers} layers of {h:g} mm build "
                                "{value:.2f} mm" + " (layers {layers})"))
    return layers, findings, stats


def _unsupported_mm2(region, below, reach_mm: float) -> float:
    """Area of `region` further than reach_mm outside `below` (the layer under it): what
    SLICE_OVERHANG reports. Slivers thinner than SLIVER_MM don't count."""
    return _open_area(_bool(region, _offset(below, reach_mm), pyclipper.CT_DIFFERENCE))


# --- orientation suggestion ---------------------------------------------------------------

SUGGEST_TURNS_DEG = (0.0, 45.0, 90.0, 135.0)
# Scoring the six up axes is one overhang_profile each, independent: above this much work (faces
# x layers, summed over the axes) they run in six processes. Measured 2026-10-25 (21-part corpus
# and the reference parts, mock bead): serial scoring costs 36-47 ns per face-layer on big meshes
# (vase 285M: 10.3 s, Stanford bunny 29M: 1.2 s, armadillo 39M: 1.8 s), and starting six spawned
# workers that import the slicer costs 2.0-2.6 s. Parallel saves about 5/6 of the serial time, so
# it wins above 2.6 s / (5/6 x 40 ns) = 78M. Every corpus part but the vase stays serial.
SUGGEST_PARALLEL_ABOVE = 80_000_000


def overhang_profile(v: np.ndarray, f: np.ndarray, st: SliceSettings) -> list[float]:
    """Unsupported area per layer (mm2) of placed vertices v (bottom at Z 0), measured as
    slice_plate measures it; layers under the SLICE_OVERHANG threshold count as 0. The first
    layer sits on the table and is supported."""
    h = st.layer_height_mm
    n = max(1, int(round(float(v[:, 2].max()) / h)))
    if n > MAX_LAYERS:
        raise SliceError(f"{n} layers of {h:g} mm; the limit is {MAX_LAYERS}")
    reach = h * math.tan(math.radians(st.max_overhang_deg))
    floor = 0.25 * st.bead_width_mm ** 2
    out: list[float] = []
    below = None
    fz = v[:, 2][f]
    fz_range = (fz.min(axis=1), fz.max(axis=1))
    for i in range(n):
        loops, _, _ = section(v, f, (i + 0.5) * h, fz_range)
        region = _bool([_to_int(lp) for lp in loops], None, pyclipper.CT_UNION)
        over = _unsupported_mm2(region, below, reach) if below is not None and region else 0.0
        out.append(over if over > floor else 0.0)
        below = region
    return out


def _profile_or_error(v: np.ndarray, f: np.ndarray, st: SliceSettings) -> tuple[list[float], float] | str:
    """overhang_profile and the first layer's section area (mm2), or the SliceError's message
    (also runs in a worker process)."""
    try:
        loops, _, _ = section(v, f, 0.5 * st.layer_height_mm)
        return overhang_profile(v, f, st), _area_mm2(_bool([_to_int(lp) for lp in loops], None, pyclipper.CT_UNION))
    except SliceError as exc:
        return str(exc)


def suggest_orientation(part: Part, st: SliceSettings,
                        volume: tuple[tuple[float, ...], tuple[float, ...]] | None = None) -> list[dict[str, Any]]:
    """Every up axis x SUGGEST_TURNS_DEG for `part`, best first. Nothing is applied here.

    Score: unsupported area summed over all layers (what SLICE_OVERHANG flags), then the
    worst layer, then height (fewer layers). With planar layers and a vertical build
    direction a turn about the vertical cannot change any overhang; turns only decide
    whether the footprint fits `volume` ((min xyz, max xyz) in the G-code frame: the
    [limits] work volume) and break ties (the part's current turn, then the smaller
    footprint). A candidate that does not fit ranks below every one that does, and so does one
    whose first layer is too small for any bead (under 0.25 x bead width^2, the slicer's
    threshold for a feature it cannot weld): a part standing on a tip has nothing to start on,
    however little it overhangs above."""
    st.validate()
    out: list[dict[str, Any]] = []
    placed = {up: replace(part, up=up, rotate_deg=0.0).placed() for up in UP_AXES}
    faces = part.mesh.faces
    work = len(faces) * sum(max(1, round(float(v[:, 2].max()) / st.layer_height_mm)) for v in placed.values())
    if work > SUGGEST_PARALLEL_ABOVE:
        with ProcessPoolExecutor(len(UP_AXES), mp_context=multiprocessing.get_context("spawn")) as ex:
            profiles = dict(zip(UP_AXES, ex.map(_profile_or_error, placed.values(), [faces] * len(UP_AXES),
                                                [st] * len(UP_AXES))))
    else:
        profiles = {up: _profile_or_error(v, faces, st) for up, v in placed.items()}
    for up in UP_AXES:
        height = float(placed[up][:, 2].max())
        prof = profiles[up]
        if isinstance(prof, str):
            out.append({"up": up, "rotate_deg": 0.0, "error": prof, "height_mm": round(height, 3)})
            continue
        prof, base = prof
        total, worst = float(sum(prof)), float(max(prof))
        flagged = [i + 1 for i, a in enumerate(prof) if a > 0]
        mine = part.rotate_deg % 360.0
        turns = SUGGEST_TURNS_DEG if up != part.up or mine in SUGGEST_TURNS_DEG else (*SUGGEST_TURNS_DEG, mine)
        for turn in turns:
            x0, y0, x1, y1, _ = replace(part, up=up, rotate_deg=turn).footprint()
            fits = None
            if volume is not None:
                lo, hi = volume
                fits = bool(lo[0] <= x0 and x1 <= hi[0] and lo[1] <= y0 and y1 <= hi[1] and height <= hi[2])
            out.append({
                "up": up, "rotate_deg": turn, "unsupported_mm2": round(total, 1), "worst_layer_mm2": round(worst, 1),
                "overhang_layers": len(flagged), "first_overhang_layer": flagged[0] if flagged else None,
                "height_mm": round(height, 3), "layers": len(prof),
                "footprint_mm": [round(x1 - x0, 1), round(y1 - y0, 1)], "fits": fits,
                "first_layer_mm2": round(base, 1), "starts": bool(base >= 0.25 * st.bead_width_mm ** 2),
                "current": up == part.up and turn == mine,
            })

    def key(c: dict[str, Any]):
        if "error" in c:
            return (2, 1, math.inf, math.inf, math.inf, 1, math.inf)
        return (0 if c["fits"] is not False else 1, 0 if c["starts"] else 1, round(c["unsupported_mm2"]), round(c["worst_layer_mm2"]),
                round(c["height_mm"], 1), 0 if c["current"] else 1, c["footprint_mm"][0] * c["footprint_mm"][1])

    out.sort(key=key)
    for rank, c in enumerate(out, start=1):
        c["rank"] = rank
    return out


def _order(layers: list[Layer]) -> None:
    """Nearest-neighbour bead order in each layer, starting where the last layer ended.
    Within an island the perimeters come first (they are listed first). Closed loops run
    counter-clockwise; tilted ones alternate later (ALTERNATE_TILTED_LOOPS)."""
    pos = np.zeros(2)
    for L in layers:
        todo = list(L.beads)
        out: list[Bead] = []
        while todo:
            best_i, best_d, best_rev = 0, math.inf, False
            for i, b in enumerate(todo):
                d = float(((b.pts[0] - pos) ** 2).sum())
                if d < best_d:
                    best_i, best_d, best_rev = i, d, False
                if not b.closed:
                    d2 = float(((b.pts[-1] - pos) ** 2).sum())
                    if d2 < best_d:
                        best_i, best_d, best_rev = i, d2, True
                if b.kind not in ("infill", "dot"):
                    break  # perimeters keep their place ahead of what follows them
            b = todo.pop(best_i)
            if best_rev:
                b = replace(b, pts=b.pts[::-1])
            out.append(b)
            pos = b.pts[-1]
        L.beads = out


# --- G-code ----------------------------------------------------------------------------------


def _n(v: float) -> str:
    s = f"{v:.3f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def _ascii(text: str) -> str:
    return re.sub(r"[^\x20-\x7e]", "?", text)


def _axis_words(axis: np.ndarray) -> str:
    """TX TY TZ for a unit tool axis, 4 decimals (well inside the 0.001 unit-length tolerance)."""
    return " ".join(f"T{k}{_n4(v)}" for k, v in zip("XYZ", axis))


def _n4(v: float) -> str:
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


VERTICAL = np.array([0.0, 0.0, 1.0])


def to_gcode(plate: Plate, layers: list[Layer], stats: dict[str, Any]) -> tuple[str, dict[int, int], dict[int, int]]:
    """G-code text, {layer index: 1-based line of its comment} and {id(bead): line of its M100}.

    A tilted bead (Bead.axes) writes the tool axis (TX TY TZ, Soo's dialect: docs/ARCHITECTURE.md)
    on its travel move and wherever it turns; the turn about it (TR) is left free for the robot
    side to choose. Once any axis was written, beads with the vertical torch write TX0 TY0 TZ1.
    Without tilted beads the G-code has no orientation words at all, as before."""
    st = plate.settings
    lines = ["; Soo slicer: G-code made from CAD by Soo, NOT NX output. Example bead settings, not a qualified",
             "; weld procedure: check layer height, bead width, step-over and speed with the weld procedure.",
             *[f"; part {p.id}: {_ascii(p.name)} sha256 {p.sha256[:16]} up {p.up} turn {_n(p.rotate_deg)} deg"
               f" at X{_n(p.x_mm)} Y{_n(p.y_mm)}" for p in plate.parts],
             f"; {stats['layers']} layers x {_n(st.layer_height_mm)} mm, bead {_n(st.bead_width_mm)} mm, step-over"
             f" {_n(st.step_over_mm)} mm, {st.perimeters} perimeter(s), infill {'on' if st.infill else 'off'},"
             f" weld F{_n(st.weld_feed_mm_min)} mm/min",
             *([f"; torch tilted into overhangs on {stats['tilted_beads']} bead(s), up to {_n(stats['max_tilt_deg'])}"
                " deg: TX TY TZ = tool axis (work frame, wire tip up the torch), turn about it free"]
               if stats.get("tilted_beads") else []),
             "G21", "G90", "G17"]
    layer_line: dict[int, int] = {}
    bead_line: dict[int, int] = {}
    over: dict[str, list] = {"lines": [], "alpha_deg": [], "limit_deg": []}
    z_top = 0.0
    started = False
    written: str | None = None  # the tool axis words in force (modal), None before any
    f_weld = _n(st.weld_feed_mm_min)

    def axis(words: str | None) -> str:
        nonlocal written
        if words is None or words == written:
            return ""
        written = words
        return " " + words

    for L in layers:
        layer_line[L.index] = len(lines) + 1
        lines.append(f"; layer {L.index + 1} of {len(layers)}, Z {_n(L.z)} mm, {len(L.beads)} bead(s)")
        for b in L.beads:
            if b.axes is None:
                keep = _simplify_keep(b.pts, SIMPLIFY_MM)
                pts = b.pts[keep]
                words: list[str | None] = [None if written is None else _axis_words(VERTICAL)] * len(pts)
            else:  # already thinned where the axis allows (_orient_layer); simplifying would drop turns
                keep = np.ones(len(b.pts), dtype=bool)
                pts, words = b.pts, [_axis_words(a) for a in b.axes]
            alpha = b.alpha[keep] if b.alpha is not None and len(b.alpha) == len(keep) else None
            limit = b.limit[keep] if b.limit is not None and len(b.limit) == len(keep) else None
            x, y = pts[0]
            prev = (_n(x), _n(y))
            moves: list[tuple[str, str | None]] = []
            point_of: list[int] = []
            for k, ((px, py), wd) in enumerate(zip(pts[1:], words[1:]), start=1):
                cur = (_n(px), _n(py))
                if cur != prev:
                    moves.append((f"G1 X{cur[0]} Y{cur[1]}" + ("" if moves else f" F{f_weld}"), wd))
                    point_of.append(k)
                    prev = cur
            if not moves:  # shorter than the 0.001 mm the G-code is written to: nothing to weld
                continue
            safe = max(z_top, L.z) + LIFT_MM
            start = axis(words[0])
            if started:  # lift with the old orientation, turn the torch on the way to the next bead
                lines += [f"G0 Z{_n(safe)}", f"G0 X{_n(x)} Y{_n(y)}{start}"]
            else:
                lines.append(f"G0 X{_n(x)} Y{_n(y)} Z{_n(safe)}{start}")
                started = True
            lines += [f"G1 Z{_n(L.z)} F{_n(DESCENT_F)}", "M100"]
            bead_line[id(b)] = len(lines)
            if alpha is not None:  # the overhang at the end point of each weld move (NaN: nothing below)
                for j, k in enumerate(point_of):
                    over["lines"].append(len(lines) + 1 + j)
                    a = float(alpha[k])
                    over["alpha_deg"].append(None if math.isnan(a) else round(a, 1))
                    over["limit_deg"].append(None if limit is None else float(limit[k]))
            lines += [mv + axis(wd) for mv, wd in moves]
            lines.append("M101")
            z_top = max(z_top, L.z)
    lines += [f"G0 Z{_n(z_top + END_LIFT_MM)}", "M30"]
    stats["overhang"] = over
    return "\n".join(lines) + "\n", layer_line, bead_line


def diagnostics(findings: list[Finding | BeadFlag], layer_line: dict[int, int], text_lines: list[str],
                mesh_notes: list[tuple[str, str]], bead_line: dict[int, int] | None = None) -> list[Diagnostic]:
    """One diagnostic per problem, part and run of nearby layers (gaps of up to RUN_GAP
    layers are bridged), pointing at the run's first layer in the G-code; and one per flagged
    bead (BeadFlag), pointing at its M100 line (the first MAX_BEAD_FLAGS of each kind, then a
    count of the rest)."""
    out: list[Diagnostic] = []
    for part, note in mesh_notes:
        out.append(Diagnostic(Severity.WARNING if " not " in note else Severity.INFO, "SLICE_MODEL", f"{part}: {note}"))
    counts: dict[str, int] = {}
    for f in findings:
        if not isinstance(f, BeadFlag):
            continue
        counts[f.code] = counts.get(f.code, 0) + 1
        if counts[f.code] > MAX_BEAD_FLAGS:
            continue
        line = (bead_line or {}).get(id(f.bead))
        src = SourceRef(line, text_lines[line - 1]) if line else None
        where = f"layer {f.layer + 1}, {f.bead.kind} bead"
        out.append(Diagnostic(Severity.WARNING, f.code, f"{f.bead.part}: {where}: {f.message}" if f.bead.part
                              else f"{where}: {f.message}", src))
    for code, n in counts.items():
        if n > MAX_BEAD_FLAGS:
            out.append(Diagnostic(Severity.WARNING, code, f"{n - MAX_BEAD_FLAGS} more bead(s) flagged {code}, not listed"))
    groups: dict[tuple[str, str, str, Severity], dict[int, float]] = {}
    for f in findings:
        if isinstance(f, BeadFlag):
            continue
        per_layer = groups.setdefault((f.code, f.part, f.message, f.severity), {})
        if f.layer not in per_layer:
            per_layer[f.layer] = f.value
        elif f.code in ("SLICE_THIN_WALL", "SLICE_DOT"):  # smallest: "down to"
            per_layer[f.layer] = min(per_layer[f.layer], f.value)
        elif f.code == "SLICE_ONE_BEAD_WALL":  # thickest: "up to"
            per_layer[f.layer] = max(per_layer[f.layer], f.value)
        else:  # areas: several islands of one layer add up
            per_layer[f.layer] += f.value
    for (code, part, message, severity), per_layer in groups.items():
        found = sorted(per_layer)
        runs = [[found[0]]]
        for k in found[1:]:
            if k - runs[-1][-1] <= RUN_GAP + 1:
                runs[-1].append(k)
            else:
                runs.append([k])
        for run in runs:
            a, b = run[0] + 1, run[-1] + 1
            layers = f"{a}" if a == b else f"{a}-{b}" if len(run) == b - a + 1 else f"{a}-{b} ({len(run)} of them)"
            values = [per_layer[k] for k in run]
            value = min(values) if code in ("SLICE_THIN_WALL", "SLICE_DOT") else max(values)
            line = layer_line.get(run[0])
            src = SourceRef(line, text_lines[line - 1]) if line else None
            msg = message.format(layers=layers, value=value)
            out.append(Diagnostic(severity, code, f"{part}: {msg}" if part else msg, src))
    return out


@dataclass
class SliceResult:
    name: str
    text: str
    diagnostics: list[Diagnostic]
    stats: dict[str, Any]
    # per welded G-code line: the overhang at its end point and the limit of its weld position
    # ({lines, alpha_deg, limit_deg}; limit_deg entries null without [deposition]): the heat map
    overhang: dict[str, list] = field(default_factory=dict)


def run(plate: Plate, deposition=None) -> SliceResult:
    """Slice and write G-code. deposition: the config's [deposition] when it is usable (see
    slice_plate); None slices with the vertical torch, as when it is unknown."""
    layers, findings, stats = slice_plate(plate, deposition)
    progress.phase("slice", "Writing the G-code")
    text, layer_line, bead_line = to_gcode(plate, layers, stats)
    notes = [(p.name, n) for p in plate.parts for n in p.mesh.notes]
    diags = diagnostics(findings, layer_line, text.split("\n"), notes, bead_line)
    if deposition is None and plate.settings.tilt_torch and any(d.code == "SLICE_OVERHANG" for d in diags):
        diags.append(Diagnostic(Severity.INFO, "SLICE_TILT_OFF", "the torch is not tilted into the overhangs: the "
                                "config's [deposition] (allowed torch tilt and overhang per weld position) is unknown"))
    elif deposition is not None and plate.settings.tilt_torch and stats["tilted_beads"]:
        label = "MOCK example values" if deposition.status.value == "mock" else "verified values"
        diags.append(Diagnostic(Severity.INFO, "SLICE_TILT", f"the torch tilts into overhangs on {stats['tilted_beads']} "
                                f"bead(s), up to {stats['max_tilt_deg']:g} deg from vertical ([deposition]: {label})"))
    overhang = stats.pop("overhang", {})
    return SliceResult(plate.program_name(), text, diags, stats, overhang)
