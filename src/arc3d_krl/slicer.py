"""CAD part -> planar WAAM layers -> G-code that the rest of Soo reads.

Soo's input is G-code. This module makes that G-code itself from a part model, so a STEP or
STL can be dropped into the app without a separate CAM / slicer program:

    model (STEP via gmsh/OpenCASCADE, or STL) -> triangle mesh -> placed on the table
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

STEP files are untrusted data. They are read by gmsh in a separate process with a time
limit, so a file that crashes or hangs OpenCASCADE cannot take the app with it.
"""

from __future__ import annotations

import hashlib
import math
import multiprocessing
import re
import struct
import tempfile
from collections import deque
from dataclasses import asdict, dataclass, field, fields, replace
from pathlib import Path
from typing import Any

import numpy as np
import pyclipper

from .diagnostics import Diagnostic, Severity, SourceRef

MODEL_SUFFIXES = (".step", ".stp", ".stl")
MAX_MODEL_BYTES = 200 * 1024 * 1024
MAX_TRIANGLES = 3_000_000
MAX_LAYERS = 2000
MAX_PARTS = 20
STEP_TIMEOUT_S = 180.0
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
    step_over_mm: float = 4.2  # centre-to-centre distance of neighbouring beads in one layer
    perimeters: int = 1
    infill: bool = True
    infill_angle_deg: float = 0.0  # raster direction of layer 1; it turns 90 deg every layer
    weld_feed_mm_min: float = 480.0
    max_overhang_deg: float = 30.0  # steeper overhangs than this from vertical are flagged
    seam_step_deg: float = 37.0  # loop starts move round the part by this much per layer

    @staticmethod
    def for_bead(width_mm: float, height_mm: float) -> SliceSettings:
        """Defaults that follow the config's [process] bead."""
        return SliceSettings(layer_height_mm=height_mm, bead_width_mm=width_mm, step_over_mm=round(0.7 * width_mm, 3))

    def updated(self, changes: dict[str, Any]) -> SliceSettings:
        names = {f.name: f for f in fields(self)}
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
        if not 0.2 * self.bead_width_mm <= self.step_over_mm <= self.bead_width_mm:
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
        return asdict(self)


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
    if suffix == ".stl":
        v, f = _read_stl(data)
        v, f = _weld(v, f)
        notes = ["STL files have no unit: read as mm"]
    else:
        if not data.lstrip()[:13].upper().startswith(b"ISO-10303-21"):
            raise SliceError(f"{name} is not a STEP file (it does not start with ISO-10303-21)")
        v, f = _mesh_step(data)
        notes = []
    if len(f) == 0:
        raise SliceError(f"{name}: no triangles; the model has no closed solid to slice")
    if len(f) > MAX_TRIANGLES:
        raise SliceError(f"{name}: {len(f):,} triangles; the limit is {MAX_TRIANGLES:,}")
    if not np.isfinite(v).all():
        raise SliceError(f"{name}: the model has coordinates that are not numbers")
    size = v.max(axis=0) - v.min(axis=0)
    if (size > 5000).any():
        raise SliceError(f"{name} is {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm; nothing over 5 m fits the cell"
                         " (an STL in inch or m would need scaling first)")
    f, bodies, more = _orient(v, f)
    return Mesh(v, f, bodies, tuple(notes + more))


def _read_stl(data: bytes) -> tuple[np.ndarray, np.ndarray]:
    if len(data) >= 84:
        (n,) = struct.unpack_from("<I", data, 80)
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                                count=n, offset=84)
            v = rec["v"].reshape(-1, 3).astype(np.float64)
            return v, np.arange(len(v), dtype=np.int64).reshape(-1, 3)
    try:
        text = data.decode("ascii")
    except UnicodeDecodeError:
        raise SliceError("not a valid STL: binary size does not match its triangle count, and it is not ASCII") from None
    nums = re.findall(r"^\s*vertex\s+(\S+)\s+(\S+)\s+(\S+)", text, re.MULTILINE)
    if not nums or len(nums) % 3:
        raise SliceError("not a valid STL: no 'vertex' lines, or not three per facet")
    try:
        v = np.array(nums, dtype=np.float64)
    except ValueError:
        raise SliceError("not a valid STL: a vertex coordinate is not a number") from None
    return v, np.arange(len(v), dtype=np.int64).reshape(-1, 3)


def _weld(v: np.ndarray, f: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Merge coincident vertices (STL stores each triangle's corners separately)."""
    key = np.round(v / 1e-4).astype(np.int64)
    order = np.lexsort((key[:, 2], key[:, 1], key[:, 0]))
    ks = key[order]
    new = np.r_[True, (ks[1:] != ks[:-1]).any(axis=1)]
    inv = np.empty(len(v), dtype=np.int64)
    inv[order] = np.cumsum(new) - 1
    first = order[new]
    f = inv[f]
    keep = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])
    return v[first], f[keep]


def _orient(v: np.ndarray, f: np.ndarray) -> tuple[np.ndarray, int, list[str]]:
    """Make every connected piece consistently and outwardly oriented. Returns the faces,
    the number of pieces and notes on anything not watertight."""
    m = len(f)
    notes: list[str] = []
    a = f.reshape(-1)
    b = f[:, [1, 2, 0]].reshape(-1)
    n = len(v)
    key = np.minimum(a, b) * n + np.maximum(a, b)
    face = np.repeat(np.arange(m), 3)
    forward = a < b
    order = np.argsort(key, kind="stable")
    ks = key[order]
    starts = np.flatnonzero(np.r_[True, ks[1:] != ks[:-1]])
    counts = np.diff(np.r_[starts, len(ks)])
    if (counts == 1).any():
        notes.append(f"the mesh is not closed: {int((counts == 1).sum())} edges have only one face; sections there"
                     " may be incomplete")
    if (counts > 2).any():
        notes.append(f"the mesh is not manifold: {int((counts > 2).sum())} edges are shared by more than two faces")
    pairs = starts[counts == 2]
    e1, e2 = order[pairs], order[pairs + 1]
    f1, f2 = face[e1], face[e2]
    same = forward[e1] == forward[e2]  # neighbours walk the shared edge the same way: one is flipped
    if not same.any():  # already consistent (nearly every STL): vectorised, no search needed
        comp, bodies = _components(m, f1, f2)
        return _outward(v, f, np.zeros(m, dtype=bool), comp, bodies), bodies, notes
    adj: list[list[tuple[int, bool]]] = [[] for _ in range(m)]
    for x, y, s in zip(f1.tolist(), f2.tolist(), same.tolist()):
        adj[x].append((y, s))
        adj[y].append((x, s))
    flip = np.zeros(m, dtype=bool)
    comp = np.full(m, -1, dtype=np.int64)
    conflicts = 0
    bodies = 0
    for seed in range(m):
        if comp[seed] >= 0:
            continue
        comp[seed] = bodies
        q = deque([seed])
        while q:
            x = q.popleft()
            for y, s in adj[x]:
                want = flip[x] ^ s
                if comp[y] < 0:
                    comp[y] = bodies
                    flip[y] = want
                    q.append(y)
                elif flip[y] != want:
                    conflicts += 1
        bodies += 1
    if conflicts:
        notes.append("the mesh is not orientable (inside and outside are mixed); sections may be wrong")
    return _outward(v, f, flip, comp, bodies), bodies, notes


def _components(m: int, a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, int]:
    """Connected pieces of m faces joined by the pairs (a[i], b[i]): union-find with numpy
    (hook the larger root onto the smaller, then compress paths), labels 0..pieces-1."""
    root = np.arange(m)
    while True:
        ra, rb = root[a], root[b]
        lo, hi = np.minimum(ra, rb), np.maximum(ra, rb)
        todo = lo != hi
        if not todo.any():
            break
        np.minimum.at(root, hi[todo], lo[todo])
        while True:
            nxt = root[root]
            if (nxt == root).all():
                break
            root = nxt
    labels, comp = np.unique(root, return_inverse=True)
    return comp.reshape(-1), len(labels)


def _outward(v: np.ndarray, f: np.ndarray, flip: np.ndarray, comp: np.ndarray, bodies: int) -> np.ndarray:
    """Apply `flip`, then turn every piece whose enclosed volume comes out negative inside out."""
    f = f.copy()
    f[flip] = f[flip][:, ::-1]
    p0, p1, p2 = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    vol = np.einsum("ij,ij->i", p0, np.cross(p1, p2)) / 6.0
    comp_vol = np.bincount(comp, weights=vol, minlength=bodies)
    inward = comp_vol[comp] < 0
    f[inward] = f[inward][:, ::-1]
    return f


def _step_worker(path: str, conn) -> None:  # runs in a child process
    try:
        import gmsh

        gmsh.initialize(readConfigFiles=False, interruptible=False)
        try:
            gmsh.option.setNumber("General.Terminal", 0)
            gmsh.option.setString("Geometry.OCCTargetUnit", "MM")
            gmsh.model.occ.importShapes(path)
            gmsh.model.occ.synchronize()
            solids = len(gmsh.model.getEntities(3))
            if solids == 0:
                conn.send(("error", "the STEP has no solid bodies (only surfaces or curves); Soo slices closed solids"))
                return
            # Coarse but faithful: a bead is millimetres wide, so ~0.1 mm chord error is plenty.
            for k, val in (("Mesh.MeshSizeFromCurvature", 12), ("Mesh.MeshSizeMin", 0.5), ("Mesh.MeshSizeMax", 10),
                           ("Mesh.MeshSizeExtendFromBoundary", 0), ("Mesh.MeshSizeFromPoints", 0),
                           ("Mesh.Algorithm", 6), ("General.NumThreads", 4)):
                gmsh.option.setNumber(k, val)
            gmsh.model.mesh.generate(2)
            tags, coords, _ = gmsh.model.mesh.getNodes()
            _, tri = gmsh.model.mesh.getElementsByType(2)
        finally:
            gmsh.finalize()
        index = np.zeros(int(tags.max()) + 1, dtype=np.int64)
        index[tags.astype(np.int64)] = np.arange(len(tags))
        conn.send(("ok", np.asarray(coords, dtype=np.float64).reshape(-1, 3),
                   index[np.asarray(tri, dtype=np.int64)].reshape(-1, 3)))
    except ImportError:
        conn.send(("error", "STEP import needs gmsh (pip install gmsh); STL files work without it"))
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
            if not parent.poll(STEP_TIMEOUT_S):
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
            ) -> tuple[list[np.ndarray], int]:
    """Closed XY loops where the plane at height z cuts an outward-oriented mesh, outer
    boundaries counter-clockwise, simplified to SIMPLIFY_MM. Returns (loops, open chains that
    could not be closed). fz_range: each face's (min z, max z), when slicing many layers."""
    if fz_range is None:
        fz = v[:, 2][f]
        fz_range = (fz.min(axis=1), fz.max(axis=1))
    cand = f[(fz_range[0] < z) & (fz_range[1] >= z)]
    if not len(cand):
        return [], 0
    above = v[:, 2] >= z  # a vertex exactly on the plane counts as above: no degenerate cases
    s = above[cand]
    cand = cand[s.any(axis=1) & ~s.all(axis=1)]
    s = above[cand]
    ea = cand  # edge k runs from corner k to corner k+1
    eb = cand[:, [1, 2, 0]]
    crosses = s != s[:, [1, 2, 0]]
    pick = np.argsort(~crosses, axis=1, kind="stable")[:, :2]
    rows = np.arange(len(cand))[:, None]
    ia, ib = ea[rows, pick], eb[rows, pick]  # (k, 2) edge end vertices for the two crossing edges
    za, zb = v[ia, 2], v[ib, 2]
    t = (z - za) / (zb - za)
    pts = v[ia, :2] + t[..., None] * (v[ib, :2] - v[ia, :2])  # (k, 2, 2)
    n = len(v)
    keys = np.minimum(ia, ib) * n + np.maximum(ia, ib)
    p0, p1, p2 = v[cand[:, 0]], v[cand[:, 1]], v[cand[:, 2]]
    nrm = np.cross(p1 - p0, p2 - p0)
    d = pts[:, 1] - pts[:, 0]
    # Material on the left: travel direction along z x n.
    swap = (d[:, 0] * -nrm[:, 1] + d[:, 1] * nrm[:, 0]) < 0
    pts[swap] = pts[swap][:, ::-1]
    keys[swap] = keys[swap][:, ::-1]
    start = {k: i for i, k in enumerate(keys[:, 0].tolist())}
    ends = keys[:, 1].tolist()
    used = np.zeros(len(keys), dtype=bool)
    loops: list[np.ndarray] = []
    broken = 0
    for i in range(len(keys)):
        if used[i]:
            continue
        chain = [i]
        used[i] = True
        j = start.get(ends[i])
        while j is not None and not used[j]:
            used[j] = True
            chain.append(j)
            j = start.get(ends[j])
        if j != i:
            broken += 1
            continue
        # A fine mesh cuts into thousands of tiny segments: simplify here, before any polygon work.
        loop = _simplify(np.vstack([pts[chain, 0], pts[chain[0], 0]]), SIMPLIFY_MM)[:-1]
        if len(loop) >= 3:
            loops.append(loop)
    return loops, broken


def _length(pts: np.ndarray) -> float:
    return float(np.hypot(*np.diff(pts, axis=0).T).sum())


def _simplify(pts: np.ndarray, tol: float) -> np.ndarray:
    """Douglas-Peucker on an open polyline (keeps both ends)."""
    if len(pts) < 3:
        return pts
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
    return pts[keep]


# --- beads ---------------------------------------------------------------------------------


@dataclass
class Bead:
    pts: np.ndarray  # (k, 2) mm; closed loops repeat the first point at the end
    closed: bool
    kind: str  # "perimeter", "wall", "infill"


def _loop_from(path, seam: np.ndarray) -> np.ndarray:
    """The closed loop `path` starting (and ending) at its point nearest to `seam`, which
    may lie inside an edge: a start on a straight side, not always at a corner."""
    pts = _to_mm(path)
    a, b = pts, np.roll(pts, -1, axis=0)
    ab = b - a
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


def _thin_beads(left: list, w: float, seam: np.ndarray) -> tuple[list[Bead], float]:
    """Centre-line beads for the strips of `left` (what the other beads leave) that are
    thinner than a bead: rings get a closed loop, strips an open bead end to end.
    Returns the beads and the thinnest strip's thickness."""
    beads: list[Bead] = []
    t_min = math.inf
    for comp in _islands(_offset(_offset(left, -SLIVER_MM / 2), SLIVER_MM / 2)):
        area = _area_mm2(comp)
        perim = sum(_length(np.vstack([_to_mm(p), _to_mm(p)[:1]])) for p in comp)
        if perim <= 0 or area < 0.25 * w * w:
            continue
        t = 2 * area / perim  # mean thickness of a long strip
        if not 0.15 * w <= t < w or perim / 2 < 2 * w:
            continue
        for core in _islands(_offset(comp, -0.4 * t)):
            if len(core[0]) < 3:
                continue
            if len(core) > 1:  # a ring: the core's outer edge runs round the centre line
                beads.append(Bead(_loop_from(core[0], seam), True, "wall"))
            else:  # a strip: one side of its thin core, from one far end to the other
                pts = _to_mm(core[0])
                a = int(np.argmax(((pts - pts[0]) ** 2).sum(axis=1)))
                b = int(np.argmax(((pts - pts[a]) ** 2).sum(axis=1)))
                pts = np.roll(pts, -a, axis=0)
                b = (b - a) % len(pts)
                one, other = pts[:b + 1], np.vstack([pts[b:], pts[:1]])
                side = one if _length(one) <= _length(other) else other[::-1]
                if _length(side) < w:
                    continue
                beads.append(Bead(side, False, "wall"))
            t_min = min(t_min, t)
    return beads, t_min


@dataclass
class Layer:
    index: int  # 0-based
    z: float  # torch height for this layer (top of the bead)
    beads: list[Bead]


@dataclass
class Finding:
    code: str
    severity: Severity
    layer: int  # 0-based
    part: str
    value: float
    message: str  # with {layers} and {value} placeholders


def _plan_layer(islands: list[list], st: SliceSettings, layer: int, part: str, findings: list[Finding]) -> list[Bead]:
    w, s = st.bead_width_mm, st.step_over_mm
    beads: list[Bead] = []
    ang = math.radians(layer * st.seam_step_deg)
    direction = np.array([math.cos(ang), math.sin(ang)])
    for isl in islands:
        pts = _to_mm(isl[0])
        centre = pts.mean(axis=0)
        reach = float(np.ptp(pts, axis=0).max()) + 1.0
        seam = centre + direction * reach
        mine: list[Bead] = []
        for k in range(st.perimeters):
            for path in _offset(isl, -(w / 2 + k * s)):
                if len(path) >= 3:
                    mine.append(Bead(_loop_from(path, seam), True, "perimeter"))
        if st.infill:
            inset = w / 2 if st.perimeters == 0 else w / 2 + (st.perimeters - 1) * s + s
            region = _offset(isl, -inset)
            angle = st.infill_angle_deg + (90.0 if layer % 2 else 0.0)
            mine += [Bead(p, False, "infill") for p in _infill(region, s, angle)]
        # Walls and strips thinner than a bead get one bead on their centre line.
        t_min = math.inf
        thin_any = False
        for _ in range(3):  # branches of a thin outline are picked up on later passes
            thin, t = _thin_beads(_bool(isl, _cover(mine, w), pyclipper.CT_DIFFERENCE), w, seam)
            if not thin:
                break
            mine += thin
            thin_any = True
            t_min = min(t_min, t)
        if thin_any:
            findings.append(Finding("SLICE_THIN_WALL", Severity.INFO, layer, part, t_min,
                                    "Layers {layers}: walls down to about {value:.1f} mm thick, thinner than the bead, "
                                    "are written as one bead on their centre line (the deposit is wider than the model)"))
        missed = _open_area(_bool(isl, _cover(mine, w), pyclipper.CT_DIFFERENCE))
        if missed > 0.25 * w * w or (not mine and missed > 0):  # a whole feature with no bead always counts
            findings.append(Finding("SLICE_NOT_DEPOSITED", Severity.WARNING, layer, part, missed,
                                    "Layers {layers}: up to {value:.0f} mm2 of the model per layer is not covered by "
                                    "any bead (features too small or too thin for the bead, or gaps between beads)"))
        beads += mine
    return beads


def slice_plate(plate: Plate) -> tuple[list[Layer], list[Finding], dict[str, Any]]:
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
    findings: list[Finding] = []
    layers: list[Layer] = []
    prev: dict[str, list] = {}
    reach = h * math.tan(math.radians(st.max_overhang_deg))
    for i in range(n_layers):
        z_cut = (i + 0.5) * h
        beads: list[Bead] = []
        for part, v in placed:
            loops, broken = section(v, part.mesh.faces, z_cut, fz_ranges[part.id])
            if broken:
                findings.append(Finding("SLICE_OPEN_SECTION", Severity.WARNING, i, part.name, broken,
                                        "Layers {layers}: the section has {value:.0f} open outline(s) that were "
                                        "left out (the mesh is not closed there)"))
            region_paths = _bool([_to_int(lp) for lp in loops], None, pyclipper.CT_UNION)
            islands = _islands(region_paths)
            below = prev.get(part.id)
            if below is not None and region_paths:
                over = _unsupported_mm2(region_paths, below, reach)
                if over > 0.25 * st.bead_width_mm ** 2:
                    findings.append(Finding("SLICE_OVERHANG", Severity.WARNING, i, part.name, over,
                                            f"Layers {{layers}}: up to {{value:.0f}} mm2 overhangs the layer below by "
                                            f"more than {st.max_overhang_deg:g} deg; there is nothing to weld onto"))
            prev[part.id] = region_paths
            beads += _plan_layer(islands, st, i, part.name, findings)
        layers.append(Layer(i, (i + 1) * h, beads))
    _order(layers)
    stats = {"layers": n_layers, "height_mm": height, "printed_height_mm": n_layers * h,
             "beads": sum(len(L.beads) for L in layers),
             "weld_length_mm": sum(_length(b.pts) for L in layers for b in L.beads)}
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
        loops, _ = section(v, f, (i + 0.5) * h, fz_range)
        region = _bool([_to_int(lp) for lp in loops], None, pyclipper.CT_UNION)
        over = _unsupported_mm2(region, below, reach) if below is not None and region else 0.0
        out.append(over if over > floor else 0.0)
        below = region
    return out


def suggest_orientation(part: Part, st: SliceSettings,
                        volume: tuple[tuple[float, ...], tuple[float, ...]] | None = None) -> list[dict[str, Any]]:
    """Every up axis x SUGGEST_TURNS_DEG for `part`, best first. Nothing is applied here.

    Score: unsupported area summed over all layers (what SLICE_OVERHANG flags), then the
    worst layer, then height (fewer layers). With planar layers and a vertical build
    direction a turn about the vertical cannot change any overhang; turns only decide
    whether the footprint fits `volume` ((min xyz, max xyz) in the G-code frame: the
    [limits] work volume) and break ties (the part's current turn, then the smaller
    footprint). A candidate that does not fit ranks below every one that does."""
    st.validate()
    out: list[dict[str, Any]] = []
    for up in UP_AXES:
        v0 = replace(part, up=up, rotate_deg=0.0).placed()
        height = float(v0[:, 2].max())
        try:
            prof = overhang_profile(v0, part.mesh.faces, st)
        except SliceError as exc:
            out.append({"up": up, "rotate_deg": 0.0, "error": str(exc), "height_mm": round(height, 3)})
            continue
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
                "current": up == part.up and turn == mine,
            })

    def key(c: dict[str, Any]):
        if "error" in c:
            return (2, math.inf, math.inf, math.inf, 1, math.inf)
        return (0 if c["fits"] is not False else 1, round(c["unsupported_mm2"]), round(c["worst_layer_mm2"]),
                round(c["height_mm"], 1), 0 if c["current"] else 1, c["footprint_mm"][0] * c["footprint_mm"][1])

    out.sort(key=key)
    for rank, c in enumerate(out, start=1):
        c["rank"] = rank
    return out


def _order(layers: list[Layer]) -> None:
    """Nearest-neighbour bead order in each layer, starting where the last layer ended.
    Within an island the perimeters come first (they are listed first)."""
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
                if b.kind != "infill":
                    break  # perimeters keep their place ahead of what follows them
            b = todo.pop(best_i)
            if best_rev:
                b = Bead(b.pts[::-1], b.closed, b.kind)
            out.append(b)
            pos = b.pts[-1]
        L.beads = out


# --- G-code ----------------------------------------------------------------------------------


def _n(v: float) -> str:
    s = f"{v:.3f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def _ascii(text: str) -> str:
    return re.sub(r"[^\x20-\x7e]", "?", text)


def to_gcode(plate: Plate, layers: list[Layer], stats: dict[str, Any]) -> tuple[str, dict[int, int]]:
    """G-code text and {layer index: 1-based line of its comment}."""
    st = plate.settings
    lines = ["; Soo slicer: G-code made from CAD by Soo, NOT NX output. Example bead settings, not a qualified",
             "; weld procedure: check layer height, bead width, step-over and speed with the weld procedure.",
             *[f"; part {p.id}: {_ascii(p.name)} sha256 {p.sha256[:16]} up {p.up} turn {_n(p.rotate_deg)} deg"
               f" at X{_n(p.x_mm)} Y{_n(p.y_mm)}" for p in plate.parts],
             f"; {stats['layers']} layers x {_n(st.layer_height_mm)} mm, bead {_n(st.bead_width_mm)} mm, step-over"
             f" {_n(st.step_over_mm)} mm, {st.perimeters} perimeter(s), infill {'on' if st.infill else 'off'},"
             f" weld F{_n(st.weld_feed_mm_min)} mm/min",
             "G21", "G90", "G17"]
    layer_line: dict[int, int] = {}
    z_top = 0.0
    started = False
    f_weld = _n(st.weld_feed_mm_min)
    for L in layers:
        layer_line[L.index] = len(lines) + 1
        lines.append(f"; layer {L.index + 1} of {len(layers)}, Z {_n(L.z)} mm, {len(L.beads)} bead(s)")
        for b in L.beads:
            pts = _simplify(b.pts, SIMPLIFY_MM)
            x, y = pts[0]
            prev = (_n(x), _n(y))
            moves: list[str] = []
            for px, py in pts[1:]:
                cur = (_n(px), _n(py))
                if cur != prev:
                    moves.append(f"G1 X{cur[0]} Y{cur[1]}" + ("" if moves else f" F{f_weld}"))
                    prev = cur
            if not moves:  # shorter than the 0.001 mm the G-code is written to: nothing to weld
                continue
            safe = max(z_top, L.z) + LIFT_MM
            if started:
                lines += [f"G0 Z{_n(safe)}", f"G0 X{_n(x)} Y{_n(y)}"]
            else:
                lines.append(f"G0 X{_n(x)} Y{_n(y)} Z{_n(safe)}")
                started = True
            lines += [f"G1 Z{_n(L.z)} F{_n(DESCENT_F)}", "M100", *moves, "M101"]
            z_top = max(z_top, L.z)
    lines += [f"G0 Z{_n(z_top + END_LIFT_MM)}", "M30"]
    return "\n".join(lines) + "\n", layer_line


def diagnostics(findings: list[Finding], layer_line: dict[int, int], text_lines: list[str],
                mesh_notes: list[tuple[str, str]]) -> list[Diagnostic]:
    """One diagnostic per problem, part and run of nearby layers (gaps of up to RUN_GAP
    layers are bridged), pointing at the run's first layer in the G-code."""
    out: list[Diagnostic] = []
    for part, note in mesh_notes:
        out.append(Diagnostic(Severity.WARNING if " not " in note else Severity.INFO, "SLICE_MODEL", f"{part}: {note}"))
    groups: dict[tuple[str, str, str, Severity], dict[int, float]] = {}
    for f in findings:
        per_layer = groups.setdefault((f.code, f.part, f.message, f.severity), {})
        if f.layer not in per_layer:
            per_layer[f.layer] = f.value
        elif f.code == "SLICE_THIN_WALL":
            per_layer[f.layer] = min(per_layer[f.layer], f.value)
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
            value = min(values) if code == "SLICE_THIN_WALL" else max(values)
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


def run(plate: Plate) -> SliceResult:
    layers, findings, stats = slice_plate(plate)
    text, layer_line = to_gcode(plate, layers, stats)
    notes = [(p.name, n) for p in plate.parts for n in p.mesh.notes]
    diags = diagnostics(findings, layer_line, text.split("\n"), notes)
    return SliceResult(plate.program_name(), text, diags, stats)
