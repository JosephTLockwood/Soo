"""KUKA 6-axis kinematics (KR 6 R1840-2 arc HW) and the robot check of a planned path.

Geometry: the standard KUKA offset arm with a spherical wrist, dims from [robot]:

  A1 about ROBROOT +Z (vertical). The A2 axis sits a1 forward of A1, d1 above ROBROOT.
  Upper arm a2 from A2 to A3. The forearm runs d4 from A3 to the wrist centre, its
  A4 axis offset a3 from A3 (perpendicular to the forearm, + = up at HOME). Flange
  face d6 from the wrist centre. A2, A3, A5 rotate about the arm's +Y ("positive
  bends down"); A4 about the forearm, A6 about the flange X.
  HOME (0, -90, 90, 0, 0, 0): upper arm vertical, forearm horizontal forward,
  flange +X (out of the flange face) pointing forward, flange frame = ROBROOT axes.

Every sign assumption is in JOINT_SIGN (KUKA readout = sign x model angle). The
A1/A4/A6 directions there are believed, not confirmed: see docs/ARCHITECTURE.md.
Their limits are symmetric, so a wrong sign cannot hide a limit violation.

Path check: every LIN is sampled at <= SAMPLE_MM, inverse kinematics is solved
for one configuration branch for the whole program (a KUKA LIN cannot change
configuration, and ARC3D only writes LINs), chosen at the first point as the
branch closest to [robot] home_joints. Joint limits, wrist singularity, joint
flips, joint speed and capsule-vs-box collisions are then checked per sample.
ROBROOT is assumed to equal WORLD (not checked on the controller).

As-built check ([process]): at every sample the part deposited so far is an
obstacle. Each deposit move is a rounded slab, bead_width wide and bead_height
tall, with its top on the programmed path (work-frame Z is the build direction).
The forearm, wrist and torch (minus the 15 mm around the TCP) must keep clearance_mm
from it, and so must the TCP of every travel move (except 10 mm next to a bead start
or end).

Torch: with [tool] torch_capsules (flange frame, from the cell CAD) the torch is those
capsules; without, its centre line flange -> TCP. Either way the part within
TORCH_TIP_EXCLUDED_MM (cell) / AS_BUILT_TORCH_TIP_MM (beads) of the TCP is not checked. Only link points within reach of the top of the material are queried,
through a uniform grid, so a large program stays fast.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np

from . import kernel, progress, robots
from .config import CellBox, CellConfig, ProcessGeometry, RobotDims, RobotModel, Status, TorchCapsule
from .diagnostics import Diagnostic, Severity
from .frames import Frame
from .plan import Chain, HomeMove, Plan
from .toolpath import Toolpath

# KUKA joint value = JOINT_SIGN[i] * model angle (model: right-handed about the axes above).
# NEEDS KUKA CHECK against the smartPAD readout: A1 positive believed clockwise seen from
# above (= negative about +Z); A4 and A6 believed inverted the same way.
JOINT_SIGN = np.array([-1.0, 1.0, 1.0, -1.0, 1.0, -1.0])

SAMPLE_MM = 5.0
ORI_SAMPLE_DEG = 5.0  # a move that turns the torch is also sampled at least this often
MAX_CHECK_SAMPLES = 2_000_000  # beyond this the check would need gigabytes: an error instead
MAX_SAMPLES_OUT = 20_000
MAX_ISSUES = 1000
NOZZLE_RIM_CHORDS = 16  # the flat end of a torch capsule where the TCP exclusion cuts it
TORCH_TIP_EXCLUDED_MM = 40.0  # torch within this of the TCP is not checked against [cell]
AS_BUILT_TORCH_TIP_MM = 15.0  # ... nor within this against deposited beads
TORCH_TCP_MISMATCH_MM = 50.0  # [tool] TCP further than this from the torch capsules' surface: warn
AS_BUILT_JOIN_MM = 10.0  # a travel move's TCP may touch material this close to a bead start/end ...
AS_BUILT_INSIDE_MM = 0.05  # ... but not be this deep inside it (the G-code is written to 0.001 mm; a bead's top is its path)
AS_BUILT_STEP_MM = 2.0  # point spacing along links for the as-built check
AS_BUILT_TCP_STEP_MM = 1.0  # point spacing along travel moves
MAX_GRID_PAIRS = 2_000_000  # point/segment pairs evaluated per batch (memory bound)
GRID_CELL_PER_REACH = 1.0  # bead grid cell size / (half the bead width + query reach)
# The first, coarse look of the as-built test (AsBuilt.coarse_for): the beads as spheres, one per
# occupied cube of side reach / this. Not a safety value: any size gives the same answer (the
# spheres hold every bead piece), only the time differs. Measured on 120 chains in the middle of
# the vase lying on its side (2026-11-10): as-built test 18.6 s without, 6.1 s with 4 or with 6.
COARSE_CUBES_PER_REACH = 6.0
# The as-built check runs in chunks of samples along the path and stops early once the answer
# is clear (the program already fails), and says so with an error. It does not stop on a clock:
# the same program must give the same result on any computer; a long check shows its progress
# and can be cancelled.
AS_BUILT_CHUNK = 256  # samples per chunk
AS_BUILT_STEP_PER_RADIUS = 10.0  # link point spacing is at most radius / this
AS_BUILT_MAX_COLLIDING_MOVES = 10
JOINT_FLIP_DEG = 90.0  # a joint moving more than this between samples <= 5 mm apart is a flip
# Steps of the golden-section search for the nearest point of a segment to a [cell] box
# (segment_box_within; the kernel takes it from here). Each step narrows the bracket to 0.618 of
# itself: after 40, 4e-9 of the segment's length; what is left is subtracted, never ignored.
BOX_SEARCH_ITERS = 40
DEFAULT_REFERENCE = (0.0, -90.0, 90.0, 0.0, 45.0, 0.0)
_UNWRAP = [0, 1, 3, 5]  # joints whose IK value is an angle modulo 360 (a list: numpy fancy index)

# Branch b = 4*shoulder + 2*elbow + wrist; 0 = front / elbow up / wrist +.
BRANCHES = tuple((s, e, w) for s in (0, 1) for e in (0, 1) for w in (0, 1))


def branch_name(b: int) -> str:
    s, e, w = BRANCHES[b]
    return f"{'front' if s == 0 else 'back'} / elbow {'up' if e == 0 else 'down'} / wrist {'+' if w == 0 else '-'}"


# --- rotation helpers (batched: angles shape (N,), result (N,3,3)) -----------------------------


def _rz(t: np.ndarray) -> np.ndarray:
    c, s, z, o = np.cos(t), np.sin(t), np.zeros_like(t), np.ones_like(t)
    return np.stack([np.stack([c, -s, z], -1), np.stack([s, c, z], -1), np.stack([z, z, o], -1)], -2)


def _ry(t: np.ndarray) -> np.ndarray:
    c, s, z, o = np.cos(t), np.sin(t), np.zeros_like(t), np.ones_like(t)
    return np.stack([np.stack([c, z, s], -1), np.stack([z, o, z], -1), np.stack([-s, z, c], -1)], -2)


def _rx(t: np.ndarray) -> np.ndarray:
    c, s, z, o = np.cos(t), np.sin(t), np.zeros_like(t), np.ones_like(t)
    return np.stack([np.stack([o, z, z], -1), np.stack([z, c, -s], -1), np.stack([z, s, c], -1)], -2)


def rotation_log(r: np.ndarray) -> np.ndarray:
    """Rotation vectors (N,3) (axis * angle, rad, angle in [0, pi]) of rotations r (N,3,3)."""
    cos = np.clip((np.trace(r, axis1=1, axis2=2) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos)
    w = np.stack([r[:, 2, 1] - r[:, 1, 2], r[:, 0, 2] - r[:, 2, 0], r[:, 1, 0] - r[:, 0, 1]], axis=1)
    sin = np.sin(angle)
    out = np.where((sin > 1e-6)[:, None], w * (angle / np.maximum(2.0 * sin, 1e-12))[:, None], w / 2.0)
    # Near 180 deg the antisymmetric part vanishes: take the axis from the symmetric part.
    for i in np.flatnonzero(angle > math.pi - 1e-3):
        b = (r[i] + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(b)))
        axis = b[:, k] / math.sqrt(max(b[k, k], 1e-12))
        if axis @ w[i] < 0:  # keep the sign the antisymmetric part still shows
            axis = -axis
        out[i] = axis * angle[i]
    return out


def rotation_exp(v: np.ndarray) -> np.ndarray:
    """Rotations (N,3,3) of rotation vectors v (N,3) (Rodrigues)."""
    angle = np.linalg.norm(v, axis=1)
    k = v / np.maximum(angle, 1e-12)[:, None]
    kx = np.zeros((len(v), 3, 3))
    kx[:, 0, 1], kx[:, 0, 2], kx[:, 1, 2] = -k[:, 2], k[:, 1], -k[:, 0]
    kx[:, 1, 0], kx[:, 2, 0], kx[:, 2, 1] = k[:, 2], -k[:, 1], k[:, 0]
    s, c = np.sin(angle)[:, None, None], np.cos(angle)[:, None, None]
    return np.eye(3) + s * kx + (1.0 - c) * (kx @ kx)


def slerp(a: np.ndarray, b: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Rotations a (N,3,3) turned towards b by fraction t (N,) of the shortest rotation."""
    rel = rotation_log(np.transpose(a, (0, 2, 1)) @ b)
    return a @ rotation_exp(rel * t[:, None])


def _frame_matrix(f: Frame) -> tuple[np.ndarray, np.ndarray]:
    return np.array(f.rotation, dtype=float), np.array([f.x, f.y, f.z], dtype=float)


# KUKA's $FLANGE has Z out of the flange and, at mechanical zero, X pointing down and Y left.
# Soo's internal flange frame (validated against KUKA's URDFs) has X out of the flange.
# Columns: the KUKA flange axes in internal coordinates (a rotation of +90 deg about Y).
KUKA_FLANGE_IN_INTERNAL = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])


def flange_to_internal(cfg: CellConfig) -> np.ndarray:
    """Rotation taking [tool] flange-frame vectors into Soo's internal flange frame."""
    return KUKA_FLANGE_IN_INTERNAL if cfg.flange_convention() == "kuka" else np.eye(3)


def tool_in_internal_flange(cfg: CellConfig) -> tuple[np.ndarray, np.ndarray]:
    """[tool] frame (rotation, offset) in the internal flange frame."""
    m = flange_to_internal(cfg)
    rot, off = _frame_matrix(cfg.frame("tool"))
    return m @ rot, m @ off


# --- forward / inverse kinematics ---------------------------------------------------------


@dataclass
class FkResult:
    points: np.ndarray  # (N,5,3): ROBROOT origin, A2 axis centre, A3 axis centre, wrist centre, flange centre
    rotation: np.ndarray  # (N,3,3) flange frame (columns = flange X, Y, Z) in ROBROOT
    forearm: np.ndarray  # (N,3,3) forearm frame (for a3 offset / drawing)


def forward(dims: RobotDims, joints_deg: np.ndarray) -> FkResult:
    """Flange pose for joints (N,6) or (6,) in KUKA degrees, in ROBROOT coordinates."""
    q = np.radians(np.atleast_2d(np.asarray(joints_deg, dtype=float))) * JOINT_SIGN
    n = q.shape[0]
    r0 = _rz(q[:, 0])
    p2 = r0 @ np.array([dims.a1, 0.0, dims.d1])
    r2 = r0 @ _ry(q[:, 1])
    p3 = p2 + r2 @ np.array([dims.a2, 0.0, 0.0])
    r3 = r0 @ _ry(q[:, 1] + q[:, 2])
    pw = p3 + r3 @ np.array([dims.d4, 0.0, dims.a3])
    r6 = r3 @ _rx(q[:, 3]) @ _ry(q[:, 4]) @ _rx(q[:, 5])
    pf = pw + dims.d6 * r6[:, :, 0]
    points = np.stack([np.zeros((n, 3)), p2, p3, pw, pf], axis=1)
    return FkResult(points, r6, r3)


def inverse(dims: RobotDims, rotation: np.ndarray, position: np.ndarray, branch: int) -> tuple[np.ndarray, np.ndarray]:
    """Joints (N,6) KUKA degrees in (-180, 180] for one branch, and a reachable mask (N,).

    Unreachable points still get the nearest stretched-arm solution (for display)."""
    shoulder, elbow, wrist = BRANCHES[branch]
    R = np.asarray(rotation, dtype=float).reshape(-1, 3, 3)
    p = np.asarray(position, dtype=float).reshape(-1, 3)
    pw = p - dims.d6 * R[:, :, 0]
    phi = np.arctan2(pw[:, 1], pw[:, 0]) + (math.pi if shoulder else 0.0)
    r = pw[:, 0] * np.cos(phi) + pw[:, 1] * np.sin(phi)
    dx, dz = r - dims.a1, pw[:, 2] - dims.d1
    length = math.hypot(dims.d4, dims.a3)
    beta = math.atan2(dims.a3, dims.d4)
    cg = (dx * dx + dz * dz - dims.a2**2 - length**2) / (2.0 * dims.a2 * length)
    reach = np.abs(cg) <= 1.0 + 1e-12
    g = np.arccos(np.clip(cg, -1.0, 1.0)) * (-1.0 if elbow == 0 else 1.0)
    psi2 = np.arctan2(dz, dx) - np.arctan2(length * np.sin(g), dims.a2 + length * np.cos(g))
    psi3 = psi2 + g - beta

    r3 = _rz(phi) @ _ry(-psi3)
    m = np.transpose(r3, (0, 2, 1)) @ R  # = Rx(a4) Ry(a5) Rx(a6), model angles
    # atan2 (not acos) keeps A5 accurate near the A5 = 0 singularity.
    b = np.arctan2(np.hypot(m[:, 0, 1], m[:, 0, 2]), m[:, 0, 0]) * (1.0 if wrist == 0 else -1.0)
    sgn = np.where(b >= 0, 1.0, -1.0)
    alpha = np.arctan2(sgn * m[:, 1, 0], -sgn * m[:, 2, 0])
    gamma = np.arctan2(sgn * m[:, 0, 1], sgn * m[:, 0, 2])
    flat = np.abs(np.sin(b)) < 1e-9  # A5 = 0 or 180: only A4 + A6 is defined; put it all in A6
    alpha = np.where(flat, 0.0, alpha)
    gamma = np.where(flat, np.where(m[:, 0, 0] > 0, np.arctan2(m[:, 2, 1], m[:, 1, 1]), np.arctan2(-m[:, 1, 2], m[:, 1, 1])), gamma)

    model = np.stack([phi, -psi2, beta - g, alpha, b, gamma], axis=1)
    joints = np.degrees(model) * JOINT_SIGN
    joints[:, _UNWRAP] = (joints[:, _UNWRAP] + 180.0) % 360.0 - 180.0
    joints[:, _UNWRAP] = np.where(joints[:, _UNWRAP] == -180.0, 180.0, joints[:, _UNWRAP])
    return joints, reach


def inverse_all(dims: RobotDims, rotation: np.ndarray, position: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """All 8 branches: joints (N,8,6) and reachable (N,8)."""
    out = [inverse(dims, rotation, position, b) for b in range(len(BRANCHES))]
    return np.stack([j for j, _ in out], axis=1), np.stack([r for _, r in out], axis=1)


def _nearest_turn(values: np.ndarray, reference: np.ndarray) -> np.ndarray:
    """values + k*360 closest to reference (elementwise)."""
    return values + 360.0 * np.round((reference - values) / 360.0)


# --- geometry for collisions ----------------------------------------------------------------


def segment_box_distance(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray, iters: int = BOX_SEARCH_ITERS) -> np.ndarray:
    """Minimum distance between segments a-b (K,3) and axis-aligned boxes lo-hi (K,3).

    Distance to a convex box along a segment is convex in the segment parameter, so a
    golden-section search finds it; the result is lowered by the remaining bracket so it
    never overestimates (a collision is never missed by the search)."""

    def dist(t: np.ndarray) -> np.ndarray:
        p = a + t[:, None] * (b - a)
        d = np.maximum(np.maximum(lo - p, 0.0), p - hi)
        return np.sqrt((d * d).sum(axis=1))

    k = a.shape[0]
    x0, x1 = np.zeros(k), np.ones(k)
    gr = (math.sqrt(5.0) - 1.0) / 2.0
    c, d = x1 - gr * (x1 - x0), x0 + gr * (x1 - x0)
    fc, fd = dist(c), dist(d)
    for _ in range(iters):
        left = fc < fd
        x1 = np.where(left, d, x1)
        x0 = np.where(left, x0, c)
        # Both interior points are re-evaluated each step (simpler than reusing one).
        c, d = x1 - gr * (x1 - x0), x0 + gr * (x1 - x0)
        fc, fd = dist(c), dist(d)
    best = np.minimum(np.minimum(fc, fd), np.minimum(dist(np.zeros(k)), dist(np.ones(k))))
    seg_len = np.linalg.norm(b - a, axis=1)
    return np.maximum(best - (x1 - x0) * seg_len, 0.0)


def clip_outside_sphere(a: np.ndarray, b: np.ndarray, c: np.ndarray, r: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The part of segments a-b (K,3) outside the spheres (c (K,3), radius r): the longer
    piece when the sphere cuts the segment in two. Returns (a, b, usable); usable is False
    where the whole segment is inside its sphere."""
    d = b - a
    f = a - c
    A = np.maximum((d * d).sum(1), 1e-18)
    B = (f * d).sum(1)
    C = (f * f).sum(1) - r * r
    disc = B * B - A * C
    root = np.sqrt(np.maximum(disc, 0.0))
    t0, t1 = (-B - root) / A, (-B + root) / A
    cuts = (disc > 0) & (t1 > 0.0) & (t0 < 1.0)
    before = np.clip(t0, 0.0, 1.0)  # piece [0, t0]
    after = 1.0 - np.clip(t1, 0.0, 1.0)  # piece [t1, 1]
    use_after = after > before
    lo = np.where(cuts & use_after, np.clip(t1, 0.0, 1.0), 0.0)
    hi = np.where(cuts & ~use_after, np.clip(t0, 0.0, 1.0), 1.0)
    usable = ~cuts | (np.maximum(before, after) > 1e-9)
    return a + lo[:, None] * d, a + hi[:, None] * d, usable


def point_segment_distance(x: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    d = b - a
    t = float(np.clip((x - a) @ d / max(float(d @ d), 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(x - (a + t * d)))


# --- the path check -------------------------------------------------------------------------


def _cell_key(cells: np.ndarray) -> np.ndarray:
    off, k = 1 << 19, 1 << 20  # +-2^19 cells per axis
    c = cells + off
    return (c[:, 0] * k + c[:, 1]) * k + c[:, 2]


class BeadGrid:
    """Deposited bead segments as rounded slabs (width w, height h, top on the programmed
    path), bucketed in a uniform 3D grid for neighbour queries. Work frame, mm."""

    def __init__(self, a: np.ndarray, b: np.ndarray, order: np.ndarray, width: float, height: float, reach: float):
        lowered = np.array([0.0, 0.0, height / 2.0])
        grow = width / 2.0 + reach
        cell = max(GRID_CELL_PER_REACH * grow, 5.0)
        # A segment goes into every cell its grown bounding box touches, so a long diagonal bead
        # would fill a whole square of cells it never comes near (memory, and many needless
        # point/segment pairs). Collinear pieces no longer than a cell have the same union.
        n = np.maximum(1, np.ceil(np.linalg.norm(b - a, axis=1) / cell)).astype(np.int64)
        if (n > 1).any():
            idx = np.repeat(np.arange(len(a)), n)
            k = (np.arange(idx.size) - np.repeat(np.cumsum(n) - n, n))[:, None]
            d = (b - a)[idx]
            a, b, order = a[idx] + d * (k / n[idx][:, None]), a[idx] + d * ((k + 1) / n[idx][:, None]), order[idx]
        self.a, self.b = a - lowered, b - lowered
        self.order = order  # program position (move index) that deposited each segment (piece)
        self.r, self.half_flat = height / 2.0, (width - height) / 2.0
        d = self.b - self.a
        self.len = np.linalg.norm(d, axis=1)
        self.u = np.where(self.len[:, None] > 1e-12, d / np.maximum(self.len, 1e-12)[:, None], [1.0, 0.0, 0.0])
        v = np.cross([0.0, 0.0, 1.0], self.u)
        nv = np.linalg.norm(v, axis=1)
        self.v = np.where(nv[:, None] > 1e-9, v / np.maximum(nv, 1e-12)[:, None], [0.0, 1.0, 0.0])
        # Each segment goes into every cell its slab + query reach can touch, so a query
        # only looks at the cell its point is in.
        self.cell = cell
        lo = np.floor((np.minimum(self.a, self.b) - grow) / self.cell).astype(np.int64)
        hi = np.floor((np.maximum(self.a, self.b) + grow) / self.cell).astype(np.int64)
        span = hi - lo + 1
        count = span.prod(axis=1)
        seg = np.repeat(np.arange(len(self.a)), count)
        k = np.arange(seg.size) - np.repeat(np.cumsum(count) - count, count)
        sx, sy = span[seg, 0], span[seg, 1]
        keys = _cell_key(lo[seg] + np.stack([k % sx, (k // sx) % sy, k // (sx * sy)], axis=1))
        idx = np.argsort(keys, kind="stable")
        self.keys, self.seg = keys[idx], seg[idx]

    def distance(self, p: np.ndarray, seg: np.ndarray) -> np.ndarray:
        """Distance from points to their slabs (negative inside)."""
        d = p - self.a[seg]
        t = np.clip((d * self.u[seg]).sum(axis=1), 0.0, self.len[seg])
        lat = np.clip((d * self.v[seg]).sum(axis=1), -self.half_flat, self.half_flat)
        closest = self.a[seg] + t[:, None] * self.u[seg] + lat[:, None] * self.v[seg]
        return np.linalg.norm(p - closest, axis=1) - self.r

    def nearest_hits(self, p: np.ndarray, order: np.ndarray, limit: np.ndarray):
        """For points p (N,3) at program position order (N,): the nearest segment deposited
        before that position (segment order < order), if it is closer than limit (N,).
        Returns (point index, segment index, distance) arrays, one entry per hit point."""
        keys = _cell_key(np.floor(p / self.cell).astype(np.int64))
        left = np.searchsorted(self.keys, keys, "left")
        count = np.searchsorted(self.keys, keys, "right") - left
        out_p, out_s, out_d = [], [], []
        start = 0
        while start < len(p):
            # Batch so that at most MAX_GRID_PAIRS pairs are in memory at once.
            cum = np.cumsum(count[start:])
            stop = start + max(1, int(np.searchsorted(cum, MAX_GRID_PAIRS, "right")))
            cnt = count[start:stop]
            pi = np.repeat(np.arange(start, stop), cnt)
            if pi.size:
                j = np.arange(pi.size) - np.repeat(np.cumsum(cnt) - cnt, cnt) + left[pi]
                si = self.seg[j]
                keep = self.order[si] < order[pi]
                pi, si = pi[keep], si[keep]
                dist = self.distance(p[pi], si)
                hit = dist < limit[pi]
                pi, si, dist = pi[hit], si[hit], dist[hit]
                if pi.size:
                    nearest = np.lexsort((dist, pi))  # by point, then distance
                    pi, si, dist = pi[nearest], si[nearest], dist[nearest]
                    first = np.unique(pi, return_index=True)[1]
                    out_p.append(pi[first])
                    out_s.append(si[first])
                    out_d.append(dist[first])
            start = stop
        if not out_p:
            empty = np.zeros(0, dtype=np.int64)
            return empty, empty, np.zeros(0)
        return np.concatenate(out_p), np.concatenate(out_s), np.concatenate(out_d)


def band_points(a: np.ndarray, b: np.ndarray, thr: np.ndarray, step: float):
    """Points at <= step spacing along segments a->b (K,3), only where z < thr (K,).
    Returns (points, segment index, parameter t along the segment)."""
    z0, z1 = a[:, 2], b[:, 2]
    dz = z1 - z0
    with np.errstate(divide="ignore", invalid="ignore"):
        tc = np.clip(np.where(np.abs(dz) > 1e-12, (thr - z0) / dz, 0.0), 0.0, 1.0)
    t0 = np.where(z0 < thr, 0.0, tc)
    t1 = np.where(z1 < thr, 1.0, tc)
    span = (t1 - t0) * np.linalg.norm(b - a, axis=1)
    n = np.where((z0 >= thr) & (z1 >= thr), 0, np.ceil(span / step).astype(np.int64) + 1)
    idx = np.repeat(np.arange(len(a)), n)
    k = np.arange(idx.size) - np.repeat(np.cumsum(n) - n, n)
    t = t0[idx] + (t1 - t0)[idx] * k / np.maximum(n[idx] - 1, 1)
    return a[idx] + t[:, None] * (b - a)[idx], idx, t


@dataclass
class RobotCheck:
    view: dict[str, Any]
    diagnostics: list[Diagnostic] = field(default_factory=list)
    failed: set[str] = field(default_factory=set)  # "cell" / "as_built": which collision checks failed
    # Joints at the end of every move as the check counts them (A1/A2/A4/A6 unwrapped along the
    # path), NaN where unreachable; None when not checked. The pose optimiser compares them with
    # its plan (poses.py).
    move_joints: np.ndarray | None = None

    @property
    def errors(self) -> list[Diagnostic]:
        return [d for d in self.diagnostics if d.severity is Severity.ERROR]

    @property
    def checked(self) -> bool:
        return self.view["status"] == "checked"


def _r(v: float, nd: int) -> float:
    return round(float(v), nd) + 0.0


def _frame_dict(f: Frame) -> dict[str, float]:
    return {k: _r(getattr(f, k), 4) for k in ("x", "y", "z", "a", "b", "c")}


def robot_to_work(cfg: CellConfig) -> Frame | None:
    """ROBROOT expressed in the work frame (ROBROOT assumed = WORLD), or None."""
    if not (cfg.section("base").usable and cfg.section("work_frame").usable):
        return None
    return cfg.frame("base").compose(cfg.frame("work_frame")).inverse()


def _model_dict(m: RobotModel, cfg: CellConfig | None = None) -> dict[str, Any]:
    return {
        "name": m.name,
        "status": m.status.value,
        "source": m.source,
        "dims_mm": {k: _r(getattr(m.dims, k), 3) for k in ("d1", "a1", "a2", "a3", "d4", "d6")},
        "joint_limits_deg": [[_r(lo, 3), _r(hi, 3)] for lo, hi in m.joint_limits_deg],
        "max_speed_deg_s": [_r(x, 3) for x in m.max_speed_deg_s] if m.max_speed_deg_s else None,
        "wrist_singularity_deg": _r(m.wrist_singularity_deg, 3),
        "wrist_warning_deg": _r(m.wrist_warning_deg, 3),
        "catalog_id": m.catalog_id,
        # meshes only while the dims are still the library's (else they would not fit the model)
        "mesh_base_url": robots.mesh_base_url(m.catalog_id, asdict(m.dims)),
        # torch mesh (flange frame) drawn at the flange: [tool] torch_model, from the cell CAD
        "torch_mesh_url": robots.torch_mesh_url(cfg.torch_model()) if cfg is not None else None,
    }


def _cell_in_work(boxes: list[CellBox], to_work: Frame | None) -> list[dict]:
    """Boxes for display in the work frame. With a rotated work frame or base this is
    the axis-aligned hull of the rotated box (display only; the check uses ROBROOT)."""
    if to_work is None:
        return []
    out = []
    rot, off = _frame_matrix(to_work)
    for b in boxes:
        corners = np.array([[x, y, z] for x in (b.min_xyz[0], b.max_xyz[0]) for y in (b.min_xyz[1], b.max_xyz[1])
                            for z in (b.min_xyz[2], b.max_xyz[2])])  # fmt: skip
        w = corners @ rot.T + off
        out.append({"name": b.name, "min": [_r(v, 3) for v in w.min(0)], "max": [_r(v, 3) for v in w.max(0)]})
    return out


def not_checked(cfg: CellConfig | None, reason: str) -> RobotCheck:
    """RobotView for a program the robot check did not run on."""
    model = to_work = None
    boxes: list[CellBox] = []
    if cfg is not None:
        if cfg.section("robot").usable:
            model = cfg.robot()
        to_work = robot_to_work(cfg)
        if cfg.section("cell").usable:
            boxes = cfg.cell_boxes()
    view = {
        "status": "not_checked",
        "reason": reason,
        "model": _model_dict(model, cfg) if model else None,
        "base_in_work": _frame_dict(to_work) if to_work else None,
        "home_joints": list(model.home_joints) if model and model.home_joints else None,
        "samples": [],
        "issues": [],
        "summary": {"min_abs_a5_deg": None, "joint_ranges_used_deg": None, "branch": None, "as_built": "not_checked"},
        "cell": _cell_in_work(boxes, to_work),
        # display mesh of the imported cell pack [cell] came from (ROBROOT mm, drawn with base_in_work)
        "cell_mesh_url": robots.cell_mesh_url(cfg.cell_pack()) if cfg is not None else None,
    }
    return RobotCheck(view)


def preview(cfg: CellConfig) -> dict[str, Any] | None:
    """RobotView of the robot standing at HOME, for the 3D view before a program is loaded
    (SessionView.robot_preview): one sample at [robot] home_joints (DEFAULT_REFERENCE without
    them, clamped into the limits), the TCP from [tool] through the same flange handling as the
    check, and the cell. None unless [robot], [base] and [work_frame] are usable."""
    if not cfg.section("robot").usable:
        return None
    to_work = robot_to_work(cfg)
    if to_work is None:
        return None
    m = cfg.robot()
    lim = np.array(m.joint_limits_deg)
    q = np.clip(np.array(m.home_joints or DEFAULT_REFERENCE, dtype=float), lim[:, 0], lim[:, 1])
    fk = forward(m.dims, q)
    flange, rot6 = fk.points[0, 4], fk.rotation[0]
    tcp = flange + rot6 @ tool_in_internal_flange(cfg)[1] if cfg.section("tool").usable else flange
    rot, off = _frame_matrix(to_work)
    pts = np.concatenate([fk.points[0], tcp[None, :]]) @ rot.T + off
    boxes = cfg.cell_boxes() if cfg.section("cell").usable else []
    vol = cfg.limits() if cfg.section("limits").usable else None
    return {
        "status": "preview",
        "reason": "no program loaded: the robot at HOME",
        "model": _model_dict(m, cfg),
        "base_in_work": _frame_dict(to_work),
        "home_joints": list(m.home_joints) if m.home_joints else None,
        "samples": [
            {
                "move": 0,
                "s": 0.0,
                "joints": [_r(x, 3) for x in q],
                "points": [[_r(c, 2) for c in p] for p in pts],
                "flange_x": [_r(c, 4) for c in rot6[:, 0] @ rot.T],
                "flange_z": [_r(c, 4) for c in rot6[:, 2] @ rot.T],
                "ok": True,
            }
        ],
        "issues": [],
        "summary": {"min_abs_a5_deg": None, "joint_ranges_used_deg": None, "branch": None, "as_built": "not_checked"},
        "cell": _cell_in_work(boxes, to_work),
        "cell_mesh_url": robots.cell_mesh_url(cfg.cell_pack()),
        # the table outline ([limits], work frame) the program view draws from ProgramView.scene
        "work_volume": {"min": list(vol.min_xyz), "max": list(vol.max_xyz)} if vol else None,
    }


def library_warnings(cfg: CellConfig, m: RobotModel) -> list[Diagnostic]:
    """A config can name a robot or torch from a custom pack that isn't imported on this computer.
    It still loads (the numbers live in the config), but say what is missing."""
    out = []
    if m.catalog_id and m.catalog_id not in robots.ids():
        out.append(
            Diagnostic(
                Severity.WARNING,
                "ROBOT_PACK_MISSING",
                f"[robot] names {m.catalog_id!r}, which is not in this computer's robot library (a custom pack "
                "not imported here?). The check uses the numbers stored in the config; no 3D model is drawn",
            )
        )
    torch = cfg.torch_model()
    if torch and torch not in robots.torch_ids():
        out.append(
            Diagnostic(
                Severity.WARNING,
                "TORCH_PACK_MISSING",
                f"[tool] names torch {torch!r}, which is not in this computer's torch library (a custom pack not "
                "imported here?). Collisions use [tool] torch_capsules from the config; the torch is drawn as a line",
            )
        )
    return out


def check_path(toolpath: Toolpath, planned: Plan, cfg: CellConfig) -> RobotCheck:
    """Robot check of a planned path. Needs a clean toolpath and plan."""
    if not cfg.section("robot").usable:
        return not_checked(cfg, "[robot] is unknown: no kinematic model to check against")
    model = cfg.robot()
    if not planned.moves:
        return not_checked(cfg, "no motion")
    samples = 1 + sum(max(1, math.ceil(p.move.length / SAMPLE_MM - 1e-9)) for p in planned.moves[1:])
    if samples > MAX_CHECK_SAMPLES:
        check = not_checked(cfg, f"the path is too long to check ({samples:,} samples)")
        check.diagnostics.append(
            Diagnostic(
                Severity.ERROR,
                "ROBOT_PATH_TOO_LONG",
                f"the robot check samples every {SAMPLE_MM:g} mm and this path needs {samples:,} samples, more "
                f"than {MAX_CHECK_SAMPLES:,} ({MAX_CHECK_SAMPLES * SAMPLE_MM / 1e6:g} km of path): it was not "
                "checked. Split the program, or check [limits] (the work volume allows very long moves)",
            )
        )
        return check
    return _Checker(toolpath, planned, cfg, model).run()


def torch_segments(fk: FkResult, tcp: np.ndarray, capsules, model: RobotModel, exclude_mm: float):
    """Torch collision segments in ROBROOT: (label, a, b, radius, usable per pose), the part within
    exclude_mm of the TCP left out. capsules: [tool] torch_capsules in the internal flange frame, or
    None for the centre line flange -> TCP."""
    flange = fk.points[:, 4]
    if not capsules:
        a, b, ok = clip_outside_sphere(flange, tcp, tcp, exclude_mm)
        return [("torch", a, b, model.link_radius_mm.get("torch", 0.0), ok)]
    out = []
    for c in capsules:
        a0 = flange + fk.rotation @ np.array(c.a)
        b0 = flange + fk.rotation @ np.array(c.b)
        a, b, ok = clip_outside_sphere(a0, b0, tcp, exclude_mm)
        # The nozzle ends flat: at its end near the TCP (or where the sphere cuts it), a capsule would
        # bulge one radius further towards the work, onto fresh metal, most of all with the torch
        # tilted. So that end stops one radius short and is checked as the nozzle's rim instead: a
        # ring of chords at the capsule's radius. Only the end facing the TCP, and only when it is
        # within two radii of the cut: the nozzle, not the joints between body and neck.
        near_b = np.linalg.norm(b - tcp, axis=1) <= np.linalg.norm(a - tcp, axis=1)
        reach = exclude_mm + 2.0 * c.radius
        cut_b = ok & near_b & (np.linalg.norm(b - tcp, axis=1) <= reach)
        cut_a = ok & ~near_b & (np.linalg.norm(a - tcp, axis=1) <= reach)
        if (cut_a | cut_b).any() and c.radius > 0:
            end = np.where(cut_b[:, None], b, a)
            other = np.where(cut_b[:, None], a, b)
            axis = end - other
            length = np.linalg.norm(axis, axis=1)
            u = axis / np.maximum(length, 1e-12)[:, None]
            cut = cut_a | cut_b
            short = np.where(cut[:, None], end - u * np.minimum(c.radius, length)[:, None], end)
            a = np.where(cut_a[:, None], short, a)
            b = np.where(cut_b[:, None], short, b)
            ok = ok & ~(cut & (length <= c.radius))  # all of it within a radius of the cut: only the rim
            v1 = np.cross(u, np.where(np.abs(u[:, :1]) < 0.9, [[1.0, 0.0, 0.0]], [[0.0, 1.0, 0.0]]))
            v1 /= np.maximum(np.linalg.norm(v1, axis=1), 1e-12)[:, None]
            v2 = np.cross(u, v1)
            # chords sit inside the circle by r(1 - cos(pi/n)): grow the chord radius by that
            n_rim = NOZZLE_RIM_CHORDS
            sag = c.radius * (1.0 - math.cos(math.pi / n_rim))
            ang = 2 * math.pi * np.arange(n_rim + 1) / n_rim
            ring = end[None] + c.radius * (np.cos(ang)[:, None, None] * v1[None] + np.sin(ang)[:, None, None] * v2[None])
            out += [(f"torch {c.name} rim", ring[k], ring[k + 1], sag, cut) for k in range(n_rim)]
        out.append((f"torch {c.name}", a, b, c.radius, ok))
    return out


def forearm_segments(fk: FkResult, model: RobotModel):
    """The forearm in ROBROOT: [robot] forearm_capsules posed by the forearm frame (A3 centre,
    fk.forearm), or one capsule A3 -> wrist centre of radius link_radius_mm.forearm."""
    pts = fk.points
    everywhere = np.ones(len(pts), dtype=bool)
    if not model.forearm_capsules:
        return [("forearm", pts[:, 2], pts[:, 3], model.link_radius_mm.get("forearm", 0.0), everywhere)]
    return [(f"forearm ({c.name})", pts[:, 2] + fk.forearm @ np.array(c.a), pts[:, 2] + fk.forearm @ np.array(c.b),
             c.radius, everywhere) for c in model.forearm_capsules]


def robot_segments(fk: FkResult, tcp: np.ndarray, capsules, model: RobotModel):
    """Every link the [cell] check tests, ROBROOT: base, upper arm, forearm, wrist and the torch
    (without its last TORCH_TIP_EXCLUDED_MM)."""
    pts = fk.points  # origin, A2, A3, wrist, flange
    everywhere = np.ones(len(tcp), dtype=bool)
    radius = model.link_radius_mm
    segments = [
        (link, pts[:, i], pts[:, j], radius.get(link, 0.0), everywhere)
        for link, i, j in (("base", 0, 1), ("upper_arm", 1, 2), ("wrist", 3, 4))
    ]
    return segments + forearm_segments(fk, model) + torch_segments(fk, tcp, capsules, model, TORCH_TIP_EXCLUDED_MM)


def segment_box_within(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray, limit: float,
                       iters: int = BOX_SEARCH_ITERS) -> np.ndarray:
    """Whether segments a-b (K,3) come within `limit` of the box lo-hi: the answer
    segment_box_distance(...) < limit gives, without finishing the search for the segments
    already decided. The same golden-section search and the same bounds: at every step the best
    distance seen is an upper bound of the minimum, and that less the bracket (the distance
    changes by at most the segment's length over the whole parameter range) a lower one. A
    segment is settled as soon as the upper bound is under the limit (within) or the lower bound
    is not (clear); most are after the first step."""

    def dist(a_, d_, t):
        p = a_ + t[:, None] * d_
        e = np.maximum(np.maximum(lo - p, 0.0), p - hi)
        return np.sqrt((e * e).sum(axis=1))

    k = a.shape[0]
    out = np.zeros(k, dtype=bool)
    if not k:
        return out
    ab = b - a
    seg_len = np.linalg.norm(ab, axis=1)
    ends = np.minimum(dist(a, ab, np.zeros(k)), dist(a, ab, np.ones(k)))
    gr = (math.sqrt(5.0) - 1.0) / 2.0
    out[ends < limit] = True
    live = np.flatnonzero((ends >= limit) & (ends - seg_len < limit))  # the rest are clear: no point is nearer than ends - length
    x0, x1 = np.zeros(live.size), np.ones(live.size)
    low = np.zeros(live.size)
    for _ in range(iters + 1):
        if not live.size:
            break
        al, dl = a[live], ab[live]
        c, d = x1 - gr * (x1 - x0), x0 + gr * (x1 - x0)
        fc, fd = dist(al, dl, c), dist(al, dl, d)
        left = fc < fd
        x1 = np.where(left, d, x1)
        x0 = np.where(left, x0, c)
        best = np.minimum(np.minimum(fc, fd), ends[live])
        low = best - (x1 - x0) * seg_len[live]
        within = best < limit
        out[live[within]] = True
        go = ~within & (low < limit)  # the others are clear
        live, x0, x1, low = live[go], x0[go], x1[go], low[go]
    # still undecided after the last step: by the lower bound, as segment_box_distance does (it
    # lowers its result by the remaining bracket, so it never misses a collision)
    out[live] = np.maximum(low, 0.0) < limit
    return out


def cell_hits(boxes: list[CellBox], model: RobotModel, segments, valid: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Poses whose links come within their radius + collision_margin_mm of a [cell] box, and what hit."""
    margin = model.collision_margin_mm
    n = len(valid)
    hit = np.zeros(n, dtype=bool)
    what = np.full(n, "", dtype=object)
    if not segments or not boxes:
        return hit, what
    # Prefilter, for all segments at once: a segment's bounding box, grown by its limit, must
    # overlap the cell box (the distance between the two boxes is a lower bound of the true
    # distance). Only the (box, segment) pairs with a pose that close are looked at one by one.
    limits = np.array([r + margin for _, _, _, r, _ in segments])
    seg_a = np.stack([a for _, a, _, _, _ in segments])  # (S, N, 3)
    seg_b = np.stack([b for _, _, b, _, _ in segments])
    seg_lo = np.minimum(seg_a, seg_b) - limits[:, None, None]
    seg_hi = np.maximum(seg_a, seg_b) + limits[:, None, None]
    live = np.stack([u for *_, u in segments]) & valid[None, :]
    is_base = np.array([link == "base" for link, *_ in segments])
    for box in boxes:
        progress.checkpoint()
        lo, hi = np.array(box.min_xyz), np.array(box.max_xyz)
        near = live & np.all((seg_lo <= hi) & (seg_hi >= lo), axis=2)
        # The base stands on whatever box holds ROBROOT (the pedestal): not a collision.
        if bool(np.all(lo - margin <= 0.0) and np.all(0.0 <= hi + margin)):
            near[is_base] = False
        for k in np.flatnonzero(near.any(axis=1)):
            idx = np.flatnonzero(near[k] & ~hit)
            if not idx.size:
                continue
            touched = idx[segment_box_within(seg_a[k, idx], seg_b[k, idx], lo, hi, float(limits[k]))]
            hit[touched] = True
            what[touched] = f"{segments[k][0]} vs {box.name}"
    return hit, what


class AsBuilt:
    """The part as built so far, as obstacles for robot links ([process] bead slabs, work frame):
    a pose at program position (move) k is checked against the beads of moves before k."""

    def __init__(self, moves, starts_work: np.ndarray, ends_work: np.ndarray, proc: ProcessGeometry):
        self.moves, self.starts_work, self.ends_work, self.proc = moves, starts_work, ends_work, proc
        self.dep = np.array([m.deposit and m.start is not None for m in moves])
        # Highest deposited point before each move (the slab top is the programmed path).
        tops = np.where(self.dep, np.maximum(starts_work[:, 2], ends_work[:, 2]), -np.inf)
        # One entry more than there are moves: position len(moves) is after the program, all of it built.
        self.top_before = np.concatenate([[-np.inf], np.maximum.accumulate(tops)])
        self.grids: dict[float, BeadGrid] = {}
        self.coarse: dict[float, BeadGrid | None] = {}

    def coarse_for(self, reach: float) -> BeadGrid | None:
        """The beads as a few spheres, for a first look with a fat link: a link point with no
        sphere (of beads deposited before it) within `reach` has no bead piece within reach
        either. Without this every point of the torch's neck (reach about 39 mm) is compared
        with every bead piece in its grid cell, some 80 mm across: thousands on a densely
        built part (82 % of the planning time of the vase lying on its side, 2026-11-10; with
        it that whole analysis takes 670 s instead of 1490 s, with the same result).

        One sphere per cube of side g that holds a point of a bead's centre line (points taken
        every g/2 along it): centre the cube's, radius g sqrt(3)/2 (the cube) + g/4 (between two
        points) + w/2 (the bead's half width, which also covers its half height), and the
        earliest program position of the beads in it. None where that is no fewer spheres than
        half the bead pieces (a thin link: nothing to gain)."""
        key = round(reach, 1)
        if key not in self.coarse:
            d = self.dep
            w, h = self.proc.bead_width_mm, self.proc.bead_height_mm
            a = self.starts_work[d] - np.array([0.0, 0.0, h / 2.0])  # the slab's centre line (BeadGrid)
            b = self.ends_work[d] - np.array([0.0, 0.0, h / 2.0])
            order = np.flatnonzero(d)
            g = key / COARSE_CUBES_PER_REACH
            n = np.ceil(np.linalg.norm(b - a, axis=1) / (g / 2.0)).astype(np.int64) + 1
            idx = np.repeat(np.arange(len(a)), n)
            k = (np.arange(idx.size) - np.repeat(np.cumsum(n) - n, n))[:, None]
            pts = a[idx] + (b - a)[idx] * (k / np.maximum(n[idx] - 1, 1)[:, None])
            cubes = np.floor(pts / g).astype(np.int64)
            keys = _cell_key(cubes)
            by_key = np.lexsort((order[idx], keys))  # by cube, the earliest bead first
            first = by_key[np.concatenate([[True], np.diff(keys[by_key]) != 0])] if len(keys) else by_key
            grid = None
            if 0 < first.size * 2 <= self.grid_for(key).a.shape[0]:
                radius = g * math.sqrt(3.0) / 2.0 + g / 4.0 + w / 2.0
                # BeadGrid lowers its segments by half the height it is given: raise the centres by it
                centre = (cubes[first] + 0.5) * g + np.array([0.0, 0.0, radius])
                grid = BeadGrid(centre, centre, order[idx][first], 2.0 * radius, 2.0 * radius, key)
            self.coarse[key] = grid
        return self.coarse[key]

    def grid_for(self, reach: float) -> BeadGrid:
        """A grid whose cells suit this query reach: one sized for the forearm's envelope would
        put the whole part in one cell and compare every point with every bead piece. Grids are
        built only when a query needs one (usually no link comes near the part)."""
        key = round(reach, 1)
        if key not in self.grids:
            d = self.dep
            self.grids[key] = BeadGrid(self.starts_work[d], self.ends_work[d], np.flatnonzero(d), self.proc.bead_width_mm,
                                       self.proc.bead_height_mm, key)
        return self.grids[key]

    def bead_text(self, grid: BeadGrid, seg: int) -> str:
        return self.move_text(int(grid.order[seg]))

    def move_text(self, move: int) -> str:
        m = self.moves[move]
        return f"bead {m.bead} (layer {m.layer}, deposited at G-code L{m.source.line})"

    def bead_fields(self, grid: BeadGrid, seg: int) -> dict[str, int]:
        m = self.moves[int(grid.order[seg])]
        return {"bead": int(m.bead), "layer": int(m.layer)}  # type: ignore[arg-type]

    @staticmethod
    def link_segments(fk: FkResult, tcp: np.ndarray, to_work: Frame, capsules, model: RobotModel):
        """Torch (without its last AS_BUILT_TORCH_TIP_MM), wrist and forearm in the work frame.
        Torch first: it is closest to the part, so collisions show up (and stop a check) early;
        the forearm's large envelope makes it the most expensive link, so it goes last."""
        rot, off = _frame_matrix(to_work)
        pts = fk.points @ rot.T + off
        everywhere = np.ones(len(pts), dtype=bool)
        radius = model.link_radius_mm
        segments = [(n, a @ rot.T + off, b @ rot.T + off, r, ok)
                    for n, a, b, r, ok in torch_segments(fk, tcp, capsules, model, AS_BUILT_TORCH_TIP_MM)]
        return segments + [("wrist", pts[:, 3], pts[:, 4], radius.get("wrist", 0.0), everywhere)] + [
            (n, a @ rot.T + off, b @ rot.T + off, r, ok) for n, a, b, r, ok in forearm_segments(fk, model)
        ]

    def link_hits(self, segments, move_of: np.ndarray, valid: np.ndarray, stop=None):
        """Poses (one per entry of move_of, their program position) whose links come within
        clearance_mm of a bead deposited before them. stop(hit) -> reason ends the search early.
        Returns (hit, info, bead fields, bead text per hit pose, the stop reason or "")."""
        proc = self.proc
        n = len(move_of)
        idx_valid = np.flatnonzero(valid & (self.top_before[move_of] > -np.inf))
        hit = np.zeros(n, dtype=bool)
        closest = np.full(n, np.inf)
        info: dict[int, str] = {}
        hit_bead: dict[int, dict[str, int]] = {}
        hit_text: dict[int, str] = {}
        stopped = ""
        # Segments of one radius in a row (the chords of the nozzle's rim) share their step, limit
        # and grid: they are tested together, as rows of (segment, pose).
        groups: list[tuple[float, list]] = []
        for seg in segments:
            if groups and groups[-1][0] == seg[3]:
                groups[-1][1].append(seg)
            else:
                groups.append((seg[3], [seg]))
        for r, members in groups:
            poses = [idx_valid[usable[idx_valid]] for *_, usable in members]
            todo_all = np.concatenate(poses)
            if not todo_all.size:
                continue
            a_all = np.concatenate([a[t] for (_, a, _, _, _), t in zip(members, poses)])
            b_all = np.concatenate([b[t] for (_, _, b, _, _), t in zip(members, poses)])
            link_of = np.repeat(np.arange(len(members)), [t.size for t in poses])
            # Points along the link every `step` mm (coarser for fat links), with half the spacing
            # added to the limit so a hit between two points is never missed.
            step = max(AS_BUILT_STEP_MM, r / AS_BUILT_STEP_PER_RADIUS)
            limit = r + proc.clearance_mm + step / 2.0
            # small chunks only where the caller may stop early (the robot check); else few, large ones
            chunk = AS_BUILT_CHUNK if stop is not None else 16 * AS_BUILT_CHUNK
            for c0 in range(0, todo_all.size, chunk):
                progress.checkpoint()
                todo = todo_all[c0 : c0 + chunk]
                thr = self.top_before[move_of[todo]] + limit
                p, k, _ = band_points(a_all[c0 : c0 + chunk], b_all[c0 : c0 + chunk], thr, step)
                sample = todo[k]
                if not len(p):
                    continue
                coarse = self.coarse_for(limit)
                if coarse is not None:  # only the points near a sphere can be near a bead
                    near, _, _ = coarse.nearest_hits(p, move_of[sample], np.full(len(p), limit))
                    p, k, sample = p[near], k[near], sample[near]
                    if not len(p):
                        if stop is not None:
                            stopped = stop(hit)
                        if stopped:
                            break
                        continue
                link_grid = self.grid_for(limit)
                pi, si, dist = link_grid.nearest_hits(p, move_of[sample], np.full(len(p), limit))
                for i, seg, d, row in zip(sample[pi], si, dist, k[pi] + c0):
                    gap = d - r  # link surface to bead surface
                    if not hit[i] or gap < closest[i]:
                        hit[i], closest[i] = True, gap
                        link = members[int(link_of[row])][0]
                        info[int(i)] = f"{link} comes within {gap:.1f} mm of {self.bead_text(link_grid, int(seg))}"
                        hit_bead[int(i)] = self.bead_fields(link_grid, int(seg))
                        hit_text[int(i)] = self.bead_text(link_grid, int(seg))
                if stop is not None:
                    stopped = stop(hit)
                if stopped:
                    break
            if stopped:
                break
        return hit, info, hit_bead, hit_text, stopped


def lin_sample_count(length_mm, turn_deg, ori_step_deg: float = ORI_SAMPLE_DEG):
    """Samples a LIN is followed at: every SAMPLE_MM of path and every `ori_step_deg` of torch turn
    (a torch turning on the spot moves the wrist a long way over no path at all). The planner and
    the check both use this, with the cell's ori_sample_deg, so they look at a move at the same
    points."""
    return np.maximum(1, np.maximum(np.ceil(np.asarray(length_mm) / SAMPLE_MM - 1e-9),
                                    np.ceil(np.asarray(turn_deg) / ori_step_deg - 1e-9))).astype(int)


def ori_sample_deg(cfg: CellConfig) -> float:
    """Torch turn per sample (deg) for this cell: ORI_SAMPLE_DEG, or less where the torch needs it.

    The torch is rigid with the tool frame, so while the tool turns about the TCP a torch point
    L mm from the TCP moves L x angle between two samples. At a sample an obstacle is seen within
    radius + margin of a capsule (margin: [robot] collision_margin_mm against the cell, [process]
    clearance_mm against the part, the smaller of those in use). Two samples leave no gap between
    them, for an obstacle however thin, while the capsule moves at most 2 (radius + margin). So
    the step is at most 2 (r + margin) / L for every torch capsule, L its end furthest from the
    TCP. The mock cell's torch allows 18 deg and more, so it keeps 5; a long thin torch gets a
    finer step instead of a gap a clamp or a thin wall could pass through."""
    margins = []
    if cfg.section("cell").usable and cfg.section("robot").usable:
        margins.append(cfg.robot().collision_margin_mm)
    if cfg.section("process").usable:
        margins.append(cfg.process().clearance_mm)
    caps = cfg.torch_capsules() or ()
    if not margins or not caps:
        return ORI_SAMPLE_DEG
    fl = flange_to_internal(cfg)
    _, tool_off = tool_in_internal_flange(cfg)
    step = ORI_SAMPLE_DEG
    for c in caps:
        far = max(float(np.linalg.norm(fl @ np.array(c.a) - tool_off)), float(np.linalg.norm(fl @ np.array(c.b) - tool_off)))
        cover = 2.0 * (c.radius + min(margins))
        if far > 0 and cover > 0:
            step = min(step, math.degrees(cover / far))
    return step


def rotation_angle_deg(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Angle between rotations a and b (N,3,3), deg."""
    return np.degrees(np.arccos(np.clip((np.einsum("kij,kij->k", a, b) - 1.0) / 2.0, -1.0, 1.0)))


def _wrap(x):
    return (x + 180.0) % 360.0 - 180.0


class RobotScene:
    """What a posture test needs, built once per program: the model, the frames, the torch, the
    [cell] boxes and the part as built. The pose planner and the regrip check both test postures
    through it, so a posture means the same thing to both."""

    def __init__(self, cfg: CellConfig, moves, use_kernel: bool = True):
        """use_kernel=False: always the numpy reference (the robot check and the moves to HOME, so
        that whatever the kernel decides in the search is tested again by the reference)."""
        self.cfg, self.m, self.moves = cfg, cfg.robot(), moves
        self.limits = np.array(self.m.joint_limits_deg)
        base = cfg.frame("base")
        world_work = base.compose(cfg.frame("work_frame"))
        self.to_work = world_work.inverse()
        self.rot_ww, self.off_ww = _frame_matrix(world_work)
        self.base_rot, _ = _frame_matrix(base)
        self.work_rot = np.array(cfg.frame("work_frame").rotation)
        self.tool_rot, self.tool_off = tool_in_internal_flange(cfg)
        fl = flange_to_internal(cfg)
        self.capsules = tuple(
            TorchCapsule(c.name, tuple(fl @ np.array(c.a)), tuple(fl @ np.array(c.b)), c.radius)  # type: ignore[arg-type]
            for c in cfg.torch_capsules() or ()
        ) or None
        self.boxes = cfg.cell_boxes() if cfg.section("cell").usable else []
        self.ends_work = np.array([m.end for m in moves], dtype=float)
        self.starts_work = np.array([m.start if m.start is not None else m.end for m in moves], dtype=float)
        self.built: AsBuilt | None = None
        if cfg.section("process").usable:
            built = AsBuilt(moves, self.starts_work, self.ends_work, cfg.process())
            if built.dep.any():
                self.built = built
        d = self.m.dims
        tool = float(np.linalg.norm(self.tool_off))
        wrist = abs(d.d6) + tool
        fore = math.hypot(d.d4, d.a3) + wrist
        self.ori_step_deg = ori_sample_deg(cfg)  # torch turn per sample of a LIN (lin_sample_count)
        # how far the furthest point of the arm and torch can be from each axis (mm): the lever a
        # joint step moves it by
        self.lever_mm = np.array([abs(d.a1) + abs(d.a2) + fore, abs(d.a2) + fore, fore, wrist, wrist, wrist])
        self.kernel = kernel.scene(self) if use_kernel else None  # collide / built_hits in Rust, or None: the code below

    def flange_rot(self, pose_rot_base: np.ndarray) -> np.ndarray:
        """Flange rotations (ROBROOT) of tool rotations given in BASE."""
        return self.base_rot @ pose_rot_base @ self.tool_rot.T

    def tcp_of(self, fk: FkResult) -> np.ndarray:
        return fk.points[:, 4] + fk.rotation @ self.tool_off

    def collide(self, q: np.ndarray, move_of: np.ndarray, built: bool = True) -> tuple[np.ndarray, np.ndarray]:
        """Postures q (N,6) at program positions move_of (N,): which collide with the [cell] or with
        the part built before that position, and with what."""
        if self.kernel is not None:
            return self.kernel.collide(q, move_of, built=built)
        n = len(q)
        hit = np.zeros(n, dtype=bool)
        why = np.full(n, "", dtype=object)
        if not n:
            return hit, why
        fk = forward(self.m.dims, q)
        tcp = self.tcp_of(fk)
        if self.boxes:
            h, what = cell_hits(self.boxes, self.m, robot_segments(fk, tcp, self.capsules, self.m), np.ones(n, dtype=bool))
            hit |= h
            why[h] = [f"collision: {w}" for w in what[h]]
        if built and self.built is not None:
            segs = self.built.link_segments(fk, tcp, self.to_work, self.capsules, self.m)
            h, info, *_ = self.built.link_hits(segs, np.asarray(move_of), ~hit)
            for i in np.flatnonzero(h):
                why[i] = f"as-built collision: {info[int(i)]}"
            hit |= h
        return hit, why

    def built_hits(self, q: np.ndarray, move_of: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """collide for the part as built alone (the [cell] is not looked at)."""
        n = len(q)
        hit = np.zeros(n, dtype=bool)
        why = np.full(n, "", dtype=object)
        if not n or self.built is None:
            return hit, why
        if self.kernel is not None:
            return self.kernel.collide(q, move_of, cell=False)
        fk = forward(self.m.dims, q)
        segs = self.built.link_segments(fk, self.tcp_of(fk), self.to_work, self.capsules, self.m)
        hit, info, *_ = self.built.link_hits(segs, np.asarray(move_of), np.ones(n, dtype=bool))
        for i in np.flatnonzero(hit):
            why[i] = f"as-built collision: {info[int(i)]}"
        return hit, why

    def lin_points(self, p0: np.ndarray, p1: np.ndarray, r0: np.ndarray, r1: np.ndarray, n: np.ndarray):
        """The points K LINs are followed at: TCP from p0 to p1 (K,3, work frame), flange rotation
        from r0 to r1 (K,3,3, ROBROOT) the shortest way in proportion to the path, at n (K,) points
        each (the last is the end). Returns (edge index, s, flange rotation, flange position) per point."""
        e = np.repeat(np.arange(len(n)), n)
        k = np.arange(e.size) - np.repeat(np.cumsum(n) - n, n) + 1
        s = k / n[e]
        rel = rotation_log(np.transpose(r0, (0, 2, 1)) @ r1)
        r = r0[e] @ rotation_exp(rel[e] * s[:, None])
        last = k == n[e]
        r[last] = r1[e[last]]  # the end pose exactly
        tcp = (p0[e] + s[:, None] * (p1 - p0)[e]) @ self.rot_ww.T + self.off_ww
        return e, s, r, tcp - r @ self.tool_off

    def follow(self, e: np.ndarray, r: np.ndarray, flange: np.ndarray, q0: np.ndarray, branch) -> tuple[np.ndarray, np.ndarray]:
        """Joints along LINs (lin_points) that start in posture q0 (K,6), in configuration branch
        (one, or one per point): A1/A2/A4/A6 followed continuously from q0, as the arm moves, not
        put back into +-180. Returns (q, reachable) per point."""
        if np.ndim(branch) == 0:
            q, reach = inverse(self.m.dims, r, flange, int(branch))
        else:
            q, reach = np.zeros((len(e), 6)), np.zeros(len(e), dtype=bool)
            for b in np.unique(branch):
                sel = branch == b
                q[sel], reach[sel] = inverse(self.m.dims, r[sel], flange[sel], int(b))
        if not len(e):
            return q, reach
        first = np.flatnonzero(np.r_[True, e[1:] != e[:-1]])
        for j in _UNWRAP:
            steps = _wrap(np.diff(q[:, j], prepend=0.0))
            steps[first] = _wrap(q[first, j] - q0[e[first], j])
            c = np.cumsum(steps)
            q[:, j] = q0[e, j] + c - np.repeat(np.r_[0.0, c[first[1:] - 1]], np.diff(np.r_[first, len(e)]))
        return q, reach

    def lin_faults(self, e: np.ndarray, q: np.ndarray, reach: np.ndarray, q0: np.ndarray) -> np.ndarray:
        """Per point of followed LINs: "" or what the check would fail it for (not collisions)."""
        why = np.full(len(e), "", dtype=object)
        if not len(e):
            return why
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        prev = np.vstack([q[:1], q[:-1]])
        first = np.flatnonzero(np.r_[True, e[1:] != e[:-1]])
        prev[first] = q0[e[first]]
        why[np.abs(q - prev).max(axis=1) > JOINT_FLIP_DEG] = "joint flip (passing a singularity)"
        why[((q < lo) | (q > hi)).any(axis=1)] = "joint limit"
        why[np.abs(q[:, 4]) < self.m.wrist_singularity_deg] = "wrist singularity"
        why[~reach] = "out of reach"
        return why


REGRIP_LIFTS_MM = (0.0, 25.0, 50.0, 100.0, 200.0, 400.0)  # tried in this order; the first that passes is used
REGRIP_STEP_MM = 10.0  # no point of the arm moves further than this between two samples of the joint move


def regrip_motion(scene: RobotScene, move: int, r_from: np.ndarray, q_from: np.ndarray, branch_from: int,
                  r_to: np.ndarray, q_to: np.ndarray, branch_to: int, lift_mm: float) -> dict[str, Any]:
    """The regrip after `move` (plan.Regrip), followed: lift (LIN straight up the work Z, old
    orientation r_from, from posture q_from), joint move (PTP: every joint linear in time) to the
    new posture at the top, lower (LIN, new orientation r_to) to posture q_to. Flange rotations in
    ROBROOT. Returns q (n,6) along it, part per sample (0 lift, 1 joint move, 2 lower), why per
    sample ("" where fine) and the postures at the top. The PTP is sampled so that no point of the
    arm moves more than REGRIP_STEP_MM between samples (joint step x lever), so a thin obstacle is
    not stepped over."""
    p = scene.ends_work[move]
    top = p + np.array([0.0, 0.0, lift_mm])
    one = np.ones(1, dtype=int)
    parts, qs, whys = [], [], []
    q_from, q_to = np.asarray(q_from, dtype=float), np.asarray(q_to, dtype=float)
    q_top_from, q_top_to = q_from, q_to
    if lift_mm > 0:
        n = lin_sample_count(lift_mm, 0.0) * one
        e, _, r, fl = scene.lin_points(p[None], top[None], r_from[None], r_from[None], n)
        q, reach = scene.follow(e, r, fl, q_from[None], branch_from)
        qs.append(q), whys.append(scene.lin_faults(e, q, reach, q_from[None])), parts.append(np.zeros(len(q), dtype=int))
        q_top_from = q[-1]
        # the way down, followed upwards from where it ends
        e, _, r, fl = scene.lin_points(p[None], top[None], r_to[None], r_to[None], n)
        down, reach = scene.follow(e, r, fl, q_to[None], branch_to)
        down_why = scene.lin_faults(e, down, reach, q_to[None])
        q_top_to = down[-1]
    dq = q_top_to - q_top_from
    n_ptp = max(1, int(math.ceil(float(np.abs(np.radians(dq)) @ scene.lever_mm) / REGRIP_STEP_MM)))
    t = np.arange(1, n_ptp + 1)[:, None] / n_ptp
    ptp = q_top_from + t * dq
    lo, hi = scene.limits[:, 0], scene.limits[:, 1]
    ptp_why = np.full(n_ptp, "", dtype=object)
    ptp_why[((ptp < lo) | (ptp > hi)).any(axis=1)] = "joint limit"
    qs.append(ptp), whys.append(ptp_why), parts.append(np.ones(n_ptp, dtype=int))
    if lift_mm > 0:
        qs.append(np.vstack([down[-2::-1], q_to[None]])), whys.append(np.r_[down_why[-2::-1], [""]])
        parts.append(np.full(len(down), 2))
    q, why, part = np.vstack(qs), np.concatenate(whys), np.concatenate(parts)
    hit, what = scene.collide(q, np.full(len(q), move + 1))
    why = np.where((why == "") & hit, what, why)
    return {"q": q, "part": part, "why": why, "q_top_from": q_top_from, "q_top_to": q_top_to}


# The way to and from HOME lifts as a regrip does, but never without a lift: the torch leaves the
# part straight up before the arm swings away (and comes down onto it the same way).
HOME_LIFTS_MM = REGRIP_LIFTS_MM[1:]


def branch_of_joints(dims: RobotDims, q: np.ndarray) -> int:
    """The arm configuration (BRANCHES index) posture q (6,) is in."""
    fk = forward(dims, q)
    joints, reach = inverse_all(dims, fk.rotation, fk.points[:, 4])
    off = np.abs(_wrap(joints[0] - np.asarray(q, dtype=float))).max(axis=1)
    return int(np.argmin(np.where(reach[0], off, np.inf)))


def home_motion(scene: RobotScene, move: int, q_point: np.ndarray, home: np.ndarray, lift_mm: float,
                built_at: int) -> dict[str, Any]:
    """The way between the end point of `move` (the arm in posture q_point) and HOME, followed
    from the point: lift (LIN straight up the work Z, orientation kept), then a joint move (PTP:
    every joint linear in time) from the top to the `home` axes. built_at: the program position
    whose as-built part it is checked against (0: nothing built, len(moves): all of it). Returns
    q (n,6) along it, part per sample (0 lift, 1 joint move), why per sample ("" where fine) and
    the posture at the top. Sampled as a regrip is (regrip_motion)."""
    p = scene.ends_work[move]
    q_point, home = np.asarray(q_point, dtype=float), np.asarray(home, dtype=float)
    q_top = q_point
    qs, whys, parts = [], [], []
    if lift_mm > 0:
        r = forward(scene.m.dims, q_point).rotation[0]
        n = lin_sample_count(lift_mm, 0.0) * np.ones(1, dtype=int)
        e, _, rot, fl = scene.lin_points(p[None], (p + np.array([0.0, 0.0, lift_mm]))[None], r[None], r[None], n)
        q, reach = scene.follow(e, rot, fl, q_point[None], branch_of_joints(scene.m.dims, q_point))
        qs.append(q), whys.append(scene.lin_faults(e, q, reach, q_point[None])), parts.append(np.zeros(len(q), dtype=int))
        q_top = q[-1]
    dq = home - q_top
    n_ptp = max(1, int(math.ceil(float(np.abs(np.radians(dq)) @ scene.lever_mm) / REGRIP_STEP_MM)))
    ptp = q_top + np.arange(1, n_ptp + 1)[:, None] / n_ptp * dq
    lo, hi = scene.limits[:, 0], scene.limits[:, 1]
    ptp_why = np.full(n_ptp, "", dtype=object)
    ptp_why[((ptp < lo) | (ptp > hi)).any(axis=1)] = "joint limit"
    qs.append(ptp), whys.append(ptp_why), parts.append(np.ones(n_ptp, dtype=int))
    q, why, part = np.vstack(qs), np.concatenate(whys), np.concatenate(parts)
    hit, what = scene.collide(q, np.full(len(q), built_at))
    why = np.where((why == "") & hit, what, why)
    return {"q": q, "part": part, "why": why, "q_top": q_top}


def _home_samples(scene: RobotScene, out: dict[str, Any], move: int, start: bool) -> list[dict[str, Any]]:
    """RobotView samples of a home_motion (at most ~40), in the order the arm runs it."""
    step = max(1, len(out["q"]) // 40)
    pick = sorted(set(range(0, len(out["q"]), step)) | {len(out["q"]) - 1}, reverse=start)
    q = out["q"][pick]
    fk = forward(scene.m.dims, q)
    rot, off = _frame_matrix(scene.to_work)
    pts = np.concatenate([fk.points, scene.tcp_of(fk)[:, None, :]], axis=1) @ rot.T + off
    names = ("lower", "ptp") if start else ("lift", "ptp")
    return [{
        "move": move, "s": 0.0 if start else 1.0, "joints": [_r(x, 3) for x in q[k]],
        "points": [[_r(c, 2) for c in pt] for pt in pts[k]],
        "flange_x": [_r(c, 4) for c in fk.rotation[k, :, 0] @ rot.T],
        "flange_z": [_r(c, 4) for c in fk.rotation[k, :, 2] @ rot.T],
        "ok": out["why"][j] == "", "regrip": names[int(out["part"][j])], "home": "start" if start else "end",
    } for k, j in enumerate(pick)]


def home_moves(cfg: CellConfig, plan: Plan, check: RobotCheck) -> tuple[HomeMove | None, HomeMove | None]:
    """[krl] home_at_start / home_at_end: the way from [home] to the first point and from the last
    point to [home] (plan.HomeMove), each with the lowest lift of HOME_LIFTS_MM whose whole motion
    passes: joint limits, reach and wrist along the lift, the [cell], and the part as built (none
    of it before the program, all of it after). A way that cannot be written, or does not pass,
    is a warning on the check and None here: the program is then written without it. The motions
    go into the check's samples, for the 3D view."""
    wanted = [(True, "home_at_start")] * cfg.home_at_start + [(False, "home_at_end")] * cfg.home_at_end
    found: dict[bool, HomeMove | None] = {True: None, False: None}
    if not wanted or not plan.moves:
        return None, None
    names = " / ".join(f"[krl] {key}" for _, key in wanted)

    def skip(reason: str, source=None) -> tuple[None, None]:
        check.diagnostics.append(Diagnostic(Severity.WARNING, "ROBOT_HOME", f"{names}: no move to HOME is written. {reason}", source))
        return None, None

    home = cfg.home_axes()
    if home is None:
        return skip("[home] does not give the axes A1..A6 (or its status is unknown): enter them in Home position")
    if not check.checked or check.move_joints is None:
        return skip(f"The way there needs the robot check, which did not run ({check.view['reason']})")
    if cfg.speeds().regrip_axis_percent is None:
        return skip("[speeds] regrip_axis_percent is not set: the joint move has no speed")
    moves = [p.move for p in plan.moves]
    scene = RobotScene(cfg, moves, use_kernel=False)  # part of the check: the numpy reference
    work = cfg.frame("work_frame")
    samples: list[dict[str, Any]] = check.view["samples"]
    last = len(moves) - 1
    grip = plan.moves[last].regrip
    for start, key in wanted:
        move = 0 if start else last
        pose = plan.moves[move].pose if start or grip is None else grip.pose
        q = plan.start_joints if start else (grip.joints if grip is not None else check.move_joints[last])
        if q is None or not np.isfinite(np.asarray(q, dtype=float)).all():
            continue  # the point itself is out of reach: already an error
        room = cfg.limits().max_xyz[2] - float(scene.ends_work[move, 2])
        out, fail, lift = None, "", 0.0
        for lift in [h for h in HOME_LIFTS_MM if h <= room + 1e-9] or [0.0]:
            out = home_motion(scene, move, np.asarray(q, dtype=float), np.array(home), lift, 0 if start else len(moves))
            bad = np.flatnonzero(out["why"] != "")
            if not bad.size:
                fail = ""
                break
            fail = f"{('lift', 'joint move')[int(out['part'][bad[0]])]}: {out['why'][bad[0]]}"
        assert out is not None
        at = 0 if start else len(samples)
        samples[at:at] = _home_samples(scene, out, move, start)
        if fail:
            what = "from HOME to the first point" if start else "from the last point to HOME"
            check.diagnostics.append(Diagnostic(
                Severity.WARNING, "ROBOT_HOME",
                f"[krl] {key}: the way {what} is not written: no lift up to {lift:g} mm passes the robot check ({fail}). "
                "Check [home] against the cell, or move there by hand", moves[move].source))
            continue
        end = moves[move].end
        found[start] = HomeMove(lift, pose, Frame(*work.apply((end[0], end[1], end[2] + lift)), pose.a, pose.b, pose.c),
                                tuple(float(v) for v in out["q_top"]), tuple(float(v) for v in home), moves[move].source.line)
    return found[True], found[False]


def reference_joints(m: RobotModel) -> np.ndarray:
    """[robot] home_joints (DEFAULT_REFERENCE without them): the pose the branch and the A4/A6 turns
    are chosen nearest to."""
    ref = np.array(m.home_joints or DEFAULT_REFERENCE, dtype=float)
    if abs(ref[4]) < m.wrist_warning_deg:
        # A home with a straight wrist (e.g. the CAD pose) can't pick a wrist configuration:
        # take A5 = +45 from the default reference instead.
        ref[4] = DEFAULT_REFERENCE[4]
    return ref


class _Checker:
    def __init__(self, toolpath: Toolpath, planned: Plan, cfg: CellConfig, model: RobotModel):
        self.tp, self.plan, self.cfg, self.m = toolpath, planned, cfg, model
        self.moves = [p.move for p in planned.moves]
        self.limits = np.array(model.joint_limits_deg)
        self.issues: list[dict] = []
        self.diags: list[Diagnostic] = library_warnings(cfg, model)
        self.dropped = 0
        self.failed: set[str] = set()
        self.as_built = "not_checked"
        m = flange_to_internal(cfg)
        self.capsules = tuple(
            TorchCapsule(c.name, tuple(m @ np.array(c.a)), tuple(m @ np.array(c.b)), c.radius)  # type: ignore[arg-type]
            for c in cfg.torch_capsules() or ()
        ) or None

    # --- sampling ------------------------------------------------------------------------
    def _samples(self) -> None:
        moves = self.moves
        ends = np.array([m.end for m in moves], dtype=float)
        starts = np.array([m.start if m.start is not None else m.end for m in moves], dtype=float)
        lengths = np.linalg.norm(ends - starts, axis=1)
        self.starts_work, self.ends_work, self.lengths = starts, ends, lengths
        base = self.cfg.frame("base")
        tool_rot, tool_off = tool_in_internal_flange(self.cfg)
        base_rot, _ = _frame_matrix(base)
        # Orientation per move: its END pose (constant [orientation]: one distinct rotation). A move
        # whose orientation differs from the one before turns the torch along the way; the samples
        # in between interpolate it (shortest rotation, proportional to the path: LIN, $ORI_TYPE #VAR).
        abc = [(p.pose.a, p.pose.b, p.pose.c) for p in self.plan.moves]
        # A move after a regrip starts in the regrip's orientation, not in the move before's.
        after = [(p.regrip.pose.a, p.regrip.pose.b, p.regrip.pose.c) if p.regrip else k for p, k in zip(self.plan.moves, abc)]
        distinct = {k: i for i, k in enumerate(dict.fromkeys(abc + after))}
        rots = np.array([base_rot @ np.array(Frame(0, 0, 0, *k).rotation) @ tool_rot.T for k in distinct])
        per_move = np.array([distinct[k] for k in abc])
        start_of = np.r_[per_move[:1], [distinct[k] for k in after[:-1]]].astype(int)  # orientation each move starts in
        self.rots, self.per_move = rots, per_move
        # A move is sampled every SAMPLE_MM of path and every ORI_SAMPLE_DEG of torch turn
        # (lin_sample_count).
        turn = np.zeros(len(moves))
        if len(distinct) > 1:
            turn[1:] = rotation_angle_deg(rots[start_of[1:]], rots[per_move[1:]])
        self.move_turn_deg = turn
        self.ori_step_deg = ori_sample_deg(self.cfg)
        n = lin_sample_count(lengths, turn, self.ori_step_deg)
        n[0] = 1  # the first move starts at the unknown robot pose: only its end is checked
        self.move_of = np.repeat(np.arange(len(moves)), n)
        first = np.repeat(np.cumsum(n) - n, n)
        k = np.arange(self.move_of.size) - first + 1
        self.s = k / n[self.move_of]
        self.tcp_work = starts[self.move_of] + self.s[:, None] * (ends - starts)[self.move_of]
        self.spacing = (lengths / n)[self.move_of]  # mm between this sample and the one before
        self.spacing[self.move_of == 0] = 0.0

        # ROBROOT (= WORLD) <- BASE <- work frame; orientation per move from the plan.
        world_work = base.compose(self.cfg.frame("work_frame"))
        rot_ww, off_ww = _frame_matrix(world_work)
        self.tcp = self.tcp_work @ rot_ww.T + off_ww
        self.flange_rot = rots[per_move[self.move_of]]
        turning = np.r_[False, per_move[1:] != start_of[1:]]
        sel = turning[self.move_of] & (self.s < 1.0)
        if sel.any():
            m = self.move_of[sel]
            self.flange_rot[sel] = slerp(rots[start_of[m]], rots[per_move[m]], self.s[sel])
        self.flange = self.tcp - self.flange_rot @ tool_off
        self.vel_mm_s = np.array([p.vel_m_s * 1000.0 for p in self.plan.moves])[self.move_of]
        self.to_work = world_work.inverse()

    # --- IK along the path ------------------------------------------------------------------
    def _solve(self) -> None:
        dims = self.m.dims
        chains = self.plan.chains
        if not chains:  # one chain: the whole program in one configuration
            ref = reference_joints(self.m)
            if self.plan.reference_joints is not None:
                ref = np.array(self.plan.reference_joints, dtype=float)
            if self.plan.branch is not None:
                branch = self.plan.branch
            else:
                joints_all, reach_all = inverse_all(dims, self.flange_rot[:1], self.flange[:1])
                cand = joints_all[0].copy()
                cand[:, _UNWRAP] = _nearest_turn(cand[:, _UNWRAP], ref[_UNWRAP])
                inside = np.all((cand >= self.limits[:, 0]) & (cand <= self.limits[:, 1]), axis=1)
                cost = np.abs(cand - ref).sum(axis=1) + np.where(reach_all[0], 0.0, 1e6) + np.where(inside, 0.0, 1e3)
                branch = int(np.argmin(cost))
            chains = [Chain(0, branch, tuple(float(x) for x in ref))]
        self.chains = chains
        self.branch = chains[0].branch
        n = len(self.move_of)
        self.q, self.reach, self.other_reach = np.zeros((n, 6)), np.zeros(n, dtype=bool), np.zeros(n, dtype=bool)
        self.branch_of = np.zeros(n, dtype=int)
        self.chain_start = np.zeros(n, dtype=bool)  # first sample of a chain after the first: no step into it
        bounds = np.searchsorted(self.move_of, [c.first for c in chains] + [len(self.moves)])
        for k, chain in enumerate(chains):
            a, b = int(bounds[k]), int(bounds[k + 1])
            if a == b:
                continue
            ref = np.array(chain.start_joints, dtype=float)
            q, reach = inverse(dims, self.flange_rot[a:b], self.flange[a:b], chain.branch)
            # Follow the modulo-360 joints along the chain (over reachable samples), from the turn
            # nearest the posture the chain starts in.
            idx = np.flatnonzero(reach)
            if idx.size:
                for j in _UNWRAP:
                    vals = np.degrees(np.unwrap(np.radians(q[idx, j])))
                    vals += 360.0 * np.round((ref[j] - vals[0]) / 360.0)
                    q[idx, j] = vals
            self.q[a:b], self.reach[a:b], self.branch_of[a:b] = q, reach, chain.branch
            other = BRANCHES[chain.branch][0] ^ 1
            _, self.other_reach[a:b] = inverse(dims, self.flange_rot[a:b], self.flange[a:b], other * 4)
            self.chain_start[a] = k > 0

    # --- issues -----------------------------------------------------------------------------
    def _issue(self, kind: str, severity: Severity, mask: np.ndarray, message, group, extra=None, key=None) -> None:
        """Issues for the samples in mask (every one of them is marked not ok).

        Consecutive moves with this issue and the same key(sample) become ONE issue:
        message(sample, count) describes a single move; group(sample) is the short text
        for a run, reported as "<group> on N consecutive moves (Lx-Ly)". extra(sample)
        adds fields to the issue (as-built: the bead hit); by default it is also the key.
        """
        hits = np.flatnonzero(mask)
        if not hits.size:
            return
        self.bad[hits] = True
        if key is None:
            key = (lambda i: tuple(sorted(extra(i).items()))) if extra is not None else (lambda i: None)
        moves, first = np.unique(self.move_of[hits], return_index=True)
        counts = np.bincount(self.move_of[hits], minlength=len(self.moves))[moves]
        samples = hits[first]
        runs: list[list[int]] = []  # indices into moves/samples
        for n, (mv, sample) in enumerate(zip(moves, samples)):
            if runs and mv == moves[runs[-1][-1]] + 1 and key(int(sample)) == key(int(samples[runs[-1][-1]])):
                runs[-1].append(n)
            else:
                runs.append([n])
        for run in runs:
            if len(self.issues) >= MAX_ISSUES:
                self.dropped += 1
                continue
            sample = int(samples[run[0]])
            move, last = self.moves[moves[run[0]]], self.moves[moves[run[-1]]]
            if len(run) == 1:
                text = message(sample, int(counts[run[0]]))
            else:
                text = f"{group(sample)} on {len(run)} consecutive moves (L{move.source.line}\u2013L{last.source.line})"
            issue = {
                "kind": kind,
                "severity": severity.value,
                "move": int(moves[run[0]]),
                "line": move.source.line,
                "message": text,
                "joints": [_r(x, 3) for x in self.q[sample]],
            }
            if len(run) > 1:
                issue["last_move"] = int(moves[run[-1]])
                issue["last_line"] = last.source.line
            if extra is not None:
                issue.update(extra(sample))
            self.issues.append(issue)
            self.diags.append(Diagnostic(severity, f"ROBOT_{kind.upper()}", text, move.source))

    def _check_joints(self) -> None:
        q, reach = self.q, self.reach
        self.bad = np.zeros(q.shape[0], dtype=bool)

        def where(sample: int, count: int) -> str:
            return f"{count} sample(s) on this move" if count > 1 else f"at {self.s[sample]:.0%} of the move"

        unreachable = ~reach
        config = unreachable & self.other_reach
        self._issue(
            "config_change",
            Severity.ERROR,
            config,
            lambda i, c: f"reachable only in another arm configuration than {branch_name(self.branch_of[i])} "
            f"({where(i, c)}); a KUKA LIN cannot change configuration",
            lambda i: f"reachable only in another arm configuration than {branch_name(self.branch_of[i])} "
            "(a KUKA LIN cannot change configuration)",
        )
        self._issue(
            "unreachable",
            Severity.ERROR,
            unreachable & ~self.other_reach,
            lambda i, c: f"out of reach of the {self.m.name} ({where(i, c)})",
            lambda i: f"out of reach of the {self.m.name}",
        )
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        over = reach[:, None] & ((q < lo) | (q > hi))

        def limit_text(i: int, c: int) -> str:
            parts = [f"A{j + 1}={q[i, j]:.1f} outside [{lo[j]:g}, {hi[j]:g}]" for j in np.flatnonzero(over[i])]
            return f"joint limit: {', '.join(parts)} ({where(i, c)})"

        def limit_group(i: int) -> str:
            parts = [f"A{j + 1} outside [{lo[j]:g}, {hi[j]:g}]" for j in np.flatnonzero(over[i])]
            return f"joint limit: {', '.join(parts)}"

        self._issue(
            "joint_limit",
            Severity.ERROR,
            over.any(axis=1),
            limit_text,
            limit_group,
            key=lambda i: tuple(np.flatnonzero(over[i])),
        )

        a5 = np.abs(q[:, 4])
        sing = reach & (a5 < self.m.wrist_singularity_deg)
        self._issue(
            "singularity",
            Severity.ERROR,
            sing,
            lambda i, c: f"wrist singularity: |A5|={a5[i]:.2f} deg < {self.m.wrist_singularity_deg:g} ({where(i, c)})",
            lambda i: f"wrist singularity: |A5| < {self.m.wrist_singularity_deg:g} deg",
        )
        near = reach & ~sing & (a5 < self.m.wrist_warning_deg)
        self._issue(
            "singularity",
            Severity.WARNING,
            near,
            lambda i, c: f"near wrist singularity: |A5|={a5[i]:.2f} deg < {self.m.wrist_warning_deg:g} ({where(i, c)})",
            lambda i: f"near wrist singularity: |A5| < {self.m.wrist_warning_deg:g} deg",
        )

        # Joint flips: a big jump between neighbouring samples (shoulder singularity, or
        # the wrist passing A5 = 0 between two samples).
        dq = np.zeros_like(q)
        dq[1:] = np.abs(np.diff(q, axis=0))
        both = np.zeros_like(reach)
        both[1:] = reach[1:] & reach[:-1]
        both &= (self.move_of != 0) & ~self.chain_start  # a regrip in between: not a step of a LIN
        flip = both & (dq.max(axis=1) > JOINT_FLIP_DEG)
        self._issue(
            "singularity",
            Severity.ERROR,
            flip,
            lambda i, c: f"joint flip: A{int(np.argmax(dq[i])) + 1} jumps {dq[i].max():.0f} deg within "
            f"{self.spacing[i]:.1f} mm (passing a singularity) ({where(i, c)})",
            lambda i: "joint flip: a joint jumps more than "
            f"{JOINT_FLIP_DEG:g} deg between samples (passing a singularity)",
        )

        if self.m.max_speed_deg_s is not None:
            # Time per sample from $VEL.CP alone: an estimate that ignores acceleration and the
            # orientation speed limits ($VEL.ORI1/ORI2, set by BAS(#INITMOV); Soo does not know
            # them). A move that turns the torch more degrees than it travels mm takes as long as
            # its turn does at $VEL.ORI, so $VEL.CP says nothing about it: not estimated, and
            # said so, rather than a joint speed nobody would see.
            vmax = np.array(self.m.max_speed_deg_s)
            dt = np.where(self.spacing > 0, self.spacing / np.maximum(self.vel_mm_s, 1e-9), np.inf)
            speed = dq / dt[:, None]
            turning = (self.move_turn_deg > np.maximum(self.lengths, 0.0) * self.ori_step_deg / SAMPLE_MM)
            turning[0] = False
            fast = both & ~flip & (speed > vmax).any(axis=1)
            skipped = np.unique(self.move_of[fast & turning[self.move_of]])
            fast &= ~turning[self.move_of]

            def speed_text(i: int, c: int) -> str:
                j = int(np.argmax(speed[i] / vmax))
                return (f"A{j + 1} needs ~{speed[i, j]:.0f} deg/s > {vmax[j]:g} deg/s, estimated from $VEL.CP "
                        f"(ignores acceleration and the orientation speed $VEL.ORI1/2) ({where(i, c)})")

            self._issue(
                "joint_speed",
                Severity.WARNING,
                fast,
                speed_text,
                lambda i: "joint speed above [robot] max_speed_deg_s, estimated from $VEL.CP "
                "(ignores acceleration and the orientation speed $VEL.ORI1/2)",
            )
            if skipped.size:
                lines = ", ".join(f"L{self.moves[k].source.line}" for k in skipped[:8]) + (" ..." if skipped.size > 8 else "")
                self.diags.append(Diagnostic(
                    Severity.INFO, "ROBOT_SPEED_ORIENTATION",
                    f"joint speed not estimated on {skipped.size} move(s) that mostly turn the torch ({lines}): "
                    "$VEL.CP would call them too fast, but the controller times a turn by the orientation speed "
                    "($VEL.ORI1/ORI2), which Soo does not know. Expect them to take longer than the cycle-time estimate",
                    self.moves[int(skipped[0])].source))
        else:
            self.diags.append(
                Diagnostic(Severity.INFO, "ROBOT_SPEED_NOT_CHECKED", "joint speed not checked: [robot] has no max_speed_deg_s")
            )

    def _torch_segments(self, fk: FkResult, exclude_mm: float) -> list[tuple[str, np.ndarray, np.ndarray, float, np.ndarray]]:
        return torch_segments(fk, self.tcp, self.capsules, self.m, exclude_mm)

    def _check_tool_geometry(self) -> None:
        """The capsules come from the real torch, the TCP from [tool] frame: they must agree,
        else the torch is checked somewhere it isn't."""
        if not self.capsules:
            return
        _, tcp = tool_in_internal_flange(self.cfg)
        gaps = [(point_segment_distance(tcp, np.array(c.a), np.array(c.b)) - c.radius, c.name) for c in self.capsules]
        gap, name = min(gaps)
        if gap > TORCH_TCP_MISMATCH_MM:
            self.diags.append(
                Diagnostic(
                    Severity.WARNING,
                    "ROBOT_TORCH_TCP",
                    f"the [tool] TCP is {gap:.0f} mm from the torch ([tool] torch_capsules, nearest: {name}); a TCP "
                    "at the wire tip is a stick-out (~10-25 mm) beyond the nozzle. The TCP frame and the torch "
                    "geometry disagree, so the torch collision check is not where the real torch is",
                )
            )

    def _check_collisions(self, fk: FkResult) -> None:
        if not self.cfg.section("cell").usable:
            self.diags.append(Diagnostic(Severity.INFO, "ROBOT_CELL_UNKNOWN", "collisions not checked: [cell] is unknown"))
            return
        boxes = self.cfg.cell_boxes()
        if not boxes:
            return
        radius = self.m.link_radius_mm
        missing = [
            k for k in ("base", "upper_arm", "forearm", "wrist", "torch") if k not in radius
            and not (k == "torch" and self.capsules) and not (k == "forearm" and self.m.forearm_capsules)
        ]
        if missing:
            words = [k.replace("_", " ") for k in missing]  # "base, upper arm, forearm, wrist and torch"
            names = words[0] if len(words) == 1 else f"{', '.join(words[:-1])} and {words[-1]}"
            why = " and no [tool] torch_capsules" if missing == ["torch"] else ""
            self.diags.append(
                Diagnostic(
                    Severity.INFO,
                    "ROBOT_LINK_RADIUS",
                    f"{names} {'has' if len(missing) == 1 else 'have'} no radius in [robot] link_radius_mm{why}: "
                    f"checked as {'its centre line' if len(missing) == 1 else 'centre lines'} plus the "
                    f"{self.m.collision_margin_mm:g} mm margin",
                )
            )
        margin = self.m.collision_margin_mm
        hit, what = cell_hits(boxes, self.m, robot_segments(fk, self.tcp, self.capsules, self.m), self.reach)
        if hit.any():
            self.failed.add("cell")
        self._issue(
            "collision",
            Severity.ERROR,
            hit,
            lambda i, c: f"collision: {what[i]} (within the {margin:g} mm margin; "
            f"{c} sample(s) on this move)",
            lambda i: f"collision: {what[i]} (within the {margin:g} mm margin)",
            key=lambda i: what[i],
        )

    def _check_as_built(self, fk: FkResult) -> None:
        if not self.cfg.section("process").usable:
            self.diags.append(
                Diagnostic(Severity.INFO, "ROBOT_AS_BUILT_NOT_CHECKED", "as-built collision: NOT CHECKED ([process] is unknown)")
            )
            return
        self.as_built = "checked"
        proc = self.cfg.process()
        scene = AsBuilt(self.moves, self.starts_work, self.ends_work, proc)
        if not scene.dep.any():
            return
        dep, top_before, grid_for, bead_text, bead_fields = scene.dep, scene.top_before, scene.grid_for, scene.bead_text, scene.bead_fields
        tcp = self.tcp_work
        segments = scene.link_segments(fk, self.tcp, self.to_work, self.capsules, self.m)

        def stop(hit: np.ndarray) -> str:
            colliding = np.unique(self.move_of[hit]).size
            if colliding >= AS_BUILT_MAX_COLLIDING_MOVES:
                return f"after collisions on {colliding} moves"
            return ""

        hit, info, hit_bead, hit_text, stopped = scene.link_hits(segments, self.move_of, self.reach, stop)
        allowance = f"needs {proc.clearance_mm:g} mm clearance (checked with a {AS_BUILT_STEP_MM / 2:g} mm sampling allowance)"
        self._issue(
            "collision",
            Severity.ERROR,
            hit,
            lambda i, c: f"as-built collision: {info[i]}; {allowance} ({c} sample(s) on this move)",
            lambda i: f"as-built collision: robot too close to {hit_text[i]}; {allowance}",
            extra=hit_bead.__getitem__,
        )

        # The TCP of travel moves (the first move starts at the unknown pose: skipped), in chunks
        # of moves under the same budget and early stop as the links.
        travel = np.flatnonzero(~np.array([m.deposit for m in self.moves]) & (np.arange(len(self.moves)) > 0))
        travel = travel[top_before[travel] > -np.inf]
        tcp_hit = np.zeros(len(tcp), dtype=bool)
        tcp_info: dict[int, str] = {}
        tcp_bead: dict[int, dict[str, int]] = {}
        tcp_text: dict[int, str] = {}
        limit = proc.clearance_mm + AS_BUILT_TCP_STEP_MM / 2.0
        sample_key = self.move_of + self.s * 0.999
        for c0 in range(0, 0 if stopped else travel.size, AS_BUILT_CHUNK):
            chunk = travel[c0 : c0 + AS_BUILT_CHUNK]
            p, k, t = band_points(self.starts_work[chunk], self.ends_work[chunk], top_before[chunk] + limit, AS_BUILT_TCP_STEP_MM)
            move = chunk[k]
            along = t * self.lengths[move]
            after_bead = np.array([self.moves[m - 1].deposit for m in move], dtype=bool)
            before_bead = np.array([m + 1 < len(self.moves) and self.moves[m + 1].deposit for m in move], dtype=bool)
            # Next to a bead start or end the wire tip is where material is: no clearance is asked
            # there. But it must not be inside material: a travel move that drags the tip through an
            # earlier bead on its way to a start is a collision however short it is. (Before, these
            # stretches were not tested at all.)
            join = (after_bead & (along < AS_BUILT_JOIN_MM)) | (before_bead & (self.lengths[move] - along < AS_BUILT_JOIN_MM))
            if not len(p):
                continue
            grid = grid_for(limit)
            pi, si, dist = grid.nearest_hits(p, move, np.where(join, -AS_BUILT_INSIDE_MM, limit))
            # Report each move once, at its closest point, on the robot sample nearest to it.
            nearest = np.lexsort((dist, move[pi]))
            pi, si, dist = pi[nearest], si[nearest], dist[nearest]
            for m, first in zip(*np.unique(move[pi], return_index=True)):
                target = m + t[pi[first]] * 0.999
                pos = np.clip(np.searchsorted(sample_key, target), 1, len(sample_key) - 1)
                i = pos if abs(sample_key[pos] - target) < abs(sample_key[pos - 1] - target) else pos - 1
                if self.move_of[i] != m:
                    i = pos if self.move_of[pos] == m else pos - 1
                tcp_hit[i] = True
                tcp_info[int(i)] = (f"travel TCP passes {dist[first]:.1f} mm from {bead_text(grid, int(si[first]))}" if dist[first] >= 0
                                    else f"travel TCP goes {-dist[first]:.1f} mm into {bead_text(grid, int(si[first]))}")
                tcp_bead[int(i)] = bead_fields(grid, int(si[first]))
                tcp_text[int(i)] = bead_text(grid, int(si[first]))
            colliding = np.unique(self.move_of[hit | tcp_hit]).size
            if colliding >= AS_BUILT_MAX_COLLIDING_MOVES:
                stopped = f"after collisions on {colliding} moves"
            if stopped:
                break
        self._issue(
            "collision",
            Severity.ERROR,
            tcp_hit,
            lambda i, c: f"as-built collision: {tcp_info[i]}; needs {proc.clearance_mm:g} mm clearance "
            f"(checked with a {AS_BUILT_TCP_STEP_MM / 2:g} mm sampling allowance)",
            lambda i: f"as-built collision: travel TCP too close to {tcp_text[i]}; needs "
            f"{proc.clearance_mm:g} mm clearance",
            extra=tcp_bead.__getitem__,
        )
        if stopped:
            self.failed.add("as_built")
            self.diags.append(
                Diagnostic(
                    Severity.ERROR,
                    "ROBOT_AS_BUILT_INCOMPLETE",
                    f"as-built collision check stopped {stopped}: the rest of the path was not checked against "
                    "the deposited part. Fix the reported collisions (often the torch orientation or tool) and check again",
                )
            )
        if hit.any() or tcp_hit.any():
            self.failed.add("as_built")

    def _check_regrips(self) -> None:
        """Every regrip of the plan (plan.Regrip), followed again from the plan's own numbers: the
        lift, the joint move and the way down, each sample against the joint limits, the [cell] and
        the part as built. The joint move must also end where the plan says it does."""
        self.regrips: dict[int, dict[str, Any]] = {}
        todo = [i for i, p in enumerate(self.plan.moves) if p.regrip is not None]
        if not todo:
            return
        scene = RobotScene(self.cfg, self.moves, use_kernel=False)  # the check: the numpy reference
        base_rot, _ = _frame_matrix(self.cfg.frame("base"))
        last = np.r_[np.flatnonzero(np.diff(self.move_of)), self.move_of.size - 1]
        for i in todo:
            g = self.plan.moves[i].regrip
            k = int(last[i])
            move = self.moves[i]
            if not self.reach[k]:
                continue  # the move before it is already an error
            r_to = base_rot @ np.array(Frame(0, 0, 0, g.pose.a, g.pose.b, g.pose.c).rotation) @ scene.tool_rot.T
            out = regrip_motion(scene, i, self.rots[self.per_move[i]], self.q[k], int(self.branch_of[k]), r_to,
                                np.array(g.joints), g.branch, g.lift_mm)
            self.regrips[i] = out
            bad = np.flatnonzero(out["why"] != "")
            text = None
            kind = "collision"
            if float(np.abs(out["q_top_to"] - np.array(g.joints_top)).max()) > 0.01:
                kind, text = "joint_limit", "the joint move's target is not the posture the plan gives for it"
            elif bad.size:
                why = str(out["why"][bad[0]])
                part = ("lift", "joint move", "lower")[int(out["part"][bad[0]])]
                text = f"{part}: {why}"
                if "collision" not in why:
                    kind = "singularity" if "singularity" in why or "flip" in why else ("unreachable" if "reach" in why else "joint_limit")
                else:
                    self.failed.add("as_built" if why.startswith("as-built") else "cell")
            if text is None:
                continue
            self.bad[k] = True
            message = f"regrip after this move (lift {g.lift_mm:g} mm, joint move, lower) fails: {text}"
            self.issues.append({"kind": kind, "severity": Severity.ERROR.value, "move": i, "line": move.source.line,
                                "message": message, "joints": [_r(x, 3) for x in out["q"][bad[0] if bad.size else 0]]})
            self.diags.append(Diagnostic(Severity.ERROR, "ROBOT_REGRIP", message, move.source))

    # --- output ---------------------------------------------------------------------------
    def run(self) -> RobotCheck:
        steps = (self._samples, self._solve, self._check_joints, self._check_tool_geometry)
        progress.phase("check", "Robot check", len(steps) + 2)
        for k, step in enumerate(steps):
            progress.advance(k)
            step()
        fk = forward(self.m.dims, self.q)
        progress.advance(len(steps))
        self._check_collisions(fk)
        progress.advance(len(steps) + 1)
        self._check_as_built(fk)
        self._check_regrips()
        if self.dropped:
            self.diags.append(
                Diagnostic(Severity.INFO, "ROBOT_ISSUES_TRUNCATED", f"{self.dropped} more robot issue(s) not listed")
            )
        self.diags.insert(
            0,
            Diagnostic(
                Severity.INFO,
                "ROBOT_ROBROOT_ASSUMED",
                f"robot check with the {self.m.status.value} [robot] model ({self.m.source}); ROBROOT is assumed "
                "to equal WORLD and the A1/A4/A6 sign conventions are not yet confirmed on the controller",
            ),
        )
        last = np.r_[np.flatnonzero(np.diff(self.move_of)), self.move_of.size - 1]
        move_joints = np.where(self.reach[last, None], self.q[last], np.nan)
        return RobotCheck(self._view(fk), self.diags, self.failed, move_joints)

    def _view(self, fk: FkResult) -> dict[str, Any]:
        n = self.q.shape[0]
        keep = np.zeros(n, dtype=bool)
        issue_idx = np.flatnonzero(self.bad)[:MAX_SAMPLES_OUT]
        keep[issue_idx] = True
        room = MAX_SAMPLES_OUT - issue_idx.size
        rest = np.flatnonzero(~keep)
        if room > 0 and rest.size:
            step = max(1, math.ceil(rest.size / room))
            keep[rest[::step][:room]] = True
        sel = np.flatnonzero(keep)

        rot, off = _frame_matrix(self.to_work)
        pts = np.concatenate([fk.points[sel], self.tcp[sel, None, :]], axis=1) @ rot.T + off
        fx = fk.rotation[sel, :, 0] @ rot.T
        fz = fk.rotation[sel, :, 2] @ rot.T
        q = self.q[sel]
        samples = [
            {
                "move": int(self.move_of[i]),
                "s": _r(self.s[i], 4),
                "joints": [_r(x, 3) for x in q[k]],
                "points": [[_r(c, 2) for c in p] for p in pts[k]],
                "flange_x": [_r(c, 4) for c in fx[k]],
                "flange_z": [_r(c, 4) for c in fz[k]],
                "ok": not bool(self.bad[i]),
            }
            for k, i in enumerate(sel)
        ]
        if self.regrips:  # the regrip's own motion, after the samples of its move (for the 3D view)
            merged = []
            for sample in samples:
                merged.append(sample)
            out_samples = []
            ends = {i: max(k for k, smp in enumerate(merged) if smp["move"] == i) for i in self.regrips
                    if any(smp["move"] == i for smp in merged)}
            after = {k: i for i, k in ends.items()}
            for k, sample in enumerate(merged):
                out_samples.append(sample)
                if k not in after:
                    continue
                g = self.regrips[after[k]]
                step = max(1, len(g["q"]) // 40)  # at most ~40 samples per regrip
                pick = sorted(set(range(0, len(g["q"]), step)) | {len(g["q"]) - 1})
                gq = g["q"][pick]
                gfk = forward(self.m.dims, gq)
                gtcp = gfk.points[:, 4] + gfk.rotation @ tool_in_internal_flange(self.cfg)[1]
                gpts = np.concatenate([gfk.points, gtcp[:, None, :]], axis=1) @ rot.T + off
                for n_, j in enumerate(pick):
                    out_samples.append({
                        "move": after[k], "s": 1.0, "joints": [_r(x, 3) for x in gq[n_]],
                        "points": [[_r(c, 2) for c in pt] for pt in gpts[n_]],
                        "flange_x": [_r(c, 4) for c in gfk.rotation[n_, :, 0] @ rot.T],
                        "flange_z": [_r(c, 4) for c in gfk.rotation[n_, :, 2] @ rot.T],
                        "ok": g["why"][j] == "", "regrip": ("lift", "ptp", "lower")[int(g["part"][j])],
                    })
            samples = out_samples
        ok = self.reach
        summary = {
            "min_abs_a5_deg": _r(np.abs(self.q[ok, 4]).min(), 3) if ok.any() else None,
            "joint_ranges_used_deg": [[_r(self.q[ok, j].min(), 3), _r(self.q[ok, j].max(), 3)] for j in range(6)]
            if ok.any()
            else None,
            "branch": branch_name(self.branch),
            "as_built": self.as_built,
        }
        boxes = self.cfg.cell_boxes() if self.cfg.section("cell").usable else []
        return {
            "status": "checked",
            "reason": None,
            "model": _model_dict(self.m, self.cfg),
            "base_in_work": _frame_dict(self.to_work),
            "home_joints": list(self.m.home_joints) if self.m.home_joints else None,
            "samples": samples,
            "issues": self.issues,
            "summary": summary,
            "cell": _cell_in_work(boxes, self.to_work),
            "cell_mesh_url": robots.cell_mesh_url(self.cfg.cell_pack()),
        }


def check_labels(cfg: CellConfig | None, check: RobotCheck | None) -> dict[str, str]:
    """checks.reachability / singularities / collisions / as_built_collisions / joint_speed texts."""
    if check is None or not check.checked:
        reason = check.view["reason"] if check else "not run"
        text = f"NOT CHECKED ({reason})"
        return {
            "reachability": text,
            "singularities": text,
            "collisions": text,
            "as_built_collisions": text,
            "joint_speed": text,
        }
    assert cfg is not None
    status = cfg.section("robot").status
    basis = "nominal model, NOT VERIFIED" if status is Status.MOCK else "verified model"
    kinds = {i["kind"] for i in check.view["issues"] if i["severity"] == "error"}
    warn = {i["kind"] for i in check.view["issues"] if i["severity"] == "warning"}

    def label(names: set[str], extra: str = "") -> str:
        if kinds & names:
            return f"FAILED ({basis})"
        return f"passed ({basis}{extra})" + (" with warnings" if warn & names else "")

    def collision_label(name: str, section: str, unverified: str, what: str = "") -> str:
        if not cfg.section(section).usable:
            return f"NOT CHECKED ([{section}] is unknown)"
        extra = f"; {unverified} NOT VERIFIED" if cfg.section(section).status is Status.MOCK else ""
        extra += f"; {what}" if what else ""
        return f"FAILED ({basis}{extra})" if name in check.failed else f"passed ({basis}{extra})"

    bead = ""
    if cfg.section("process").usable:  # say which bead the growing part was modelled with
        proc = cfg.process()
        bead = f"bead {proc.bead_width_mm:g} x {proc.bead_height_mm:g} mm"

    return {
        "reachability": label({"unreachable", "joint_limit", "config_change"}),
        "singularities": label({"singularity"}),
        "collisions": collision_label("cell", "cell", "cell boxes"),
        "as_built_collisions": collision_label("as_built", "process", "bead geometry", bead),
        "joint_speed": label({"joint_speed"}, "; estimated from $VEL.CP, orientation speed not included")
        if cfg.robot().max_speed_deg_s
        else "NOT CHECKED ([robot] has no max_speed_deg_s)",
    }
