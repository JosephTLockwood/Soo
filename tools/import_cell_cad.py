#!/usr/bin/env python3
"""3D model of the ARC3D cell's own robot and torch for Soo, from the cell CAD (STEP).

DEV-ONLY. Needs gmsh (OpenCASCADE STEP import + surface mesher) in the venv:

    .venv\\Scripts\\python -m pip install gmsh

gmsh is NOT an app dependency: only this tool imports it, so it is not in pyproject's
dependencies and PyInstaller does not bundle it into Soo.exe. STEP files are untrusted
data: they are read (gmsh/OpenCASCADE and tools/step_inventory.py), never executed. Run
isolated, from the repo root:

    .venv\\Scripts\\python -I tools\\import_cell_cad.py --robot <KR_6_R1840-2_arc_HW_V01.step> --torch <Weld_Torch.step>

ROBOT -> catalog.json entry kr6_r1840_2_arc_hw_cell + meshes/kr6_r1840_2_arc_hw_cell/visual.glb
* The STEP robot is one part, 10 solids "Body1".."Body10", in KUKA HOME (0, -90, 90, 0, 0, 0).
  Its part frame is ROBROOT: base underside on the A1 axis, X forward, Z up
  (docs/cell_cad_findings.md section 8).
* Solids are assigned to links by LINK_BODIES, from the joint axes found on each solid
  (section 8): a solid belongs to the link that carries it between two joint axes.
* The chain cell_urdf() (KUKA joint values, Soo's JOINT_SIGN directions) is checked the
  same way as KUKA's own models: import_kuka_robots.derive() must give exactly the config's
  [robot] dims and validate() must reproduce Soo's FK at HOME, zeros, limits and 200
  random poses.
* Each link's triangles are moved from the HOME pose into its link frame, simplified to the
  library's triangle budget and written in the library's visual.glb format.
* The catalog's cell entry gets meshes / urdf / validation; import_kuka_robots.py keeps
  them on later runs while the [robot] dims stay the same.

TORCH -> torches.json + meshes/<torch id>/visual.glb
* Weld_Torch.step is the torch stack in its own frame (the same frame and part placements
  as in Cell_ASM.step). The torch frame is put on the flange by TORCH_IN_FLANGE: origin =
  flange face centre (the adapter's counterbore floor seats on the flange spigot), X along
  the flange X, neck bent towards flange -Z (the clocking of the cell CAD at A6 = 0).
* Nominal TCP = free end of the modelled wire, KUKA tool frame relative to the FLANGE with
  tool +X along the wire's working direction. NOMINAL FROM CAD, NOT A MEASURED TCP.
* Collision capsules (body, neck, nozzle) in the flange frame: radius = largest distance of
  the mesh vertices of the parts in CAPSULE_PARTS from the capsule's segment, rounded up to
  1 mm. Vertices behind the flange face (inside the hollow wrist) are left to the wrist capsule.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import tomllib
from dataclasses import dataclass
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))

import import_kuka_robots as kuka  # noqa: E402
import step_inventory as si  # noqa: E402
sys.path.insert(0, str(TOOLS.parent / "src"))
from arc3d_krl.frames import abc_to_matrix, matrix_to_abc  # noqa: E402
from arc3d_krl.robot import KUKA_FLANGE_IN_INTERNAL  # noqa: E402

ROOT = TOOLS.parent
ROBOTS = ROOT / "src" / "arc3d_krl" / "robots"
CONFIG = ROOT / "config" / "mock_cell.toml"

ROBOT_PRODUCT = "KR_6_R1840-2_arc_HW_V01"
# Solid -> link. Evidence (docs/cell_cad_findings.md section 8): Body8 carries A1 only (base);
# Body6/7/9 are fixed accessories at the base's rear; Body1 carries A1 + A2 (carousel);
# Body3 A2 + A3 (upper arm); Body2 A3 + the A4 bearing (arm housing, link 3); Body10 A4 + A5
# (forearm tube, turns with A4); Body4 A5 + A6 (wrist); Body5 A6 only (flange).
LINK_BODIES = {
    "base_link": ("Body8", "Body6", "Body7", "Body9"),
    "link_1": ("Body1",),
    "link_2": ("Body3",),
    "link_3": ("Body2",),
    "link_4": ("Body10",),
    "link_5": ("Body4",),
    "link_6": ("Body5",),
}
BODY_MATCH_TOL_MM = 15.0  # gmsh mesh box vs STEP vertex/arc box (B-spline bulges differ a little)
# Robot mesh before simplification: coarse enough to stay well under a million triangles.
ROBOT_MESH = {"size_min": 3.0, "size_max": 40.0, "curvature": 10}

TORCH_ID = "fronius_mtb500i_w_r45_l209_h107"
TORCH_NAME = "Fronius MTB 500i W R/45°/L209/H107, CrashBox /i PAP XL"
TORCH_ROOT = "260911_181116 (1)"
TORCH_BUDGET = 4000
TORCH_MESH = {"size_min": 0.5, "size_max": 8.0, "curvature": 12}
# Torch frame (Weld_Torch.step) in the flange frame. Origin: the adapter Z0158881_S has 6 x
# dia 4 dowel pins on the flange's dia 58 hole circle and a dia 65 x 4 mm counterbore for the
# flange's r 32.5 spigot; the counterbore floor (adapter z = 4) is the torch frame origin and
# seats on the flange face. Rotation Rx(+90): torch Y = flange Z, so the neck (torch -Y)
# points to flange -Z, the clocking in Cell_ASM.step at A6 = 0 (neck down at HOME, confirmed by
# the team's assembly screenshot 2026-10-21). This is Soo's internal flange frame (X out of the
# flange); torches.json also lists the TCP and capsules in KUKA's $FLANGE convention (*_kuka).
TORCH_IN_FLANGE = (0.0, 0.0, 0.0, 0.0, 0.0, 90.0)  # x, y, z, a, b, c (KUKA ABC)


def _to_kuka_frame(f: dict) -> dict:
    """A frame in the internal flange frame (X out) -> KUKA's $FLANGE convention (Z out)."""
    m = KUKA_FLANGE_IN_INTERNAL.T
    pos = m @ np.array([f["x"], f["y"], f["z"]])
    a, b, c = matrix_to_abc(tuple(map(tuple, m @ np.array(abc_to_matrix(f["a"], f["b"], f["c"])))))
    return {"x": _r(pos[0]), "y": _r(pos[1]), "z": _r(pos[2]), "a": _r(a + 0.0), "b": _r(b + 0.0), "c": _r(c + 0.0)}
ADAPTER = "Z0158881_S"
ADAPTER_SEAT_Z_MM = 4.0  # counterbore depth: adapter local z of the counterbore floor
NECK = "Z0134684_3D_EXPORT_S"
NECK_SHOULDER_Z_MM = 12.0  # neck's clamping shoulder plane (dia 35), local z
NOZZLE = "Z0146786_S"  # gas nozzle, dia 25 / bore 17 x 61 mm; local x = 0 is its front face
TIP = "Z0212469_SLEEVE_M8X1_5_S"  # contact tip (holder), ends at local x = its box max
WIRE = "260911_181116"  # dia 1.2 x 17 mm rod: the wire stick-out
DARK_PARTS = ("Z0158881_S", "Z0146436_S", "Z0175000_S", "BZ0009_MUTTER_S")  # adapter, CrashBox, body
CATALOGUE_L_H_MM = (209.0, 107.0)
# Collision capsules: segment ends and which parts each one stands for. The body segment runs
# from the flange face to the end of the torch body Z0175000 (x 100.5); the neck from there to
# the back of the nozzle; the nozzle to its front face. The wire (the stick-out, next to the
# TCP) is in none: the robot check leaves the space around the TCP out anyway.
BODY_CAPSULE_END_X = 100.0
CAPSULE_PARTS = {
    "body": ("Z0158881_S", "Z0146436_S", "Z0175000_S", "BZ0009_MUTTER_S"),
    "neck": ("Z0134684_3D_EXPORT_S",),
    "nozzle": ("Z0146786_S", "Z0212469_SLEEVE_M8X1_5_S"),
}


# --- meshing -----------------------------------------------------------------------------


@dataclass
class Volume:
    tag: int
    parts: list  # list[kuka.Part], positions in mm in the STEP part / assembly frame
    lo: np.ndarray
    hi: np.ndarray


def mesh_step(path: Path, size_min: float, size_max: float, curvature: int) -> list[Volume]:
    """Surface triangles of every solid in a STEP file (mm). Faces without a STEP colour
    are the paint ("shell"), faces with one are dark parts ("dark")."""
    try:
        import gmsh
    except ImportError:
        raise SystemExit("this dev tool needs gmsh: .venv\\Scripts\\python -m pip install gmsh") from None
    gmsh.initialize(["-noenv"])
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("Geometry.OCCImportLabels", 1)
        gmsh.option.setString("Geometry.OCCTargetUnit", "MM")
        gmsh.model.occ.importShapes(str(path), highestDimOnly=True)
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", curvature)
        gmsh.option.setNumber("Mesh.MeshSizeMin", size_min)
        gmsh.option.setNumber("Mesh.MeshSizeMax", size_max)
        gmsh.option.setNumber("Mesh.Algorithm", 6)
        gmsh.model.mesh.generate(2)
        tags, coords, _ = gmsh.model.mesh.getNodes()
        index = np.full(int(tags.max()) + 1, -1, dtype=np.int64)
        index[tags.astype(np.int64)] = np.arange(len(tags))
        allp = coords.reshape(-1, 3)
        out = []
        for _, vtag in gmsh.model.getEntities(3):
            tris: dict[str, list[np.ndarray]] = {"shell": [], "dark": []}
            for _, s in gmsh.model.getBoundary([(3, vtag)], oriented=False, recursive=False):
                cls = "shell" if gmsh.model.getColor(2, s)[3] == 0 else "dark"
                types, _, nodes = gmsh.model.mesh.getElements(2, s)
                for t, n in zip(types, nodes):
                    if t == 2:  # 3-node triangles
                        tris[cls].append(index[n.astype(np.int64)].reshape(-1, 3))
            parts = []
            for cls, lists in tris.items():
                if lists:
                    t = np.concatenate(lists)
                    used, local = np.unique(t, return_inverse=True)
                    parts.append(kuka.Part(cls, allp[used].copy(), local.reshape(-1, 3)))
            if parts:
                pts = np.concatenate([p.positions for p in parts])
                out.append(Volume(vtag, parts, pts.min(0), pts.max(0)))
        return out
    finally:
        gmsh.finalize()


def match_volumes(volumes: list[Volume], boxes: dict[str, tuple]) -> dict[str, Volume]:
    """Name -> volume by bounding box (one to one)."""
    out: dict[str, Volume] = {}
    for vol in volumes:
        dev = {n: float(max(np.abs(vol.lo - b[0]).max(), np.abs(vol.hi - b[1]).max())) for n, b in boxes.items()}
        name = min(dev, key=dev.get)
        if dev[name] > BODY_MATCH_TOL_MM:
            raise SystemExit(f"gmsh volume {vol.tag} matches no STEP solid (closest {name}, {dev[name]:.1f} mm)")
        if name in out:
            raise SystemExit(f"two gmsh volumes match {name}")
        out[name] = vol
    missing = set(boxes) - set(out)
    if missing:
        raise SystemExit(f"STEP solids without a gmsh volume: {sorted(missing)}")
    return out


def inventory(path: Path) -> si.Analyzer:
    m = si.StepModel()
    m.load(str(path))
    an = si.Analyzer(m)  # converts to mm whatever the file's unit
    an.run()
    return an


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


# --- robot ---------------------------------------------------------------------------------


def cell_urdf(robot: dict) -> kuka.Urdf:
    """Chain of the cell robot (metres, rad), joint value = KUKA axis value. Directions are
    Soo's JOINT_SIGN: A1, A4, A6 about -Z / -X, A2, A3, A5 about +Y."""
    d = {k: float(v) / 1000.0 for k, v in robot["dims"].items()}
    lim = [(math.radians(lo), math.radians(hi)) for lo, hi in robot["joint_limits_deg"]]
    vel = [math.radians(v) for v in robot.get("max_speed_deg_s", [0.0] * 6)]
    spec = [  # name, parent, child, xyz (parent link frame), axis
        ("joint_1", "base_link", "link_1", (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
        ("joint_2", "link_1", "link_2", (d["a1"], 0.0, d["d1"]), (0.0, 1.0, 0.0)),
        ("joint_3", "link_2", "link_3", (d["a2"], 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("joint_4", "link_3", "link_4", (0.0, 0.0, d["a3"]), (-1.0, 0.0, 0.0)),
        ("joint_5", "link_4", "link_5", (d["d4"], 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("joint_6", "link_5", "link_6", (d["d6"], 0.0, 0.0), (-1.0, 0.0, 0.0)),
    ]
    joints = [
        kuka.Joint(n, "revolute", p, c, kuka.Origin(xyz), np.array(ax), lim[i][0], lim[i][1], vel[i] or None)
        for i, (n, p, c, xyz, ax) in enumerate(spec)
    ]
    joints.append(kuka.Joint("link6-flange", "fixed", "link_6", "flange", kuka.Origin(), np.array([1.0, 0.0, 0.0])))
    links = {n: {"visual": None, "collision": None} for n in ["base_link"] + [f"link_{i}" for i in range(1, 7)] + ["flange"]}
    return kuka.Urdf("kr6_r1840_2_arc_hw_cell", links, joints)


def build_robot(step: Path, budget: int) -> dict:
    robot = tomllib.loads(CONFIG.read_text(encoding="utf-8"))["robot"]
    an = inventory(step)
    pd = next((p for p in an.pd_product if an.pd_name(p) == ROBOT_PRODUCT), None)
    if pd is None:
        raise SystemExit(f"{step.name}: no product {ROBOT_PRODUCT!r}")
    bodies = {b["name"]: b["bbox"] for b in an.geom_info[pd]["bodies"]}
    want = {b for names in LINK_BODIES.values() for b in names}
    if set(bodies) != want:
        raise SystemExit(f"{step.name}: solids {sorted(bodies)} are not the expected {sorted(want)}")
    if an.root_occ[0].world != si.IDENTITY:
        raise SystemExit(f"{step.name}: the robot part is not at the file origin")

    urdf = cell_urdf(robot)
    kin = kuka.derive(urdf)
    dims = {k: float(v) for k, v in robot["dims"].items()}
    if any(abs(kin.dims_mm[k] - dims[k]) > 1e-6 for k in dims):
        raise SystemExit(f"chain dims {kin.dims_mm} differ from [robot] dims {dims}")
    check = kuka.validate(kin)
    if not check["passed"]:
        raise SystemExit(f"chain does not reproduce Soo's FK: {check}")
    print(f"chain ok: dims {kin.dims_mm}; FK check {check}")

    print(f"meshing {step.name} with gmsh ...")
    vols = match_volumes(mesh_step(step, **ROBOT_MESH), {n: (np.array(b[0]), np.array(b[1])) for n, b in bodies.items()})
    frames, _ = kuka.chain_frames(kin.chain, np.radians(kuka.HOME))
    links: dict[str, list] = {}
    for link, names in LINK_BODIES.items():
        T = np.linalg.inv(frames[link])  # robot frame (m) -> link frame at HOME
        parts = [kuka.Part(p.cls, p.positions, p.tris) for n in names for p in vols[n].parts]
        links[link] = kuka.merge_classes(
            [kuka.Part(p.cls, (p.positions / 1000.0 @ T[:3, :3].T + T[:3, 3]) * 1000.0, p.tris) for p in parts]
        )
    dense = sum(len(p.tris) for ps in links.values() for p in ps)
    simplified, cell = kuka.simplify_model(links, budget)
    out = ROBOTS / "meshes" / kuka.CELL_ID / "visual.glb"
    info = kuka.write_glb(simplified, out)
    info["cell_mm"] = round(cell, 2)
    print(f"robot mesh: {dense} -> {info['triangles']} triangles, {info['bytes'] / 1e3:.0f} kB -> {out}")

    catalog = json.loads((ROBOTS / "catalog.json").read_text(encoding="utf-8"))
    entry = next(r for r in catalog["robots"] if r["id"] == kuka.CELL_ID)
    entry.update(
        {
            "meshes": {"file": "visual.glb", **info},
            "urdf": kuka.urdf_export(kin),
            "validation": check,
            "notes": [],
            "mesh_source": {
                "file": step.name,
                "sha256": sha256(step),
                "generated_by": "tools/import_cell_cad.py",
                "link_bodies": {k: list(v) for k, v in LINK_BODIES.items()},
                "dense_triangles": dense,
            },
            "source": "Dims and meshes: cell CAD (KR_6_R1840-2_arc_HW_V01.step, docs/cell_cad_findings.md section 8), "
            "dims matching KUKA datasheet 0000-355-822 V3.1; limits and speeds: same datasheet. NOT VERIFIED on the cell",
        }
    )
    kuka.write_catalog(catalog, ROBOTS)
    # the importer must reproduce this entry from config + previous catalog
    if kuka.cell_robot_entry(catalog) != entry:
        raise SystemExit("import_kuka_robots.cell_robot_entry() would not keep this entry")
    return entry


# --- torch ---------------------------------------------------------------------------------


def _frame(x, y, z, a, b, c) -> np.ndarray:
    T = np.eye(4)
    A, B, C = np.radians([a, b, c])
    rz = np.array([[math.cos(A), -math.sin(A), 0], [math.sin(A), math.cos(A), 0], [0, 0, 1]])
    ry = np.array([[math.cos(B), 0, math.sin(B)], [0, 1, 0], [-math.sin(B), 0, math.cos(B)]])
    rx = np.array([[1, 0, 0], [0, math.cos(C), -math.sin(C)], [0, math.sin(C), math.cos(C)]])
    T[:3, :3] = rz @ ry @ rx
    T[:3, 3] = (x, y, z)
    return T


def _abc(R: np.ndarray) -> tuple[float, float, float]:
    b = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if abs(math.cos(b)) < 1e-9:
        return 0.0, math.degrees(b), math.degrees(math.atan2(-R[1, 2], R[1, 1]))
    return math.degrees(math.atan2(R[1, 0], R[0, 0])), math.degrees(b), math.degrees(math.atan2(R[2, 1], R[2, 2]))


def _r(v: float, nd: int = 2) -> float:
    return round(float(v), nd) + 0.0


def _seg_dist(x: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    d = b - a
    t = np.clip(((x - a) @ d) / max(float(d @ d), 1e-12), 0.0, 1.0)
    return np.linalg.norm(x - (a + t[:, None] * d), axis=1)


def build_torch(step: Path, budget: int) -> dict:
    an = inventory(step)
    occ = {o.product: o for o in an.occurrences}
    if TORCH_ROOT not in occ or occ[TORCH_ROOT].path:
        raise SystemExit(f"{step.name}: top assembly {TORCH_ROOT!r} not found")

    def mat(o) -> np.ndarray:
        return np.array(o.world)

    def point(o, local) -> np.ndarray:
        return (mat(o) @ np.array([*local, 1.0]))[:3]

    F = _frame(*TORCH_IN_FLANGE)  # torch frame -> flange frame
    # mounting: adapter axis = torch X through the origin, counterbore floor at the origin
    ad = occ[ADAPTER]
    seat = point(ad, (0.0, 0.0, ADAPTER_SEAT_Z_MM))
    ad_axis = mat(ad)[:3, 2]
    if np.linalg.norm(seat) > 0.01 or abs(ad_axis[0] - 1.0) > 1e-9:
        raise SystemExit(f"adapter seat {seat} / axis {ad_axis}: not on the torch frame origin / X")
    wire = occ[WIRE]
    w_len = float(wire.geom_box_local[1][0] - wire.geom_box_local[0][0])
    w_dia = float(wire.geom_box_local[1][1] - wire.geom_box_local[0][1])
    w_dir = mat(wire)[:3, 0]
    tip = point(wire, (w_len, 0.0, 0.0))
    nozzle = occ[NOZZLE]
    noz_front = point(nozzle, (0.0, 0.0, 0.0))
    noz_len = float(nozzle.geom_box_local[1][0])
    noz_back = point(nozzle, (noz_len, 0.0, 0.0))
    ct_front = point(occ[TIP], (float(occ[TIP].geom_box_local[1][0]), 0.0, 0.0))
    shoulder_x = float(point(occ[NECK], (0.0, 0.0, NECK_SHOULDER_Z_MM))[0])
    L, H = float(tip[0] - shoulder_x), float(-tip[1])
    print(f"torch: wire {w_len:.2f} mm long, dia {w_dia:.2f} mm, tip {np.round(tip, 3)}, dir {np.round(w_dir, 4)}; "
          f"nozzle front {np.round(noz_front, 2)}, contact tip front {np.round(ct_front, 2)}; "
          f"L {L:.2f} (from neck shoulder x {shoulder_x:.2f}), H {H:.2f}")
    if abs(L - CATALOGUE_L_H_MM[0]) > 0.5 or abs(H - CATALOGUE_L_H_MM[1]) > 0.5:
        raise SystemExit(f"L/H {L:.2f}/{H:.2f} do not match the catalogue {CATALOGUE_L_H_MM}")

    # nominal TCP in the flange frame, tool X = wire working direction, tool Y = flange Y
    tip_f = (F @ np.array([*tip, 1.0]))[:3]
    x = F[:3, :3] @ w_dir
    y = np.array([0.0, 1.0, 0.0]) - x[1] * x
    y /= np.linalg.norm(y)
    R = np.column_stack([x, y, np.cross(x, y)])
    a, b, c = _abc(R)
    tcp = {"x": _r(tip_f[0]), "y": _r(tip_f[1]), "z": _r(tip_f[2]), "a": _r(a), "b": _r(b), "c": _r(c)}
    print(f"nominal TCP (flange): {tcp}")

    print(f"meshing {step.name} with gmsh ...")
    boxes = {o.product: (np.array(o.geom_box_world[0]), np.array(o.geom_box_world[1]))
             for o in an.occurrences if o.geom_box_world is not None}
    vols = match_volumes(mesh_step(step, **TORCH_MESH), boxes)
    parts = []
    flange_pts: dict[str, np.ndarray] = {}
    for name, vol in vols.items():
        cls = "dark" if name in DARK_PARTS else "shell"
        moved = [kuka.Part(cls, p.positions @ F[:3, :3].T + F[:3, 3], p.tris) for p in vol.parts]
        parts += moved
        flange_pts[name] = np.concatenate([p.positions for p in moved])

    # capsules (flange frame)
    to_f = lambda v: (F @ np.array([*v, 1.0]))[:3]  # noqa: E731
    segs = {
        "body": (np.zeros(3), np.array([BODY_CAPSULE_END_X, 0.0, 0.0])),
        "neck": (np.array([BODY_CAPSULE_END_X, 0.0, 0.0]), to_f(noz_back)),
        "nozzle": (to_f(noz_back), to_f(noz_front)),
    }
    capsules = []
    for name, (a_, b_) in segs.items():
        pts = np.concatenate([flange_pts[n] for n in CAPSULE_PARTS[name]])
        pts = pts[pts[:, 0] >= 0.0]  # behind the flange face = inside the hollow wrist
        d = _seg_dist(pts, a_, b_)
        r = float(math.ceil(d.max()))
        capsules.append({"name": name, "a": [_r(v) for v in a_], "b": [_r(v) for v in b_], "radius": r})
        print(f"capsule {name}: {np.round(a_, 2)} -> {np.round(b_, 2)} r {r:g} (p95 {np.percentile(d, 95):.1f}, {d.size} vertices)")

    dense = sum(len(p.tris) for p in parts)
    simplified, cell = kuka.simplify_model({"torch": kuka.merge_classes(parts)}, budget)
    out = ROBOTS / "meshes" / TORCH_ID / "visual.glb"
    info = kuka.write_glb(simplified, out)
    info["cell_mm"] = round(cell, 2)
    print(f"torch mesh: {dense} -> {info['triangles']} triangles, {info['bytes'] / 1e3:.0f} kB -> {out}")

    tf = dict(zip("xyzabc", TORCH_IN_FLANGE))
    return {
        "id": TORCH_ID,
        "name": TORCH_NAME,
        "status": "NOMINAL FROM CAD - NOT A MEASURED TCP",
        "source": {"file": step.name, "sha256": sha256(step), "generated_by": "tools/import_cell_cad.py"},
        "frame": "flange",
        "torch_frame_in_flange": tf,
        "mount": "torch frame origin = flange face centre: adapter Z0158881_S counterbore (dia 65 x 4) over the "
                 "flange spigot, 6 x dia 4 pins in the flange's dia 58 holes; clocking from Cell_ASM.step (neck to "
                 "flange -Z at A6 = 0)",
        "tcp_nominal": tcp,
        "wire": {"diameter_mm": _r(w_dia), "stickout_mm": _r(w_len), "direction_in_flange": [_r(v, 4) for v in x]},
        "nozzle_front_in_flange": [_r(v) for v in to_f(noz_front)],
        "contact_tip_front_in_flange": [_r(v) for v in to_f(ct_front)],
        "catalogue_check": {"L_mm": _r(L), "H_mm": _r(H), "from": "neck shoulder plane (Z0134684_3D_EXPORT_S z = 12)"},
        "capsules": capsules,
        # The same TCP and capsules in KUKA's $FLANGE convention (Z out of the flange): what goes
        # into [tool] frame / torch_capsules, comparable with the numbers on the smartPAD.
        "tcp_kuka": _to_kuka_frame(tcp),
        "capsules_kuka": [
            {**c, "a": [_r(v) for v in KUKA_FLANGE_IN_INTERNAL.T @ np.array(c["a"])],
             "b": [_r(v) for v in KUKA_FLANGE_IN_INTERNAL.T @ np.array(c["b"])]}
            for c in capsules
        ],
        "capsule_method": "radius = max distance of the mesh vertices of the capsule's parts (x >= 0 in the flange "
                          "frame) from its segment, rounded up to 1 mm",
        "capsule_parts": {k: list(v) for k, v in CAPSULE_PARTS.items()},
        "meshes": {"file": "visual.glb", **info, "dense_triangles": dense},
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--robot", type=Path, help="KR_6_R1840-2_arc_HW_V01.step (robot alone, HOME pose)")
    ap.add_argument("--torch", type=Path, help="Weld_Torch.step (torch stack in its own frame)")
    ap.add_argument("--budget", type=int, default=kuka.TRIANGLE_BUDGET, help="robot triangles")
    ap.add_argument("--torch-budget", type=int, default=TORCH_BUDGET, help="torch triangles")
    args = ap.parse_args(argv)
    if not args.robot and not args.torch:
        ap.error("give --robot and/or --torch")
    if args.robot:
        build_robot(args.robot, args.budget)
    if args.torch:
        torch = build_torch(args.torch, args.torch_budget)
        data = {"schema": 1, "generated_by": "tools/import_cell_cad.py", "torches": [torch]}
        (ROBOTS / "torches.json").write_text(json.dumps(data, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"wrote {ROBOTS / 'torches.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
