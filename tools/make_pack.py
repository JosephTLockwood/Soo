#!/usr/bin/env python3
"""Make Soo packs (.soopack: robot, torch or cell) from STEP files. Format: docs/PACKS.md.

DEV-ONLY. Needs gmsh (OpenCASCADE STEP import + surface mesher) and numpy in the venv:

    .venv\\Scripts\\python -m pip install gmsh

gmsh is NOT an app dependency: Soo.exe only reads finished packs. STEP files are untrusted
data: they are read (gmsh/OpenCASCADE and tools/step_inventory.py), never executed. Run
isolated, from the repo root:

    .venv\\Scripts\\python -I tools\\make_pack.py robot <robot.step> <recipe.toml> [--out build\\packs]
    .venv\\Scripts\\python -I tools\\make_pack.py torch <torch.step> <recipe.toml>
    .venv\\Scripts\\python -I tools\\make_pack.py cell  <cell.step>  <recipe.toml> [--no-mesh]
    .venv\\Scripts\\python -I tools\\make_pack.py export            # Soo's own robot, torch and cell as packs

Recipes (TOML, examples in tools/pack_recipes/) hold what a STEP file cannot say: names,
datasheet values, which solids belong to which link, the pose the CAD is in, how the torch
sits on the flange. Every pack is validated with Soo's own importer (arc3d_krl.packs.read_pack)
before it is written, so a pack this tool writes is one Soo accepts.

ROBOT: the chain is Soo's (KUKA offset arm + spherical wrist) built from the recipe's dims
(tools/import_cell_cad.py cell_urdf), checked like KUKA's own models (derive() gives back the
dims, validate() reproduces Soo's FK at 204 poses). The solids are assigned to links by name,
meshed with gmsh, matched to the STEP solids by bounding box, moved from the CAD pose into
their link frames and simplified to the library budget. Line-up checks (fail loudly): every
joint axis must pass through its link's mesh, and the flange link's outer face must be the
flange plane. Collision radii: from the recipe, or "auto" (p95 of the mesh about Soo's
capsule segments, labelled auto).

TORCH: the STEP is moved onto the flange by the recipe's mount transform. TCP: given, or
"wire_tip" (the free end of a thin rod part, tool +X along it, as tools/import_cell_cad.py
finds it on the Fronius torch). Capsules: given, or "auto" (2-3 capsules along the torch's
centreline, sized to the mesh, labelled auto). The pack carries TCP and capsules in KUKA's $FLANGE
convention (Z out of the flange, as [tool] and the smartPAD); the mesh stays in Soo's internal
flange frame (X out of the flange), like the built-in torch's.

CELL: collision boxes are the bounding boxes of named products / instances, put in ROBROOT
through the robot's placement in the assembly (as in docs/cell_cad_findings.md). An optional
decimated display mesh of chosen products, in ROBROOT.

EXPORT: Soo's built-in cell robot (catalog kr6_r1840_2_arc_hw_cell), torch (torches.json)
and the [cell] boxes of config/mock_cell.toml, as packs (ids get a suffix, default "_pack":
Soo refuses packs that reuse a built-in id).

NOTHING in a pack is verified on the real cell. Soo sets every section filled from a pack to Mock.
"""

from __future__ import annotations

import argparse
import datetime as dt
import itertools
import json
import math
import sys
import tempfile
import tomllib
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(ROOT / "src"))

import import_cell_cad as cad  # noqa: E402
import import_kuka_robots as kuka  # noqa: E402
import step_inventory as si  # noqa: E402

from arc3d_krl import __version__, packs, robots  # noqa: E402
from arc3d_krl.robot import KUKA_FLANGE_IN_INTERNAL  # noqa: E402

TOOL = "tools/make_pack.py"
DEFAULT_OUT = ROOT / "build" / "packs"  # build/ is gitignored
AXIS_TOL_MM = 15.0  # a joint axis must pass this close to its link's mesh box
FLANGE_TOL_MM = 2.0  # the flange link's outer face vs the flange plane
WIRE_MAX_DIA_MM = 3.0  # "wire_tip": the wire is a rod at most this thick ...
WIRE_MIN_SLENDER = 4.0  # ... and at least this many times longer than thick
AUTO_SPINE_SLICES = 24


def fail(msg: str) -> SystemExit:
    return SystemExit(f"make_pack: {msg}")


def _manifest(kind: str, pack: dict, data: dict, notes: list[str]) -> dict:
    for k in ("id", "name", "source"):
        if not isinstance(pack.get(k), str) or not pack[k].strip():
            raise fail(f"recipe [pack] needs {k}")
    m = {
        "format_version": packs.FORMAT_VERSION,
        "kind": kind,
        "id": pack["id"],
        "name": pack["name"],
        "source": pack["source"],
        "created": dt.date.today().isoformat(),
        "created_by": {"tool": TOOL, "version": __version__},
        kind: data,
    }
    notes = list(pack.get("notes", [])) + notes
    if notes:
        m["notes"] = notes
    return m


def write_pack(manifest: dict, files: dict[str, bytes], out_dir: Path) -> Path:
    """Validate with Soo's own importer, then write <out>/<id>.soopack."""
    data = packs.build_pack(manifest, files)
    try:
        packs.read_pack(data)
    except packs.PackError as exc:
        raise fail("Soo would reject this pack:\n  - " + "\n  - ".join(exc.reasons)) from None
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"{manifest['id']}{packs.EXTENSION}"
    out.write_bytes(data)
    print(f"wrote {out} ({len(data) / 1e3:.0f} kB)")
    return out


def _glb_bytes(links: dict[str, list], budget: int) -> tuple[bytes, dict]:
    simplified, cell = kuka.simplify_model(links, budget)
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "visual.glb"
        info = kuka.write_glb(simplified, out)
        blob = out.read_bytes()
    info["cell_mm"] = round(cell, 2)
    return blob, info


def _frame_matrix(f: dict | None) -> np.ndarray:
    f = f or {}
    return cad._frame(*(float(f.get(k, 0.0)) for k in "xyzabc"))


# --- STEP solids -------------------------------------------------------------------------------


def step_solids(an: si.Analyzer, product: str | None) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Every solid of the file with its bounding box in the file frame (mm). Names: with
    `product`, the body names of that one part ("Body1" ...); else "<product>" for a one-solid
    product, "<product>/<body>" otherwise (repeated instances get "#2", "#3" ...)."""
    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    occs = [o for o in an.occurrences if an.geom_info.get(o.pd, {}).get("bodies")]
    if product:
        occs = [o for o in occs if o.product == product]
        if len(occs) != 1:
            raise fail(f"product {product!r}: {len(occs)} occurrences with solids, need exactly 1")
    seen: dict[str, int] = {}
    for o in occs:
        bodies = an.geom_info[o.pd]["bodies"]
        for b in bodies:
            body = b["name"] or f"#{b['item']}"
            name = body if product else (o.product if len(bodies) == 1 else f"{o.product}/{body}")
            seen[name] = seen.get(name, 0) + 1
            if seen[name] > 1:
                name = f"{name}#{seen[name]}"
            lo, hi = si.box_transform(o.world, b["bbox"])
            out[name] = (np.array(lo), np.array(hi))
    return out


def assign(solids: dict, groups: dict[str, list[str]], ignore: list[str]) -> dict[str, list[str]]:
    """Group -> solid names. A recipe name matches a solid name exactly, its product part
    ("<product>" of "<product>/<body>"), or a repeated instance ("name#2"). Every solid must
    land in exactly one group or in `ignore`."""

    def matches(pattern: str) -> list[str]:
        return [s for s in solids if s == pattern or s.split("#")[0] == pattern or s.split("/")[0] == pattern]

    out: dict[str, list[str]] = {}
    owner: dict[str, str] = {}
    problems = []
    for group, names in list(groups.items()) + [("(ignore)", ignore)]:
        for n in names:
            hit = matches(n)
            if not hit:
                problems.append(f"{group}: {n!r} matches no solid")
            for s in hit:
                if s in owner:
                    problems.append(f"solid {s!r} is in both {owner[s]} and {group}")
                owner[s] = group
                out.setdefault(group, []).append(s)
    left = sorted(set(solids) - set(owner))
    if left:
        problems.append(f"solids not assigned (add them to a group or to ignore): {', '.join(left)}")
    if problems:
        raise fail("solid assignment:\n  - " + "\n  - ".join(problems) + f"\n  solids in the file: {', '.join(sorted(solids))}")
    out.pop("(ignore)", None)
    return out


def mesh_solids(step: Path, solids: dict, mesh: dict) -> dict[str, cad.Volume]:
    print(f"meshing {step.name} with gmsh ...")
    opts = {"size_min": 3.0, "size_max": 40.0, "curvature": 10} | {k: mesh[k] for k in ("size_min", "size_max", "curvature") if k in mesh}
    return cad.match_volumes(cad.mesh_step(step, **opts), solids)


def _moved(parts: list, T: np.ndarray) -> list:
    return [kuka.Part(p.cls, p.positions @ T[:3, :3].T + T[:3, 3], p.tris) for p in parts]


# --- robot -------------------------------------------------------------------------------------


def _line_hits_box(d: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> bool:
    """Does the line through the origin along d pass through the box [lo, hi]?"""
    t0, t1 = -np.inf, np.inf
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if not lo[k] <= 0.0 <= hi[k]:
                return False
        else:
            a, b = sorted((lo[k] / d[k], hi[k] / d[k]))
            t0, t1 = max(t0, a), min(t1, b)
    return t0 <= t1


def make_robot(step: Path, recipe: dict, out_dir: Path) -> Path:
    r, st = recipe.get("robot", {}), recipe.get("step", {})
    for k in ("dims_mm", "joint_limits_deg"):
        if k not in r:
            raise fail(f"recipe [robot] needs {k} (from the robot's datasheet)")
    cfg = {"dims": r["dims_mm"], "joint_limits_deg": r["joint_limits_deg"]}
    if "max_speed_deg_s" in r:
        cfg["max_speed_deg_s"] = r["max_speed_deg_s"]
    urdf = cad.cell_urdf(cfg)
    kin = kuka.derive(urdf)
    dims = {k: float(v) for k, v in r["dims_mm"].items()}
    if any(abs(kin.dims_mm[k] - dims[k]) > 1e-6 for k in dims):
        raise fail(f"chain dims {kin.dims_mm} differ from the recipe's {dims}")
    check = kuka.validate(kin)
    if not check["passed"]:
        raise fail(f"chain does not reproduce Soo's FK: {check}")
    print(f"chain ok: dims {kin.dims_mm}; FK check {check}")

    groups = recipe.get("links", {})
    want = ["base_link"] + [f"link_{i}" for i in range(1, 7)]
    if sorted(groups) != sorted(want):
        raise fail(f"recipe [links] needs exactly {', '.join(want)} (ignore = [...] for solids to leave out)")
    an = cad.inventory(step)
    solids = step_solids(an, st.get("product"))
    groups = assign(solids, {k: list(v) for k, v in groups.items()}, list(recipe.get("ignore", {}).get("solids", [])))
    vols = mesh_solids(step, {n: solids[n] for g in groups.values() for n in g}, st.get("mesh", {}))

    pose = [float(v) for v in st.get("cad_pose_deg", kuka.HOME)]
    C = _frame_matrix(st.get("cad_frame"))  # STEP frame -> ROBROOT (mm)
    frames, _ = kuka.chain_frames(kin.chain, np.radians(pose))
    links: dict[str, list] = {}
    for link in want:
        T = np.linalg.inv(frames[link])  # ROBROOT (m) -> link frame at the CAD pose
        T[:3, 3] *= 1000.0
        parts = [p for n in groups[link] for p in vols[n].parts]
        links[link] = kuka.merge_classes(_moved(_moved(parts, C), T))

    # line-up checks: each joint axis passes through its link's mesh; the flange link ends at the flange plane
    problems = []
    for j in (j for j in kin.chain if j.movable):
        pts = np.concatenate([p.positions for p in links[j.child]])
        lo, hi = pts.min(0) - AXIS_TOL_MM, pts.max(0) + AXIS_TOL_MM
        ok = _line_hits_box(j.axis / np.linalg.norm(j.axis), lo, hi)
        print(f"  {j.name} axis through {j.child} mesh: {'yes' if ok else 'NO'}")
        if not ok:
            problems.append(f"the {j.name} axis misses the {j.child} mesh: wrong solids in [links] {j.child}, wrong dims or cad_pose_deg")
    flange = np.concatenate([p.positions for p in links["link_6"]])
    face = float(flange[:, 0].max())
    print(f"  flange link outer face at x = {face:+.3f} mm in the flange frame")
    if abs(face) > FLANGE_TOL_MM:
        problems.append(f"the link_6 mesh ends {face:+.2f} mm from the flange plane (limit {FLANGE_TOL_MM} mm): check d6, cad_pose_deg and cad_frame")
    if problems:
        raise fail("the meshes do not line up with the chain:\n  - " + "\n  - ".join(problems))

    dense = sum(len(p.tris) for ps in links.values() for p in ps)
    blob, info = _glb_bytes(links, int(st.get("budget", kuka.TRIANGLE_BUDGET)))
    print(f"robot mesh: {dense} -> {info['triangles']} triangles, {info['bytes'] / 1e3:.0f} kB")

    data = {k: r[k] for k in ("family", "arc", "reach_mm", "max_speed_deg_s", "home_joints") if k in r}
    data |= {"dims_mm": dims, "joint_limits_deg": [[float(a), float(b)] for a, b in r["joint_limits_deg"]]}
    radii = r.get("link_radius_mm")
    if radii == "auto":
        data["link_radius_mm"], data["link_radius_method"] = auto_radii(kin, links)
    elif radii:
        data["link_radius_mm"] = {k: float(v) for k, v in radii.items()}
        if "link_radius_method" in r:
            data["link_radius_method"] = r["link_radius_method"]
    data["urdf"] = kuka.urdf_export(kin)
    data["meshes"] = {"file": "visual.glb", **info, "dense_triangles": dense}
    notes = [f"Meshes from {step.name} (sha256 {cad.sha256(step)[:16]}...) by {TOOL}: links "
             + "; ".join(f"{k} = {', '.join(v)}" for k, v in groups.items())]
    return write_pack(_manifest("robot", recipe["pack"], data, notes), {"visual.glb": blob}, out_dir)


def auto_radii(kin: kuka.Kinematics, links: dict[str, list]) -> tuple[dict[str, float], str]:
    """Collision capsule radii from the visual meshes, like import_kuka_robots.link_radii
    does from KUKA's collision meshes (p95 about Soo's capsule segments at HOME)."""
    from arc3d_krl.config import RobotDims
    from arc3d_krl.robot import forward

    frames, _ = kuka.chain_frames(kin.chain, np.radians(kuka.HOME))
    p = forward(RobotDims(**kin.dims_mm), np.array(kuka.HOME)).points[0]
    out = {}
    for name, members, i, j in kuka.CAPSULES:
        pts = []
        for link in members:
            T = frames[link].copy()
            T[:3, 3] *= 1000.0
            pts += [q.positions @ T[:3, :3].T + T[:3, 3] for q in links[link]]
        d = kuka._segment_distance(np.concatenate(pts), p[i], p[j])
        out[name] = float(math.ceil(np.percentile(d, kuka.RADIUS_PERCENTILE)))
    method = ("auto (tools/make_pack.py): p95 distance of the link's VISUAL mesh vertices from Soo's capsule segment "
              "at HOME, rounded up to 1 mm. NOT VERIFIED; visual meshes include cables and covers")
    print(f"auto link radii: {out}")
    return out, method


# --- torch -------------------------------------------------------------------------------------


def find_wire(an: si.Analyzer, name: str | None, F: np.ndarray) -> tuple[np.ndarray, np.ndarray, float, float, str]:
    """The wire: a thin straight rod part. Returns (start, tip, length, diameter, product) in
    the flange frame; the tip is the end farther from the flange."""
    cands = []
    for o in an.occurrences:
        box = o.geom_box_local
        if box is None or (name and o.product != name):
            continue
        size = np.array(box[1]) - np.array(box[0])
        k = int(np.argmax(size))
        thick = np.delete(size, k)
        if thick.max() <= WIRE_MAX_DIA_MM and size[k] >= WIRE_MIN_SLENDER * thick.max() and abs(thick[0] - thick[1]) < 0.05 * thick.max() + 1e-6:
            lo, hi = np.array(box[0]), np.array(box[1])
            mid = (lo + hi) / 2.0
            a, b = mid.copy(), mid.copy()
            a[k], b[k] = lo[k], hi[k]
            M = np.array(o.world)
            a = (F @ M @ np.array([*a, 1.0]))[:3]
            b = (F @ M @ np.array([*b, 1.0]))[:3]
            start, tip = (a, b) if np.linalg.norm(b) >= np.linalg.norm(a) else (b, a)
            cands.append((start, tip, float(size[k]), float(thick.max()), o.product))
    if len(cands) != 1:
        found = ", ".join(c[4] for c in cands) or "none"
        raise fail(f"wire_tip: need exactly one thin rod part (<= {WIRE_MAX_DIA_MM} mm thick, >= {WIRE_MIN_SLENDER}x longer)"
                   f"{f' named {name!r}' if name else ''}; found {found}. Name it with [tcp] wire_part or give [tcp] frame")
    return cands[0]


def auto_capsules(pts: np.ndarray, end: np.ndarray, count: int) -> tuple[list[dict], str]:
    """`count` capsules along the torch from the flange centre to `end` (where the wire
    leaves the torch): the centreline is the vertex centroid of slices between them; the
    knots are the slice centroids that give the smallest summed radius x length."""
    d = end / np.linalg.norm(end)
    t = pts @ d
    edges = np.linspace(0.0, float(end @ d), AUTO_SPINE_SLICES + 1)
    spine = []
    for a, b in zip(edges[:-1], edges[1:]):
        sel = pts[(t >= a) & (t < b)]
        if len(sel):
            spine.append(sel.mean(0))
    best = None
    for knots in itertools.combinations(range(1, len(spine) - 1), count - 1):
        ends = [np.zeros(3)] + [spine[k] for k in knots] + [end]
        dist = np.stack([cad._seg_dist(pts, a, b) for a, b in zip(ends[:-1], ends[1:])], 1)
        owner = dist.argmin(1)
        radii = [float(math.ceil(dist[owner == s, s].max())) if (owner == s).any() else 1.0 for s in range(count)]
        cost = sum(r * float(np.linalg.norm(b - a)) for r, a, b in zip(radii, ends[:-1], ends[1:]))
        if best is None or cost < best[0]:
            best = (cost, ends, radii)
    if best is None:
        raise fail("auto capsules: the torch mesh is too small to fit capsules to")
    _, ends, radii = best
    names = {1: ["torch"], 2: ["body", "neck"], 3: ["body", "neck", "nozzle"]}[count]
    caps = [{"name": n, "a": [cad._r(v) for v in a], "b": [cad._r(v) for v in b], "radius": r}
            for n, a, b, r in zip(names, ends[:-1], ends[1:], radii)]
    method = (f"auto (tools/make_pack.py): {count} capsules along the vertex-centroid line from the flange centre to the "
              "wire exit; radius = max distance of the mesh vertices (x >= 0 in the flange frame) nearest each capsule, "
              "rounded up to 1 mm. NOT VERIFIED")
    return caps, method


def make_torch(step: Path, recipe: dict, out_dir: Path) -> Path:
    st, tcp_r, cap_r = recipe.get("step", {}), recipe.get("tcp", {}), recipe.get("capsules", {"mode": "auto"})
    if "torch_in_flange" not in st:
        raise fail("recipe [step] needs torch_in_flange = {x, y, z, a, b, c}: where the STEP frame sits on the flange")
    F = _frame_matrix(st["torch_in_flange"])  # STEP frame -> flange frame
    an = cad.inventory(step)
    solids = step_solids(an, None)
    vols = mesh_solids(step, solids, st.get("mesh", {"size_min": 0.5, "size_max": 8.0, "curvature": 12}))
    dark = set(st.get("dark_parts", []))
    parts = []
    for name, vol in vols.items():
        cls = "dark" if name.split("/")[0].split("#")[0] in dark else "shell"
        parts += _moved([kuka.Part(cls, p.positions, p.tris) for p in vol.parts], F)

    mode = tcp_r.get("mode", "wire_tip")
    wire_start = None
    if mode == "wire_tip":
        wire_start, tip, length, dia, wire = find_wire(an, tcp_r.get("wire_part"), F)
        x = (tip - wire_start) / np.linalg.norm(tip - wire_start)
        y = np.array([0.0, 1.0, 0.0]) - x[1] * x
        if np.linalg.norm(y) < 1e-6:  # wire along flange Y: take flange Z instead
            y = np.array([0.0, 0.0, 1.0]) - x[2] * x
        y /= np.linalg.norm(y)
        a, b, c = cad._abc(np.column_stack([x, y, np.cross(x, y)]))
        tcp = cad._to_kuka_frame({"x": tip[0], "y": tip[1], "z": tip[2], "a": a, "b": b, "c": c})
        tcp_method = (f"wire_tip (tools/make_pack.py): free end of the modelled wire {wire!r} ({length:.2f} mm long, "
                      f"dia {dia:.2f} mm), tool +X along the wire, tool Y = flange Y. NOMINAL FROM CAD, NOT A MEASURED TCP")
    elif mode == "given":
        tcp = {k: float(tcp_r["frame"][k]) for k in "xyzabc"}
        tcp_method = tcp_r.get("method", "given in the recipe. NOT A MEASURED TCP")
    else:
        raise fail(f"[tcp] mode must be wire_tip or given, got {mode!r}")
    print(f"TCP (KUKA $FLANGE frame): {tcp}")

    data: dict = {"flange_convention": "kuka", "tcp": tcp, "torch_axis": tcp_r.get("torch_axis", "+X"), "tcp_method": tcp_method,
                  "torch_frame_in_flange": {k: float(st["torch_in_flange"].get(k, 0.0)) for k in "xyzabc"}}
    if "mount" in st:
        data["mount"] = st["mount"]
    cmode = cap_r.get("mode", "auto")
    if cmode == "auto":
        pts = np.concatenate([p.positions for p in parts])
        pts = pts[pts[:, 0] >= 0.0]  # behind the flange face = inside the hollow wrist
        end = wire_start if wire_start is not None else KUKA_FLANGE_IN_INTERNAL @ np.array([tcp["x"], tcp["y"], tcp["z"]])
        caps, data["capsule_method"] = auto_capsules(pts, end, int(cap_r.get("count", 3)))
        to_kuka = KUKA_FLANGE_IN_INTERNAL.T  # fitted in the internal frame (X out), stored like [tool]
        data["capsules"] = [{**c, "a": [cad._r(v) for v in to_kuka @ np.array(c["a"])],
                             "b": [cad._r(v) for v in to_kuka @ np.array(c["b"])]} for c in caps]
    elif cmode == "given":
        data["capsules"] = cap_r["list"]
        data["capsule_method"] = cap_r.get("method", "given in the recipe")
    elif cmode != "none":
        raise fail(f"[capsules] mode must be auto, given or none, got {cmode!r}")
    for c in data.get("capsules", []):
        print(f"capsule {c['name']}: {c['a']} -> {c['b']} r {c['radius']:g}")

    dense = sum(len(p.tris) for p in parts)
    blob, info = _glb_bytes({"torch": kuka.merge_classes(parts)}, int(st.get("budget", cad.TORCH_BUDGET)))
    print(f"torch mesh: {dense} -> {info['triangles']} triangles, {info['bytes'] / 1e3:.0f} kB")
    data["meshes"] = {"file": "visual.glb", **info, "dense_triangles": dense}
    notes = [f"Mesh from {step.name} (sha256 {cad.sha256(step)[:16]}...) by {TOOL}"]
    return write_pack(_manifest("torch", recipe["pack"], data, notes), {"visual.glb": blob}, out_dir)


# --- cell --------------------------------------------------------------------------------------


def _matching(an: si.Analyzer, names: list[str]) -> list[si.Occurrence]:
    """Occurrences whose product or instance name is in `names` (top-most only)."""
    hits = [o for o in an.occurrences if o.product in names or o.name in names]
    inner = {id(c) for o in hits for c in _descendants(o)}
    return [o for o in hits if id(o) not in inner]


def _descendants(o: si.Occurrence):
    for c in o.children:
        yield c
        yield from _descendants(c)


def make_cell(step: Path, recipe: dict, out_dir: Path, with_mesh: bool = True) -> Path:
    st = recipe.get("step", {})
    if "robot" not in st:
        raise fail("recipe [step] needs robot = <product or instance name of the robot>: its frame is ROBROOT")
    an = cad.inventory(step)
    robot = _matching(an, [st["robot"]])
    if len(robot) != 1:
        raise fail(f"[step] robot {st['robot']!r}: {len(robot)} matching occurrences, need exactly 1")
    # ROBROOT = the robot part's frame (docs/cell_cad_findings.md section 4), optionally offset
    to_robroot = np.linalg.inv(np.array(robot[0].world) @ _frame_matrix(st.get("robroot_in_robot")))
    if not np.allclose(np.abs(to_robroot[:3, :3]), np.round(np.abs(to_robroot[:3, :3])), atol=1e-6):
        print("WARNING: the robot is not axis-aligned in the assembly; boxes become the axis-aligned hull")
    T = tuple(tuple(float(v) for v in row) for row in to_robroot)

    boxes, problems = [], []
    for b in recipe.get("boxes", []):
        occs = _matching(an, list(b.get("match", [])))
        box = None
        for o in occs:
            box = si.box_union(box, si.box_transform(T, o.subtree_box_world))
        if box is None:
            problems.append(f"box {b.get('name')!r}: {b.get('match')} matches nothing with geometry")
            continue
        lo, hi = box
        boxes.append({"name": b["name"], "min": [round(v, 1) + 0.0 for v in lo], "max": [round(v, 1) + 0.0 for v in hi]})
        print(f"box {b['name']!r}: {len(occs)} occurrence(s) -> min {boxes[-1]['min']} max {boxes[-1]['max']}")
    if problems or not boxes:
        raise fail("cell boxes:\n  - " + "\n  - ".join(problems or ["the recipe has no [[boxes]]"]))

    data: dict = {"frame": "ROBROOT", "boxes": boxes, "boxes_method": (
        f"{TOOL}: axis-aligned bounding box of each listed product/instance (STEP vertices + circular edges, "
        "tools/step_inventory.py), in the robot part's frame (= ROBROOT, assumed). NOT VERIFIED")}
    files = {}
    m = recipe.get("mesh")
    if m and with_mesh:
        blob, info = cell_mesh(step, an, m, to_robroot)
        data["mesh"] = {"file": "cell.glb", **info}
        files["cell.glb"] = blob
    notes = [f"From {step.name} (sha256 {cad.sha256(step)[:16]}...) by {TOOL}"]
    return write_pack(_manifest("cell", recipe["pack"], data, notes), files, out_dir)


def mesh_selected(path: Path, boxes: list, size_min: float, size_max: float, curvature: int) -> list:
    """Surface triangles (one "shell" part per solid, file frame, mm) of the solids lying inside
    one of `boxes`. Like import_cell_cad.mesh_step, but the other solids are removed BEFORE gmsh
    synchronises its model: gmsh 4.15 fails to synchronise all of Cell_ASM.step (no message)."""
    try:
        import gmsh
    except ImportError:
        raise SystemExit("this dev tool needs gmsh: .venv\\Scripts\\python -m pip install gmsh") from None
    gmsh.initialize(["-noenv"])
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setString("Geometry.OCCTargetUnit", "MM")
        ents = gmsh.model.occ.importShapes(str(path), highestDimOnly=True)
        drop = []
        for dim, tag in ents:
            b = np.array(gmsh.model.occ.getBoundingBox(dim, tag))
            if not any(np.all(b[:3] >= lo) and np.all(b[3:] <= hi) for lo, hi in boxes):
                drop.append((dim, tag))
        print(f"  {len(ents) - len(drop)} of {len(ents)} solids inside the included products")
        gmsh.model.occ.remove(drop, recursive=True)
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
            tris = []
            for _, s in gmsh.model.getBoundary([(3, vtag)], oriented=False, recursive=False):
                types, _, nodes = gmsh.model.mesh.getElements(2, s)
                tris += [index[n.astype(np.int64)].reshape(-1, 3) for t, n in zip(types, nodes) if t == 2]
            if tris:
                used, local = np.unique(np.concatenate(tris), return_inverse=True)
                out.append(kuka.Part("shell", allp[used].copy(), local.reshape(-1, 3)))
        return out
    finally:
        gmsh.finalize()


def cell_mesh(step: Path, an: si.Analyzer, m: dict, to_robroot: np.ndarray) -> tuple[bytes, dict]:
    """Display mesh of the products in m["include"] (ROBROOT mm): gmsh volumes kept when their
    box lies inside one of the included occurrences' boxes."""
    keep = _matching(an, list(m.get("include", [])))
    if not keep:
        raise fail("[mesh] include matches nothing")
    boxes = [(np.array(o.subtree_box_world[0]) - 5.0, np.array(o.subtree_box_world[1]) + 5.0) for o in keep if o.subtree_box_world]
    print(f"meshing {step.name} with gmsh (display mesh of {len(keep)} occurrences) ...")
    opts = {"size_min": 5.0, "size_max": 120.0, "curvature": 0} | {k: m[k] for k in ("size_min", "size_max", "curvature") if k in m}
    parts = mesh_selected(step, boxes, **opts)
    if not parts:
        raise fail("no meshed solid lies inside the included products")
    parts = _moved(parts, to_robroot)
    dense = sum(len(p.tris) for p in parts)
    blob, info = _glb_bytes({"cell": kuka.merge_classes(parts)}, int(m.get("budget", 30_000)))
    print(f"cell mesh: {dense} -> {info['triangles']} triangles, {info['bytes'] / 1e3:.0f} kB")
    return blob, info | {"dense_triangles": dense}


# --- export ------------------------------------------------------------------------------------


def export(out_dir: Path, suffix: str, config: Path) -> list[Path]:
    """Soo's built-in cell robot, torch and [cell] boxes as packs."""
    out = []
    e = robots.entry(kuka.CELL_ID)
    data = {k: e[k] for k in ("family", "arc", "reach_mm", "dims_mm", "joint_limits_deg") if e.get(k) is not None}
    data |= {k: e[k] for k in ("max_speed_deg_s", "home_joints", "link_radius_mm", "urdf", "meshes") if e.get(k)}
    if e.get("link_radius_mm"):
        data["link_radius_method"] = "from config/mock_cell.toml [robot] link_radius_mm (CAD envelope, p95). NOT VERIFIED"
    files = {}
    if data.get("meshes"):
        data["meshes"] = {k: v for k, v in e["meshes"].items() if k in ("file", "triangles", "bytes", "cell_mm")}
        files[e["meshes"]["file"]] = (robots.MESH_DIR / kuka.CELL_ID / e["meshes"]["file"]).read_bytes()
    pack = {"id": kuka.CELL_ID + suffix, "name": e["name"], "source": e["source"] + f" (exported from Soo's library by {TOOL})"}
    out.append(write_pack(_manifest("robot", pack, data, list(e.get("notes", []))), files, out_dir))

    for t in json.loads(robots.TORCHES_FILE.read_text(encoding="utf-8"))["torches"]:
        data = {"flange_convention": "kuka", "tcp": t["tcp_kuka"], "torch_axis": t.get("torch_axis", "+X"),
                "tcp_method": t["status"], "torch_frame_in_flange": t["torch_frame_in_flange"], "mount": t["mount"],
                "capsules": t["capsules_kuka"], "capsule_method": t["capsule_method"]}
        files = {}
        if t.get("meshes"):
            data["meshes"] = {k: v for k, v in t["meshes"].items() if k in ("file", "triangles", "bytes", "cell_mm", "dense_triangles")}
            files[t["meshes"]["file"]] = (robots.MESH_DIR / t["id"] / t["meshes"]["file"]).read_bytes()
        src = t["source"]
        pack = {"id": t["id"] + suffix, "name": t["name"],
                "source": f"{src['file']} (sha256 {src['sha256'][:16]}...) by {src['generated_by']}; exported by {TOOL}"}
        out.append(write_pack(_manifest("torch", pack, data, []), files, out_dir))

    cell = tomllib.loads(config.read_text(encoding="utf-8")).get("cell")
    if not cell or not cell.get("boxes"):
        raise fail(f"{config}: no [cell] boxes to export")
    data = {"frame": "ROBROOT", "boxes": cell["boxes"], "boxes_method": " ".join(str(cell.get("note", "")).split())[:500] or "from [cell]"}
    pack = {"id": "arc3d_cell" + suffix, "name": "ARC3D cell boxes",
            "source": f"{config.name} [cell] (status {cell.get('status')}), exported by {TOOL}"}
    out.append(write_pack(_manifest("cell", pack, data, []), {}, out_dir))
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for kind in ("robot", "torch", "cell"):
        p = sub.add_parser(kind, help=f"{kind} pack from a STEP file and a TOML recipe")
        p.add_argument("step", type=Path)
        p.add_argument("recipe", type=Path)
        p.add_argument("--out", type=Path, default=DEFAULT_OUT)
        if kind == "cell":
            p.add_argument("--no-mesh", action="store_true", help="boxes only, no display mesh (fast)")
    p = sub.add_parser("export", help="Soo's built-in robot, torch and cell boxes as packs")
    p.add_argument("--out", type=Path, default=DEFAULT_OUT)
    p.add_argument("--suffix", default="_pack", help="added to the built-in ids (Soo refuses a built-in id)")
    p.add_argument("--config", type=Path, default=ROOT / "config" / "mock_cell.toml")
    args = ap.parse_args(argv)
    if args.cmd == "export":
        export(args.out, args.suffix, args.config)
        return 0
    recipe = tomllib.loads(args.recipe.read_text(encoding="utf-8"))
    if "pack" not in recipe:
        raise fail(f"{args.recipe}: needs a [pack] table (id, name, source)")
    if args.cmd == "robot":
        make_robot(args.step, recipe, args.out)
    elif args.cmd == "torch":
        make_torch(args.step, recipe, args.out)
    else:
        make_cell(args.step, recipe, args.out, with_mesh=not args.no_mesh)
    return 0


if __name__ == "__main__":
    sys.exit(main())
