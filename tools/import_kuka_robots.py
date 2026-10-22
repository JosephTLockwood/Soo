#!/usr/bin/env python3
"""Build Soo's robot library from KUKA's official ROS robot descriptions.

Source: https://github.com/kuka-ros/kuka_robot_descriptions (Apache-2.0), pinned to
COMMIT below. Standard library + numpy. Downloaded files are untrusted data: XML is
parsed, never evaluated (xacro expressions are not run; only ${prefix} and
${package_name} are substituted). Run with the project venv, isolated:

    .venv\\Scripts\\python -I tools\\import_kuka_robots.py            # catalog + meshes
    .venv\\Scripts\\python -I tools\\import_kuka_robots.py --no-meshes

For every 6-axis model in the repo it:

* parses <family>_support/urdf/<model>_macro.xacro (joint origins, rpy, axes, limits,
  velocities) and config/<model>_joint_limits.yaml (cross-check of the velocities);
* derives Soo's dims {d1, a1, a2, a3, d4, d6} by forward kinematics of the URDF chain at
  KUKA HOME (0, -90, 90, 0, 0, 0): the axis lines of A1..A6 and the flange origin;
* VALIDATES the conversion: Soo's FK (arc3d_krl.robot.forward, with its JOINT_SIGN
  conventions) must reproduce the URDF flange pose (frame "flange" relative to frame
  "base") at HOME, at all zeros and at random poses within the limits, to
  < 0.1 mm / 0.01 deg. URDF joint value = KUKA axis value (rad) is assumed and is what
  this check proves. Models that don't fit the offset arm + spherical wrist model, or
  fail the check, are excluded and listed (catalog "excluded" + stdout), never forced;
* derives collision capsule radii (link_radius_mm) from the collision meshes (RADIUS_METHOD);
* converts the visual meshes (.dae / .stl) to one small .glb per model (see MESHES);
* writes src/arc3d_krl/robots/catalog.json and copies KUKA's LICENSE next to it.

The user's own robot (KR 6 R1840-2 arc HW, not in KUKA's repo) is added from the current
config/mock_cell.toml [robot] values: dims from the cell CAD matching KUKA's datasheet, limits
and speeds from the datasheet, no meshes.

MESHES: each link's visual mesh is put in its link frame (URDF visual origin applied),
converted to mm, cross-checked against the link's collision STL (bounding boxes must
agree, which catches unit / up-axis mistakes), simplified by vertex clustering to a
triangle budget per model, and written as glTF 2.0 binary with KHR_mesh_quantization
(int16 positions, uint16/uint32 indices, no normals: the viewer computes creased
normals). One node per link ("base_link", "link_1".."link_6"), one primitive per
material class ("shell" = paint, "dark" = motors / black parts).
"""

from __future__ import annotations

import argparse
import ast
import concurrent.futures
import json
import math
import re
import shutil
import struct
import sys
import tomllib
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from arc3d_krl.config import RobotDims  # noqa: E402
from arc3d_krl.robot import forward  # noqa: E402

REPO = "kuka-ros/kuka_robot_descriptions"
COMMIT = "5ddbc41ce8726fd680bcc19562d78bcabfbdf96d"  # master, 2026-09-30
RAW = "https://raw.githubusercontent.com/{repo}/{commit}/{path}"
TREE = "https://api.github.com/repos/{repo}/git/trees/{commit}?recursive=1"
BLOB = "https://github.com/{repo}/blob/{commit}/{path}"

DEFAULT_CACHE = ROOT / "build" / "kuka_cache"
DEFAULT_OUT = ROOT / "src" / "arc3d_krl" / "robots"
CELL_CONFIG = ROOT / "config" / "mock_cell.toml"
CELL_SOURCE = ("Dims: cell CAD, matching KUKA datasheet 0000-355-822 V3.1; limits and speeds: same datasheet. "
               "Not in KUKA's ROS descriptions, so no meshes")

HOME = (0.0, -90.0, 90.0, 0.0, 0.0, 0.0)
POS_TOL_MM = 0.1
ROT_TOL_DEG = 0.01
RANDOM_POSES = 200
STRUCT_TOL_M = 5e-5  # structural checks on axis lines (URDF m); the URDFs carry ~0.01 mm rounding noise

FAMILIES = {
    "kuka_agilus_support": "KR AGILUS",
    "kuka_cybertech_support": "KR CYBERTECH",
    "kuka_fortec_support": "KR FORTEC",
    "kuka_iontec_support": "KR IONTEC",
    "kuka_quantec_support": "KR QUANTEC",
    "kuka_kl_support": "KL linear unit",
    "kuka_lbr_iico_support": "LBR iico",
    "kuka_lbr_iisy_support": "LBR iisy",
    "kuka_lbr_iiwa_support": "LBR iiwa",
}

# Triangles per model after simplification (the whole arm, all links).
TRIANGLE_BUDGET = 24_000
# Visual and collision bounding boxes of a link must agree within this (mm), else the
# visual mesh is taken to be wrongly placed and the model ships without meshes.
BBOX_TOL_MM = 25.0
BBOX_TOL_REL = 0.08


# --- download -----------------------------------------------------------------------------


def _get(url: str) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "arc3d-krl robot importer"})
    with urllib.request.urlopen(req, timeout=120) as r:
        return r.read()


class Source:
    """Files of the pinned commit, downloaded once into cache/<commit>/."""

    def __init__(self, cache: Path, commit: str):
        self.commit = commit
        self.dir = cache / commit
        self.dir.mkdir(parents=True, exist_ok=True)
        tree_file = self.dir / "_tree.json"
        if not tree_file.is_file():
            tree_file.write_bytes(_get(TREE.format(repo=REPO, commit=commit)))
        tree = json.loads(tree_file.read_text(encoding="utf-8"))
        if tree.get("truncated"):
            raise SystemExit("GitHub returned a truncated tree; cannot list the repo")
        self.files = {e["path"]: e for e in tree["tree"] if e["type"] == "blob"}

    def path(self, repo_path: str) -> Path:
        if repo_path not in self.files:
            raise FileNotFoundError(repo_path)
        local = self.dir.joinpath(*repo_path.split("/"))
        if not local.is_file() or local.stat().st_size != self.files[repo_path]["size"]:
            local.parent.mkdir(parents=True, exist_ok=True)
            data = _get(RAW.format(repo=REPO, commit=self.commit, path=repo_path))
            tmp = local.with_suffix(local.suffix + ".part")
            tmp.write_bytes(data)
            tmp.replace(local)
        return local

    def prefetch(self, paths: list[str], workers: int = 8) -> None:
        todo = [p for p in paths if p in self.files]
        with concurrent.futures.ThreadPoolExecutor(workers) as pool:
            for _ in pool.map(self.path, todo):
                pass

    def blob_url(self, repo_path: str) -> str:
        return BLOB.format(repo=REPO, commit=self.commit, path=repo_path)


# --- URDF ----------------------------------------------------------------------------------


def rot_rpy(r: float, p: float, y: float) -> np.ndarray:
    """URDF fixed-axis roll/pitch/yaw: R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def rot_axis(axis: np.ndarray, q: float) -> np.ndarray:
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * (K @ K)


def transform(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def rpy_of(R: np.ndarray) -> tuple[float, float, float]:
    """Inverse of rot_rpy (URDF convention)."""
    p = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if abs(math.cos(p)) < 1e-9:
        return math.atan2(-R[1, 2], R[1, 1]), p, 0.0
    return math.atan2(R[2, 1], R[2, 2]), p, math.atan2(R[1, 0], R[0, 0])


@dataclass
class Origin:
    xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)

    @property
    def T(self) -> np.ndarray:
        return transform(rot_rpy(*self.rpy), self.xyz)


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: Origin
    axis: np.ndarray
    lower: float | None = None
    upper: float | None = None
    velocity: float | None = None

    @property
    def movable(self) -> bool:
        return self.type in ("revolute", "continuous", "prismatic")


@dataclass
class Visual:
    mesh: str  # repo path
    origin: Origin
    material: str | None


@dataclass
class Urdf:
    name: str
    links: dict[str, dict[str, Visual | None]]
    joints: list[Joint]

    def chain(self, tip: str) -> list[Joint]:
        """Joints from the root link to `tip`, in order."""
        by_child = {j.child: j for j in self.joints}
        out = []
        link = tip
        while link in by_child:
            j = by_child[link]
            out.append(j)
            link = j.parent
        return out[::-1]

    @property
    def root(self) -> str:
        children = {j.child for j in self.joints}
        roots = [n for n in self.links if n not in children]
        if len(roots) != 1:
            raise ValueError(f"expected one root link, found {roots}")
        return roots[0]


def _floats(text: str | None, n: int, default: float = 0.0) -> tuple[float, ...]:
    if text is None:
        return (default,) * n
    vals = tuple(float(x) for x in text.split())
    if len(vals) != n:
        raise ValueError(f"expected {n} numbers, got {text!r}")
    return vals


def _origin(el: ET.Element | None) -> Origin:
    if el is None:
        return Origin()
    return Origin(_floats(el.get("xyz"), 3), _floats(el.get("rpy"), 3))  # type: ignore[arg-type]


def _local(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


_FUNCS = {"radians": math.radians, "degrees": math.degrees}
_BINOPS = {ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b, ast.Mult: lambda a, b: a * b, ast.Div: lambda a, b: a / b}


def eval_number(expr: str) -> float:
    """A numeric xacro expression such as "-pi/2.0" or "radians(175)". Only numbers, pi,
    + - * / and radians()/degrees() are accepted; anything else raises ValueError."""

    def ev(n: ast.AST) -> float:
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)) and not isinstance(n.value, bool):
            return float(n.value)
        if isinstance(n, ast.Name) and n.id == "pi":
            return math.pi
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.USub, ast.UAdd)):
            return -ev(n.operand) if isinstance(n.op, ast.USub) else ev(n.operand)
        if isinstance(n, ast.BinOp) and type(n.op) in _BINOPS:
            return _BINOPS[type(n.op)](ev(n.left), ev(n.right))
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in _FUNCS and len(n.args) == 1 and not n.keywords:
            return _FUNCS[n.func.id](ev(n.args[0]))
        raise ValueError(f"unsupported xacro expression {expr!r}")

    try:
        tree = ast.parse(expr.strip(), mode="eval")
    except SyntaxError as exc:
        raise ValueError(f"unsupported xacro expression {expr!r}") from exc
    return ev(tree.body)


def parse_macro(text: str, package: str) -> Urdf:
    """A <model>_macro.xacro as a URDF: ${prefix} / ${package_name} substituted, numeric
    expressions evaluated by eval_number (never by Python's eval)."""
    text = text.replace("${prefix}", "").replace("${package_name}", package)
    try:
        text = re.sub(r"\$\{([^}]*)\}", lambda m: repr(eval_number(m.group(1))), text)
    except ValueError as exc:
        raise NotStandard(f"{exc} (not a plain robot description)") from exc
    root = ET.fromstring(text)
    macro = next(e for e in root.iter() if _local(e.tag) == "macro")
    links: dict[str, dict[str, Visual | None]] = {}
    joints: list[Joint] = []
    for el in macro:
        tag = _local(el.tag)
        if tag == "link":
            entry: dict[str, Visual | None] = {"visual": None, "collision": None}
            for kind in ("visual", "collision"):
                v = el.find(kind)
                if v is None:
                    continue
                mesh = v.find("geometry/mesh")
                if mesh is None:
                    continue
                scale = mesh.get("scale")
                if scale and _floats(scale, 3) != (1.0, 1.0, 1.0):
                    raise ValueError(f"mesh scale {scale} on {el.get('name')} not supported")
                m = re.fullmatch(r"package://(.+)", mesh.get("filename", ""))
                if not m:
                    raise ValueError(f"mesh filename {mesh.get('filename')!r} is not package://")
                mat = next((_local(c.tag) for c in v if _local(c.tag).startswith("material_")), None)
                mat_el = v.find("material")
                entry[kind] = Visual(m.group(1), _origin(v.find("origin")), mat or (mat_el.get("name") if mat_el is not None else None))
            links[el.get("name", "")] = entry
        elif tag == "joint":
            lim = el.find("limit")
            axis_el = el.find("axis")
            joints.append(
                Joint(
                    name=el.get("name", ""),
                    type=el.get("type", ""),
                    parent=el.find("parent").get("link"),  # type: ignore[union-attr]
                    child=el.find("child").get("link"),  # type: ignore[union-attr]
                    origin=_origin(el.find("origin")),
                    axis=np.array(_floats(axis_el.get("xyz") if axis_el is not None else None, 3, 0.0))
                    if axis_el is not None
                    else np.array([1.0, 0.0, 0.0]),
                    lower=float(lim.get("lower")) if lim is not None and lim.get("lower") else None,
                    upper=float(lim.get("upper")) if lim is not None and lim.get("upper") else None,
                    velocity=float(lim.get("velocity")) if lim is not None and lim.get("velocity") else None,
                )
            )
    return Urdf(root.get("name", ""), links, joints)


def chain_frames(chain: list[Joint], q: np.ndarray) -> tuple[dict[str, np.ndarray], list[np.ndarray]]:
    """Link frames (4x4, root frame) and each movable joint's frame (after its origin)."""
    T = np.eye(4)
    frames: dict[str, np.ndarray] = {chain[0].parent: T.copy()} if chain else {}
    joint_frames = []
    k = 0
    for j in chain:
        T = T @ j.origin.T
        if j.movable:
            joint_frames.append(T.copy())
            if j.type == "prismatic":
                T = T @ transform(np.eye(3), j.axis * q[k])
            else:
                T = T @ transform(rot_axis(j.axis, q[k]), (0, 0, 0))
            k += 1
        frames[j.child] = T.copy()
    return frames, joint_frames


# --- conversion to Soo's model ---------------------------------------------------------------


class NotStandard(Exception):
    """The model doesn't fit Soo's offset arm + spherical wrist (reason in the message)."""


@dataclass
class Kinematics:
    chain: list[Joint]  # root -> flange
    base_in_root: np.ndarray  # frame "base" (= ROBROOT) in the root link frame
    dims_mm: dict[str, float]
    limits_deg: list[list[float]]
    speeds_deg_s: list[float] | None


def _flange_in_base(kin_chain: list[Joint], base_in_root: np.ndarray, q_rad: np.ndarray) -> np.ndarray:
    frames, _ = chain_frames(kin_chain, q_rad)
    return np.linalg.inv(base_in_root) @ frames["flange"]


def derive(urdf: Urdf) -> Kinematics:
    if "flange" not in urdf.links:
        raise NotStandard("no 'flange' link")
    chain = urdf.chain("flange")
    if not chain or chain[0].parent != urdf.root:
        raise NotStandard("flange is not connected to the root link")
    movable = [j for j in chain if j.movable]
    if len(movable) != 6 or any(j.type != "revolute" for j in movable):
        kinds = ", ".join(j.type for j in movable)
        raise NotStandard(f"{len(movable)} movable joints ({kinds}); Soo models 6 revolute axes")
    base_in_root = np.eye(4)
    if "base" in urdf.links:
        frames, _ = chain_frames(urdf.chain("base"), np.zeros(0))
        base_in_root = frames["base"]
    to_base = np.linalg.inv(base_in_root)

    # Axis lines at HOME, in the base frame (URDF joint value = KUKA axis value, rad).
    q_home = np.radians(HOME)
    frames, jframes = chain_frames(chain, q_home)
    lines = []
    for j, F in zip(movable, jframes):
        G = to_base @ F
        lines.append((G[:3, 3], G[:3, :3] @ (j.axis / np.linalg.norm(j.axis))))
    flange = (to_base @ frames["flange"])[:3, 3]
    tol = STRUCT_TOL_M

    def along(d: np.ndarray, k: int) -> bool:
        return abs(abs(d[k]) - 1.0) < 1e-9

    (p1, d1v), (p2, d2v), (p3, d3v), (p4, d4v), (p5, d5v), (p6, d6v) = lines
    if not (along(d1v, 2) and math.hypot(p1[0], p1[1]) < tol):
        raise NotStandard("A1 is not a vertical axis through the base origin")
    if not (along(d2v, 1) and along(d3v, 1) and along(d5v, 1)):
        raise NotStandard("A2/A3/A5 are not parallel horizontal axes at HOME")
    if not (along(d4v, 0) and along(d6v, 0)):
        raise NotStandard("A4/A6 are not along the forearm at HOME")
    if abs(p3[0] - p2[0]) > tol:
        raise NotStandard("A3 is not straight above A2 at HOME (upper arm offset)")
    if abs(p4[1]) > tol or abs(p6[1]) > tol or abs(flange[1]) > tol:
        raise NotStandard("wrist axes are offset sideways (not in the arm plane)")
    if abs(p5[2] - p4[2]) > tol or abs(p6[2] - p4[2]) > tol or abs(flange[2] - p4[2]) > tol:
        raise NotStandard("A4, A5, A6 and the flange do not meet in a spherical wrist")
    m = 1000.0
    dims = {
        "d1": p2[2] * m,
        "a1": p2[0] * m,
        "a2": (p3[2] - p2[2]) * m,
        "a3": (p4[2] - p3[2]) * m,
        "d4": (p5[0] - p3[0]) * m,
        "d6": (flange[0] - p5[0]) * m,
    }
    dims = {k: round(v, 4) + 0.0 for k, v in dims.items()}
    if not (dims["d1"] > 0 and dims["a2"] > 0 and dims["d4"] > 0 and dims["a1"] >= 0 and dims["d6"] >= 0):
        raise NotStandard(f"dims outside Soo's model: {dims}")

    limits = []
    for j in movable:
        if j.lower is None or j.upper is None:
            raise NotStandard(f"{j.name} has no position limits")
        limits.append([round(math.degrees(j.lower), 3) + 0.0, round(math.degrees(j.upper), 3) + 0.0])
    speeds = [round(math.degrees(j.velocity), 3) for j in movable] if all(j.velocity for j in movable) else None
    return Kinematics(chain, base_in_root, dims, limits, speeds)


def _rot_err_deg(Ra: np.ndarray, Rb: np.ndarray) -> float:
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def validate(kin: Kinematics, seed: int = 1, signs: np.ndarray | None = None) -> dict:
    """Soo FK (robot.forward) vs URDF flange at HOME, zeros, limit corners and random poses.
    `signs` (diagnosis only): URDF joint value = signs * KUKA value instead of the identity."""
    sg = np.ones(6) if signs is None else np.asarray(signs, dtype=float)
    rng = np.random.default_rng(seed)
    lo = np.array([a for a, _ in kin.limits_deg])
    hi = np.array([b for _, b in kin.limits_deg])
    poses = [np.array(HOME), np.zeros(6), lo.copy(), hi.copy()]
    poses += list(lo + (hi - lo) * rng.random((RANDOM_POSES, 6)))
    dims = RobotDims(**kin.dims_mm)
    soo = forward(dims, np.array(poses))
    pos_err = rot_err = 0.0
    for k, q in enumerate(poses):
        T = _flange_in_base(kin.chain, kin.base_in_root, np.radians(q) * sg)
        pos_err = max(pos_err, float(np.linalg.norm(T[:3, 3] * 1000.0 - soo.points[k, 4])))
        rot_err = max(rot_err, _rot_err_deg(T[:3, :3], soo.rotation[k]))
    return {
        "poses": len(poses),
        "max_position_error_mm": float(f"{pos_err:.3g}"),
        "max_rotation_error_deg": float(f"{rot_err:.3g}"),
        "passed": pos_err < POS_TOL_MM and rot_err < ROT_TOL_DEG,
    }


def diagnose_signs(kin: Kinematics) -> str | None:
    """For a model that fails validation: joint sign flips (on axes that are 0 at HOME, so
    the derived dims stay valid) under which it would fit. Reported, never applied."""
    for mask in range(1, 16):
        flip = [j for j, bit in zip((0, 3, 4, 5), range(4)) if mask >> bit & 1]
        signs = np.ones(6)
        signs[flip] = -1.0
        if validate(kin, signs=signs)["passed"]:
            return "fits only with the URDF direction of " + ", ".join(f"A{j + 1}" for j in flip) + " reversed"
    return None


def parse_limits_yaml(text: str) -> dict[str, float]:
    """max_velocity per joint from <model>_joint_limits.yaml (flat two-level YAML only)."""
    out: dict[str, float] = {}
    joint = None
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip())
        key, _, val = line.strip().partition(":")
        if indent == 2 and not val.strip():
            joint = key
        elif indent == 4 and joint and key == "max_velocity":
            out[joint] = float(val)
    return out


# --- names -----------------------------------------------------------------------------------


def display_name(model_id: str) -> str:
    """kr8_r1440_2_arc_hw -> "KR 8 R1440-2 arc HW", lbr_iisy3_r760 -> "LBR iisy 3 R760"."""
    toks = model_id.split("_")
    out: list[str] = []
    i = 0
    if toks[0] == "lbr":
        m = re.fullmatch(r"([a-z]+)(\d+)", toks[1])
        out += ["LBR", m.group(1), m.group(2)] if m else ["LBR", toks[1]]
        i = 2
    else:
        m = re.fullmatch(r"([a-z]+)(\d+)", toks[0])
        out += [m.group(1).upper(), m.group(2)] if m else [toks[0].upper()]
        i = 1
    while i < len(toks):
        t = toks[i]
        if re.fullmatch(r"r\d+", t):
            word = "R" + t[1:]
            if i + 1 < len(toks) and toks[i + 1].isdigit():
                word += "-" + toks[i + 1]
                i += 1
            out.append(word)
        elif t.isdigit():
            out[-1] += "-" + t
        elif t == "arc" or len(t) > 2:
            out.append(t)
        else:
            out.append(t.upper())
        i += 1
    return " ".join(out)


def rated_reach_mm(model_id: str) -> int | None:
    m = re.search(r"(?:^|_)r(\d{3,4})(?:_|$)", model_id)
    return int(m.group(1)) if m else None


# --- meshes ----------------------------------------------------------------------------------


@dataclass
class Part:
    """Triangles of one material class, in one frame. positions (N,3), tris (M,3)."""

    cls: str
    positions: np.ndarray
    tris: np.ndarray


def _material_class(rgb: tuple[float, float, float] | None, name: str | None) -> str:
    if rgb is not None:
        # linear RGB from COLLADA; luminance below ~0.03 (sRGB ~ 0.2) is black / dark grey.
        lum = 0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]
        return "dark" if lum < 0.03 else "shell"
    n = (name or "").lower()
    return "dark" if any(w in n for w in ("black", "dark", "grey", "gray", "anthracite")) else "shell"


def read_stl(path: Path) -> tuple[np.ndarray, np.ndarray]:
    data = path.read_bytes()
    if len(data) >= 84:
        n = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
            pos = rec["v"].reshape(-1, 3).astype(np.float64)
            return pos, np.arange(len(pos)).reshape(-1, 3)
    text = data.decode("ascii", errors="replace")
    verts = [tuple(map(float, m)) for m in re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", text)]
    if not verts or len(verts) % 3:
        raise ValueError(f"{path.name}: not a binary or ASCII STL")
    pos = np.array(verts, dtype=np.float64)
    return pos, np.arange(len(pos)).reshape(-1, 3)


def read_dae(path: Path) -> list[Part]:
    """Triangles of a COLLADA 1.4 file in metres, Z up, grouped by material class."""
    root = ET.parse(path).getroot()
    ns = {"c": root.tag[1:].split("}")[0]} if root.tag.startswith("{") else {}
    q = (lambda p: p.replace("c:", "")) if not ns else (lambda p: p)

    def find(el, p):
        return el.find(q(p), ns)

    def findall(el, p):
        return el.findall(q(p), ns)

    unit_el = find(root, "c:asset/c:unit")
    unit = float(unit_el.get("meter", "1")) if unit_el is not None else 1.0
    up_el = find(root, "c:asset/c:up_axis")
    up = (up_el.text or "Z_UP").strip() if up_el is not None else "Y_UP"
    ids = {e.get("id"): e for e in root.iter() if e.get("id")}

    def color_of(material_id: str | None):
        mat = ids.get((material_id or "").lstrip("#"))
        if mat is None:
            return None, None
        eff = ids.get((find(mat, "c:instance_effect").get("url") or "").lstrip("#")) if find(mat, "c:instance_effect") is not None else None
        if eff is not None:
            for d in eff.iter():
                if _local(d.tag) == "diffuse":
                    c = next((x for x in d if _local(x.tag) == "color"), None)
                    if c is not None and c.text:
                        r, g, b = (float(x) for x in c.text.split()[:3])
                        return (r, g, b), mat.get("name")
        return None, mat.get("name")

    def node_matrix(node) -> np.ndarray:
        M = np.eye(4)
        for t in node:
            tag = _local(t.tag)
            vals = [float(x) for x in (t.text or "").split()]
            if tag == "matrix":
                M = M @ np.array(vals).reshape(4, 4)
            elif tag == "translate":
                M = M @ transform(np.eye(3), vals)
            elif tag == "rotate":
                M = M @ transform(rot_axis(np.array(vals[:3]), math.radians(vals[3])), (0, 0, 0))
            elif tag == "scale":
                S = np.eye(4)
                S[0, 0], S[1, 1], S[2, 2] = vals
                M = M @ S
        return M

    def geometry_parts(geom, bindings: dict[str, str]) -> list[tuple[str, np.ndarray, np.ndarray]]:
        mesh = find(geom, "c:mesh")
        if mesh is None:
            return []
        sources = {}
        for s in findall(mesh, "c:source"):
            fa = find(s, "c:float_array")
            acc = find(s, "c:technique_common/c:accessor")
            stride = int(acc.get("stride", "3")) if acc is not None else 3
            arr = np.array((fa.text or "").split(), dtype=np.float64) if fa is not None else np.zeros(0)
            sources[s.get("id")] = arr.reshape(-1, stride)[:, :3]
        verts = find(mesh, "c:vertices")
        vpos = None
        if verts is not None:
            for inp in findall(verts, "c:input"):
                if inp.get("semantic") == "POSITION":
                    vpos = sources[inp.get("source").lstrip("#")]
        out = []
        for prim in mesh:
            kind = _local(prim.tag)
            if kind not in ("triangles", "polylist", "polygons"):
                continue
            inputs = findall(prim, "c:input")
            stride = max(int(i.get("offset", "0")) for i in inputs) + 1
            voff = next(int(i.get("offset", "0")) for i in inputs if i.get("semantic") == "VERTEX")
            pos = vpos
            if pos is None:
                raise ValueError(f"{path.name}: no POSITION source")
            if kind == "polygons":
                polys = [np.array((p.text or "").split(), dtype=np.int64).reshape(-1, stride)[:, voff] for p in findall(prim, "c:p")]
            else:
                p = np.array((find(prim, "c:p").text or "").split(), dtype=np.int64).reshape(-1, stride)[:, voff]
                if kind == "triangles":
                    polys = [p]
                    tris = p.reshape(-1, 3)
                else:
                    counts = np.array((find(prim, "c:vcount").text or "").split(), dtype=np.int64)
                    polys = np.split(p, np.cumsum(counts)[:-1])
            if kind != "triangles":
                tl = [np.stack([np.full(len(poly) - 2, poly[0]), poly[1:-1], poly[2:]], 1) for poly in polys if len(poly) >= 3]
                tris = np.concatenate(tl) if tl else np.zeros((0, 3), dtype=np.int64)
            out.append((bindings.get(prim.get("material", ""), prim.get("material")), pos, tris))
        return out

    parts: list[Part] = []

    def walk(node, M: np.ndarray):
        M = M @ node_matrix(node)
        for child in node:
            tag = _local(child.tag)
            if tag == "instance_geometry":
                geom = ids.get(child.get("url", "").lstrip("#"))
                bindings = {
                    im.get("symbol"): im.get("target")
                    for im in child.iter()
                    if _local(im.tag) == "instance_material"
                }
                for mat_id, pos, tris in geometry_parts(geom, bindings):
                    rgb, name = color_of(mat_id)
                    p = pos @ M[:3, :3].T + M[:3, 3]
                    parts.append(Part(_material_class(rgb, name), p, tris))
            elif tag == "instance_node":
                ref = ids.get(child.get("url", "").lstrip("#"))
                if ref is not None:
                    walk(ref, M)
            elif tag == "node":
                walk(child, M)

    scene_ref = find(root, "c:scene/c:instance_visual_scene")
    scene = ids.get(scene_ref.get("url", "").lstrip("#")) if scene_ref is not None else None
    if scene is None:
        raise ValueError(f"{path.name}: no visual scene")
    for node in findall(scene, "c:node"):
        walk(node, np.eye(4))
    up_fix = {"Z_UP": np.eye(3), "Y_UP": rot_axis(np.array([1.0, 0, 0]), math.pi / 2), "X_UP": rot_axis(np.array([0, 1.0, 0]), -math.pi / 2)}[up]
    for p in parts:
        p.positions = (p.positions @ up_fix.T) * unit
    return parts


def _transform_parts(parts: list[Part], T: np.ndarray, scale: float) -> list[Part]:
    return [Part(p.cls, (p.positions @ T[:3, :3].T + T[:3, 3]) * scale, p.tris) for p in parts]


def _bbox(parts: list[Part]) -> tuple[np.ndarray, np.ndarray]:
    allp = np.concatenate([p.positions[np.unique(p.tris)] for p in parts if len(p.tris)])
    return allp.min(0), allp.max(0)


def cluster(parts: list[Part], cell: float) -> list[Part]:
    """Vertex clustering on a shared grid (one link). Every vertex moves to its cell's
    quadric-error optimal point (Lindstrom 2000: the point closest to the planes of the
    faces around it, so CAD edges and corners stay sharp), regularised towards the cell's
    mean and kept near the cell. Triangles that collapse or repeat are dropped."""
    allp = np.concatenate([p.positions for p in parts])
    keys = np.floor(allp / cell).astype(np.int64)
    uniq, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    n = len(uniq)
    counts = np.bincount(inv, minlength=n).astype(np.float64)
    mean = np.stack([np.bincount(inv, weights=allp[:, k], minlength=n) for k in range(3)], 1) / counts[:, None]
    A = np.zeros((n, 3, 3))
    b = np.zeros((n, 3))
    off = 0
    for p in parts:
        t = p.tris + off
        off += len(p.positions)
        nrm = np.cross(allp[t[:, 1]] - allp[t[:, 0]], allp[t[:, 2]] - allp[t[:, 0]])
        area = np.linalg.norm(nrm, axis=1)
        ok = area > 1e-12
        u = nrm[ok] / area[ok, None]
        w = area[ok] / 2.0
        d = -(u * allp[t[ok, 0]]).sum(1)
        Q = w[:, None, None] * u[:, :, None] * u[:, None, :]
        q = -(w * d)[:, None] * u
        for k in range(3):
            np.add.at(A, inv[t[ok, k]], Q)
            np.add.at(b, inv[t[ok, k]], q)
    lam = 1e-3 * np.trace(A, axis1=1, axis2=2) / 3.0 + 1e-12
    reps = np.linalg.solve(A + lam[:, None, None] * np.eye(3), (b + lam[:, None] * mean)[:, :, None])[:, :, 0]
    far = np.linalg.norm(reps - mean, axis=1) > cell
    reps[far] = mean[far]
    out = []
    off = 0
    for p in parts:
        t = inv[p.tris + off]
        off += len(p.positions)
        t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
        if len(t):
            canon = np.sort(t, axis=1)
            _, first = np.unique(canon, axis=0, return_index=True)
            t = t[np.sort(first)]
        used, local = np.unique(t, return_inverse=True)
        out.append(Part(p.cls, reps[used], local.reshape(-1, 3)))
    return out


def merge_classes(parts: list[Part]) -> list[Part]:
    out = []
    for cls in ("shell", "dark"):
        sel = [p for p in parts if p.cls == cls and len(p.tris)]
        if not sel:
            continue
        offs = np.cumsum([0] + [len(p.positions) for p in sel[:-1]])
        out.append(Part(cls, np.concatenate([p.positions for p in sel]), np.concatenate([p.tris + o for p, o in zip(sel, offs)])))
    return out


def simplify_model(links: dict[str, list[Part]], budget: int) -> tuple[dict[str, list[Part]], float]:
    """Smallest common cell size (mm) whose clustered model has <= budget triangles."""
    total = sum(len(p.tris) for ps in links.values() for p in ps)
    if total <= budget:
        return {k: merge_classes(v) for k, v in links.items()}, 0.0
    lo, hi = 0.05, 200.0
    best = None
    for _ in range(18):
        mid = math.sqrt(lo * hi)
        trial = {k: cluster(v, mid) for k, v in links.items()}
        n = sum(len(p.tris) for ps in trial.values() for p in ps)
        if n > budget:
            lo = mid
        else:
            hi, best = mid, trial
        if hi / lo < 1.05:
            break
    if best is None:
        best = {k: cluster(v, hi) for k, v in links.items()}
    return {k: merge_classes(v) for k, v in best.items()}, hi


MATERIAL_COLORS = {"shell": [0.913, 0.051, 0.015, 1.0], "dark": [0.05, 0.05, 0.05, 1.0]}


def write_glb(links: dict[str, list[Part]], out: Path) -> dict:
    """glTF 2.0 binary, KHR_mesh_quantization: int16 positions + per-mesh dequantize node."""
    bin_parts: list[bytes] = []
    offset = 0
    buffer_views, accessors, meshes, nodes, scene_nodes = [], [], [], [], []
    materials = [{"name": cls, "pbrMetallicRoughness": {"baseColorFactor": col, "metallicFactor": 0.1, "roughnessFactor": 0.6}}
                 for cls, col in MATERIAL_COLORS.items()]
    mat_index = {cls: i for i, cls in enumerate(MATERIAL_COLORS)}
    triangles = 0

    def add_view(data: bytes, target: int) -> int:
        nonlocal offset
        pad = (-offset) % 4
        if pad:
            bin_parts.append(b"\0" * pad)
            offset += pad
        buffer_views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(data), "target": target})
        bin_parts.append(data)
        offset += len(data)
        return len(buffer_views) - 1

    for link, parts in links.items():
        if not parts:
            nodes.append({"name": link})
            scene_nodes.append(len(nodes) - 1)
            continue
        allp = np.concatenate([p.positions for p in parts])
        lo, hi = allp.min(0), allp.max(0)
        centre = (lo + hi) / 2.0
        scale = max(float((hi - lo).max()) / 2.0 / 32767.0, 1e-9)  # uniform: normals stay valid
        prims = []
        for p in parts:
            qpos = np.round((p.positions - centre) / scale).astype(np.int16)
            pos_view = add_view(np.ascontiguousarray(np.pad(qpos, ((0, 0), (0, 1)))).tobytes(), 34962)
            buffer_views[pos_view]["byteStride"] = 8
            accessors.append({"bufferView": pos_view, "componentType": 5122, "count": len(qpos), "type": "VEC3",
                              "min": qpos.min(0).tolist(), "max": qpos.max(0).tolist()})
            pos_acc = len(accessors) - 1
            wide = len(qpos) > 65535
            idx = p.tris.astype(np.uint32 if wide else np.uint16).reshape(-1)
            accessors.append({"bufferView": add_view(idx.tobytes(), 34963), "componentType": 5125 if wide else 5123,
                              "count": int(idx.size), "type": "SCALAR"})
            prims.append({"attributes": {"POSITION": pos_acc}, "indices": len(accessors) - 1, "material": mat_index[p.cls]})
            triangles += len(p.tris)
        meshes.append({"name": link, "primitives": prims})
        nodes.append({"name": f"{link}_mesh", "mesh": len(meshes) - 1, "translation": centre.tolist(), "scale": [scale] * 3})
        nodes.append({"name": link, "children": [len(nodes) - 1]})
        scene_nodes.append(len(nodes) - 1)
    binary = b"".join(bin_parts)
    binary += b"\0" * ((-len(binary)) % 4)
    gltf = {
        "asset": {"version": "2.0", "generator": "arc3d-krl tools/import_kuka_robots.py"},
        "extensionsUsed": ["KHR_mesh_quantization"],
        "extensionsRequired": ["KHR_mesh_quantization"],
        "scene": 0,
        "scenes": [{"nodes": scene_nodes}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(binary)}],
    }
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    glb = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(binary))
    glb += struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(binary), 0x004E4942) + binary
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(glb)
    return {"triangles": triangles, "bytes": len(glb)}


def load_visual(src: Source, vis: Visual) -> list[Part]:
    path = src.path(vis.mesh)
    if vis.mesh.lower().endswith(".dae"):
        return read_dae(path)
    if vis.mesh.lower().endswith(".stl"):
        pos, tris = read_stl(path)
        return [Part(_material_class(None, vis.material), pos, tris)]
    raise ValueError(f"unsupported mesh format: {vis.mesh}")


def build_meshes(src: Source, urdf: Urdf, out_dir: Path, budget: int) -> tuple[dict | None, list[str]]:
    """visual.glb for one model, or (None, reasons) when a mesh can't be trusted."""
    notes: list[str] = []
    links: dict[str, list[Part]] = {}
    for name in ["base_link"] + [f"link_{i}" for i in range(1, 7)]:
        entry = urdf.links.get(name)
        vis = entry and entry["visual"]
        if vis is None:
            return None, [f"{name} has no visual mesh"]
        parts = _transform_parts(load_visual(src, vis), vis.origin.T, 1000.0)  # link frame, mm
        col = entry["collision"]
        if col is not None:
            cpos, ctris = read_stl(src.path(col.mesh))
            cparts = _transform_parts([Part("shell", cpos, ctris)], col.origin.T, 1000.0)
            clo, chi = _bbox(cparts)
            # Tiny fragments wholly outside the collision hull are strays in the source file
            # (kr30_r2100 link_6 has 8 triangles 1.4 m from the flange): drop and note them.
            total = sum(len(p.tris) for p in parts)
            stray = []
            for p in parts:
                plo, phi = _bbox([p])
                if len(p.tris) < 0.01 * total and (np.any(plo > chi + BBOX_TOL_MM) or np.any(phi < clo - BBOX_TOL_MM)):
                    stray.append(p)
            if stray:
                parts = [p for p in parts if not any(p is s for s in stray)]
                notes.append(f"{name}: dropped {sum(len(p.tris) for p in stray)} stray triangles outside the link")
            vlo, vhi = _bbox(parts)
            vsize, csize = float((vhi - vlo).max()), float((chi - clo).max())
            tol = max(BBOX_TOL_MM, BBOX_TOL_REL * vsize)
            dev = float(np.linalg.norm((vlo + vhi) / 2 - (clo + chi) / 2))
            if csize > 0.5 * vsize:  # a real hull (some collision meshes are tiny placeholders)
                dev = max(dev, float(np.abs((vhi - vlo) - (chi - clo)).max()))
            if dev > tol:
                return None, [f"{name}: visual mesh is {dev:.0f} mm off its collision mesh (unit or axis problem)"]
        links[name] = parts
    simplified, cell = simplify_model(links, budget)
    info = write_glb(simplified, out_dir / "visual.glb")
    info["cell_mm"] = round(cell, 2)
    return info, notes


# --- catalog ---------------------------------------------------------------------------------


def _r(v: float, nd: int = 6) -> float:
    return round(float(v), nd) + 0.0


# Soo's collision capsules (robot.py _check_collisions) and the URDF links whose collision
# meshes they stand for. Segments are between Soo's FK points: 0 ROBROOT, 1 A2 axis centre,
# 2 A3 axis centre, 3 wrist centre, 4 flange centre.
CAPSULES = (
    ("base", ("base_link", "link_1"), 0, 1),
    ("upper_arm", ("link_2",), 1, 2),
    ("forearm", ("link_3", "link_4"), 2, 3),
    ("wrist", ("link_5", "link_6"), 3, 4),
)
RADIUS_PERCENTILE = 95
RADIUS_METHOD = (
    f"p{RADIUS_PERCENTILE} distance of the link's KUKA collision-mesh vertices from the capsule segment "
    "the robot check uses (base: ROBROOT -> A2 axis; upper arm: A2 -> A3; forearm (links 3+4): A3 -> wrist "
    "centre; wrist (links 5+6): wrist centre -> flange), at HOME, rounded up to 1 mm. No torch radius."
)


def _segment_distance(x: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    d = b - a
    t = np.clip(((x - a) @ d) / max(float(d @ d), 1e-12), 0.0, 1.0)
    return np.linalg.norm(x - (a + t[:, None] * d), axis=1)


def link_radii(src: Source, urdf: Urdf, kin: Kinematics) -> dict[str, float] | None:
    """Collision capsule radii (mm) from KUKA's collision meshes (RADIUS_METHOD), or None
    when a link has no collision mesh."""
    frames, _ = chain_frames(kin.chain, np.radians(HOME))
    to_base = np.linalg.inv(kin.base_in_root)
    p = forward(RobotDims(**kin.dims_mm), np.array(HOME)).points[0]
    out = {}
    for name, links, i, j in CAPSULES:
        pts = []
        for link in links:
            col = (urdf.links.get(link) or {}).get("collision")
            if col is None or link not in frames:
                return None
            pos, _ = read_stl(src.path(col.mesh))
            T = to_base @ frames[link] @ col.origin.T
            pts.append((pos @ T[:3, :3].T + T[:3, 3]) * 1000.0)
        d = _segment_distance(np.concatenate(pts), p[i], p[j])
        out[name] = float(math.ceil(np.percentile(d, RADIUS_PERCENTILE)))
    return out


def urdf_export(kin: Kinematics) -> dict:
    """The chain the viewer poses the link meshes with (mm, rad)."""
    inv = np.linalg.inv(kin.base_in_root)
    return {
        "root": kin.chain[0].parent,
        "root_in_base": {"xyz_mm": [_r(v * 1000.0, 4) for v in inv[:3, 3]], "rpy": [_r(v) for v in rpy_of(inv[:3, :3])]},
        "joints": [
            {
                "name": j.name,
                "parent": j.parent,
                "child": j.child,
                "xyz_mm": [_r(v * 1000.0, 4) for v in j.origin.xyz],
                "rpy": [_r(v, 9) for v in j.origin.rpy],
                "axis": [_r(v) for v in j.axis] if j.movable else None,
            }
            for j in kin.chain
        ],
        # URDF joint value (rad) = sign * KUKA axis value + offset; checked by the validation above.
        "joint_map": [{"sign": 1, "offset_deg": 0} for _ in range(6)],
    }


CELL_ID = "kr6_r1840_2_arc_hw_cell"
# Mesh-run results of the cell robot written by tools/import_cell_cad.py (from the cell CAD, not
# from KUKA's repo). This importer keeps them while the config dims still match.
CELL_MESH_KEYS = ("meshes", "urdf", "validation", "notes", "mesh_source")


def cell_robot_entry(previous: dict | None = None) -> dict:
    """The user's own robot from config/mock_cell.toml [robot], values as they are today
    (speeds too, when the config has them: choosing the entry must not drop them).
    Meshes / URDF chain come from the previous catalog's entry (tools/import_cell_cad.py),
    kept only while its .glb exists and its dims equal the config's."""
    v = tomllib.loads(CELL_CONFIG.read_text(encoding="utf-8"))["robot"]
    dims = {k: float(x) for k, x in v["dims"].items()}
    entry = {
        "id": CELL_ID,
        "name": v["name"],
        "family": "ARC3D cell",
        "official": False,
        "arc": True,
        "reach_mm": rated_reach_mm("kr6_r1840_2_arc_hw"),
        "dims_mm": dims,
        "joint_limits_deg": [[float(a), float(b)] for a, b in v["joint_limits_deg"]],
        "max_speed_deg_s": [float(x) for x in v["max_speed_deg_s"]] if "max_speed_deg_s" in v else None,
        "home_joints": [float(x) for x in v["home_joints"]] if "home_joints" in v else None,
        "link_radius_mm": {k: float(x) for k, x in v.get("link_radius_mm", {}).items()},
        "meshes": None,
        "source": CELL_SOURCE,
        "source_url": None,
        "validation": None,
        "urdf": None,
    }
    old = next((r for r in (previous or {}).get("robots", []) if r["id"] == CELL_ID), None)
    glb = DEFAULT_OUT / "meshes" / CELL_ID / "visual.glb"
    if old and old.get("meshes") and glb.is_file():
        if old.get("dims_mm") == dims:
            entry.update({k: old[k] for k in CELL_MESH_KEYS if k in old})
            entry["source"] = old.get("source", CELL_SOURCE)
        else:
            entry["notes"] = ["no meshes: [robot] dims differ from the cell CAD the meshes were made from; "
                              "re-run tools/import_cell_cad.py"]
    return entry


def write_catalog(catalog: dict, out_dir: Path) -> None:
    """catalog.json with the innermost lists on one line (reviewable diffs)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    text = json.dumps(catalog, indent=1)
    text = re.sub(r"\[\s+([^\[\]{}]*?)\s+\]", lambda m: "[" + re.sub(r"\s*\n\s*", " ", m.group(1)) + "]", text)
    (out_dir / "catalog.json").write_text(text + "\n", encoding="utf-8")


def _torches(out_dir: Path) -> list[dict]:
    f = out_dir / "torches.json"
    return json.loads(f.read_text(encoding="utf-8")).get("torches", []) if f.is_file() else []


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--cache", type=Path, default=DEFAULT_CACHE, help="download cache (default build/kuka_cache)")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output folder (default src/arc3d_krl/robots)")
    ap.add_argument("--commit", default=COMMIT, help="commit of kuka_robot_descriptions to import")
    ap.add_argument("--no-meshes", action="store_true", help="catalog only; keep existing meshes untouched")
    ap.add_argument("--only", nargs="*", help="model ids to import (default: all)")
    ap.add_argument("--budget", type=int, default=TRIANGLE_BUDGET, help="triangles per model")
    args = ap.parse_args(argv)

    src = Source(args.cache, args.commit)
    macros = sorted(
        p for p in src.files
        if re.fullmatch(r"kuka_[a-z_]+_support/urdf/[a-z0-9_]+_macro\.xacro", p) and "ros2_control" not in p
    )
    src.prefetch(macros + [p for p in src.files if p.endswith("_joint_limits.yaml")])

    robots, excluded = [], []
    old_file = args.out / "catalog.json"
    previous = json.loads(old_file.read_text(encoding="utf-8")) if old_file.is_file() else {}
    mesh_dir = args.out / "meshes"
    if not args.no_meshes and mesh_dir.exists() and not args.only:
        # Only KUKA's models are rebuilt here: keep the folders tools/import_cell_cad.py made
        # (the cell robot and the torches, see torches.json).
        keep = {CELL_ID} | {t["id"] for t in _torches(args.out)}
        for sub in mesh_dir.iterdir():
            if sub.is_dir() and sub.name not in keep:
                shutil.rmtree(sub)
    for macro in macros:
        package = macro.split("/")[0]
        model_id = Path(macro).name.removesuffix("_macro.xacro")
        if args.only and model_id not in args.only:
            continue
        try:
            if package == "kuka_kl_support":
                raise NotStandard("KL linear unit (a robot track), not a 6-axis arm")
            urdf = parse_macro(src.path(macro).read_text(encoding="utf-8"), package)
            kin = derive(urdf)
        except (NotStandard, ValueError) as exc:
            excluded.append({"id": model_id, "reason": str(exc), "source_url": src.blob_url(macro)})
            print(f"EXCLUDED {model_id}: {exc}")
            continue
        check = validate(kin)
        if not check["passed"]:
            reason = (f"conversion check failed: Soo FK differs from the URDF by up to "
                      f"{check['max_position_error_mm']} mm / {check['max_rotation_error_deg']} deg")
            hint = diagnose_signs(kin)
            if hint:
                reason += f"; it {hint}, a different joint direction convention from KUKA's other descriptions"
            excluded.append({"id": model_id, "reason": reason, "source_url": src.blob_url(macro)})
            print(f"EXCLUDED {model_id}: {reason}")
            continue
        notes = []
        yaml_path = f"{package}/config/{model_id}_joint_limits.yaml"
        if kin.speeds_deg_s and yaml_path in src.files:
            yv = parse_limits_yaml(src.path(yaml_path).read_text(encoding="utf-8"))
            mov = [j for j in kin.chain if j.movable]
            # 0.1 %: some YAMLs round the URDF value
            diff = [j.name for j in mov if j.name in yv and abs(yv[j.name] - (j.velocity or 0.0)) > 1e-3 * yv[j.name]]
            if diff:
                notes.append(f"joint_limits.yaml max_velocity differs from the URDF for {', '.join(diff)} (URDF used)")
        meshes = None
        if not args.no_meshes:
            try:
                info, mesh_notes = build_meshes(src, urdf, mesh_dir / model_id, args.budget)
            except (ValueError, FileNotFoundError, ET.ParseError) as exc:
                info, mesh_notes = None, [f"mesh conversion failed: {exc}"]
            notes += [f"no meshes: {n}" for n in mesh_notes] if info is None else mesh_notes
            if info is not None:
                meshes = {"file": "visual.glb", **info}
        else:  # keep what the last mesh run found
            old = next((r for r in previous.get("robots", []) if r["id"] == model_id), {})
            if (mesh_dir / model_id / "visual.glb").is_file():
                meshes = old.get("meshes")
            notes += [n for n in old.get("notes", []) if n.startswith("no meshes") or "stray" in n]
        try:
            radii = link_radii(src, urdf, kin)
        except (ValueError, FileNotFoundError) as exc:
            radii = None
            notes.append(f"no link radii: {exc}")
        if radii is None and not any(n.startswith("no link radii") for n in notes):
            notes.append("no link radii: a link has no collision mesh")
        entry = {
            "id": model_id,
            "name": display_name(model_id),
            "family": FAMILIES.get(package, package),
            "official": True,
            "arc": "_arc" in model_id,
            "reach_mm": rated_reach_mm(model_id),
            "dims_mm": kin.dims_mm,
            "joint_limits_deg": kin.limits_deg,
            "max_speed_deg_s": kin.speeds_deg_s,
            "home_joints": None,
            "link_radius_mm": radii or {},
            "meshes": meshes,
            "source": f"KUKA kuka_robot_descriptions {args.commit[:7]} ({macro}), Apache-2.0; NOT VERIFIED on the cell",
            "source_url": src.blob_url(macro),
            "validation": check,
            "notes": notes,
            "urdf": urdf_export(kin),
        }
        robots.append(entry)
        mesh_txt = f"{meshes['triangles']} tris, {meshes['bytes'] / 1e3:.0f} kB" if meshes else "no meshes"
        print(f"ok {model_id:24s} {entry['name']:24s} err {check['max_position_error_mm']:.2g} mm "
              f"{check['max_rotation_error_deg']:.2g} deg; {mesh_txt}" + (f"; {'; '.join(notes)}" if notes else ""))

    robots.sort(key=lambda r: (r["family"], r["reach_mm"] or 0, r["id"]))
    catalog = {
        "schema": 1,
        "generated_by": "tools/import_kuka_robots.py",
        "source": {
            "repo": f"https://github.com/{REPO}",
            "commit": args.commit,
            "license": "Apache-2.0 (see LICENSE in this folder)",
            "url": f"https://github.com/{REPO}/tree/{args.commit}",
        },
        "conventions": "joint values are KUKA axis values in degrees; URDF joint value (rad) = KUKA value, proven "
                       "per model by comparing Soo's FK with the URDF flange pose (validation)",
        "link_radius_method": RADIUS_METHOD,
        "robots": [cell_robot_entry(previous)] + robots,
        "excluded": excluded,
    }
    write_catalog(catalog, args.out)
    shutil.copyfile(src.path("LICENSE"), args.out / "LICENSE")
    for extra in ("NOTICE", "NOTICE.txt", "NOTICE.md"):
        if extra in src.files:
            shutil.copyfile(src.path(extra), args.out / extra)
    total = sum((r["meshes"] or {}).get("bytes", 0) for r in robots)
    print(f"\n{len(robots)} models imported ({sum(1 for r in robots if r['meshes'])} with meshes, "
          f"{total / 1e6:.1f} MB), {len(excluded)} excluded:")
    for e in excluded:
        print(f"  {e['id']}: {e['reason']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
