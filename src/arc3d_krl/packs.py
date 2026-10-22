"""Packs: robots, torches and cells users add to Soo without editing code (docs/PACKS.md).

A pack is a `.soopack` file: a zip holding `manifest.json` plus GLB meshes. Packs are made
from STEP by the dev tool tools/make_pack.py (gmsh); Soo itself only reads them, so the app
never needs a CAD kernel.

Packs come from other people and other machines: they are UNTRUSTED input. read_pack()
checks everything before anything is stored and returns every reason it found:
* the zip: size limits (MAX_PACK_BYTES file, MAX_MESH_BYTES per mesh, MAX_UNPACKED_BYTES
  in all, MAX_FILES), only `manifest.json` + flat `*.glb` names (no folders, absolute
  paths, `..`, backslashes, symlinks, nested zips, encryption, odd compression);
* the manifest: strict JSON (finite numbers only), known keys only, safe id, sane ranges;
* robot: dims / limits / speeds / radii through the same validator as config [robot], and
  the mesh chain must reproduce Soo's FK from those dims (HOME, zeros, limit corners and
  random poses, < 0.1 mm / 0.01 deg, like tools/import_kuka_robots.py);
* torch: TCP frame, torch axis and capsules (KUKA $FLANGE convention, as [tool]) through the
  config [tool] validator;
* cell: boxes like config [cell], in ROBROOT mm;
* every GLB: header (magic, version, length), JSON chunk, no external or data URIs, and
  node names the viewer can use.

Accepted packs are stored in the user's data dir (Library: <root>/<kind>/<id>/), never
inside the app. Nothing in a pack is verified on the real cell: choosing a pack's robot or
torch, or applying a cell pack, sets the config section to Mock.
"""

from __future__ import annotations

import datetime as dt
import hashlib
import io
import json
import math
import os
import re
import shutil
import stat
import struct
import threading
import uuid
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from . import robots
from .config import ROBOT_DIM_KEYS, RobotDims, Section, Status, _validate_section
from .diagnostics import Diagnostics
from .frames import abc_to_matrix, matrix_to_abc
from .robot import KUKA_FLANGE_IN_INTERNAL, forward

FORMAT_VERSION = 1
KINDS = ("robot", "torch", "cell")
EXTENSION = ".soopack"
MANIFEST = "manifest.json"

MAX_PACK_BYTES = 50 * 1024 * 1024  # the .soopack file
MAX_UNPACKED_BYTES = 50 * 1024 * 1024  # everything in it, uncompressed (zip bombs)
MAX_MESH_BYTES = 30 * 1024 * 1024
MAX_MANIFEST_BYTES = 1024 * 1024
MAX_FILES = 16
MAX_COMPRESSION_RATIO = 200  # a real GLB compresses ~2-4x; far more is a bomb

ID_RE = re.compile(r"[a-z0-9][a-z0-9_]{1,63}")
# Windows device names: a folder or file with one of these names (with or without an extension)
# can't be created ("nul") or is hard to delete. Pack ids become folders, mesh names files.
WINDOWS_RESERVED = frozenset({"con", "prn", "aux", "nul", *(f"com{i}" for i in range(10)), *(f"lpt{i}" for i in range(10))})


def windows_reserved(name: str) -> bool:
    return name.split(".")[0].lower() in WINDOWS_RESERVED
FILE_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,99}\.glb")
NODE_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,63}")
MAX_NAME = 100
MAX_TEXT = 500
MAX_NOTES = 20

DIM_LIMIT_MM = 10_000.0
SPEED_LIMIT_DEG_S = 3600.0
RADIUS_LIMIT_MM = 2000.0
MAX_CELL_BOXES = 200
CELL_COORD_LIMIT_MM = 100_000.0
MAX_CHAIN_JOINTS = 32

# Mesh chain check (same tolerances as tools/import_kuka_robots.py).
HOME = (0.0, -90.0, 90.0, 0.0, 0.0, 0.0)
FK_POS_TOL_MM = 0.1
FK_ROT_TOL_DEG = 0.01
FK_RANDOM_POSES = 200

_GLB_MAGIC = 0x46546C67
_CHUNK_JSON = 0x4E4F534A
_CHUNK_BIN = 0x004E4942

_COMMON_KEYS = ("format_version", "kind", "id", "name", "source", "created", "created_by")
_ROBOT_KEYS = ("dims_mm", "joint_limits_deg")
_ROBOT_OPTIONAL = ("family", "arc", "reach_mm", "max_speed_deg_s", "home_joints", "link_radius_mm",
                   "link_radius_method", "urdf", "meshes")
_TORCH_KEYS = ("flange_convention", "tcp", "torch_axis")
_TORCH_OPTIONAL = ("capsules", "capsule_method", "tcp_method", "mount", "torch_frame_in_flange", "meshes")
_CELL_KEYS = ("frame", "boxes")
_CELL_OPTIONAL = ("boxes_method", "mesh")
_FRAME_KEYS = ("x", "y", "z", "a", "b", "c")


class PackError(Exception):
    """The pack was rejected; `reasons` lists every problem found."""

    def __init__(self, reasons: list[str]):
        super().__init__("; ".join(reasons))
        self.reasons = reasons


class PackExists(Exception):
    """A different pack with this kind and id is already in the library (replace needs confirmation)."""

    def __init__(self, existing: InstalledPack):
        super().__init__(f"a {existing.kind} pack {existing.id!r} is already in the library")
        self.existing = existing


@dataclass
class Pack:
    manifest: dict[str, Any]
    files: dict[str, bytes]  # mesh file name -> bytes
    sha256: str  # of the .soopack bytes
    validation: dict[str, Any] | None = None  # robot: the mesh chain check

    @property
    def kind(self) -> str:
        return self.manifest["kind"]

    @property
    def id(self) -> str:
        return self.manifest["id"]


@dataclass
class InstalledPack:
    manifest: dict[str, Any]
    folder: Path
    sha256: str
    installed_on: str
    file_name: str | None
    validation: dict[str, Any] | None = None

    @property
    def kind(self) -> str:
        return self.manifest["kind"]

    @property
    def id(self) -> str:
        return self.manifest["id"]

    def summary(self) -> dict[str, Any]:
        m = self.manifest
        data = m[m["kind"]]
        mesh = data.get("meshes") or data.get("mesh")
        return {
            "kind": m["kind"],
            "id": m["id"],
            "name": m["name"],
            "source": m["source"],
            "created": m["created"],
            "created_by": m["created_by"],
            "installed_on": self.installed_on,
            "file_name": self.file_name,
            "sha256": self.sha256,
            "has_mesh": bool(mesh),
            "custom": True,
            "official": False,
        }


# --- strict JSON -----------------------------------------------------------------------------


def _finite_float(text: str) -> float:
    v = float(text)
    if not math.isfinite(v):
        raise ValueError(f"number {text} is not finite")
    return v


def _no_constant(name: str) -> float:
    raise ValueError(f"{name} is not allowed (numbers must be finite)")


def strict_json(data: bytes, what: str) -> Any:
    """JSON with finite numbers only (no NaN / Infinity / 1e999)."""
    try:
        return json.loads(data.decode("utf-8"), parse_float=_finite_float, parse_constant=_no_constant)
    except (UnicodeDecodeError, ValueError, RecursionError) as exc:
        raise PackError([f"{what} is not valid JSON: {exc}"]) from None


# --- small checks ------------------------------------------------------------------------------


def _is_num(x: object) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _bad_text(value: object, max_len: int) -> str | None:
    """Why `value` is not acceptable display text (names end up in reports and KRL comments)."""
    if not isinstance(value, str) or not value.strip():
        return "must be non-empty text"
    if any((ord(c) < 32 and c != "\t") or c in "\x7f\x85  " for c in value):
        return "may not contain line breaks or control characters"
    if len(value) > max_len:
        return f"is longer than {max_len} characters"
    return None


def _keys(d: object, required: tuple[str, ...], optional: tuple[str, ...], what: str, reasons: list[str]) -> bool:
    if not isinstance(d, dict):
        reasons.append(f"{what} must be an object")
        return False
    missing = [k for k in required if k not in d]
    unknown = sorted(k for k in d if k not in required and k not in optional)
    if missing:
        reasons.append(f"{what} is missing: {', '.join(missing)}")
    if unknown:
        reasons.append(f"{what} has unknown key(s): {', '.join(unknown)} (known: {', '.join(required + optional)})")
    return not missing and not unknown


def _vec3(x: object) -> bool:
    return isinstance(x, list) and len(x) == 3 and all(_is_num(c) for c in x)


def _frame_ok(f: object) -> bool:
    return isinstance(f, dict) and set(f) == set(_FRAME_KEYS) and all(_is_num(f[k]) for k in _FRAME_KEYS)


def _section_reasons(name: str, values: dict[str, Any], label: str) -> list[str]:
    """The config validator's verdict on `values` as a mock [name] section, worded for the pack."""
    diags = Diagnostics()
    _validate_section(Section(name, Status.MOCK, values), diags)
    return [f"{label}: " + d.message.removeprefix(f"[{name}] ") for d in diags.errors]


def _mesh_ref(m: object, what: str, reasons: list[str]) -> str | None:
    if not _keys(m, ("file",), ("triangles", "bytes", "cell_mm", "dense_triangles"), what, reasons):
        return None
    assert isinstance(m, dict)
    if not isinstance(m["file"], str) or not FILE_RE.fullmatch(m["file"]):
        reasons.append(f"{what}.file must be a plain .glb file name (letters, digits, _ . -)")
        return None
    if windows_reserved(m["file"]):
        reasons.append(f"{what}.file {m['file']!r} is a Windows device name; rename the mesh")
        return None
    for k in ("triangles", "bytes", "cell_mm", "dense_triangles"):
        if k in m and not (_is_num(m[k]) and m[k] >= 0):
            reasons.append(f"{what}.{k} must be a number >= 0")
    return m["file"]


# --- manifest ----------------------------------------------------------------------------------


def check_manifest(m: object) -> tuple[list[str], list[str]]:
    """Reasons the manifest is invalid, and the mesh files it references."""
    reasons: list[str] = []
    refs: list[str] = []
    if not isinstance(m, dict):
        return ["manifest.json must be a JSON object"], refs
    kind = m.get("kind")
    if kind not in KINDS:
        return [f"kind must be one of {', '.join(KINDS)}, got {kind!r}"], refs
    _keys(m, _COMMON_KEYS + (kind,), ("notes",), "manifest", reasons)
    if m.get("format_version") != FORMAT_VERSION:
        reasons.append(f"format_version must be {FORMAT_VERSION} (this Soo reads format {FORMAT_VERSION}), "
                       f"got {m.get('format_version')!r}")
    pid = m.get("id")
    if not isinstance(pid, str) or not ID_RE.fullmatch(pid):
        reasons.append("id must be 2-64 characters: lowercase letters, digits and _, starting with a letter or digit")
    elif windows_reserved(pid):
        reasons.append(f"id {pid!r} is a Windows device name (the pack is stored in a folder of that name); choose another")
    for k, n in (("name", MAX_NAME), ("source", MAX_TEXT)):
        if k in m and (why := _bad_text(m[k], n)):
            reasons.append(f"{k} {why}")
    if "created" in m:
        try:
            if not isinstance(m["created"], str):
                raise ValueError
            dt.datetime.fromisoformat(m["created"])
        except ValueError:
            reasons.append("created must be an ISO date (e.g. 2026-10-21)")
    if "created_by" in m and _keys(m["created_by"], ("tool", "version"), (), "created_by", reasons):
        for k in ("tool", "version"):
            if why := _bad_text(m["created_by"][k], MAX_NAME):
                reasons.append(f"created_by.{k} {why}")
    if "notes" in m:
        notes = m["notes"]
        if not isinstance(notes, list) or len(notes) > MAX_NOTES or any(_bad_text(n, MAX_TEXT) for n in notes):
            reasons.append(f"notes must be a list of up to {MAX_NOTES} one-line texts")
    if kind in m:
        check = {"robot": _check_robot, "torch": _check_torch, "cell": _check_cell}[kind]
        check(m, m[kind], reasons, refs)
    return reasons, refs


def _check_robot(m: dict, d: object, reasons: list[str], refs: list[str]) -> None:
    if not _keys(d, _ROBOT_KEYS, _ROBOT_OPTIONAL, "robot", reasons):
        return
    assert isinstance(d, dict)
    values: dict[str, Any] = {
        "name": m.get("name", "?"),
        "source": m.get("source", "?"),
        "dims": d["dims_mm"],
        "joint_limits_deg": d["joint_limits_deg"],
    }
    for src, dst in (("max_speed_deg_s", "max_speed_deg_s"), ("home_joints", "home_joints"), ("link_radius_mm", "link_radius_mm")):
        if d.get(src) is not None:
            values[dst] = d[src]
    before = len(reasons)
    reasons += _section_reasons("robot", values, "robot")
    if len(reasons) > before:
        return
    dims = d["dims_mm"]
    if any(abs(dims[k]) > DIM_LIMIT_MM for k in ROBOT_DIM_KEYS):
        reasons.append(f"robot: dims_mm must be within +-{DIM_LIMIT_MM:g} mm")
    if d.get("max_speed_deg_s") and any(s > SPEED_LIMIT_DEG_S for s in d["max_speed_deg_s"]):
        reasons.append(f"robot: max_speed_deg_s must be <= {SPEED_LIMIT_DEG_S:g} deg/s")
    if any(r > RADIUS_LIMIT_MM for r in (d.get("link_radius_mm") or {}).values()):
        reasons.append(f"robot: link_radius_mm must be <= {RADIUS_LIMIT_MM:g} mm")
    if "family" in d and (why := _bad_text(d["family"], 60)):
        reasons.append(f"robot: family {why}")
    if "arc" in d and not isinstance(d["arc"], bool):
        reasons.append("robot: arc must be true or false")
    if d.get("reach_mm") is not None and not (_is_num(d["reach_mm"]) and 0 < d["reach_mm"] <= DIM_LIMIT_MM):
        reasons.append(f"robot: reach_mm must be a number from 0 to {DIM_LIMIT_MM:g}")
    if "link_radius_method" in d and (why := _bad_text(d["link_radius_method"], MAX_TEXT)):
        reasons.append(f"robot: link_radius_method {why}")
    has_urdf, has_mesh = d.get("urdf") is not None, d.get("meshes") is not None
    if has_urdf != has_mesh:
        reasons.append("robot: urdf (the mesh chain) and meshes go together: give both or neither")
        return
    if has_urdf and _check_urdf(d["urdf"], reasons):
        f = _mesh_ref(d["meshes"], "robot.meshes", reasons)
        if f:
            refs.append(f)


def _check_urdf(u: object, reasons: list[str]) -> bool:
    """Structure of the mesh chain (the catalog's `urdf`: mm, rad). Its fit is checked later."""
    n0 = len(reasons)
    if not _keys(u, ("root", "root_in_base", "joints", "joint_map"), (), "robot.urdf", reasons):
        return False
    assert isinstance(u, dict)
    if not isinstance(u["root"], str) or not NODE_RE.fullmatch(u["root"]):
        reasons.append("robot.urdf.root must be a link name (letters, digits, _ . -)")
        return False
    rib = u["root_in_base"]
    if not (isinstance(rib, dict) and set(rib) == {"xyz_mm", "rpy"} and _vec3(rib["xyz_mm"]) and _vec3(rib["rpy"])):
        reasons.append("robot.urdf.root_in_base needs xyz_mm [x,y,z] and rpy [r,p,y], finite numbers")
    joints = u["joints"]
    if not (isinstance(joints, list) and 1 <= len(joints) <= MAX_CHAIN_JOINTS):
        reasons.append(f"robot.urdf.joints must be a list of 1 to {MAX_CHAIN_JOINTS} joints")
        return False
    links = {u["root"]}
    movable = 0
    for i, j in enumerate(joints):
        what = f"robot.urdf.joints[{i}]"
        if not _keys(j, ("name", "parent", "child", "xyz_mm", "rpy", "axis"), (), what, reasons):
            continue
        if not all(isinstance(j[k], str) and NODE_RE.fullmatch(j[k]) for k in ("name", "parent", "child")):
            reasons.append(f"{what}: name, parent and child must be link/joint names (letters, digits, _ . -)")
            continue
        if j["parent"] not in links:
            reasons.append(f"{what}: parent {j['parent']!r} is not the root or an earlier joint's child")
        if j["child"] in links:
            reasons.append(f"{what}: child {j['child']!r} appears twice")
        links.add(j["child"])
        if not (_vec3(j["xyz_mm"]) and _vec3(j["rpy"])):
            reasons.append(f"{what}: xyz_mm and rpy must be [x,y,z] finite numbers")
        if j["axis"] is not None:
            movable += 1
            if not (_vec3(j["axis"]) and math.hypot(*j["axis"]) > 1e-6):
                reasons.append(f"{what}: axis must be a non-zero [x,y,z] (or null for a fixed joint)")
    if movable != 6:
        reasons.append(f"robot.urdf has {movable} movable joints; Soo models 6 (A1..A6)")
    if "flange" not in links:
        reasons.append("robot.urdf has no 'flange' link (the chain must end at the flange)")
    jm = u["joint_map"]
    if not (isinstance(jm, list) and len(jm) == 6 and all(
        isinstance(x, dict) and set(x) == {"sign", "offset_deg"} and x["sign"] in (1, -1)
        and _is_num(x["offset_deg"]) and abs(x["offset_deg"]) <= 360 for x in jm
    )):
        reasons.append("robot.urdf.joint_map must be 6 {sign: 1 | -1, offset_deg: number within +-360}")
    return len(reasons) == n0


def _check_torch(m: dict, d: object, reasons: list[str], refs: list[str]) -> None:
    if not _keys(d, _TORCH_KEYS, _TORCH_OPTIONAL, "torch", reasons):
        return
    assert isinstance(d, dict)
    if d["flange_convention"] != "kuka":
        reasons.append('torch.flange_convention must be "kuka": tcp and capsules are given in KUKA\'s $FLANGE frame '
                       "(Z out of the flange), as the smartPAD shows TOOL_DATA")
    if not _frame_ok(d["tcp"]):
        reasons.append("torch.tcp must be {x, y, z, a, b, c}, finite numbers (flange frame, mm / deg)")
    elif math.hypot(*(d["tcp"][k] for k in "xyz")) > 2000.0:
        reasons.append("torch.tcp must lie within 2000 mm of the flange")
    values: dict[str, Any] = {"frame": d["tcp"] if _frame_ok(d["tcp"]) else {k: 0.0 for k in _FRAME_KEYS},
                              "torch_axis": d["torch_axis"], "flange_convention": "kuka"}
    if "capsules" in d:
        values["torch_capsules"] = d["capsules"]
    reasons += _section_reasons("tool", values, "torch")
    if "torch_frame_in_flange" in d and not _frame_ok(d["torch_frame_in_flange"]):
        reasons.append("torch.torch_frame_in_flange must be {x, y, z, a, b, c}, finite numbers")
    for k in ("capsule_method", "tcp_method", "mount"):
        if k in d and (why := _bad_text(d[k], MAX_TEXT)):
            reasons.append(f"torch.{k} {why}")
    if "meshes" in d:
        f = _mesh_ref(d["meshes"], "torch.meshes", reasons)
        if f:
            refs.append(f)


def _check_cell(m: dict, d: object, reasons: list[str], refs: list[str]) -> None:
    if not _keys(d, _CELL_KEYS, _CELL_OPTIONAL, "cell", reasons):
        return
    assert isinstance(d, dict)
    if d["frame"] != "ROBROOT":
        reasons.append('cell.frame must be "ROBROOT" (boxes and mesh in robot base coordinates, mm)')
    boxes = d["boxes"]
    if not (isinstance(boxes, list) and 1 <= len(boxes) <= MAX_CELL_BOXES):
        reasons.append(f"cell.boxes must be a list of 1 to {MAX_CELL_BOXES} boxes")
        return
    before = len(reasons)
    reasons += _section_reasons("cell", {"boxes": boxes}, "cell")
    if len(reasons) > before:
        return
    names = [b["name"] for b in boxes]
    for i, b in enumerate(boxes):
        if why := _bad_text(b["name"], MAX_NAME):
            reasons.append(f"cell.boxes[{i}] name {why}")
        if any(abs(c) > CELL_COORD_LIMIT_MM for c in b["min"] + b["max"]):
            reasons.append(f"cell.boxes[{i}] ({b['name']}) must lie within +-{CELL_COORD_LIMIT_MM:g} mm of ROBROOT")
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        reasons.append(f"cell box names must be unique (the diff matches boxes by name): {', '.join(dup)}")
    if "boxes_method" in d and (why := _bad_text(d["boxes_method"], MAX_TEXT)):
        reasons.append(f"cell.boxes_method {why}")
    if "mesh" in d:
        f = _mesh_ref(d["mesh"], "cell.mesh", reasons)
        if f:
            refs.append(f)


# --- GLB -----------------------------------------------------------------------------------------


def _has_uri(x: object) -> bool:
    if isinstance(x, dict):
        return "uri" in x or any(_has_uri(v) for v in x.values())
    if isinstance(x, list):
        return any(_has_uri(v) for v in x)
    return False


def glb_nodes(name: str, data: bytes) -> tuple[list[str], list[str]]:
    """Reasons the GLB is not usable, and the names of its scene's top-level nodes."""
    if len(data) < 20 or struct.unpack_from("<I", data, 0)[0] != _GLB_MAGIC:
        return [f"{name}: not a binary glTF (bad magic)"], []
    version, length = struct.unpack_from("<II", data, 4)
    if version != 2:
        return [f"{name}: glTF version {version}; only 2 is supported"], []
    if length != len(data):
        return [f"{name}: header says {length} bytes, the file has {len(data)}"], []
    jlen, jtype = struct.unpack_from("<II", data, 12)
    if jtype != _CHUNK_JSON or 20 + jlen > length:
        return [f"{name}: first chunk is not a complete JSON chunk"], []
    end = 20 + jlen
    if end < length:
        if end + 8 > length:
            return [f"{name}: truncated binary chunk header"], []
        blen, btype = struct.unpack_from("<II", data, end)
        if btype != _CHUNK_BIN or end + 8 + blen > length:
            return [f"{name}: second chunk is not a complete BIN chunk"], []
    try:
        gltf = strict_json(data[20:end], f"{name} JSON chunk")
    except PackError as exc:
        return exc.reasons, []
    if not isinstance(gltf, dict) or not isinstance(gltf.get("asset"), dict) or gltf["asset"].get("version") != "2.0":
        return [f"{name}: JSON chunk is not a glTF 2.0 asset"], []
    if _has_uri(gltf):
        return [f"{name}: references external or embedded (data:) files; a pack mesh must be self-contained"], []
    nodes, scenes = gltf.get("nodes", []), gltf.get("scenes", [])
    try:
        scene = scenes[gltf.get("scene", 0)]
        top = [nodes[i].get("name", "") for i in scene.get("nodes", [])]
    except (IndexError, TypeError, AttributeError, KeyError):
        return [f"{name}: scene / node indices are out of range"], []
    if not top:
        return [f"{name}: the scene has no nodes"], []
    return [], [str(n) for n in top]


# --- the mesh chain vs Soo's FK ------------------------------------------------------------------


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _axis_rot(axis: np.ndarray, q: float) -> np.ndarray:
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * (K @ K)


def _tf(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def chain_flange(urdf: dict, kuka_deg) -> np.ndarray:
    """Flange pose (4x4, ROBROOT, mm) of the mesh chain for KUKA joint values: the same math
    as the viewer (frontend lib/robotLibrary.ts linkPoses)."""
    q = [math.radians(m["sign"] * v + m["offset_deg"]) for m, v in zip(urdf["joint_map"], kuka_deg)]
    frames = {urdf["root"]: _tf(_rpy(*urdf["root_in_base"]["rpy"]), urdf["root_in_base"]["xyz_mm"])}
    k = 0
    for j in urdf["joints"]:
        T = frames[j["parent"]] @ _tf(_rpy(*j["rpy"]), j["xyz_mm"])
        if j["axis"] is not None:
            T = T @ _tf(_axis_rot(np.array(j["axis"], dtype=float), q[k]), (0.0, 0.0, 0.0))
            k += 1
        frames[j["child"]] = T
    return frames["flange"]


def check_chain(robot: dict) -> dict[str, Any]:
    """The mesh chain against Soo's FK with the pack's dims, at HOME, zeros, the limit corners
    and random poses within the limits (tools/import_kuka_robots.py validate())."""
    lim = np.array(robot["joint_limits_deg"], dtype=float)
    lo, hi = lim[:, 0], lim[:, 1]
    rng = np.random.default_rng(1)
    poses = [np.array(HOME), np.zeros(6), lo.copy(), hi.copy()] + list(lo + (hi - lo) * rng.random((FK_RANDOM_POSES, 6)))
    soo = forward(RobotDims(**{k: float(robot["dims_mm"][k]) for k in ROBOT_DIM_KEYS}), np.array(poses))
    pos_err = rot_err = 0.0
    for k, q in enumerate(poses):
        T = chain_flange(robot["urdf"], q)
        pos_err = max(pos_err, float(np.linalg.norm(T[:3, 3] - soo.points[k, 4])))
        c = (np.trace(T[:3, :3].T @ soo.rotation[k]) - 1.0) / 2.0
        rot_err = max(rot_err, math.degrees(math.acos(max(-1.0, min(1.0, c)))))
    return {
        "poses": len(poses),
        "max_position_error_mm": float(f"{pos_err:.3g}"),
        "max_rotation_error_deg": float(f"{rot_err:.3g}"),
        "passed": pos_err < FK_POS_TOL_MM and rot_err < FK_ROT_TOL_DEG,
    }


def _check_contents(manifest: dict, files: dict[str, bytes]) -> tuple[list[str], dict[str, Any] | None]:
    """Mesh contents and (robots) the chain fit. The manifest already passed check_manifest."""
    reasons: list[str] = []
    kind, data = manifest["kind"], manifest[manifest["kind"]]
    validation = None
    for name, blob in files.items():
        bad, top = glb_nodes(name, blob)
        reasons += bad
        if bad:
            continue
        if kind == "robot":
            links = {data["urdf"]["root"]} | {j["child"] for j in data["urdf"]["joints"]}
            stray = [n for n in top if n not in links]
            if stray:
                reasons.append(f"{name}: mesh node(s) {', '.join(map(repr, stray))} are not links of robot.urdf "
                               "(the viewer poses each top-level node by its link name)")
        elif kind == "torch" and "torch" not in top:
            reasons.append(f"{name}: needs a top-level node named 'torch' (the torch in the flange frame)")
    if kind == "robot" and data.get("urdf") is not None:
        validation = check_chain(data)
        if not validation["passed"]:
            reasons.append(
                "robot: the mesh chain (urdf) does not match dims_mm: Soo's FK and the chain differ by up to "
                f"{validation['max_position_error_mm']} mm / {validation['max_rotation_error_deg']} deg "
                f"(limit {FK_POS_TOL_MM} mm / {FK_ROT_TOL_DEG} deg); the meshes would not move with the checked robot"
            )
    return reasons, validation


# --- reading a .soopack --------------------------------------------------------------------------


def read_pack(data: bytes) -> Pack:
    """Validate a .soopack; raises PackError with every reason found."""
    if len(data) > MAX_PACK_BYTES:
        raise PackError([f"the pack is {len(data) / 1e6:.1f} MB; the limit is {MAX_PACK_BYTES / 1e6:.0f} MB"])
    try:
        zf = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        raise PackError(["not a .soopack (not a zip file)"]) from None
    reasons: list[str] = []
    with zf:
        infos = zf.infolist()
        if len(infos) > MAX_FILES:
            raise PackError([f"the pack holds {len(infos)} files; the limit is {MAX_FILES}"])
        seen: set[str] = set()
        total = 0
        wanted: list[zipfile.ZipInfo] = []
        for info in infos:
            n = info.filename
            mode = info.external_attr >> 16
            if n in seen or n.lower() in {s.lower() for s in seen}:
                # Windows file names ignore case: Mesh.glb and mesh.glb are the same file on disk
                reasons.append(f"{n!r}: appears twice (file names are compared ignoring case)")
                continue
            seen.add(n)
            if n.startswith(("/", "\\")) or re.match(r"[A-Za-z]:", n) or "\\" in n or ".." in n.split("/"):
                reasons.append(f"{n!r}: absolute or parent-relative path (zip-slip)")
                continue
            if info.is_dir() or "/" in n:
                reasons.append(f"{n!r}: folders are not allowed; a pack is flat (manifest.json + *.glb)")
                continue
            if stat.S_ISLNK(mode):
                reasons.append(f"{n!r}: symbolic links are not allowed")
                continue
            if info.flag_bits & 0x1:
                reasons.append(f"{n!r}: encrypted entries are not allowed")
                continue
            if info.compress_type not in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED):
                reasons.append(f"{n!r}: compression method {info.compress_type} is not allowed (stored or deflate only)")
                continue
            if n != MANIFEST and not FILE_RE.fullmatch(n):
                reasons.append(f"{n!r}: only manifest.json and .glb meshes may be in a pack")
                continue
            limit = MAX_MANIFEST_BYTES if n == MANIFEST else MAX_MESH_BYTES
            if info.file_size > limit:
                reasons.append(f"{n!r}: {info.file_size / 1e6:.1f} MB unpacked; the limit is {limit / 1e6:.0f} MB")
                continue
            if info.compress_size and info.file_size / info.compress_size > MAX_COMPRESSION_RATIO and info.file_size > 1e6:
                reasons.append(f"{n!r}: compression ratio {info.file_size / info.compress_size:.0f}:1 looks like a zip bomb")
                continue
            total += info.file_size
            wanted.append(info)
        if total > MAX_UNPACKED_BYTES:
            reasons.append(f"the pack unpacks to {total / 1e6:.1f} MB; the limit is {MAX_UNPACKED_BYTES / 1e6:.0f} MB")
        if MANIFEST not in seen:
            reasons.append("manifest.json is missing")
        if reasons:
            raise PackError(reasons)
        blobs: dict[str, bytes] = {}
        for info in wanted:
            limit = MAX_MANIFEST_BYTES if info.filename == MANIFEST else MAX_MESH_BYTES
            try:
                with zf.open(info) as fh:
                    blob = fh.read(limit + 1)  # never trust the header's size
            except (zipfile.BadZipFile, OSError, EOFError, RuntimeError, NotImplementedError) as exc:
                raise PackError([f"{info.filename!r}: cannot be read ({exc})"]) from None
            if len(blob) > limit:
                raise PackError([f"{info.filename!r}: larger than its header says (limit {limit / 1e6:.0f} MB)"])
            if blob[:4] == b"PK\x03\x04":
                raise PackError([f"{info.filename!r}: nested zip files are not allowed"])
            blobs[info.filename] = blob

    manifest = strict_json(blobs.pop(MANIFEST), MANIFEST)
    reasons, refs = check_manifest(manifest)
    if reasons:
        raise PackError(reasons)
    missing = sorted(set(refs) - set(blobs))
    unused = sorted(set(blobs) - set(refs))
    if missing:
        reasons.append(f"mesh file(s) named in the manifest are missing: {', '.join(missing)}")
    if unused:
        reasons.append(f"file(s) not named in the manifest: {', '.join(unused)}")
    if reasons:
        raise PackError(reasons)
    if manifest["id"] in robots.builtin_ids() | robots.builtin_torch_ids():
        raise PackError([f"id {manifest['id']!r} is a built-in robot or torch of Soo; give the pack another id"])
    reasons, validation = _check_contents(manifest, blobs)
    if reasons:
        raise PackError(reasons)
    return Pack(manifest, blobs, hashlib.sha256(data).hexdigest(), validation)


def build_pack(manifest: dict[str, Any], files: dict[str, bytes]) -> bytes:
    """The .soopack bytes (deterministic: fixed timestamps, sorted names)."""
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
        entries = {MANIFEST: (json.dumps(manifest, indent=1, ensure_ascii=False) + "\n").encode("utf-8"), **files}
        for name in sorted(entries, key=lambda n: (n != MANIFEST, n)):
            info = zipfile.ZipInfo(name, date_time=(2026, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            zf.writestr(info, entries[name])
    return buf.getvalue()


# --- library (user data dir) ---------------------------------------------------------------------


def default_library_dir() -> Path:
    """%APPDATA%\\arc3d-krl\\library, next to settings.json."""
    base = os.environ.get("APPDATA") or str(Path.home())
    return Path(base) / "arc3d-krl" / "library"


INSTALLED = "installed.json"


class Library:
    """Imported packs: <root>/<kind>/<id>/{manifest.json, *.glb, installed.json}. Read once and
    re-validated (a pack edited on disk is listed under problems, not used)."""

    def __init__(self, root: Path | str):
        self.root = Path(root)
        self._lock = threading.RLock()
        self._cache: dict[str, dict[str, InstalledPack]] | None = None
        self.problems: list[dict[str, Any]] = []

    def folder(self, kind: str, pack_id: str) -> Path:
        return self.root / kind / pack_id

    def _load(self) -> dict[str, dict[str, InstalledPack]]:
        with self._lock:
            if self._cache is not None:
                return self._cache
            out: dict[str, dict[str, InstalledPack]] = {k: {} for k in KINDS}
            problems = []
            for kind in KINDS:
                base = self.root / kind
                if not base.is_dir():
                    continue
                for sub in sorted(base.iterdir()):
                    if not sub.is_dir() or sub.name.startswith("."):
                        continue
                    try:
                        p = self._read_installed(kind, sub)
                    except PackError as exc:
                        problems.append({"kind": kind, "folder": str(sub), "reasons": exc.reasons})
                        continue
                    out[kind][p.id] = p
            self._cache, self.problems = out, problems
            return out

    def _read_installed(self, kind: str, folder: Path) -> InstalledPack:
        mf = folder / MANIFEST
        if not mf.is_file() or mf.stat().st_size > MAX_MANIFEST_BYTES:
            raise PackError(["manifest.json is missing or too large"])
        manifest = strict_json(mf.read_bytes(), MANIFEST)
        reasons, refs = check_manifest(manifest)
        if reasons:
            raise PackError(reasons)
        if manifest["kind"] != kind or manifest["id"] != folder.name:
            raise PackError([f"the manifest says {manifest['kind']}/{manifest['id']}, the folder is {kind}/{folder.name}"])
        if manifest["id"] in robots.builtin_ids() | robots.builtin_torch_ids():
            raise PackError([f"id {manifest['id']!r} is a built-in robot or torch"])
        files = {}
        for f in refs:
            path = folder / f
            if not path.is_file() or path.is_symlink() or path.stat().st_size > MAX_MESH_BYTES:
                raise PackError([f"mesh {f} is missing or too large"])
            files[f] = path.read_bytes()
        reasons, validation = _check_contents(manifest, files)
        if reasons:
            raise PackError(reasons)
        info: dict[str, Any] = {}
        try:
            info = json.loads((folder / INSTALLED).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pass
        return InstalledPack(manifest, folder, str(info.get("sha256", "")), str(info.get("installed_on", "")),
                             info.get("file_name") if isinstance(info.get("file_name"), str) else None, validation)

    def invalidate(self) -> None:
        with self._lock:
            self._cache = None

    def entries(self, kind: str) -> dict[str, InstalledPack]:
        return self._load()[kind]

    def get(self, kind: str, pack_id: str) -> InstalledPack | None:
        return self._load().get(kind, {}).get(pack_id)

    def install(self, pack: Pack, replace: bool = False, file_name: str | None = None) -> tuple[InstalledPack, str]:
        """Store a validated pack. Returns it and "installed" | "replaced" | "unchanged".
        Raises PackExists for a different pack with the same kind/id unless `replace`."""
        with self._lock:
            old = self.get(pack.kind, pack.id)
            if old is not None and old.sha256 == pack.sha256:
                return old, "unchanged"
            if old is not None and not replace:
                raise PackExists(old)
            self.root.mkdir(parents=True, exist_ok=True)
            tmp = self.root / f".tmp-{uuid.uuid4().hex}"
            tmp.mkdir()
            try:
                (tmp / MANIFEST).write_text(json.dumps(pack.manifest, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
                for name, blob in pack.files.items():
                    (tmp / name).write_bytes(blob)
                (tmp / INSTALLED).write_text(json.dumps({
                    "sha256": pack.sha256,
                    "installed_on": dt.date.today().isoformat(),
                    "file_name": file_name,
                }, indent=1) + "\n", encoding="utf-8")
                dest = self.folder(pack.kind, pack.id)
                dest.parent.mkdir(parents=True, exist_ok=True)
                # Swap by renaming, so a failure (a mesh open in another program, a full disk)
                # leaves the old pack as it was instead of half deleted.
                old_dir = None
                if dest.exists():
                    old_dir = self.root / f".old-{uuid.uuid4().hex}"
                    os.replace(dest, old_dir)
                try:
                    os.replace(tmp, dest)
                except OSError:
                    if old_dir is not None:
                        os.replace(old_dir, dest)
                    raise
                if old_dir is not None:
                    shutil.rmtree(old_dir, ignore_errors=True)
            finally:
                if tmp.exists():
                    shutil.rmtree(tmp, ignore_errors=True)
            self.invalidate()
            new = self.get(pack.kind, pack.id)
            if new is None:  # re-validation of what was just written failed: never leave it half-used
                raise PackError([f"the stored pack did not re-validate: {self.problems}"])
            return new, "replaced" if old is not None else "installed"

    def remove(self, kind: str, pack_id: str) -> bool:
        with self._lock:
            if self.get(kind, pack_id) is None:
                return False
            # Rename first (one step: the pack is gone or still whole), then delete what was moved.
            trash = self.root / f".removed-{uuid.uuid4().hex}"
            os.replace(self.folder(kind, pack_id), trash)
            shutil.rmtree(trash, ignore_errors=True)
            self.invalidate()
            return True

    # --- shapes the robot library serves (robots/__init__.py) -------------------------------

    def robot_entries(self) -> dict[str, dict[str, Any]]:
        return {i: robot_entry(p) for i, p in self.entries("robot").items()}

    def torch_entries(self) -> dict[str, dict[str, Any]]:
        return {i: torch_entry(p) for i, p in self.entries("torch").items()}

    def cell_entries(self) -> dict[str, dict[str, Any]]:
        return {i: cell_entry(p) for i, p in self.entries("cell").items()}


def _pack_info(p: InstalledPack) -> dict[str, Any]:
    m = p.manifest
    return {"format_version": m["format_version"], "created": m["created"], "created_by": m["created_by"],
            "installed_on": p.installed_on, "file_name": p.file_name, "sha256": p.sha256}


def robot_entry(p: InstalledPack) -> dict[str, Any]:
    """A robot pack in catalog.json's entry shape (docs/API.md RobotEntry)."""
    m, d = p.manifest, p.manifest["robot"]
    return {
        "id": m["id"],
        "name": m["name"],
        "family": d.get("family", "Custom"),
        "official": False,
        "custom": True,
        "arc": bool(d.get("arc", False)),
        "reach_mm": d.get("reach_mm"),
        "dims_mm": {k: float(d["dims_mm"][k]) for k in ROBOT_DIM_KEYS},
        "joint_limits_deg": [[float(a), float(b)] for a, b in d["joint_limits_deg"]],
        "max_speed_deg_s": [float(x) for x in d["max_speed_deg_s"]] if d.get("max_speed_deg_s") else None,
        "home_joints": [float(x) for x in d["home_joints"]] if d.get("home_joints") else None,
        "link_radius_mm": {k: float(v) for k, v in (d.get("link_radius_mm") or {}).items()},
        "meshes": d.get("meshes"),
        "source": m["source"],
        "source_url": None,
        "validation": p.validation,
        "notes": list(m.get("notes", [])),
        "urdf": d.get("urdf"),
        "pack": _pack_info(p),
    }


def _kuka_to_internal_frame(f: dict[str, float]) -> dict[str, float]:
    """A KUKA $FLANGE-convention frame in Soo's internal flange frame (X out of the flange)."""
    m = KUKA_FLANGE_IN_INTERNAL
    pos = m @ np.array([f["x"], f["y"], f["z"]], dtype=float)
    a, b, c = matrix_to_abc(tuple(map(tuple, m @ np.array(abc_to_matrix(f["a"], f["b"], f["c"])))))
    return {k: round(float(v), 6) + 0.0 for k, v in zip(_FRAME_KEYS, (*pos, a, b, c))}


def torch_entry(p: InstalledPack) -> dict[str, Any]:
    """A torch pack in torches.json's entry shape: tcp_kuka / capsules_kuka as in the pack (what
    [tool] takes), tcp_nominal / capsules in the internal flange frame (what the mesh is in)."""
    m, d = p.manifest, p.manifest["torch"]
    caps = d.get("capsules", [])
    to_int = lambda v: [round(float(x), 6) + 0.0 for x in KUKA_FLANGE_IN_INTERNAL @ np.array(v, dtype=float)]  # noqa: E731
    return {
        "id": m["id"],
        "name": m["name"],
        "status": "IMPORTED PACK - NOT A MEASURED TCP",
        "source": m["source"],
        "frame": "flange",
        "tcp_kuka": dict(d["tcp"]),
        "capsules_kuka": caps,
        "tcp_nominal": _kuka_to_internal_frame(d["tcp"]),
        "torch_axis": d["torch_axis"],
        "capsules": [{**c, "a": to_int(c["a"]), "b": to_int(c["b"])} for c in caps],
        "capsule_method": d.get("capsule_method"),
        "tcp_method": d.get("tcp_method"),
        "mount": d.get("mount"),
        "meshes": d.get("meshes"),
        "notes": list(m.get("notes", [])),
        "official": False,
        "custom": True,
        "pack": _pack_info(p),
    }


def cell_entry(p: InstalledPack) -> dict[str, Any]:
    m, d = p.manifest, p.manifest["cell"]
    return {
        "id": m["id"],
        "name": m["name"],
        "source": m["source"],
        "boxes": d["boxes"],
        "boxes_method": d.get("boxes_method"),
        "mesh": d.get("mesh"),
        "notes": list(m.get("notes", [])),
        "custom": True,
        "pack": _pack_info(p),
    }


# --- cell diff -----------------------------------------------------------------------------------


def cell_diff(current: list[dict[str, Any]] | None, incoming: list[dict[str, Any]]) -> dict[str, Any]:
    """What applying `incoming` boxes would do to the current [cell] boxes, matched by name
    (repeated names in order). Numbers in ROBROOT mm."""

    def box(b: dict) -> dict[str, Any]:
        return {"name": b["name"], "min": [float(v) for v in b["min"]], "max": [float(v) for v in b["max"]]}

    pool: dict[str, list[dict]] = {}
    for b in current or []:
        pool.setdefault(b["name"], []).append(box(b))
    added, changed, unchanged = [], [], []
    for b in map(box, incoming):
        olds = pool.get(b["name"])
        if not olds:
            added.append(b)
            continue
        old = olds.pop(0)
        if old["min"] == b["min"] and old["max"] == b["max"]:
            unchanged.append(b)
        else:
            changed.append({"name": b["name"], "from": {"min": old["min"], "max": old["max"]},
                            "to": {"min": b["min"], "max": b["max"]}})
    removed = [b for olds in pool.values() for b in olds]
    return {"added": added, "removed": removed, "changed": changed, "unchanged": unchanged}
