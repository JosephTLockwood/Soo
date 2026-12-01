"""The optional Rust kernel (rust/arc3d_kernel): the posture planner's hot loops, same results.

Soo works without it: robot.py and planner.py are the reference implementation and run as they
are when the module `arc3d_kernel` is not installed (pip install -e . needs no Rust), has another
API version, was built from other source than this checkout's rust/arc3d_kernel (a stale build),
or ARC3D_NO_KERNEL is set to anything but "" or "0". REASON says which. With it:

- robot.RobotScene.collide / built_hits (a posture against the [cell] and the part as built) run
  in Rust, posture by posture, in the scenes of the posture search: forward kinematics, the links
  and the torch as capsules, the box test, the bead grid queries. The bead grids themselves are
  still built by robot.BeadGrid. The robot check after planning (check_path, its regrips) and the
  moves to HOME always run the numpy reference, so whatever the kernel decides is tested again.
- the dynamic programme of planner._Planner._solve runs in Rust (chain_dp; planner.chain_dp_numpy
  is the reference, with the same arguments).

What is the same and what is not (docs/ARCHITECTURE.md, "The Rust kernel"): given the same
numbers, the box test, the bead queries and the dynamic programme return the same bits as numpy
(only + - * / sqrt in the same order). The forward kinematics and the capsule ends differ from
numpy's by rounding (7e-13 mm at most, measured: numpy multiplies matrices in OpenBLAS, whose
order of operations depends on the CPU; the kernel has one order and its own sin/cos, so its
result does not depend on the computer). Non-finite input is refused (ValueError), never read as
"no collision". tests/test_kernel.py holds these statements; tools/corpus/compare_kernel.py
compares whole programs.

Which implementation planned a program is in its robot view ("implementation") and its report.
"""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
from typing import Any

import numpy as np

from . import progress

API_VERSION = 2  # of arc3d_kernel this file is written for
# The kernel's source in a checkout (absent in an installed or frozen app: then the module is
# trusted as built, and packaging/arc3d.spec checked it against the source when it built the app).
SOURCE_DIR = Path(__file__).resolve().parents[2] / "rust" / "arc3d_kernel"
# Postures per call of the kernel's posture test, with a cancel check between calls (progress.py):
# the batch the reference tests between two checks is 256 to 4096 samples (AS_BUILT_CHUNK). On the
# vase lying on its side a call takes 9 ms at the 99th percentile and 1.2 s at most, the call that
# first needs a bead grid and has it built in Python (measured 2026-12-01).
COLLIDE_BATCH = 2048


class KernelError(RuntimeError):
    """The Rust kernel failed (a panic in it): an ordinary error, which the analysis turns into an
    INTERNAL diagnostic. A Rust panic arrives as pyo3's PanicException, a BaseException that
    `except Exception` would let through."""


def source_hash(root: Path = SOURCE_DIR) -> str | None:
    """The hash rust/arc3d_kernel/build.rs compiles into the module (SOURCE_HASH), of the source
    under root now; None where there is no such source."""
    head = ["Cargo.toml", "Cargo.lock", "build.rs", "pyproject.toml"]
    if not all((root / f).is_file() for f in head) or not (root / "src").is_dir():
        return None
    files = head + [f"src/{p.name}" for p in sorted((root / "src").glob("*.rs"), key=lambda p: p.name.encode())]
    h = hashlib.sha256()
    for f in files:
        h.update(f.encode() + b"\0" + (root / f).read_bytes().replace(b"\r\n", b"\n") + b"\0")
    return h.hexdigest()


def check_module(mod: Any, source: str | None) -> str:
    """'' when this arc3d_kernel module may be used with this Soo; else why not."""
    version = getattr(mod, "API_VERSION", None)
    if version != API_VERSION:
        return f"arc3d_kernel has API version {version}, this Soo needs {API_VERSION}: rebuild it (pip install ./rust/arc3d_kernel)"
    built = getattr(mod, "SOURCE_HASH", None)
    if source is not None and built != source:
        return (f"arc3d_kernel was built from other source ({str(built)[:12]}) than rust/arc3d_kernel holds now "
                f"({source[:12]}): rebuild it (pip install ./rust/arc3d_kernel)")
    return ""


def _load() -> tuple[Any, str, bool]:
    if os.environ.get("ARC3D_NO_KERNEL", "") not in ("", "0"):
        return None, "ARC3D_NO_KERNEL is set", False
    try:
        import arc3d_kernel as mod  # type: ignore[import-not-found]
    except ImportError as exc:
        return None, f"arc3d_kernel is not installed ({exc})", False
    source = source_hash()
    why = check_module(mod, source)
    return (None, why, False) if why else (mod, "", source is not None)


_k, REASON, SOURCE_CHECKED = _load()  # REASON: why the kernel is not used ("" when it is)
AVAILABLE = _k is not None
# Read where a scene is built and where a chain is searched; tests switch it to compare the two.
ACTIVE = AVAILABLE


def describe(used: bool | None) -> dict[str, str]:
    """Which implementation planned the postures, for the robot view and the report. used: the
    kernel took part (True), the numpy reference did (False), no posture search ran (None)."""
    if used is None:
        out = {"posture_search": "not run (the robot check alone)"}
    elif used and _k is not None:
        out = {"posture_search": "rust kernel (numpy reference for the robot check)",
               "kernel": f"arc3d_kernel API {API_VERSION}, source {_k.SOURCE_HASH[:12]}"
                         + ("" if SOURCE_CHECKED else " (no source tree here to compare with)")}
    else:
        out = {"posture_search": "numpy"}
    if not AVAILABLE:
        out["kernel_not_used"] = REASON
    return out


def _call(fn, *args):
    """A kernel function, its panics turned into KernelError."""
    try:
        return fn(*args)
    except BaseException as exc:
        if type(exc).__name__ == "PanicException":
            raise KernelError(f"the Rust kernel failed ({exc}); please report it. ARC3D_NO_KERNEL=1 runs Soo without "
                              "it") from exc
        raise


def _f(a, shape=None) -> np.ndarray:
    a = np.ascontiguousarray(a, dtype=np.float64)
    return a if shape is None else a.reshape(shape)


def _i(a) -> np.ndarray:
    return np.ascontiguousarray(a, dtype=np.int64)


def _b(a) -> np.ndarray:
    return np.ascontiguousarray(a, dtype=np.bool_)


def _grid_arrays(g) -> tuple:
    """A robot.BeadGrid as the kernel takes it."""
    return (_f(g.a), _f(g.u), _f(g.v), _f(g.len), _i(g.order), float(g.r), float(g.half_flat), float(g.cell), _i(g.keys), _i(g.seg))


def slot_labels(model, capsules) -> list[str]:
    """The kernel's link slots, named as robot.robot_segments / AsBuilt.link_segments name them."""
    fore = [f"forearm ({c.name})" for c in model.forearm_capsules or ()] or ["forearm"]
    torch = [name for c in capsules or () for name in (f"torch {c.name} rim", f"torch {c.name}")] or ["torch"]
    return ["base", "upper_arm", "wrist"] + fore + torch


class SceneKernel:
    """robot.RobotScene's posture tests in Rust. Holds no reference back to the scene (the Rust
    object is not seen by Python's garbage collector: a cycle through it would never be freed)."""

    def __init__(self, scene) -> None:
        from . import robot as rb

        m, d, built = scene.m, scene.m.dims, scene.built
        rot, off = rb._frame_matrix(scene.to_work)
        self.labels = slot_labels(m, scene.capsules)
        self.box_names = [b.name for b in scene.boxes]
        self.built = built

        def grids(limit: float):  # built lazily, as the reference does: most links never come near the part
            coarse = built.coarse_for(limit)
            return (None if coarse is None else _grid_arrays(coarse)), _grid_arrays(built.grid_for(limit))

        self.scene = _k.Scene(
            dims=[d.d1, d.a1, d.a2, d.a3, d.d4, d.d6],
            joint_sign=rb.JOINT_SIGN.tolist(),
            tool_off=np.asarray(scene.tool_off, dtype=float).tolist(),
            link_radius=[float(m.link_radius_mm.get(k, 0.0)) for k in ("base", "upper_arm", "wrist", "forearm", "torch")],
            forearm_capsules=[(list(c.a), list(c.b), float(c.radius)) for c in m.forearm_capsules or ()],
            torch_capsules=[(list(map(float, c.a)), list(map(float, c.b)), float(c.radius)) for c in scene.capsules or ()],
            margin=float(m.collision_margin_mm),
            cell_tip_mm=rb.TORCH_TIP_EXCLUDED_MM,
            built_tip_mm=rb.AS_BUILT_TORCH_TIP_MM,
            box_iters=rb.BOX_SEARCH_ITERS,
            rim_chords=rb.NOZZLE_RIM_CHORDS,
            boxes=[(list(map(float, b.min_xyz)), list(map(float, b.max_xyz))) for b in scene.boxes],
            work_rot=rot.tolist(),
            work_off=off.tolist(),
            clearance=float(built.proc.clearance_mm) if built is not None else 0.0,
            step_mm=rb.AS_BUILT_STEP_MM,
            step_per_radius=rb.AS_BUILT_STEP_PER_RADIUS,
            top_before=built.top_before.tolist() if built is not None else None,
            grid_fn=grids if built is not None else None,
        )

    def _why(self, hit, slot, box, gap, order) -> np.ndarray:
        why = np.full(len(hit), "", dtype=object)
        for i in np.flatnonzero(hit):
            link = self.labels[int(slot[i])]
            if box[i] >= 0:
                why[i] = f"collision: {link} vs {self.box_names[int(box[i])]}"
            else:
                why[i] = f"as-built collision: {link} comes within {gap[i]:.1f} mm of {self.built.move_text(int(order[i]))}"
        return why

    def collide(self, q, move_of, cell: bool = True, built: bool = True) -> tuple[np.ndarray, np.ndarray]:
        """RobotScene.collide (cell and built) or RobotScene.built_hits (cell=False), in batches of
        COLLIDE_BATCH postures with a cancel check before each (postures do not depend on each
        other: the batches give what one call would)."""
        q, move_of = _f(q, (-1, 6)), _i(move_of)
        if len(q) != len(move_of):
            raise ValueError(f"{len(q)} postures and {len(move_of)} program positions")
        outs = []
        for a in range(0, len(q), COLLIDE_BATCH) if len(q) else [0]:
            progress.checkpoint()
            outs.append(_call(self.scene.collide, q[a:a + COLLIDE_BATCH], move_of[a:a + COLLIDE_BATCH], cell, built))
        out = [np.concatenate(col) for col in zip(*outs)]
        return out[0], self._why(*out)


def scene(robot_scene) -> SceneKernel | None:
    """The kernel for a robot.RobotScene, or None where the reference runs."""
    return SceneKernel(robot_scene) if ACTIVE else None


def chain_dp(s_bounds, s_q, s_cl, s_hard, s_sec, prim0, sec0, sizes, turns, length, in_bead, vmax, lo, hi, tables, consts):
    """planner.chain_dp_numpy in Rust, the same arguments and the same result to the bit. Non-finite
    numbers are refused (ValueError)."""
    count = np.array([t.size for t in turns[1:]], dtype=np.int64)
    turn_off = np.zeros(len(turns), dtype=np.int64)
    turn_off[1:] = np.cumsum(count) - count
    flat = np.concatenate([_f(t).ravel() for t in turns[1:]]) if len(turns) > 1 else np.zeros(0)
    tabs = {int(k): (_b(f), _f(d), _f(lw), _f(ab)) for k, (f, d, lw, ab) in tables.items()}
    return _call(_k.chain_dp, _i(s_bounds), _f(s_q), _i(s_cl), _b(s_hard), _f(s_sec), _f(prim0), _f(sec0), _i(sizes), flat,
                 turn_off, _f(length), _b(in_bead), _f(vmax), _f(lo), _f(hi), tabs, [float(c) for c in consts])
