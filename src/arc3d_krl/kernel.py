"""The optional Rust kernel (rust/arc3d_kernel): the posture planner's hot loops, same results.

Soo works without it: robot.py and planner.py are the reference implementation and run as they
are when the module `arc3d_kernel` is not installed (pip install -e . needs no Rust), has another
API version, or ARC3D_NO_KERNEL is set to anything but "" or "0". With it:

- robot.RobotScene.collide / built_hits (a posture against the [cell] and the part as built) run
  in Rust, posture by posture: forward kinematics, the links and the torch as capsules, the box
  test, the bead grid queries. The bead grids themselves are still built by robot.BeadGrid.
- the dynamic programme of planner._Planner._solve runs in Rust (chain_dp).

What is the same and what is not (docs/ARCHITECTURE.md, "The Rust kernel"): given the same
numbers, the box test, the bead queries and the dynamic programme return the same bits as numpy
(only + - * / sqrt in the same order). The forward kinematics and the capsule ends differ from
numpy's by rounding (7e-13 mm at most, measured: numpy multiplies matrices in OpenBLAS, whose
order of operations depends on the CPU; the kernel has one order and its own sin/cos, so its
result does not depend on the computer). tests/test_kernel.py holds both statements; tools/corpus/time_gcode.py
compares whole programs.
"""

from __future__ import annotations

import os
from typing import Any

import numpy as np

API_VERSION = 1  # of arc3d_kernel this file is written for

_k: Any = None
REASON = ""  # why the kernel is not used
if os.environ.get("ARC3D_NO_KERNEL", "") not in ("", "0"):
    REASON = "ARC3D_NO_KERNEL is set"
else:
    try:
        import arc3d_kernel as _k  # type: ignore[import-not-found,no-redef]
    except ImportError as exc:
        REASON = f"arc3d_kernel is not installed ({exc})"
    else:
        if getattr(_k, "API_VERSION", None) != API_VERSION:
            REASON = f"arc3d_kernel has API version {getattr(_k, 'API_VERSION', None)}, this Soo needs {API_VERSION}"
            _k = None

AVAILABLE = _k is not None
# Read where a scene is built and where a chain is searched; tests switch it to compare the two.
ACTIVE = AVAILABLE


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
            box_iters=40,  # robot.segment_box_within's default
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
        """RobotScene.collide (cell and built) or RobotScene.built_hits (cell=False)."""
        out = self.scene.collide(_f(q, (-1, 6)), _i(move_of), cell, built)
        return out[0], self._why(*out)


def scene(robot_scene) -> SceneKernel | None:
    """The kernel for a robot.RobotScene, or None where the reference runs."""
    return SceneKernel(robot_scene) if ACTIVE else None


def chain_dp(s_bounds, s_q, s_cl, s_hard, s_sec, prim0, sec0, sizes, turns, length, in_bead, vmax, lo, hi, tables, consts):
    """planner._solve's dynamic programme. turns: per column k >= 1 the torch turn (deg) between the
    candidates of columns k - 1 and k, [sizes[k-1], sizes[k]] (entry 0 is not used). Returns (state
    per column, edge_bad, weld_turn, prim, sec)."""
    count = np.array([t.size for t in turns[1:]], dtype=np.int64)
    turn_off = np.zeros(len(turns), dtype=np.int64)
    turn_off[1:] = np.cumsum(count) - count
    flat = np.concatenate([_f(t).ravel() for t in turns[1:]]) if len(turns) > 1 else np.zeros(0)
    tabs = {int(k): (_b(f), _f(d), _f(lw), _f(ab)) for k, (f, d, lw, ab) in tables.items()}
    return _k.chain_dp(_i(s_bounds), _f(s_q), _i(s_cl), _b(s_hard), _f(s_sec), _f(prim0), _f(sec0), _i(sizes), flat, turn_off,
                       _f(length), _b(in_bead), _f(vmax), _f(lo), _f(hi), tabs, [float(c) for c in consts])
