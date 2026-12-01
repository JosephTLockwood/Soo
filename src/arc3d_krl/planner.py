"""Choose the arm's posture along the path: the turn about the wire and the arm configuration.

A move whose G-code gives a tool axis without a turn (TX TY TZ, no TR: orientation.py) leaves the
rotation of the torch about the wire free. This module chooses it, and with it the arm
configuration and the turns of A4/A6, chain by chain:

- A chain is a stretch of moves the arm does as LINs in one configuration: a bead (or beads that
  touch) with the travel moves that lead to it and away from it. Chains meet in the middle of the
  travel between beads, at its highest point.
- Each chain is searched on its own (dynamic programming over sampled turns x joint
  representations), in each configuration that can do it. Where the posture a chain starts in is
  not the one the chain before ended in, the plan gets a regrip there (plan.Regrip): lift, a joint
  move, lower. So a wrist that has wound up over one bead unwinds before the next, and a bead that
  needs another configuration gets it.
- One motion model: a move between two postures is followed at the points the robot check samples
  (robot.lin_sample_count) with the check's own tests (robot.RobotScene). The search first assumes
  a pair of postures can be joined when their joints are close, then follows the pairs it chose;
  where one fails, every pair of that move is followed and the chain is searched again. The path
  it returns has been followed move by move, so the check after it is a second opinion, not a
  repair step.
- What is worse than what is an order, not a weight: a posture that fails a hard limit, then a
  torch turn over MAX_WELD_TURN_DEG inside a bead, then a regrip, then the cost (wrist near its
  singularity, joints near their limits, joint motion).

A move for which nothing passes stays an error at its G-code line; its least bad posture is still
planned, so the check shows what goes wrong. Nothing is dropped and the tool axis is never bent.
"""

from __future__ import annotations

import hashlib
import itertools
import math
from dataclasses import dataclass, replace
from typing import Any

import numpy as np

from . import kernel, progress
from . import robot as rb
from .config import CellConfig
from .diagnostics import Diagnostic, Severity
from .frames import AXIS_VECTORS, Frame, matrix_to_abc
from .orientation import _PARALLEL, PERP_FOR_TORCH_AXIS, default_turn
from .plan import Chain, Plan, PlannedMove, Regrip
from .toolpath import Toolpath

TURN_STEP_DEG = 15.0
COMFORT_A5_DEG = 30.0  # |A5| below this costs (the check's limits are far lower)
LIMIT_MARGIN_DEG = 10.0  # a joint closer than this to a limit costs
W_A5, W_LIMIT, W_MOTION, W_DEFAULT = 4.0, 2.0, 1.0, 0.25
MAX_WELD_TURN_DEG = 35.0  # the torch may turn this much between two welding moves of a bead, not more
# A LIN turns the tool the shortest way; at 180 deg both ways are equally short and which one the
# controller takes is not defined, so no move is planned to turn the flange this far.
MAX_LIN_TURN_DEG = 175.0
HARD, WARN, REGRIP = 1e6, 1e3, 1.0  # the order of what is worse (exact in a float: counts stay far under 1e3)
SAME_JOINTS_DEG = 1e-6
ARRIVE_DEG = 1.0  # a followed move arrives at the planned posture within this, not a whole turn away
MAX_SEARCHES = 40  # per chain and configuration; each one follows more pairs, so it ends long before
BUILT_SPREAD = 2  # a chosen posture that hits the part: test every candidate this many moves either side too


def _tool_rotations(axes: np.ndarray, turns_deg: np.ndarray, torch_axis: str) -> np.ndarray:
    """orientation.tool_rotation for many (axis, turn) pairs at once: (N,3) unit axes, (N,) turns
    -> (N,3,3) tool frames in the work frame. Same construction, vectorised."""
    a = np.asarray(axes, dtype=float).reshape(-1, 3)
    ref = np.eye(3)[0] - a[:, :1] * a
    use_y = np.linalg.norm(ref, axis=1) <= _PARALLEL
    ref[use_y] = np.eye(3)[1] - a[use_y, 1:2] * a[use_y]
    ref /= np.linalg.norm(ref, axis=1)[:, None]
    t = np.radians(np.asarray(turns_deg, dtype=float))[:, None]
    p_work = ref * np.cos(t) - np.cross(ref, a) * np.sin(t)
    p_work /= np.linalg.norm(p_work, axis=1)[:, None]
    w_work = -a
    w_tool = np.array(AXIS_VECTORS[torch_axis])
    p_tool = np.array(AXIS_VECTORS[PERP_FOR_TORCH_AXIS[torch_axis]])
    q_tool, q_work = np.cross(w_tool, p_tool), np.cross(w_work, p_work)
    return (w_work[:, :, None] * w_tool[None, None, :] + p_work[:, :, None] * p_tool[None, None, :]
            + q_work[:, :, None] * q_tool[None, None, :])


# The last program planned and checked, so the export writes the KRL of the plan the preview
# showed and does not plan it a second time (minutes on a long tilted part).
_last: tuple[tuple, Toolpath, Plan, rb.RobotCheck] | None = None


def _key(text: str, cfg: CellConfig) -> tuple:
    return (hashlib.sha256(text.encode("utf-8", "surrogatepass")).hexdigest(), len(text), cfg.raw_text)


def remember(text: str, cfg: CellConfig, toolpath: Toolpath, planned: Plan, check: rb.RobotCheck) -> None:
    global _last
    _last = (_key(text, cfg), toolpath, planned, check)


def recall(text: str, cfg: CellConfig) -> tuple[Toolpath, Plan, rb.RobotCheck] | None:
    """The toolpath, plan and robot check of this G-code text with this config, if it was the last
    one planned (the plan's moves are that toolpath's, so the three belong together)."""
    last = _last
    if last is not None and last[0] == _key(text, cfg):
        return last[1], last[2], last[3]
    return None


def _free(p: PlannedMove) -> bool:
    return p.move.tool is not None and p.move.tool.turn_deg is None


def plan_and_check(toolpath: Toolpath, planned: Plan, cfg: CellConfig) -> tuple[Plan, rb.RobotCheck]:
    """The plan with the posture chosen along the path, and the robot check of that plan. Without
    a usable [robot] (or without motion) this is exactly robot.check_path. The plan carries the
    joints the check found at the first point (Plan.start_joints)."""
    plan, check = _plan_and_check(toolpath, planned, cfg)
    check.view.setdefault("implementation", kernel.describe(None))  # the search did not run (or was not kept)
    q = check.move_joints
    if q is not None and len(q) and np.isfinite(q[0]).all():
        plan = replace(plan, start_joints=tuple(float(v) for v in q[0]))
    if cfg.home_at_start or cfg.home_at_end:
        home_start, home_end = rb.home_moves(cfg, plan, check)
        plan = replace(plan, home_start=home_start, home_end=home_end)
    return plan, check


def _plan_and_check(toolpath: Toolpath, planned: Plan, cfg: CellConfig) -> tuple[Plan, rb.RobotCheck]:
    free = [i for i, p in enumerate(planned.moves) if _free(p)]
    if not cfg.section("robot").usable or not planned.moves:
        check = rb.check_path(toolpath, planned, cfg)
        if not free:
            return planned, check
        check.diagnostics.append(Diagnostic(
            Severity.INFO, "ROBOT_POSE_NOT_OPTIMISED",
            f"{len(free)} move(s) leave the turn about the wire free (TX TY TZ without TR); with [robot] unknown it "
            "is the one nearest the [orientation], not optimised for the arm"))
        check.view["optimiser"] = {"status": "not_run", "reason": "[robot] is unknown", "free_moves": len(free)}
        return planned, check
    if not free:
        # Every pose is given (all NX output today). In one configuration from the reference
        # posture, as LINs alone, most such programs pass, and then that is the plan: nothing to
        # choose. Only where that fails is the arm's posture planned (configuration per chain,
        # regrips between beads), and kept if it leaves fewer errors.
        check = rb.check_path(toolpath, planned, cfg)
        # ... and only for what another posture can cure: a joint past its limit (wound up) or a
        # point only another configuration reaches. A collision or a point out of reach stays.
        kinds = {i["kind"] for i in check.view["issues"] if i["severity"] == "error"}
        if not kinds & {"joint_limit", "config_change"}:
            return planned, check
        new_plan, new_check = _Planner(toolpath, planned, cfg).run()
        def failing(c: rb.RobotCheck) -> int:  # what the check itself fails, not what the plan then asks for
            return sum(1 for i in c.view["issues"] if i["severity"] == "error")

        return (new_plan, new_check) if failing(new_check) < failing(check) else (planned, check)
    return _Planner(toolpath, planned, cfg).run()


@dataclass
class _End:
    """The posture a chain ends in."""

    branch: int
    cand: int  # global candidate
    q: np.ndarray


@dataclass
class _Solution:
    branch: int
    prim: float
    sec: float
    cand: np.ndarray  # global candidate per column
    q: np.ndarray  # (columns, 6)
    node_bad: np.ndarray  # per column: the chosen posture fails a hard limit
    edge_bad: np.ndarray  # per column: the move into it cannot be followed as planned
    weld_turn: np.ndarray  # per column: torch turn into it, where over MAX_WELD_TURN_DEG inside a bead (else 0)
    why: list[str]  # per column: what most candidates fail for (where node_bad)
    searches: int

    @property
    def key(self) -> tuple[float, float]:
        return (self.prim, self.sec)


def chain_dp_numpy(s_bounds, s_q, s_cl, s_hard, s_sec, prim0, sec0, sizes, turns, length, in_bead, vmax, lo, hi, tables,
                   consts) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, float]:
    """The dynamic programme of _Planner._solve: the cheapest sequence of states along the columns
    (moves) of a chain, cost compared as (prim, sec). The reference implementation; kernel.chain_dp
    is the same in Rust, with the same arguments, and must give the same result to the bit
    (tests/test_kernel.py).

    s_bounds: first state of each column and one past the last; s_q (states, 6) joints; s_cl the
    candidate of each state, counted within its column; s_hard, s_sec per state; prim0, sec0 the
    first column's costs; sizes candidates per column; turns[k] (k >= 1) the torch turn (deg)
    between the candidates of columns k - 1 and k; length, in_bead per column; vmax, lo, hi per
    joint; tables {column: (fine, delta, below, above)} of followed pairs; consts (HARD, WARN,
    MAX_LIN_TURN_DEG, MAX_WELD_TURN_DEG, ARRIVE_DEG, SAMPLE_MM, JOINT_FLIP_DEG, torch turn per
    sample, W_MOTION). Returns (state per column, edge_bad, weld_turn, prim, sec)."""
    hard, warn, max_lin, max_weld, arrive, sample_mm, flip, ori_step, w_motion = consts
    assert sample_mm == rb.SAMPLE_MM  # lin_sample_count's own
    n_cols = len(sizes)
    back: list[np.ndarray] = [np.zeros(0, dtype=int)] * n_cols
    bad_in: list[np.ndarray] = [np.zeros(0, dtype=bool)] * n_cols
    turn_in: list[np.ndarray] = [np.zeros(0)] * n_cols
    prim, sec = np.asarray(prim0, dtype=float), np.asarray(sec0, dtype=float)
    for k in range(1, n_cols):
        p0, p1, b0, b1 = s_bounds[k - 1], s_bounds[k], s_bounds[k], s_bounds[k + 1]
        qa, qb = s_q[p0:p1], s_q[b0:b1]
        ca, cb = s_cl[p0:p1], s_cl[b0:b1]
        dq = np.abs(qb[None, :, :] - qa[:, None, :])
        big = dq.max(axis=2)
        turn = turns[k][ca][:, cb]
        samples = rb.lin_sample_count(length[k], turn, ori_step)
        e_hard = (big > 180.0) | (big / samples > flip) | (turn > max_lin)
        if k in tables:
            fine, delta, below, above = tables[k]
            ia, ib = ca[:, None], cb[None, :]
            qa_, qb_ = qa[:, None, :], qb[None, :, :]
            joined = (fine[ia, ib] & (np.abs(qb_ - qa_ - delta[ia, ib]).max(axis=-1) < arrive)
                      & np.all((qa_ + below[ia, ib] >= lo) & (qa_ + above[ia, ib] <= hi), axis=-1))
            e_hard |= ~joined
        weld = in_bead[k] & (turn > max_weld)
        e_prim = hard * e_hard + warn * weld
        e_sec = w_motion * (dq / vmax).sum(axis=2)
        tp = prim[:, None] + e_prim
        best = tp.min(axis=0)
        ts = np.where(tp == best, sec[:, None] + e_sec, np.inf)
        arg = np.argmin(ts, axis=0)
        cur = np.arange(b1 - b0)
        back[k], bad_in[k], turn_in[k] = arg, e_hard[arg, cur], np.where(weld[arg, cur], turn[arg, cur], 0.0)
        prim = best + hard * s_hard[b0:b1]
        sec = ts[arg, cur] + s_sec[b0:b1]
    order = np.lexsort((sec, prim))
    last = int(order[0])
    path = np.zeros(n_cols, dtype=np.int64)
    edge_bad = np.zeros(n_cols, dtype=bool)
    weld_turn = np.zeros(n_cols)
    prim_total, sec_total = float(prim[last]), float(sec[last])
    for k in range(n_cols - 1, -1, -1):
        path[k] = s_bounds[k] + last
        if k:
            edge_bad[k], weld_turn[k] = bad_in[k][last], turn_in[k][last]
            last = int(back[k][last])
    return path, edge_bad, weld_turn, prim_total, sec_total


class _Planner:
    def __init__(self, toolpath: Toolpath, planned: Plan, cfg: CellConfig):
        self.tp, self.plan, self.cfg = toolpath, planned, cfg
        self.moves = [p.move for p in planned.moves]
        self.scene = rb.RobotScene(cfg, self.moves)
        self.m = self.scene.m
        self.limits = self.scene.limits
        self.torch_axis = cfg.torch_axis()
        self.work = cfg.frame("work_frame")
        self.ref = rb.reference_joints(self.m)
        self.lengths = np.linalg.norm(self.scene.ends_work - self.scene.starts_work, axis=1)
        self.vmax = np.array(self.m.max_speed_deg_s) if self.m.max_speed_deg_s is not None else np.full(6, 300.0)
        dep = np.array([m.deposit for m in self.moves])
        bead = np.array([m.bead if m.bead is not None else -1 for m in self.moves])
        # move i continues the bead of move i - 1: the torch turn between them is a weld turn
        self.in_bead = np.r_[False, dep[1:] & dep[:-1] & (bead[1:] == bead[:-1])]
        self.dep = dep
        offsets = np.array(list(itertools.product((-1, 0, 1), repeat=len(rb._UNWRAP))))
        self.offsets = offsets
        self.base_combo = int(np.flatnonzero((offsets == 0).all(axis=1))[0])

    # --- candidates: the turns a move may use ------------------------------------------------
    def _candidates(self) -> None:
        orient = self.cfg.orientation()
        turns = np.arange(0.0, 360.0, TURN_STEP_DEG)
        move_of, turn, rots, default = [], [], [], []
        need_row, need_axis, need_turn = [], [], []
        for i, p in enumerate(self.plan.moves):
            tool = p.move.tool
            if tool is None:
                options = [(None, np.array(orient.rotation), True)]
            elif tool.turn_deg is not None:
                options = [(tool.turn_deg, None, True)]
            else:
                # the grid starts at the configured turn, so that turn itself is a candidate
                pref = default_turn(tool.axis, orient.rotation, self.torch_axis)
                options = [(float((pref + t) % 360.0), None, t == 0.0) for t in turns]
            for t, r, is_default in options:
                if r is None:
                    need_row.append(len(rots))
                    need_axis.append(tool.axis)  # type: ignore[union-attr]
                    need_turn.append(t)
                move_of.append(i)
                turn.append(t)
                rots.append(r)
                default.append(is_default)
        self.c_move = np.array(move_of)
        self.c_turn = np.array([np.nan if t is None else t for t in turn])
        self.c_default = np.array(default)
        tool_work = np.empty((len(rots), 3, 3))
        fixed = [k for k, r in enumerate(rots) if r is not None]
        if fixed:
            tool_work[fixed] = np.array([rots[k] for k in fixed])
        if need_row:
            tool_work[need_row] = _tool_rotations(np.array(need_axis), np.array(need_turn), self.torch_axis)
        sc = self.scene
        self.c_pose_rot = sc.work_rot @ tool_work  # tool frame in BASE
        self.c_flange_rot = sc.flange_rot(self.c_pose_rot)
        tcp = sc.ends_work[self.c_move] @ sc.rot_ww.T + sc.off_ww
        self.c_flange = tcp - self.c_flange_rot @ sc.tool_off
        self.c_bounds = np.searchsorted(self.c_move, np.arange(len(self.moves) + 1))

    def _junctions(self) -> list[int]:
        """Where chains meet: in every run of travel moves between two beads, the end of its highest
        move (the first of them), where the torch is furthest from the part."""
        dep = self.dep
        out = []
        n = len(dep)
        i = 0
        seen_bead = False
        while i < n:
            if dep[i]:
                seen_bead = True
                i += 1
                continue
            j = i
            while j < n and not dep[j]:
                j += 1
            if seen_bead and j < n:  # a run i..j-1 between two beads
                z = self.scene.ends_work[i:j, 2]
                out.append(i + int(np.argmax(z)))
            i = j
        return out

    # --- one chain in one configuration ------------------------------------------------------
    def _inside_some_turn(self, q: np.ndarray) -> np.ndarray:
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        ok = np.ones(len(q), dtype=bool)
        for j in range(6):
            if j in rb._UNWRAP:
                ok &= np.any([(q[:, j] + k * 360.0 >= lo[j]) & (q[:, j] + k * 360.0 <= hi[j]) for k in (-1, 0, 1)], axis=0)
            else:
                ok &= (q[:, j] >= lo[j]) & (q[:, j] <= hi[j])
        return ok

    def _coverage(self, cols: np.ndarray, only: int | None = None) -> np.ndarray:
        """Per configuration: how many of these moves have a candidate that is reachable, off the
        wrist singularity and inside the joint limits. only: just that configuration (the others 0)."""
        cidx = np.concatenate([np.arange(self.c_bounds[i], self.c_bounds[i + 1]) for i in cols])
        col = np.repeat(np.arange(len(cols)), [self.c_bounds[i + 1] - self.c_bounds[i] for i in cols])
        out = np.zeros(len(rb.BRANCHES), dtype=int)
        for b in range(len(rb.BRANCHES)) if only is None else (only,):
            q, reach = rb.inverse(self.m.dims, self.c_flange_rot[cidx], self.c_flange[cidx], b)
            ok = reach & (np.abs(q[:, 4]) >= self.m.wrist_singularity_deg) & self._inside_some_turn(q)
            out[b] = np.unique(col[ok]).size
        return out

    def _solve(self, cols: np.ndarray, has_start: bool, branch: int, prev: _End | None) -> _Solution:
        """The cheapest sequence of postures for the moves `cols` in one configuration. With
        has_start the first column is the junction move the chain before ended on: its posture is
        where this chain starts (no move leads into it here), and one that differs from `prev`
        costs a regrip."""
        sc, m = self.scene, self.m
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        sizes = np.array([self.c_bounds[i + 1] - self.c_bounds[i] for i in cols])
        cidx = np.concatenate([np.arange(self.c_bounds[i], self.c_bounds[i + 1]) for i in cols])  # global candidates
        c_col = np.repeat(np.arange(len(cols)), sizes)
        c_lo = np.cumsum(sizes) - sizes  # first local candidate of each column
        c_mv = cols[c_col]
        c_rot = self.c_flange_rot[cidx]
        q, reach = rb.inverse(m.dims, c_rot, self.c_flange[cidx], branch)
        ok = reach & (np.abs(q[:, 4]) >= m.wrist_singularity_deg)
        why = np.full(len(cidx), "", dtype=object)
        why[~reach] = "out of reach"
        why[reach & ~ok] = f"wrist singularity (|A5| < {m.wrist_singularity_deg:g} deg)"
        inside = self._inside_some_turn(q)
        why[ok & ~inside] = "joint limit"
        ok &= inside
        idx = np.flatnonzero(ok)
        if idx.size and sc.boxes:
            hit, what = sc.collide(q[idx], c_mv[idx], built=False)
            why[idx[hit]] = what[hit]
            ok[idx[hit]] = False
        built_tested = np.zeros(len(cidx), dtype=bool) if sc.built is not None else np.ones(len(cidx), dtype=bool)

        def test_built(cands: np.ndarray) -> np.ndarray:
            cands = np.unique(cands)
            cands = cands[~built_tested[cands]]
            built_tested[cands] = True
            todo = cands[ok[cands]]
            if not todo.size:
                return todo
            hit, what = sc.built_hits(q[todo], c_mv[todo])
            bad = np.flatnonzero(hit)
            why[todo[bad]] = what[bad]
            ok[todo[bad]] = False
            return todo[bad]

        # states: each candidate in every A1/A2/A4/A6 representation inside the limits
        unwrap = rb._UNWRAP
        other = [j for j in range(6) if j not in unwrap]
        in_other = np.all((q[:, other] >= lo[other]) & (q[:, other] <= hi[other]), axis=1)
        mask = np.ones((len(q), 1), dtype=bool)
        turns = 360.0 * np.array([-1, 0, 1])
        for j in unwrap:
            v = q[:, j, None] + turns
            mask = (mask[:, :, None] & ((v >= lo[j]) & (v <= hi[j]))[:, None, :]).reshape(len(q), -1)
        mask &= in_other[:, None]
        mask[:, self.base_combo] = True
        s_c, combo = np.nonzero(mask)  # ordered by candidate, so by column
        s_q = q[s_c].copy()
        s_q[:, unwrap] += 360.0 * self.offsets[combo]
        s_inside = np.all((s_q >= lo) & (s_q <= hi), axis=1)
        s_bounds = np.searchsorted(c_col[s_c], np.arange(len(cols) + 1))
        a5 = np.abs(s_q[:, 4])
        margin = np.minimum(s_q - lo, hi - s_q)
        s_sec = (W_A5 * (np.maximum(0.0, COMFORT_A5_DEG - a5) / COMFORT_A5_DEG) ** 2
                 + W_LIMIT * ((np.maximum(0.0, LIMIT_MARGIN_DEG - margin) / LIMIT_MARGIN_DEG) ** 2).sum(axis=1)
                 + np.where(self.c_default[cidx[s_c]], 0.0, W_DEFAULT))
        # moves are short and many: a posture's cost counts per mm of the move that ends in it
        s_sec *= np.maximum(self.lengths[c_mv[s_c]], 1.0) / rb.SAMPLE_MM

        tables: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}  # column -> every pair of its move, followed
        followed: set[tuple[int, int, int]] = set()  # (column, state before, state) pairs followed and fine

        def follow_pairs(k: np.ndarray, ca: np.ndarray, cb: np.ndarray):
            """Follow the moves of columns k from candidate ca to cb (local, in their base
            representation). Per pair: fine apart from the joint limits, the joint change to the end,
            and how far below / above the start each joint goes on the way."""
            mv = cols[k]
            ra, rb_ = c_rot[ca], c_rot[cb]
            n = rb.lin_sample_count(self.lengths[mv], rb.rotation_angle_deg(ra, rb_), sc.ori_step_deg)
            e, _, r, fl = sc.lin_points(sc.starts_work[mv], sc.ends_work[mv], ra, rb_, n)
            qs, rch = sc.follow(e, r, fl, q[ca], branch)
            first = np.cumsum(n) - n
            prev_q = np.vstack([qs[:1], qs[:-1]])
            prev_q[first] = q[ca]
            fault = ~rch | (np.abs(qs[:, 4]) < m.wrist_singularity_deg) | (np.abs(qs - prev_q).max(axis=1) > rb.JOINT_FLIP_DEG)
            end = np.cumsum(n) - 1
            interior = np.ones(len(e), dtype=bool)
            interior[end] = False  # the end is the posture itself, tested as one
            # a pair that already fails somewhere needs no collision test anywhere
            pair_ok = np.add.reduceat(fault.astype(int), first) == 0
            todo = np.flatnonzero(interior & pair_ok[e])
            if todo.size:
                hit, _ = sc.collide(qs[todo], mv[e[todo]])
                fault[todo[hit]] = True
            fine = np.add.reduceat(fault.astype(int), first) == 0
            rel = qs - q[ca][e]
            return fine, rel[end], np.minimum(np.minimum.reduceat(rel, first), 0.0), np.maximum(np.maximum.reduceat(rel, first), 0.0)

        def joined(fine, delta, below, above, qa, qb) -> np.ndarray:
            """Whether states qa -> qb are joined by a followed pair: it arrives at qb, and stays
            inside the joint limits on the way."""
            arrive = np.abs(qb - qa - delta).max(axis=-1) < ARRIVE_DEG
            within = np.all((qa + below >= lo) & (qa + above <= hi), axis=-1)
            return fine & arrive & within

        first_col = 0
        start_prim = np.zeros(s_bounds[1] - s_bounds[0])
        if has_start and prev is not None:
            s0 = np.arange(s_bounds[0], s_bounds[1])
            same = ((branch == prev.branch) & (cidx[s_c[s0]] == prev.cand)
                    & (np.abs(s_q[s0] - prev.q).max(axis=1) < SAME_JOINTS_DEG))
            start_prim = np.where(same, 0.0, REGRIP)

        n_cols = len(cols)
        path = np.zeros(n_cols, dtype=int)
        edge_bad = np.zeros(n_cols, dtype=bool)
        weld_turn = np.zeros(n_cols)
        prim_total = sec_total = 0.0
        searches = 0

        def turn_between(k: int) -> np.ndarray:
            """Torch turn (deg) between every candidate of column k - 1 and every one of column k."""
            return np.degrees(np.arccos(np.clip(
                (np.einsum("pij,cij->pc", c_rot[c_lo[k - 1]:c_lo[k - 1] + sizes[k - 1]], c_rot[c_lo[k]:c_lo[k] + sizes[k]]) - 1.0) / 2.0,
                -1.0, 1.0)))

        # what the dynamic programme reads and no search changes
        dp_turns = [np.zeros(0)] + [turn_between(k) for k in range(1, n_cols)]
        dp_cl = s_c - c_lo[c_col[s_c]]
        dp_consts = (HARD, WARN, MAX_LIN_TURN_DEG, MAX_WELD_TURN_DEG, ARRIVE_DEG, rb.SAMPLE_MM, rb.JOINT_FLIP_DEG,
                     sc.ori_step_deg, W_MOTION)
        # the numpy loop (chain_dp_numpy, the reference) or the same in Rust: the same result to the bit
        dp = kernel.chain_dp if kernel.ACTIVE else chain_dp_numpy
        while True:
            searches += 1
            progress.checkpoint()
            s_hard = ~(ok[s_c] & s_inside)
            # --- dynamic programming, cheapest (prim, sec) ---
            a0, a1 = s_bounds[first_col], s_bounds[first_col + 1]
            prim = HARD * s_hard[a0:a1] + start_prim
            sec = s_sec[a0:a1].copy() if not has_start else np.zeros(a1 - a0)
            if prev is None:  # the program's first posture: near the reference posture (HOME), as the arm comes from there
                sec = sec + W_MOTION * (np.abs(s_q[a0:a1] - self.ref) / self.vmax).sum(axis=1)
            path[:], edge_bad[:], weld_turn[:], prim_total, sec_total = dp(
                s_bounds, s_q, dp_cl, s_hard, s_sec, prim, sec, sizes, dp_turns, self.lengths[cols], self.in_bead[cols],
                self.vmax, lo, hi, tables, dp_consts)
            if searches >= MAX_SEARCHES:
                break
            # --- test what the search chose: the part as built, then the moves followed ---
            failed = test_built(s_c[path])
            if failed.size:
                near = np.unique(np.clip(c_col[failed][:, None] + np.arange(-BUILT_SPREAD, BUILT_SPREAD + 1), 0, n_cols - 1))
                test_built(np.flatnonzero(np.isin(c_col, near)))
                continue
            ks = np.array([k for k in range(1, n_cols)
                           if not edge_bad[k] and k not in tables and not s_hard[path[k]] and not s_hard[path[k - 1]]
                           and (k, int(path[k - 1]), int(path[k])) not in followed], dtype=int)
            if not ks.size:
                break
            sa, sb = path[ks - 1], path[ks]
            fine, delta, below, above = follow_pairs(ks, s_c[sa], s_c[sb])
            good = joined(fine, delta, below, above, s_q[sa], s_q[sb])
            for k, a, b, g in zip(ks, sa, sb, good):
                if g:
                    followed.add((int(k), int(a), int(b)))
            redo = ks[~good]
            if not redo.size:
                break
            for k in redo:  # every pair of this move, so the next search knows which ones join
                na, nb = int(sizes[k - 1]), int(sizes[k])
                ia, ib = np.meshgrid(np.arange(na), np.arange(nb), indexing="ij")
                live = ok[c_lo[k - 1] + ia] & ok[c_lo[k] + ib]
                fine_t = np.zeros((na, nb), dtype=bool)
                delta_t, below_t, above_t = np.zeros((na, nb, 6)), np.zeros((na, nb, 6)), np.zeros((na, nb, 6))
                if live.any():
                    f, d, lo_, hi_ = follow_pairs(np.full(int(live.sum()), k), c_lo[k - 1] + ia[live], c_lo[k] + ib[live])
                    fine_t[live], delta_t[live], below_t[live], above_t[live] = f, d, lo_, hi_
                tables[int(k)] = (fine_t, delta_t, below_t, above_t)

        s_hard = ~(ok[s_c] & s_inside)
        node_bad = s_hard[path]
        reasons = []
        for k in range(n_cols):
            if not node_bad[k]:
                reasons.append("")
                continue
            r = [w for w in why[c_lo[k]:c_lo[k] + sizes[k]] if w]
            reasons.append(max(set(r), key=r.count) if r else "joint limit")
        return _Solution(branch, prim_total, sec_total, cidx[s_c[path]], s_q[path].copy(), node_bad, edge_bad.copy(),
                         weld_turn.copy(), reasons, searches)

    # --- the whole path ----------------------------------------------------------------------
    def _regrip(self, move: int, a: _End, b: _End) -> tuple[Regrip, str]:
        """The regrip after `move` from posture a to posture b: the lowest lift whose whole motion
        passes. Returns it and "" or, when none passes, the highest one tried with what fails."""
        sc = self.scene
        room = self.cfg.limits().max_xyz[2] - float(sc.ends_work[move, 2])
        ra, rb_ = self.c_flange_rot[a.cand], self.c_flange_rot[b.cand]
        out = fail = None
        lift = 0.0
        for lift in [h for h in rb.REGRIP_LIFTS_MM if h <= room + 1e-9] or [0.0]:
            out = rb.regrip_motion(sc, move, ra, a.q, a.branch, rb_, b.q, b.branch, lift)
            bad = np.flatnonzero(out["why"] != "")
            if not bad.size:
                fail = ""
                break
            fail = f"{('lift', 'joint move', 'lower')[int(out['part'][bad[0]])]}: {out['why'][bad[0]]}"
        p = self.plan.moves[move]
        abc_to = matrix_to_abc(tuple(map(tuple, self.c_pose_rot[b.cand])))
        x, y, z = self.work.apply((p.move.end[0], p.move.end[1], p.move.end[2] + lift))
        abc_from = matrix_to_abc(tuple(map(tuple, self.c_pose_rot[a.cand])))
        turn = None if np.isnan(self.c_turn[b.cand]) else float(self.c_turn[b.cand])
        grip = Regrip(lift, Frame(p.pose.x, p.pose.y, p.pose.z, *abc_to), Frame(x, y, z, *abc_from),
                      tuple(float(v) for v in out["q_top_to"]), tuple(float(v) for v in b.q), b.branch, turn)  # type: ignore[index]
        return grip, fail or ""

    def run(self) -> tuple[Plan, rb.RobotCheck]:
        progress.phase("poses", "Preparing torch poses", 1)
        self._candidates()
        n = len(self.moves)
        cuts = self._junctions()
        spans = list(zip([None] + cuts, [-1] + cuts, cuts + [n - 1]))  # (start column, move before the first, last move)
        progress.phase("poses", "Choosing torch poses", n)
        chosen = np.zeros(n, dtype=int)
        chosen_q = np.zeros((n, 6))
        node_bad = np.zeros(n, dtype=bool)
        edge_bad = np.zeros(n, dtype=bool)
        weld_turn = np.zeros(n)
        why = [""] * n
        chains: list[Chain] = []
        regrips: dict[int, Regrip] = {}
        regrip_fail: dict[int, str] = {}
        prev: _End | None = None
        searches = 0
        for start, before, last in spans:
            progress.advance(before + 1)
            cols = np.arange(before + 1, last + 1) if start is None else np.arange(start, last + 1)
            # The configurations that cover the most of these moves, the one the arm is in first.
            # Where that one covers every move and its plan has nothing wrong, no other can do
            # better and the others are not even surveyed (8 times the inverse kinematics).
            best: _Solution | None = None
            if prev is not None and int(self._coverage(cols, prev.branch)[prev.branch]) == len(cols):
                best = self._solve(cols, start is not None, prev.branch, prev)
                searches += best.searches
            if best is None or best.prim != 0.0:
                cover = self._coverage(cols)
                order = [b for b in np.argsort(-cover, kind="stable") if cover[b] == cover.max()]
                if prev is not None and prev.branch in order:
                    order.remove(prev.branch)
                    if best is None:
                        order.insert(0, prev.branch)
                for b in order:
                    sol = self._solve(cols, start is not None, int(b), prev)
                    searches += sol.searches
                    if best is None or sol.key < best.key:
                        best = sol
                    if sol.prim == 0.0:
                        break  # nothing wrong and no regrip: no other configuration can do better
            assert best is not None
            first = 0
            begin = _End(best.branch, int(best.cand[0]), best.q[0])
            if start is not None:
                first = 1
                same = (prev.branch == begin.branch and prev.cand == begin.cand  # type: ignore[union-attr]
                        and float(np.abs(prev.q - begin.q).max()) < SAME_JOINTS_DEG)  # type: ignore[union-attr]
                if not same:
                    regrips[start], fail = self._regrip(start, prev, begin)  # type: ignore[arg-type]
                    if fail:
                        regrip_fail[start] = fail
            mv = cols[first:]
            chosen[mv], chosen_q[mv] = best.cand[first:], best.q[first:]
            node_bad[mv], edge_bad[mv], weld_turn[mv] = best.node_bad[first:], best.edge_bad[first:], best.weld_turn[first:]
            for i, w in zip(mv, best.why[first:]):
                why[int(i)] = w
            chains.append(Chain(int(mv[0]) if mv.size else before + 1, best.branch, tuple(float(v) for v in best.q[0])))
            prev = _End(best.branch, int(best.cand[-1]), best.q[-1])

        moves = []
        for i, p in enumerate(self.plan.moves):
            c = int(chosen[i])
            if _free(p):
                abc = matrix_to_abc(tuple(map(tuple, self.c_pose_rot[c])))
                p = PlannedMove(p.move, Frame(p.pose.x, p.pose.y, p.pose.z, *abc), p.vel_m_s, float(self.c_turn[c]))
            if i in regrips:
                p = replace(p, regrip=regrips[i])
            moves.append(p)
        plan = replace(self.plan, moves=moves, branch=chains[0].branch, reference_joints=chains[0].start_joints, chains=chains)
        check = rb.check_path(self.tp, plan, self.cfg)
        check.view["implementation"] = kernel.describe(kernel.ACTIVE)
        self._report(check, chosen, chosen_q, node_bad, edge_bad, weld_turn, why, chains, regrips, regrip_fail, searches)
        return plan, check

    def _report(self, check: rb.RobotCheck, chosen, q, node_bad, edge_bad, weld_turn, why, chains, regrips, regrip_fail,
                searches: int) -> None:
        free = np.array([_free(p) for p in self.plan.moves])
        a5 = np.abs(q[:, 4])
        margin = np.minimum(q - self.limits[:, 0], self.limits[:, 1] - q)
        j_tight = int(np.argmin(margin.min(axis=0)))
        moved = int((free & ~self.c_default[chosen]).sum())
        turns = self.c_turn[chosen][free]
        steps = np.abs((np.diff(turns) + 180.0) % 360.0 - 180.0) if turns.size > 1 else np.zeros(0)
        branches = list(dict.fromkeys(rb.branch_name(c.branch) for c in chains))
        # The configured turn (what the plan had before) in the same configurations, for comparison.
        firsts = np.array([c.first for c in chains])
        move_branch = np.array([c.branch for c in chains])[np.searchsorted(firsts, np.arange(len(self.moves)), "right") - 1]
        dflt = np.flatnonzero(self.c_default)
        dflt_a5 = np.full(len(dflt), np.nan)
        dflt_bad = np.zeros(len(dflt), dtype=bool)
        for b in np.unique(move_branch):
            sel = move_branch[self.c_move[dflt]] == b
            qd, reach = rb.inverse(self.m.dims, self.c_flange_rot[dflt[sel]], self.c_flange[dflt[sel]], int(b))
            dflt_a5[sel] = np.where(reach, np.abs(qd[:, 4]), np.nan)
            dflt_bad[sel] = ~(reach & (np.abs(qd[:, 4]) >= self.m.wrist_singularity_deg) & self._inside_some_turn(qd))
        view: dict[str, Any] = {
            "status": "optimised" if free.any() else "fixed",  # fixed: every turn was given; only the arm's posture was chosen
            "free_moves": int(free.sum()),
            "turn_step_deg": TURN_STEP_DEG,
            "candidates": int(len(self.c_move)),
            "branch": " / then ".join(branches) if len(branches) > 1 else branches[0],
            "rounds": 1,
            "chains": len(chains),
            "regrips": len(regrips),
            "searches": searches,
            "moved_from_configured_turn": moved,
            "min_abs_a5_deg": round(float(a5.min()), 2),
            "configured_turn_min_abs_a5_deg": round(float(np.nanmin(dflt_a5)), 2) if np.isfinite(dflt_a5).any() else None,
            "configured_turn_infeasible_moves": int(dflt_bad.sum()),
            "tightest_joint": f"A{j_tight + 1}",
            "tightest_margin_deg": round(float(margin[:, j_tight].min()), 2),
            "max_turn_step_deg": round(float(steps.max()), 1) if steps.size else 0.0,
            "consequence_errors": 0,
        }
        trade = [f"|A5| at least {view['min_abs_a5_deg']:g} deg (comfort {COMFORT_A5_DEG:g}; configured turn: "
                 f"{view['configured_turn_min_abs_a5_deg']} deg)",
                 f"closest to a joint limit: {view['tightest_joint']}, {view['tightest_margin_deg']:g} deg inside"]
        if steps.size:
            trade.append(f"the turn changes by up to {view['max_turn_step_deg']:g} deg between neighbouring moves")
        if regrips:
            lifts = sorted({g.lift_mm for g in regrips.values()})
            trade.append(f"{len(regrips)} regrip(s) between beads (the arm changes posture with a joint move; lift "
                         f"{lifts[0]:g}" + (f"-{lifts[-1]:g}" if len(lifts) > 1 else "") + " mm)")
        view["tradeoffs"] = trade
        problems = []
        for i in np.flatnonzero(node_bad):
            problems.append({"move": int(i), "line": self.moves[i].source.line, "reason": why[int(i)]})
        failing = set()
        for issue in check.view["issues"]:
            if issue["severity"] == "error" and issue.get("move") is not None:
                failing.update(range(issue["move"], issue.get("last_move", issue["move"]) + 1))
        for i in np.flatnonzero(edge_bad & ~node_bad):
            problems.append({"move": int(i), "line": self.moves[i].source.line,
                             "reason": "no pair of postures joins it to the move before (a joint would jump, go the long "
                                       "way round, or pass a singularity or an obstacle on the way)"})
        problems.sort(key=lambda p: p["move"])
        view["no_pose"] = problems[:100]
        view["no_pose_moves"] = len(problems)
        check.view["optimiser"] = view
        msg = (f"posture chosen for {view['free_moves']} move(s) with a free turn about the wire ({TURN_STEP_DEG:g} deg steps), "
               f"in {len(chains)} chain(s), {view['branch']}: " + "; ".join(trade))
        if free.any() or regrips:
            check.diagnostics.insert(1, Diagnostic(Severity.INFO, "ROBOT_POSE_OPTIMISED", msg))
        for i in np.flatnonzero(weld_turn > 0):
            check.diagnostics.append(Diagnostic(
                Severity.WARNING, "ROBOT_WELD_TURN",
                f"the torch turns {weld_turn[i]:.0f} deg about the wire inside a bead (the search keeps it under "
                f"{MAX_WELD_TURN_DEG:g} deg where it can): no smaller turn here gets past the hard limits. The arm "
                "can do it; check what it does to the bead, or change the tool axes", self.moves[int(i)].source))
        for first, last, reason in self._runs(problems):
            where = f"L{first['line']}" + (f"-L{last['line']}" if last is not first else "")
            what = reason if reason.startswith("no pair") else f"most turns fail with {reason}"
            check.diagnostics.append(Diagnostic(
                Severity.ERROR, "ROBOT_POSE_INFEASIBLE",
                f"no turn about the wire gives a posture that passes the robot check ({where}): {what}. Change the tool "
                "axis (the slicer's tilt), the part's place or the cell; nothing was bent",
                self.moves[first["move"]].source))
        if regrips and self.cfg.speeds().regrip_axis_percent is None:
            first = min(regrips)
            check.diagnostics.append(Diagnostic(
                Severity.ERROR, "ROBOT_REGRIP_SPEED",
                f"{len(regrips)} regrip(s) are needed (the arm changes posture between beads with a joint move) and "
                "[speeds] regrip_axis_percent is not set: the joint move has no speed. Set it (% of the axis speeds)",
                self.moves[first].source))
        for i, fail in regrip_fail.items():
            check.diagnostics.append(Diagnostic(
                Severity.ERROR, "ROBOT_REGRIP_INFEASIBLE",
                f"the arm has to change posture after L{self.moves[i].source.line} and no lift up to "
                f"{regrips[i].lift_mm:g} mm lets it ({fail})", self.moves[i].source))
        # The search followed every move it chose; an error of the check on a move the search holds
        # to be fine means the two disagree, which is a fault in Soo, not in the program.
        # After a move the search could not join, the check (which follows the arm) may count A4/A6
        # a turn away from the plan up to the end of that chain: those moves are not fine either.
        clean = ~(node_bad | edge_bad)
        firsts = [c.first for c in chains] + [len(clean)]
        for a, b in zip(firsts[:-1], firsts[1:]):
            bad = np.flatnonzero(~clean[a:b])
            if bad.size:
                clean[a + bad[0]:b] = False
        clean[[i for i in regrip_fail]] = False
        odd = sorted(i for i in failing if i < len(clean) and clean[i] and any(
            iss["severity"] == "error" and iss["kind"] != "collision" and iss["move"] <= i <= iss.get("last_move", iss["move"])
            for iss in check.view["issues"]))
        view["check_disagrees_moves"] = len(odd)
        if odd:
            check.diagnostics.append(Diagnostic(
                Severity.WARNING, "ROBOT_PLAN_MISMATCH",
                f"the robot check fails {len(odd)} move(s) the pose search had followed and found fine (first: "
                f"L{self.moves[odd[0]].source.line}). The check's result stands; please report this", self.moves[odd[0]].source))

    @staticmethod
    def _runs(problems: list[dict]) -> list[tuple[dict, dict, str]]:
        out: list[list] = []
        for p in problems:
            if out and p["move"] == out[-1][1]["move"] + 1 and p["reason"] == out[-1][2]:
                out[-1][1] = p
            else:
                out.append([p, p, p["reason"]])
        return [tuple(x) for x in out]  # type: ignore[misc]
