"""Choose the torch's turn about the wire per move (robot pose optimisation).

A move whose G-code gives a tool axis without a turn (TX TY TZ, no TR: orientation.py) leaves
one degree of freedom: the rotation of the torch about the wire. It decides where the 45 deg neck,
the wrist and the arm go. This module picks it per move with dynamic programming over sampled
turns, for the whole path at once:

- states: TURN_STEP_DEG turns per free move, each in every A4/A6 representation (+-360) that lies
  within the joint limits; a move with a fixed turn (TR) or with the constant [orientation] has
  only its own pose. One arm configuration branch for the whole path (a KUKA LIN cannot change
  it), chosen as the branch that can do the most moves, then nearest the reference pose.
- hard limits, with the robot check's own code: reachable, every joint inside its limits, |A5|
  not below wrist_singularity_deg, no collision with the [cell] boxes or the part as built so far,
  no joint step the check would call a flip.
- cost: |A5| close to the singularity, joints close to their limits, joint motion between
  neighbouring moves (and joint speed above [robot] max_speed_deg_s), and a little for turning
  away from the configured [orientation], so a free choice stays predictable.

The chosen path then goes through the full robot check (every 5 mm, with the orientation
interpolated along each move). Where the check still fails, those poses are banned and the
search runs again (REPAIR_ROUNDS). A move for which no turn passes stays an error at its G-code
line: nothing is dropped or bent. Without a usable [robot] model, or without free turns, nothing
changes (files without TX TY TZ: every NX program today).
"""

from __future__ import annotations

import itertools
import math
from dataclasses import replace
from typing import Any

import numpy as np

from . import progress
from . import robot as rb
from .config import CellConfig
from .diagnostics import Diagnostic, Severity
from .frames import Frame, matrix_to_abc
from .frames import AXIS_VECTORS
from .orientation import _PARALLEL, PERP_FOR_TORCH_AXIS, default_turn
from .plan import Plan, PlannedMove
from .toolpath import Toolpath

TURN_STEP_DEG = 15.0
# Turns searched per free move: within this of the configured [orientation]'s turn (the torch neck
# kept fixed in the cell, as RoboDK's default and the UTK WAAM work recommend), not all round.
TURN_WINDOW_DEG = 180.0  # all round: +-90 / +-60 sped Benchy up (12 -> 7 s) but broke the upright vase (2 -> 16 / 37 robot errors), whose lean turns all the way round every loop
COMFORT_A5_DEG = 30.0  # |A5| below this costs (the check's limits are far lower)
LIMIT_MARGIN_DEG = 10.0  # a joint closer than this to a limit costs
W_A5, W_LIMIT, W_MOTION, W_SPEED, W_DEFAULT = 4.0, 2.0, 1.0, 20.0, 0.25
MAX_WELD_TURN_DEG = 35.0  # the torch may turn this much between two welding moves of a bead, not more
MIDPOINT_ABOVE_DEG = 10.0  # pairs of poses further apart than this are followed along the move (_edge_grade)
MAX_JOINT_STEP_DEG = 180.0  # between neighbouring moves; beyond it the turn direction is ambiguous
BANNED = 1e9  # cost of a state that fails a hard limit
# _dp: a move's totals in two passes count as the same within this share of the total. Totals are
# relative to the move's cheapest state, so a usable state's total is a cost difference between turns
# (well under 1e4): 1e-12 of it is under 1e-8, while the smallest real difference the search sees,
# 0.01 deg of joint motion, costs W_MOTION x 0.01 / max_speed_deg_s (a few hundred deg/s) ~ 3e-5.
# Float rounding of one step is a few ulp (2.2e-16) of the total, far under 1e-12.
SAME_COST_REL = 1e-12
NO_POSE = 1e6  # node cost when no state of a move is feasible (the search must still go on)
# Each round bans the poses the full check failed on and searches again; the best round is kept, so
# more rounds only cost time. A round after the second costs ~2 s on a 3-8k move part (the search
# reuses the last pass, _dp). Final errors of the parts that do not converge early (21-part corpus,
# mock cell), 8 / 16 / 24 rounds: cone_out_30 1/0/0, torus 2/1/0, bunny 2/1/1, lying cone 6/3/3; the
# others reach 0 by round 8 (the upright vase by round 6). Past 16 only the torus gained, in its last
# round. A "stop when the errors repeat" rule was rejected: the sphere repeats 1 error for 4 rounds,
# then reaches 0; Spot reaches 0 only in round 8.
REPAIR_ROUNDS = 16
AS_BUILT_SPREAD = 2  # a chosen pose that hits the part: test every candidate this many moves either side too
# Long programs: a coarse pass over key moves, then the full search near its answer (_search).
COARSE_ABOVE_MOVES = 3000  # free moves; fewer: one full search, every turn of every move
KEY_MM = 25.0  # inside a bead, a key move at least every this much path ...
KEY_AXIS_DEG = 10.0  # ... or wherever the tool axis has turned this much since the last key move
WINDOW_DEG = TURN_STEP_DEG + 0.5  # the full search looks at turns this close to the coarse answer
# A repair round opens the window (every turn) around a move the check failed on: the key interval
# holding it, the stretch whose shape the coarse pass decided. If it fails there again, the next
# round opens twice as many key intervals either side (1, 2, 4, ...), so how far back the way out
# starts need not be guessed. The upright vase's layer 2 (45 deg lean at table level) needs 3 key
# intervals: the turn must leave the coarse answer well before the table blocks it (layers 1-3 alone:
# full search 0 errors; windowed 2 after 8 rounds; opened by a fixed 1 / 2 / 3 intervals: 1 / 1 / 0).


def _tool_rotations(axes: np.ndarray, turns_deg: np.ndarray, torch_axis: str) -> np.ndarray:
    """orientation.tool_rotation for many (axis, turn) pairs at once: (N,3) unit axes, (N,) turns
    -> (N,3,3) tool frames in the work frame. Same construction, vectorised."""
    a = np.asarray(axes, dtype=float).reshape(-1, 3)
    # ref(axis): X with its axis part removed, or Y where the axis is (nearly) X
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
    # R = sum over the orthonormal pairs of work_vec (outer) tool_vec
    return (w_work[:, :, None] * w_tool[None, None, :] + p_work[:, :, None] * p_tool[None, None, :]
            + q_work[:, :, None] * q_tool[None, None, :])


def _free(p: PlannedMove) -> bool:
    return p.move.tool is not None and p.move.tool.turn_deg is None


def optimise_and_check(toolpath: Toolpath, planned: Plan, cfg: CellConfig) -> tuple[Plan, rb.RobotCheck]:
    """The plan with the turn about the wire chosen for every free move, and the robot check of
    that plan. Without free moves or a usable [robot] this is exactly robot.check_path."""
    free = [i for i, p in enumerate(planned.moves) if _free(p)]
    if not free:
        return planned, rb.check_path(toolpath, planned, cfg)
    if not cfg.section("robot").usable:
        check = rb.check_path(toolpath, planned, cfg)
        check.diagnostics.append(Diagnostic(
            Severity.INFO, "ROBOT_POSE_NOT_OPTIMISED",
            f"{len(free)} move(s) leave the turn about the wire free (TX TY TZ without TR); with [robot] unknown it "
            "is the one nearest the [orientation], not optimised for the arm"))
        check.view["optimiser"] = {"status": "not_run", "reason": "[robot] is unknown", "free_moves": len(free)}
        return planned, check
    return _Optimiser(toolpath, planned, cfg).run()


class _Optimiser:
    def __init__(self, toolpath: Toolpath, planned: Plan, cfg: CellConfig):
        self.tp, self.plan, self.cfg = toolpath, planned, cfg
        self.m = cfg.robot()
        self.limits = np.array(self.m.joint_limits_deg)
        self.moves = [p.move for p in planned.moves]
        self.torch_axis = cfg.torch_axis()
        self.work = cfg.frame("work_frame")
        base = cfg.frame("base")
        world_work = base.compose(self.work)
        self.to_work = world_work.inverse()
        self.rot_ww, self.off_ww = rb._frame_matrix(world_work)
        self.base_rot, _ = rb._frame_matrix(base)
        self.work_rot = np.array(self.work.rotation)
        self.tool_rot, self.tool_off = rb.tool_in_internal_flange(cfg)
        fl = rb.flange_to_internal(cfg)
        self.capsules = tuple(
            rb.TorchCapsule(c.name, tuple(fl @ np.array(c.a)), tuple(fl @ np.array(c.b)), c.radius)  # type: ignore[arg-type]
            for c in cfg.torch_capsules() or ()
        ) or None
        self.ref = rb.reference_joints(self.m)
        self.passes = 0  # searches run in this repair round, for the progress display
        self.keys: np.ndarray | None = None  # key moves of a long program (_keys)
        self.opened: np.ndarray | None = None  # per move: the window is open, every turn (_open)
        self.open_reach: dict[int, int] = {}  # key interval -> key intervals opened either side of it

    # --- candidates ----------------------------------------------------------------------
    def _candidates(self) -> None:
        orient = self.cfg.orientation()
        turns = np.arange(0.0, 360.0, TURN_STEP_DEG)
        move_of, turn, rots, default = [], [], [], []
        need_row, need_axis, need_turn = [], [], []  # rows whose rotation is computed in one go below
        for i, p in enumerate(self.plan.moves):
            tool = p.move.tool
            if tool is None:
                options = [(None, np.array(orient.rotation), True)]
            elif tool.turn_deg is not None:
                options = [(tool.turn_deg, None, True)]
            else:
                pref = default_turn(tool.axis, orient.rotation, self.torch_axis)
                off = np.abs((turns - pref + 180.0) % 360.0 - 180.0)
                near = float(turns[np.argmin(off)])
                options = [(float(t), None, t == near) for t, o in zip(turns, off) if o <= TURN_WINDOW_DEG or t == near]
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
        tool_work = np.empty((len(rots), 3, 3))  # tool frame in the work frame
        fixed = [k for k, r in enumerate(rots) if r is not None]
        if fixed:
            tool_work[fixed] = np.array([rots[k] for k in fixed])
        if need_row:
            tool_work[need_row] = _tool_rotations(np.array(need_axis), np.array(need_turn), self.torch_axis)
        ends = np.array([m.end for m in self.moves], dtype=float)
        self.c_tcp = ends[self.c_move] @ self.rot_ww.T + self.off_ww  # ROBROOT
        self.c_pose_rot = self.work_rot @ tool_work  # tool frame in BASE
        self.c_flange_rot = self.base_rot @ self.c_pose_rot @ self.tool_rot.T
        self.c_flange = self.c_tcp - self.c_flange_rot @ self.tool_off
        self.starts_work = np.array([m.start if m.start is not None else m.end for m in self.moves], dtype=float)
        self.ends_work = ends
        self.keys = self._keys()

    # --- branch and joint states -------------------------------------------------------------
    def _branch(self) -> None:
        """The arm configuration that can do the most moves, then the one nearest the reference
        pose at the first move. A long program is judged on its key moves (_keys), then solved
        once in the chosen configuration."""
        dims, sing = self.m.dims, self.m.wrist_singularity_deg
        sel = np.flatnonzero(np.isin(self.c_move, self.keys)) if self.keys is not None else np.arange(len(self.c_move))
        moves = self.c_move[sel]
        best = None
        for b in range(len(rb.BRANCHES)):
            q, reach = rb.inverse(dims, self.c_flange_rot[sel], self.c_flange[sel], b)
            ok = reach & (np.abs(q[:, 4]) >= sing) & self._inside_some_turn(q)
            covered = np.zeros(len(self.moves), dtype=bool)
            covered[moves[ok]] = True
            first = np.flatnonzero(moves == 0)
            q0 = q[first].copy()
            q0[:, rb._UNWRAP] = rb._nearest_turn(q0[:, rb._UNWRAP], self.ref[rb._UNWRAP])
            closeness = float(np.min(np.abs(q0 - self.ref).sum(axis=1) + np.where(ok[first], 0.0, 1e4)))
            key = (-int(covered.sum()), closeness)
            if best is None or key < best[0]:
                best = (key, b, q, reach)
        _, self.branch, self.c_q, self.c_reach = best  # type: ignore[misc]
        if self.keys is not None:
            self.c_q, self.c_reach = rb.inverse(dims, self.c_flange_rot, self.c_flange, self.branch)

    def _inside_some_turn(self, q: np.ndarray) -> np.ndarray:
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        ok = np.ones(len(q), dtype=bool)
        for j in range(6):
            if j in rb._UNWRAP:
                ok &= np.any([(q[:, j] + k * 360.0 >= lo[j]) & (q[:, j] + k * 360.0 <= hi[j]) for k in (-1, 0, 1)], axis=0)
            else:
                ok &= (q[:, j] >= lo[j]) & (q[:, j] <= hi[j])
        return ok

    def _states(self) -> None:
        """Expand each candidate into its joint representations inside the limits: every
        combination of -360/0/+360 on the A1/A2/A4/A6 values that keeps all joints inside, and the
        base representation always. States are ordered by candidate, then by combination."""
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        unwrap = rb._UNWRAP
        other = [j for j in range(6) if j not in unwrap]
        offsets = np.array(list(itertools.product((-1, 0, 1), repeat=len(unwrap))))  # combinations, product order
        base = int(np.flatnonzero((offsets == 0).all(axis=1))[0])
        turns = 360.0 * np.array([-1, 0, 1])
        cands, combos = [], []
        for c0 in range(0, len(self.c_q), 200_000):  # a mask of (candidates x combinations) at a time
            q = self.c_q[c0:c0 + 200_000]
            inside = np.all((q[:, other] >= lo[other]) & (q[:, other] <= hi[other]), axis=1)
            mask = np.ones((len(q), 1), dtype=bool)
            for j in unwrap:  # the last joint varies fastest, as in itertools.product
                v = q[:, j, None] + turns
                mask = (mask[:, :, None] & ((v >= lo[j]) & (v <= hi[j]))[:, None, :]).reshape(len(q), -1)
            mask &= inside[:, None]
            mask[:, base] = True
            r, k = np.nonzero(mask)
            cands.append(r + c0)
            combos.append(k)
        self.s_cand = np.concatenate(cands)
        self.s_q = self.c_q[self.s_cand]
        self.s_q[:, unwrap] += 360.0 * offsets[np.concatenate(combos)]
        self.s_move = self.c_move[self.s_cand]
        within = np.all((self.s_q >= lo) & (self.s_q <= hi), axis=1)
        self.s_inside = within

    # --- hard limits ---------------------------------------------------------------------------
    def _feasibility(self) -> None:
        sing = self.m.wrist_singularity_deg
        c_ok = self.c_reach & (np.abs(self.c_q[:, 4]) >= sing)
        self.c_why = np.full(len(self.c_move), "", dtype=object)
        self.c_why[~self.c_reach] = "out of reach"
        self.c_why[self.c_reach & ~c_ok] = f"wrist singularity (|A5| < {sing:g} deg)"
        inside_any = self._inside_some_turn(self.c_q)
        self.c_why[c_ok & ~inside_any] = "joint limit"
        c_ok &= inside_any
        idx = np.flatnonzero(c_ok)
        if idx.size and self.cfg.section("cell").usable and self.cfg.cell_boxes():
            fk = rb.forward(self.m.dims, self.c_q[idx])
            hit, what = rb.cell_hits(self.cfg.cell_boxes(), self.m, rb.robot_segments(fk, self.c_tcp[idx], self.capsules, self.m),
                                     np.ones(idx.size, dtype=bool))
            self.c_why[idx[hit]] = [f"collision: {w}" for w in what[hit]]
            c_ok[idx[hit]] = False
        self.c_ok = c_ok
        self.banned = np.zeros(len(self.s_cand), dtype=bool)
        self._edge_cache: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}
        self._unfollowed: dict[int, set[tuple[int, int]]] = {}  # per move: pairs _follow_path failed
        self._regraded: set[int] = set()  # moves whose edge grades _follow_path changed
        # The as-built test is the expensive one (every candidate against the part built so far):
        # it runs lazily, on the poses the search picks (_search_built). The configured turn of
        # every move is tested now, so the report's comparison with it stays exact.
        self.scene = None
        self.built_tested = np.ones(len(self.c_move), dtype=bool)
        if self.cfg.section("process").usable:
            scene = rb.AsBuilt(self.moves, self.starts_work, self.ends_work, self.cfg.process())
            if scene.dep.any():
                self.scene = scene
                self.built_tested[:] = False
                self._test_built(np.flatnonzero(self.c_default))

    def _test_built(self, cands: np.ndarray) -> np.ndarray:
        """As-built test of these candidates (those not tested yet and otherwise feasible); returns
        the ones that collide, now infeasible with the reason."""
        cands = np.unique(cands)
        cands = cands[~self.built_tested[cands]]
        self.built_tested[cands] = True
        idx = cands[self.c_ok[cands]]
        if not idx.size or self.scene is None:
            return idx[:0]
        fk = rb.forward(self.m.dims, self.c_q[idx])
        segs = self.scene.link_segments(fk, self.c_tcp[idx], self.to_work, self.capsules, self.m)
        hit, info, *_ = self.scene.link_hits(segs, self.c_move[idx], np.ones(idx.size, dtype=bool))
        bad = np.flatnonzero(hit)
        self.c_why[idx[bad]] = [f"as-built collision: {info[int(i)]}" for i in bad]
        self.c_ok[idx[bad]] = False
        return idx[bad]

    def _search_built(self) -> np.ndarray:
        """The search with the as-built test done lazily: test the poses the chosen path uses;
        where one collides, test every candidate of that move and its neighbours (the part is in
        the way of a whole stretch, not one pose), and search again. Ends when every chosen pose
        has been tested, so the result is the path the search would find with every candidate
        tested up front."""
        while True:
            path = self._search()
            chosen = self.s_cand[path]
            failed = self._test_built(chosen)
            unfollowed = self._follow_path(path)
            if not failed.size and not unfollowed:
                return path
            if not failed.size:
                continue
            near = np.unique((self.c_move[failed][:, None] + np.arange(-AS_BUILT_SPREAD, AS_BUILT_SPREAD + 1)).ravel())
            self._test_built(np.flatnonzero(np.isin(self.c_move, near)))

    # --- costs and the search ------------------------------------------------------------------
    def _node_cost(self) -> np.ndarray:
        q = self.s_q
        a5 = np.abs(q[:, 4])
        cost = W_A5 * (np.maximum(0.0, COMFORT_A5_DEG - a5) / COMFORT_A5_DEG) ** 2
        margin = np.minimum(q - self.limits[:, 0], self.limits[:, 1] - q)
        cost += W_LIMIT * ((np.maximum(0.0, LIMIT_MARGIN_DEG - margin) / LIMIT_MARGIN_DEG) ** 2).sum(axis=1)
        cost += np.where(self.c_default[self.s_cand], 0.0, W_DEFAULT)
        hard = ~(self.c_ok[self.s_cand] & self.s_inside) | self.banned
        return np.where(hard, BANNED, cost)

    def _search(self) -> np.ndarray:
        """Cheapest sequence of states, one per move (indices into the state arrays).

        A long program (more than COARSE_ABOVE_MOVES free moves) is searched in two levels: a
        coarse pass over the key moves only (_keys), with every turn, then the full search over
        every move with only the turns near the coarse answer (_window). Neighbouring moves a few
        mm apart want nearly the same turn, so the coarse pass decides the shape and the full pass
        refines it with every rule of the search. Shorter programs: the full search, every turn."""
        node = self._node_cost()
        n_moves = len(self.moves)
        bounds = np.searchsorted(self.s_move, np.arange(n_moves + 1))
        full = [np.arange(bounds[i], bounds[i + 1]) for i in range(n_moves)]
        self.passes += 1
        suffix = f" · search {self.passes} of this round" if self.passes > 1 else ""
        allowed = full
        if self.keys is not None:
            progress.phase("poses", "Choosing torch poses: key moves" + suffix, len(self.keys))
            key_path, *_ = self._dp(node, self.keys, [full[i] for i in self.keys], "_memo_keys")
            allowed = self._window(node, key_path, full)
        progress.phase("poses", "Choosing torch poses" + suffix, n_moves)
        path, self.total_cost, self.no_pose, self.no_edge = self._dp(node, np.arange(n_moves), allowed, "_memo")
        return path

    def _keys(self) -> np.ndarray | None:
        """Key moves of a long program (None for a short one): the first and last move, every move
        with a fixed pose, every bead start and end and every travel move, and inside a bead one
        move every KEY_MM of path or wherever the tool axis has turned KEY_AXIS_DEG since the
        last key move."""
        free = np.array([_free(p) for p in self.plan.moves])
        if free.sum() <= COARSE_ABOVE_MOVES:
            return None
        n = len(self.moves)
        lengths = np.linalg.norm(self.ends_work - self.starts_work, axis=1)
        axes = np.array([m.tool.axis if m.tool is not None else (0.0, 0.0, 1.0) for m in self.moves], dtype=float)
        cos_key = math.cos(math.radians(KEY_AXIS_DEG))
        keys = []
        since, key_axis = 0.0, axes[0]
        for i, m in enumerate(self.moves):
            prev = self.moves[i - 1] if i else None
            nxt = self.moves[i + 1] if i + 1 < n else None
            since += lengths[i]
            edge = (prev is None or nxt is None or not free[i] or not m.deposit
                    or not (prev.deposit and prev.bead == m.bead) or not (nxt.deposit and nxt.bead == m.bead))
            if edge or since >= KEY_MM or float(axes[i] @ key_axis) < cos_key:
                keys.append(i)
                since, key_axis = 0.0, axes[i]
        return np.array(keys)

    def _window(self, node: np.ndarray, key_path: np.ndarray, full: list[np.ndarray]) -> list[np.ndarray]:
        """Per move, the states whose turn lies within WINDOW_DEG of the turn the coarse pass gives
        there (between two key moves: along the path, the short way round). A move none of whose
        nearby states passes the hard limits keeps all its states, and so does a move a repair
        round opened (_open)."""
        keys = self.keys
        n = len(self.moves)
        turn_of = self.c_turn[self.s_cand]
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(self.ends_work - self.starts_work, axis=1)[1:])])
        key_turn = turn_of[key_path]
        # each move between key moves a and b: a's turn plus a share of the short way to b's
        right = np.clip(np.searchsorted(keys, np.arange(n)), 0, len(keys) - 1)
        left = np.clip(right - (keys[right] != np.arange(n)), 0, len(keys) - 1)
        ka, kb = keys[left], keys[right]
        ta, tb = key_turn[left], key_turn[right]
        span = s[kb] - s[ka]
        w = np.where(span > 0, (s - s[ka]) / np.where(span > 0, span, 1.0), 0.0)
        target = ta + w * ((tb - ta + 180.0) % 360.0 - 180.0)
        out = []
        for i in range(n):
            idx = full[i]
            t = turn_of[idx]
            if len(idx) <= 1 or np.isnan(t).all() or np.isnan(target[i]) or (self.opened is not None and self.opened[i]):
                out.append(idx)  # a fixed pose, or no turn to aim at: nothing to narrow
                continue
            near = idx[np.abs((t - target[i] + 180.0) % 360.0 - 180.0) <= WINDOW_DEG]
            out.append(near if near.size and (node[near] < BANNED).any() else idx)
        return out

    def _open(self, moves: set[int]) -> bool:
        """Open the window of a long program around these moves (they failed the check): the key
        interval holding each searches every turn from now on; one opened before opens twice as
        far either side. Returns whether any move was newly opened."""
        if self.keys is None or not moves:
            return False
        if self.opened is None:
            self.opened = np.zeros(len(self.moves), dtype=bool)
        before = int(self.opened.sum())
        last = len(self.keys) - 1
        grown = set()
        for mv in moves:
            k = int(np.searchsorted(self.keys, mv, "right")) - 1  # the key interval keys[k]..keys[k + 1]
            if k not in grown:
                reach = self.open_reach.get(k)
                self.open_reach[k] = 0 if reach is None else max(1, 2 * reach)
                grown.add(k)
            r = self.open_reach[k]
            lo = int(self.keys[max(0, k - r)]) if k >= 0 else 0
            hi = int(self.keys[min(last, k + 1 + r)]) if k < last else len(self.moves) - 1
            self.opened[lo:hi + 1] = True
        return int(self.opened.sum()) > before

    def _dp(self, node: np.ndarray, seq: np.ndarray, allowed: list[np.ndarray], memo_name: str | None
            ) -> tuple[np.ndarray, float, list[int], list[int]]:
        """Dynamic programming over the moves `seq` (in order), move seq[k] choosing among the
        states allowed[k]. Neighbours in seq that are several moves apart (the coarse pass) count
        as one move spanning them: their lengths and times add up and the per-move limits scale with
        the number of moves spanned; the along-the-move checks (_edge_grade) are left to the full search.
        Returns the chosen state per position, the total cost, and the moves without a pose and
        those no pair of poses joins to the one before.

        memo_name: where to keep the forward pass between calls. A later pass (rounds only ban
        states, or open a window) redoes it only where it can differ: from each position whose
        costs or allowed states changed, until the new totals are the old ones plus one constant
        for every state. From there on every choice is the old one (each step adds the same costs
        to both and takes the minimum), so the old pass is kept, shifted by that constant, up to the
        next changed position. The path is the one a pass from scratch finds.

        Totals are kept relative to each position's cheapest state (its offset in memo["off"]): a
        program whose least bad path breaks a hard limit carries BANNED-sized totals, where float
        rounding (2e-7 at 1e9) would otherwise decide near-ties differently from pass to pass."""
        m = len(seq)
        memo = getattr(self, memo_name, None) if memo_name else None
        if memo is not None and len(memo["total"]) == m and np.array_equal(memo["seq"], seq):
            dirty = np.zeros(m, dtype=bool)
            moved = np.unique(self.s_move[np.flatnonzero(node != memo["node"])])
            dirty[np.flatnonzero(np.isin(seq, moved))] = True
            dirty[np.flatnonzero(np.isin(seq, list(self._regraded - memo["regraded"])))] = True
            old_allowed = memo["allowed"]
            for k in range(m):
                if not dirty[k] and allowed[k] is not old_allowed[k] and not np.array_equal(allowed[k], old_allowed[k]):
                    dirty[k] = True
        else:
            memo = {"seq": seq, "total": [None] * m, "c": [None] * m, "back": [None] * m, "bad": [None] * m,
                    "no_pose": np.zeros(m, dtype=bool), "off": np.zeros(m)}
            dirty = np.ones(m, dtype=bool)
        fresh = memo["total"][0] is None  # nothing to fall back on
        memo["node"], memo["allowed"], memo["regraded"] = node, allowed, set(self._regraded)
        if memo_name:
            setattr(self, memo_name, memo)
        dirty_at = np.flatnonzero(dirty)
        start = int(dirty_at[0]) if dirty_at.size else m
        vmax = np.array(self.m.max_speed_deg_s) if self.m.max_speed_deg_s else None
        lengths = np.linalg.norm(self.ends_work - self.starts_work, axis=1)
        vel = np.array([p.vel_m_s * 1000.0 for p in self.plan.moves])
        cum_len = np.cumsum(lengths)
        cum_time = np.cumsum(lengths / np.maximum(vel, 1e-9))
        prev_cost = prev_idx = prev_c = None
        prev_off = 0.0
        if 0 < start <= m:
            prev_cost, prev_c, prev_idx = memo["total"][start - 1], memo["c"][start - 1], allowed[start - 1]
            prev_off = float(memo["off"][start - 1])
        k = start
        while k < m:
            if not k % 256:
                progress.advance(k)
            i = int(seq[k])
            idx = allowed[k]
            c = node[idx].copy()
            memo["no_pose"][k] = (c >= BANNED).all()
            if memo["no_pose"][k]:
                c = np.minimum(c, NO_POSE + (c - BANNED).clip(0, 1e5))  # least bad: the check reports it
            if prev_cost is None:
                total = c
                memo["back"][k] = np.full(len(idx), -1)
                memo["bad"][k] = np.zeros(len(idx), dtype=bool)
            else:
                j = int(seq[k - 1])
                span = i - j
                if span == 1:
                    length = lengths[i]
                    t = max(lengths[i] / max(vel[i], 1e-9), 1e-3)
                else:
                    length = cum_len[i] - cum_len[j]
                    t = max(cum_time[i] - cum_time[j], 1e-3)
                dq = np.abs(self.s_q[idx][None, :, :] - self.s_q[prev_idx][:, None, :])  # (prev, cur, 6)
                # as the check samples the move: every SAMPLE_MM of path and every ORI_SAMPLE_DEG of turn
                ra_, rc_ = self.c_flange_rot[self.s_cand[prev_idx]], self.c_flange_rot[self.s_cand[idx]]
                cos_ = np.clip((np.einsum("pij,cij->pc", ra_, rc_) - 1.0) / 2.0, -1.0, 1.0)
                samples = np.maximum(1, np.maximum(math.ceil(length / rb.SAMPLE_MM - 1e-9),
                                                   np.ceil(np.degrees(np.arccos(cos_)) / rb.ORI_SAMPLE_DEG - 1e-9)))[:, :, None]
                if vmax is not None:
                    motion = (dq / vmax).sum(axis=2)
                    ratio = (dq / (vmax * t)).max(axis=2)
                    edge = W_MOTION * motion + W_SPEED * np.maximum(0.0, ratio - 1.0) ** 2
                else:
                    edge = W_MOTION * dq.sum(axis=2) / 300.0
                jump = (dq.max(axis=2) > MAX_JOINT_STEP_DEG * span) | (dq.max(axis=2) / samples[:, :, 0] > rb.JOINT_FLIP_DEG)
                edge = np.where(jump, 2.0 * BANNED, edge)  # the arm would not follow it as planned: grade 2
                # prev_c / c: node costs after relaxing a move without any feasible state, so the
                # edges into and out of the least bad pose are still checked for the turn count
                open_ = (edge < BANNED) & (prev_c < BANNED)[:, None] & (c < BANNED)[None, :]
                if span == 1:
                    # a pair that only turns too far inside a bead (grade 1) is a lesser evil than one
                    # the arm cannot follow as planned (grade 2): when every pair of a move breaks a
                    # rule, the least bad one the search goes through is then one the arm can do
                    grade = self._edge_grade_cached(i, prev_idx, idx, open_)
                    edge = np.where(open_ & (grade == 2), 2.0 * BANNED, np.where(open_ & (grade > 0), BANNED, edge))
                else:
                    m0, m1 = self.moves[j], self.moves[i]
                    if m0.deposit and m1.deposit and m0.bead == m1.bead:
                        edge = np.where(np.degrees(np.arccos(cos_)) > MAX_WELD_TURN_DEG * span, BANNED, edge)
                tot = prev_cost[:, None] + edge
                arg = np.argmin(tot, axis=0)
                total = tot[arg, np.arange(len(idx))] + c
                memo["back"][k] = arg
                memo["bad"][k] = edge[arg, np.arange(len(idx))] >= BANNED  # its cheapest way in breaks a hard limit
            low = float(total.min())
            total = total - low
            old, old_off = memo["total"][k], float(memo["off"][k])
            prev_off += low
            memo["total"][k], memo["c"][k], memo["off"][k] = total, c, prev_off
            prev_cost, prev_idx, prev_c = total, idx, c
            k += 1
            if dirty[k - 1] or fresh or old is None:
                continue
            if np.all(np.abs(total - old) <= SAME_COST_REL * np.maximum(1.0, np.abs(total))):
                # the old pass from here on, its offsets shifted, up to the next changed position
                nxt = int(np.searchsorted(dirty_at, k))
                stop = int(dirty_at[nxt]) if nxt < dirty_at.size else m
                memo["off"][k:stop] += prev_off - old_off
                k = stop
                if k < m:
                    prev_cost, prev_c, prev_idx = memo["total"][k - 1], memo["c"][k - 1], allowed[k - 1]
                    prev_off = float(memo["off"][k - 1])
        no_pose_pos = set(np.flatnonzero(memo["no_pose"]).tolist())
        last = memo["total"][m - 1]
        path = np.empty(m, dtype=np.int64)
        kk = int(np.argmin(last))
        # Moves whose poses pass but that no pair of poses joins (e.g. the torch would turn more
        # than MAX_WELD_TURN_DEG inside a bead, or a joint would jump): the search still goes on
        # through the least bad pair, and the move is reported like one without a pose.
        no_edge = set()
        for k in range(m - 1, -1, -1):
            path[k] = allowed[k][kk]
            if memo["bad"][k][kk] and k not in no_pose_pos and k - 1 not in no_pose_pos:
                no_edge.add(int(seq[k]))
            if k:
                kk = int(memo["back"][k][kk])
        return path, float(last.min() + memo["off"][m - 1]), [int(seq[k]) for k in sorted(no_pose_pos)], sorted(no_edge)

    def _edge_grade_cached(self, i: int, prev_idx: np.ndarray, idx: np.ndarray, todo: np.ndarray) -> np.ndarray:
        """_edge_grade for the todo pairs of move i, remembered between search passes (an edge's
        answer depends only on its two poses; passes only ban states, or change which states of
        a move are looked at, which starts that move's memory afresh). Pairs _follow_path found
        the arm does not follow stay grade 2 whatever the memory."""
        entry = self._edge_cache.get(i)
        if entry is None or not (np.array_equal(entry[0], prev_idx) and np.array_equal(entry[1], idx)):
            entry = (prev_idx, idx, np.zeros(todo.shape, dtype=np.int8), np.zeros(todo.shape, dtype=bool))
            self._edge_cache[i] = entry
            for a, b in self._unfollowed.get(i, ()):
                pa, pb = np.flatnonzero(prev_idx == a), np.flatnonzero(idx == b)
                if pa.size and pb.size:
                    entry[2][pa[0], pb[0]], entry[3][pa[0], pb[0]] = 2, True
        _, _, grade, done = entry
        need = todo & ~done
        if need.any():
            grade[need] = self._edge_grade(i, prev_idx, idx, need)[need]
            done |= need
        # Pairs that turn too far inside a bead are followed along the move only when the search
        # may have to go through one: no pair it looks at keeps every rule (grade 0).
        deep = todo & (grade == 3)
        if deep.any() and not (grade[todo] == 0).any():
            grade[deep] = self._edge_grade(i, prev_idx, idx, deep, deep=True)[deep]
        return grade

    def _edge_grade(self, i: int, prev_idx: np.ndarray, idx: np.ndarray, todo: np.ndarray, deep: bool = False
                    ) -> np.ndarray:
        """Whether the robot really goes through the state pairs (prev, cur) of move i as the
        search counts them: 0 yes; 1 yes, but the torch turns more than MAX_WELD_TURN_DEG between
        two welding moves of a bead; 2 no; 3 the torch turns too far and the pair was not followed
        along the move (deep=False: _edge_grade_cached follows those only when needed). Pairs that
        turn the torch more than MIDPOINT_ABOVE_DEG are followed half way along the move (_follows);
        the search then follows the pairs it chose at every sample of the robot check
        (_follow_path)."""
        ca, cb = self.s_cand[prev_idx], self.s_cand[idx]
        ra, rbm = self.c_flange_rot[ca], self.c_flange_rot[cb]
        cos = np.clip((np.einsum("pij,cij->pc", ra, rbm) - 1.0) / 2.0, -1.0, 1.0)
        turn = np.degrees(np.arccos(cos))
        grade = np.zeros(todo.shape, dtype=np.int8)
        m0, m1 = self.moves[i - 1], self.moves[i]
        if m0.deposit and m1.deposit and m0.bead == m1.bead:
            grade[turn > MAX_WELD_TURN_DEG] = 1 if deep else 3
        pa, pc = np.nonzero(todo & (turn > MIDPOINT_ABOVE_DEG) & (grade != 3))
        if pa.size:
            good = self._follows(np.full(pa.size, i), prev_idx[pa], idx[pc], np.full(pa.size, 2))
            grade[pa[~good], pc[~good]] = 2
        return grade

    def _follows(self, move: np.ndarray, a: np.ndarray, b: np.ndarray, n: np.ndarray) -> np.ndarray:
        """Whether the arm goes from state a[k] to state b[k] along move[k] as the search counts
        it, followed at the n[k] - 1 points that split the move into n[k] equal parts (the
        orientation turned the shortest way, proportional to the path, as the robot check does):
        every point reachable and off the wrist singularity, and A1/A2/A4/A6 arriving at b's
        values, not a whole turn (360 deg) away. The joints follow the interpolated orientation,
        not the shortest way between the two end poses: near the wrist singularity A4/A6 can go
        the long way round."""
        ra, rbm = self.c_flange_rot[self.s_cand[a]], self.c_flange_rot[self.s_cand[b]]
        pair = np.repeat(np.arange(a.size), n - 1)  # one row per interior point
        k = np.arange(pair.size) - np.repeat(np.cumsum(n - 1) - (n - 1), n - 1) + 1
        s = k / n[pair]
        # rb.slerp, with the relative rotation's log taken once per pair, not once per point
        rel = rb.rotation_log(np.transpose(ra, (0, 2, 1)) @ rbm)
        r_s = ra[pair] @ rb.rotation_exp(rel[pair] * s[:, None])
        mv = move[pair]
        p_work = self.starts_work[mv] + s[:, None] * (self.ends_work[mv] - self.starts_work[mv])
        tcp_s = p_work @ self.rot_ww.T + self.off_ww
        q_s, reach = rb.inverse(self.m.dims, r_s, tcp_s - r_s @ self.tool_off, self.branch)
        qa, qb = self.s_q[a], self.s_q[b]

        def wrap(x):
            return (x + 180.0) % 360.0 - 180.0

        last = np.cumsum(n - 1) - 1  # each pair's last interior point
        first = last - (n - 2)
        same = np.ones(a.size, dtype=bool)
        for j in rb._UNWRAP:
            steps = wrap(np.diff(q_s[:, j], prepend=0.0))
            steps[first] = wrap(q_s[first, j] - qa[:, j])  # from the start pose to the first point
            through = np.add.reduceat(steps, first) + wrap(qb[:, j] - q_s[last, j])
            same &= np.abs(through - (qb[:, j] - qa[:, j])) < 1.0
        fine = reach & (np.abs(q_s[:, 4]) >= self.m.wrist_singularity_deg)
        return same & (np.add.reduceat((~fine).astype(int), first) == 0)

    def _follow_path(self, path: np.ndarray) -> int:
        """Follow the chosen path's pairs that turn the torch more than MIDPOINT_ABOVE_DEG at every
        point the robot check samples them at (each rb.ORI_SAMPLE_DEG of turn), not only half way.
        Near the wrist singularity A4/A6 swing within a fraction of a move: the Stanford bunny's
        L105 (121 deg turn, |A5| 50 and 68 deg at its ends, 4 deg inside) passed the half-way test
        and ended a whole A6 turn away from the planned state (36 moves past A6's limit). Done on
        the chosen pairs only, as the as-built test is (_search_built): every pair at every point
        made Benchy's search 2.6x slower. A pair that fails is grade 2 from then on; returns how
        many failed (the search then runs again)."""
        i = np.arange(1, len(path))
        a, b = path[:-1], path[1:]
        ra, rbm = self.c_flange_rot[self.s_cand[a]], self.c_flange_rot[self.s_cand[b]]
        turn = np.degrees(np.arccos(np.clip((np.einsum("kij,kij->k", ra, rbm) - 1.0) / 2.0, -1.0, 1.0)))
        n = np.ceil(turn / rb.ORI_SAMPLE_DEG - 1e-9).astype(int)
        todo = np.flatnonzero((turn > MIDPOINT_ABOVE_DEG) & (n > 2))  # n = 2: the half-way test was this one
        todo = todo[[(int(a[t]), int(b[t])) not in self._unfollowed.get(int(i[t]), ()) for t in todo]]
        if not todo.size:
            return 0
        good = self._follows(i[todo], a[todo], b[todo], n[todo])
        for t in todo[~good]:
            mv = int(i[t])
            self._unfollowed.setdefault(mv, set()).add((int(a[t]), int(b[t])))
            self._edge_cache.pop(mv, None)  # its grades are worked out again, with this pair at 2
            self._regraded.add(mv)
        return int((~good).sum())

    # --- result --------------------------------------------------------------------------------
    def _plan_for(self, path: np.ndarray) -> Plan:
        moves = []
        for i, p in enumerate(self.plan.moves):
            c = int(self.s_cand[path[i]])
            if not _free(p):
                moves.append(p)
                continue
            a, b, cc = matrix_to_abc(tuple(map(tuple, self.c_pose_rot[c])))
            moves.append(PlannedMove(p.move, Frame(p.pose.x, p.pose.y, p.pose.z, a, b, cc), p.vel_m_s, float(self.c_turn[c])))
        return replace(self.plan, moves=moves, branch=self.branch,
                       reference_joints=tuple(float(x) for x in self.s_q[path[0]]))

    def run(self) -> tuple[Plan, rb.RobotCheck]:
        prep = (self._candidates, self._branch, self._states, self._feasibility)
        progress.phase("poses", "Preparing torch poses", len(prep))
        for k, step in enumerate(prep):
            progress.advance(k)
            step()
        best = None
        rounds = 0
        for rounds in range(1, REPAIR_ROUNDS + 1):
            progress.set_round(rounds, REPAIR_ROUNDS)
            self.passes = 0
            path = self._search_built()
            plan = self._plan_for(path)
            check = rb.check_path(self.tp, plan, self.cfg)
            errors = [i for i in check.view["issues"] if i["severity"] == "error"]
            if best is None or len(errors) < best[2]:
                best = (path, plan, len(errors), check, list(self.no_pose), list(self.no_edge))
            if not errors:
                break
            # Ban the chosen pose of every free move the check failed on (and the move before it:
            # the orientation is interpolated from there), then search again.
            hit = set()
            for e in errors:
                for mv in range(e["move"], e.get("last_move", e["move"]) + 1):
                    hit.update((mv - 1, mv))
            # A long program: the turns away from the coarse answer may hold the way out, so the
            # failed stretch searches every turn from now on.
            changed = self._open({mv for mv in hit if 0 <= mv < len(self.moves)})
            for mv in sorted(hit):
                if 0 <= mv < len(self.moves) and _free(self.plan.moves[mv]):
                    st = path[mv]
                    if not self.banned[st]:
                        self.banned[st] = changed = True
            if not changed:
                break
        path, plan, _, check, no_pose, no_edge = best  # type: ignore[misc]
        self._report(path, check, rounds, no_pose, no_edge)
        return plan, check

    def _edge_break(self, path: np.ndarray, i: int) -> tuple[float | None, str | None]:
        """What the chosen poses of moves i-1 and i break of the search's edge rules: the torch turn
        inside a bead when that is over MAX_WELD_TURN_DEG (else None), and the joint motion problem
        (a jump, or A4/A6 the long way round / through the wrist singularity), else None."""
        a, b = path[i - 1], path[i]
        ra, rbm = self.c_flange_rot[self.s_cand[a]], self.c_flange_rot[self.s_cand[b]]
        turn = math.degrees(math.acos(max(-1.0, min(1.0, (float(np.einsum("ij,ij->", ra, rbm)) - 1.0) / 2.0))))
        m0, m1 = self.moves[i - 1], self.moves[i]
        weld = turn if m0.deposit and m1.deposit and m0.bead == m1.bead and turn > MAX_WELD_TURN_DEG else None
        dq = np.abs(self.s_q[b] - self.s_q[a])
        if dq.max() > MAX_JOINT_STEP_DEG:
            k = int(np.argmax(dq))
            return weld, f"A{k + 1} jumping {dq[k]:.0f} deg from the move before"
        if weld is None or self._edge_grade(i, np.array([a]), np.array([b]), np.ones((1, 1), dtype=bool), deep=True)[0, 0] == 2:
            return weld, "A4/A6 going the long way round (or through the wrist singularity) from the move before"
        return weld, None

    def _consequences(self, path: np.ndarray, check: rb.RobotCheck, causes: dict[int, int]) -> int:
        """Joint-limit errors that follow from an earlier move without a workable pose.

        After such a move the least bad pose leaves the check counting A4/A6 (or A1/A2) whole
        turns away from the poses the search planned. Every later move then fails "A6 outside its
        limits" although its planned pose is inside them. Those errors stay errors (nothing is
        hidden; the robot really would stop there), but they say what they follow from. Returns
        how many were marked."""
        actual = check.move_joints
        if actual is None or not causes:
            return 0
        planned = self.s_q[path]
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        turns = np.where(np.isfinite(actual), np.round((np.nan_to_num(actual) - planned) / 360.0), 0.0)
        cause_moves = np.array(sorted(causes))
        by_text = {(d.source.line, d.message): k for k, d in enumerate(check.diagnostics)
                   if d.code == "ROBOT_JOINT_LIMIT" and d.source is not None}
        marked = 0
        for issue in check.view["issues"]:
            if issue["kind"] != "joint_limit" or issue["severity"] != "error":
                continue
            m0 = issue["move"]
            q = actual[m0]
            if not np.isfinite(q).all():
                continue
            over = np.flatnonzero((q < lo) | (q > hi))
            if not over.size or not all(j in rb._UNWRAP and turns[m0, j] != 0 and lo[j] <= planned[m0, j] <= hi[j] for j in over):
                continue  # a joint the plan itself has outside its limits: a failure of its own
            j = int(over[0])
            start = m0
            while start > 0 and turns[start - 1, j] == turns[m0, j]:
                start -= 1
            near = cause_moves[(cause_moves >= start - 1) & (cause_moves <= m0)]
            if not near.size:
                continue  # the count went off somewhere else: not explained, left as it is
            c = int(near[-1]) if near[-1] <= start else int(near[0])
            n = int(abs(turns[m0, j]))
            joints = "/".join(f"A{k + 1}" for k in over)
            why = (f"from there on the check counts {joints} {n} turn(s) ({360 * n} deg) away from the planned poses, "
                   "which are inside the limits")
            line = causes[c]
            old = issue["message"]
            if c == m0:
                count = issue.get("last_move", m0) - m0
                if not count:
                    continue  # only the move itself: a failure of its own
                text = (f"{old}. Only L{line} fails on its own (no workable pose there, see ROBOT_POSE_INFEASIBLE); "
                        f"the {joints} errors on the {count} move(s) after it follow from it: {why}")
            else:
                text = f"{old}: follows from L{line} (no workable pose there, see ROBOT_POSE_INFEASIBLE): {why}"
            issue["message"] = text
            issue["consequence_of"] = {"move": c, "line": line}
            k = by_text.get((issue["line"], old))
            if k is not None:
                check.diagnostics[k] = replace(check.diagnostics[k], message=text)
            marked += 1
        return marked

    def _report(self, path: np.ndarray, check: rb.RobotCheck, rounds: int, no_pose: list[int],
                no_edge: list[int] | None = None) -> None:
        no_edge = no_edge or []
        free = np.array([_free(p) for p in self.plan.moves])
        q = self.s_q[path]
        cand = self.s_cand[path]
        a5 = np.abs(q[:, 4])
        margin = np.minimum(q - self.limits[:, 0], self.limits[:, 1] - q)
        j_tight = int(np.argmin(margin.min(axis=0)))
        # The configured turn (what the plan had before) at the same moves, for comparison.
        default_c = np.flatnonzero(self.c_default)
        dflt_ok = self.c_ok[default_c]
        dflt_a5 = np.abs(self.c_q[default_c, 4])
        moved = int((free & ~self.c_default[cand]).sum())
        turns = self.c_turn[cand][free]
        steps = np.abs((np.diff(turns) + 180.0) % 360.0 - 180.0) if turns.size > 1 else np.zeros(0)
        view: dict[str, Any] = {
            "status": "optimised",
            "free_moves": int(free.sum()),
            "turn_step_deg": TURN_STEP_DEG,
            "candidates": int(len(self.c_move)),
            "branch": rb.branch_name(self.branch),
            "rounds": rounds,
            "moved_from_configured_turn": moved,
            "min_abs_a5_deg": round(float(a5.min()), 2),
            "configured_turn_min_abs_a5_deg": round(float(dflt_a5[self.c_reach[default_c]].min()), 2)
            if self.c_reach[default_c].any() else None,
            "configured_turn_infeasible_moves": int((~dflt_ok).sum()),
            "tightest_joint": f"A{j_tight + 1}",
            "tightest_margin_deg": round(float(margin[:, j_tight].min()), 2),
            "max_turn_step_deg": round(float(steps.max()), 1) if steps.size else 0.0,
        }
        trade = []
        if view["configured_turn_infeasible_moves"]:
            trade.append(f"the configured turn fails a hard limit on {view['configured_turn_infeasible_moves']} move(s); "
                         f"{moved} move(s) use another turn")
        trade.append(f"|A5| at least {view['min_abs_a5_deg']:g} deg (comfort {COMFORT_A5_DEG:g}; configured turn: "
                     f"{view['configured_turn_min_abs_a5_deg']} deg)")
        trade.append(f"closest to a joint limit: {view['tightest_joint']}, {view['tightest_margin_deg']:g} deg inside")
        if steps.size:
            trade.append(f"the turn changes by up to {view['max_turn_step_deg']:g} deg between neighbouring moves")
        speed = [i for i in check.view["issues"] if i["kind"] == "joint_speed"]
        if speed:
            trade.append(f"estimated joint speed above [robot] max_speed_deg_s on {len(speed)} stretch(es), accepted to keep "
                         "the hard limits (an estimate from $VEL.CP that ignores the orientation speed; the controller slows down)")
        view["tradeoffs"] = trade
        problems = []
        for i in no_pose:
            reasons = [self.c_why[c] for c in np.flatnonzero(self.c_move == i) if self.c_why[c]]
            common = max(set(reasons), key=reasons.count) if reasons else "the move before / after forces a jump"
            problems.append({"move": i, "line": self.moves[i].source.line, "reason": common})
        # A move no pair of poses joins to the one before: a joint problem is an error where the
        # check fails on that move too (the check follows the arm, so elsewhere the plan's turn
        # count was only a representation); a torch turn over MAX_WELD_TURN_DEG inside a bead is a
        # weld-quality warning: the arm can do it, the bead may not like it.
        failing = set()
        for issue in check.view["issues"]:
            if issue["severity"] == "error" and issue.get("move") is not None:
                failing.update(range(issue["move"], issue.get("last_move", issue["move"]) + 1))
        for i in no_edge:
            weld, joint = self._edge_break(path, i)
            if joint is not None and i in failing:
                problems.append({"move": i, "line": self.moves[i].source.line,
                                 "reason": f"no pair of poses joins it to the move before; the least bad needs {joint}"})
            if weld is not None:
                check.diagnostics.append(Diagnostic(
                    Severity.WARNING, "ROBOT_WELD_TURN",
                    f"the torch turns {weld:.0f} deg about the wire inside a bead (the search keeps it under "
                    f"{MAX_WELD_TURN_DEG:g} deg where it can): no smaller turn here gets past the search's hard limits. The arm "
                    "can do it; check what it does to the bead, or change the tool axes", self.moves[i].source))
        problems.sort(key=lambda p: p["move"])
        view["no_pose"] = problems[:100]
        view["no_pose_moves"] = len(problems)
        view["consequence_errors"] = self._consequences(path, check, {p["move"]: p["line"] for p in problems})
        check.view["optimiser"] = view
        msg = (f"turn about the wire chosen for {view['free_moves']} move(s) ({TURN_STEP_DEG:g} deg steps, "
               f"{rb.branch_name(self.branch)}, {rounds} search round(s)): " + "; ".join(trade))
        check.diagnostics.insert(1, Diagnostic(Severity.INFO, "ROBOT_POSE_OPTIMISED", msg))
        for p in self._runs(problems):
            first, last, reason = p
            where = f"L{first['line']}" + (f"-L{last['line']}" if last is not first else "")
            what = (f"most turns fail with {reason}" if not reason.startswith("no pair")
                    else reason)
            check.diagnostics.append(Diagnostic(
                Severity.ERROR, "ROBOT_POSE_INFEASIBLE",
                f"no turn about the wire gives a pose that passes the robot check ({where}): {what}. Change the tool "
                "axis (the slicer's tilt), the part's place or the cell; nothing was bent",
                self.moves[first["move"]].source))

    @staticmethod
    def _runs(problems: list[dict]) -> list[tuple[dict, dict, str]]:
        out: list[list] = []
        for p in problems:
            if out and p["move"] == out[-1][1]["move"] + 1 and p["reason"] == out[-1][2]:
                out[-1][1] = p
            else:
                out.append([p, p, p["reason"]])
        return [tuple(x) for x in out]  # type: ignore[misc]
