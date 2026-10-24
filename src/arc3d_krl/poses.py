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

from . import robot as rb
from .config import CellConfig
from .diagnostics import Diagnostic, Severity
from .frames import Frame, matrix_to_abc
from .orientation import default_turn, tool_rotation
from .plan import Plan, PlannedMove
from .toolpath import Toolpath

TURN_STEP_DEG = 15.0
COMFORT_A5_DEG = 30.0  # |A5| below this costs (the check's limits are far lower)
LIMIT_MARGIN_DEG = 10.0  # a joint closer than this to a limit costs
W_A5, W_LIMIT, W_MOTION, W_SPEED, W_DEFAULT = 4.0, 2.0, 1.0, 20.0, 0.25
MAX_WELD_TURN_DEG = 35.0  # the torch may turn this much between two welding moves of a bead, not more
MIDPOINT_ABOVE_DEG = 10.0  # pairs of poses further apart than this are checked half way along the move
MAX_JOINT_STEP_DEG = 180.0  # between neighbouring moves; beyond it the turn direction is ambiguous
BANNED = 1e9  # cost of a state that fails a hard limit
NO_POSE = 1e6  # node cost when no state of a move is feasible (the search must still go on)
REPAIR_ROUNDS = 3
AS_BUILT_SPREAD = 2  # a chosen pose that hits the part: test every candidate this many moves either side too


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

    # --- candidates ----------------------------------------------------------------------
    def _candidates(self) -> None:
        orient = self.cfg.orientation()
        turns = np.arange(0.0, 360.0, TURN_STEP_DEG)
        rot_cache: dict[tuple, np.ndarray] = {}
        move_of, turn, rots, default = [], [], [], []
        for i, p in enumerate(self.plan.moves):
            tool = p.move.tool
            if tool is None:
                options = [(None, np.array(orient.rotation), True)]
            elif tool.turn_deg is not None:
                options = [(tool.turn_deg, None, True)]
            else:
                pref = default_turn(tool.axis, orient.rotation, self.torch_axis)
                near = float(turns[np.argmin(np.abs((turns - pref + 180.0) % 360.0 - 180.0))])
                options = [(float(t), None, t == near) for t in turns]
            for t, r, is_default in options:
                if r is None:
                    key = (tool.axis, t)  # type: ignore[union-attr]
                    if key not in rot_cache:
                        rot_cache[key] = np.array(tool_rotation(tool.axis, t, self.torch_axis))  # type: ignore[union-attr]
                    r = rot_cache[key]
                move_of.append(i)
                turn.append(t)
                rots.append(r)
                default.append(is_default)
        self.c_move = np.array(move_of)
        self.c_turn = np.array([np.nan if t is None else t for t in turn])
        self.c_default = np.array(default)
        tool_work = np.array(rots)  # tool frame in the work frame
        ends = np.array([m.end for m in self.moves], dtype=float)
        self.c_tcp = ends[self.c_move] @ self.rot_ww.T + self.off_ww  # ROBROOT
        self.c_pose_rot = self.work_rot @ tool_work  # tool frame in BASE
        self.c_flange_rot = self.base_rot @ self.c_pose_rot @ self.tool_rot.T
        self.c_flange = self.c_tcp - self.c_flange_rot @ self.tool_off
        self.starts_work = np.array([m.start if m.start is not None else m.end for m in self.moves], dtype=float)
        self.ends_work = ends

    # --- branch and joint states -------------------------------------------------------------
    def _branch(self) -> None:
        dims, sing = self.m.dims, self.m.wrist_singularity_deg
        best = None
        for b in range(len(rb.BRANCHES)):
            q, reach = rb.inverse(dims, self.c_flange_rot, self.c_flange, b)
            ok = reach & (np.abs(q[:, 4]) >= sing) & self._inside_some_turn(q)
            covered = np.zeros(len(self.moves), dtype=bool)
            covered[self.c_move[ok]] = True
            first = np.flatnonzero(self.c_move == 0)
            q0 = q[first].copy()
            q0[:, rb._UNWRAP] = rb._nearest_turn(q0[:, rb._UNWRAP], self.ref[rb._UNWRAP])
            closeness = float(np.min(np.abs(q0 - self.ref).sum(axis=1) + np.where(ok[first], 0.0, 1e4)))
            key = (-int(covered.sum()), closeness)
            if best is None or key < best[0]:
                best = (key, b, q, reach)
        _, self.branch, self.c_q, self.c_reach = best  # type: ignore[misc]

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
        """Expand each candidate into its joint representations inside the limits."""
        lo, hi = self.limits[:, 0], self.limits[:, 1]
        s_cand, s_q = [], []
        for ks in itertools.product((-1, 0, 1), repeat=len(rb._UNWRAP)):
            q = self.c_q.copy()
            q[:, rb._UNWRAP] += 360.0 * np.array(ks)
            ok = np.all((q >= lo) & (q <= hi), axis=1)
            idx = np.flatnonzero(ok | (np.array(ks) == 0).all())  # keep the base representation always
            s_cand.append(idx)
            s_q.append(q[idx])
        cand = np.concatenate(s_cand)
        order = np.argsort(cand, kind="stable")
        self.s_cand = cand[order]
        self.s_q = np.concatenate(s_q)[order]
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
        self._edge_cache: dict[int, tuple[np.ndarray, np.ndarray]] = {}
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
            if not failed.size:
                return path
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
        """Cheapest sequence of states, one per move (indices into the state arrays)."""
        node = self._node_cost()
        n_moves = len(self.moves)
        bounds = np.searchsorted(self.s_move, np.arange(n_moves + 1))
        vmax = np.array(self.m.max_speed_deg_s) if self.m.max_speed_deg_s else None
        lengths = np.linalg.norm(self.ends_work - self.starts_work, axis=1)
        vel = np.array([p.vel_m_s * 1000.0 for p in self.plan.moves])
        self.no_pose: list[int] = []
        prev_cost = prev_idx = prev_c = None
        back: list[np.ndarray] = []
        back_bad: list[np.ndarray] = []  # per state: its cheapest way in breaks a hard limit of the edge
        for i in range(n_moves):
            idx = np.arange(bounds[i], bounds[i + 1])
            c = node[idx].copy()
            if (c >= BANNED).all():
                self.no_pose.append(i)
                c = np.minimum(c, NO_POSE + (c - BANNED).clip(0, 1e5))  # least bad: the check reports it
            if prev_cost is None:
                total = c
                back.append(np.full(len(idx), -1))
                back_bad.append(np.zeros(len(idx), dtype=bool))
            else:
                dq = np.abs(self.s_q[idx][None, :, :] - self.s_q[prev_idx][:, None, :])  # (prev, cur, 6)
                # as the check samples the move: every SAMPLE_MM of path and every ORI_SAMPLE_DEG of turn
                ra_, rc_ = self.c_flange_rot[self.s_cand[prev_idx]], self.c_flange_rot[self.s_cand[idx]]
                cos_ = np.clip((np.einsum("pij,cij->pc", ra_, rc_) - 1.0) / 2.0, -1.0, 1.0)
                samples = np.maximum(1, np.maximum(math.ceil(lengths[i] / rb.SAMPLE_MM - 1e-9),
                                                   np.ceil(np.degrees(np.arccos(cos_)) / rb.ORI_SAMPLE_DEG - 1e-9)))[:, :, None]
                t = max(lengths[i] / max(vel[i], 1e-9), 1e-3)
                if vmax is not None:
                    motion = (dq / vmax).sum(axis=2)
                    ratio = (dq / (vmax * t)).max(axis=2)
                    edge = W_MOTION * motion + W_SPEED * np.maximum(0.0, ratio - 1.0) ** 2
                else:
                    edge = W_MOTION * dq.sum(axis=2) / 300.0
                jump = (dq.max(axis=2) > MAX_JOINT_STEP_DEG) | (dq.max(axis=2) / samples[:, :, 0] > rb.JOINT_FLIP_DEG)
                edge = np.where(jump, BANNED, edge)
                # prev_c / c: node costs after relaxing a move without any feasible state, so the
                # edges into and out of the least bad pose are still checked for the turn count
                open_ = (edge < BANNED) & (prev_c < BANNED)[:, None] & (c < BANNED)[None, :]
                edge = np.where(open_ & ~self._edges_ok_cached(i, prev_idx, idx, open_), BANNED, edge)
                tot = prev_cost[:, None] + edge
                arg = np.argmin(tot, axis=0)
                total = tot[arg, np.arange(len(idx))] + c
                back.append(arg)
                back_bad.append(edge[arg, np.arange(len(idx))] >= BANNED)
            prev_cost, prev_idx, prev_c = total, idx, c
        path = np.empty(n_moves, dtype=np.int64)
        k = int(np.argmin(prev_cost))
        # Moves whose poses pass but that no pair of poses joins (e.g. the torch would turn more
        # than MAX_WELD_TURN_DEG inside a bead, or a joint would jump): the search still goes on
        # through the least bad pair, and the move is reported like one without a pose.
        no_edge = set()
        for i in range(n_moves - 1, -1, -1):
            path[i] = bounds[i] + k
            if back_bad[i][k] and i not in self.no_pose and i - 1 not in self.no_pose:
                no_edge.add(i)
            if i:
                k = int(back[i][k])
        self.no_edge = sorted(no_edge)
        self.total_cost = float(prev_cost.min())
        return path

    def _edges_ok_cached(self, i: int, prev_idx: np.ndarray, idx: np.ndarray, todo: np.ndarray) -> np.ndarray:
        """_edges_ok for the todo pairs of move i, remembered between search rounds (an edge's
        answer depends only on its two poses; rounds only ban states)."""
        ok, done = self._edge_cache.setdefault(i, (np.ones(todo.shape, dtype=bool), np.zeros(todo.shape, dtype=bool)))
        need = todo & ~done
        if need.any():
            ok[need] = self._edges_ok(i, prev_idx, idx, need)[need]
            done |= need
        return ok

    def _edges_ok(self, i: int, prev_idx: np.ndarray, idx: np.ndarray, todo: np.ndarray) -> np.ndarray:
        """Which state pairs (prev, cur) of move i the robot really goes through as the search
        counts them. The orientation is interpolated along the move, and the joints follow that
        path, not the shortest way between the two end poses: near the wrist singularity A4/A6 can
        go the long way round, which would put them a turn (360 deg) away from the state. Pairs
        that turn the torch more than MIDPOINT_ABOVE_DEG are checked at the move's midpoint;
        between two welding moves of a bead the torch may turn at most MAX_WELD_TURN_DEG."""
        ca, cb = self.s_cand[prev_idx], self.s_cand[idx]
        ra, rbm = self.c_flange_rot[ca], self.c_flange_rot[cb]
        cos = np.clip((np.einsum("pij,cij->pc", ra, rbm) - 1.0) / 2.0, -1.0, 1.0)
        turn = np.degrees(np.arccos(cos))
        ok = np.ones(todo.shape, dtype=bool)
        m0, m1 = self.moves[i - 1], self.moves[i]
        if m0.deposit and m1.deposit and m0.bead == m1.bead:
            ok &= turn <= MAX_WELD_TURN_DEG
        pa, pc = np.nonzero(todo & ok & (turn > MIDPOINT_ABOVE_DEG))
        if not pa.size:
            return ok
        r_mid = rb.slerp(ra[pa], rbm[pc], np.full(pa.size, 0.5))
        mid_work = (self.starts_work[i] + self.ends_work[i]) / 2.0
        tcp_mid = mid_work @ self.rot_ww.T + self.off_ww
        q_mid, reach = rb.inverse(self.m.dims, r_mid, tcp_mid - r_mid @ self.tool_off, self.branch)
        qa, qb = self.s_q[prev_idx][pa], self.s_q[idx][pc]

        def wrap(x):
            return (x + 180.0) % 360.0 - 180.0

        same = np.ones(pa.size, dtype=bool)
        for j in rb._UNWRAP:
            through = wrap(q_mid[:, j] - qa[:, j]) + wrap(qb[:, j] - q_mid[:, j])
            same &= np.abs(through - (qb[:, j] - qa[:, j])) < 1.0
        good = reach & same & (np.abs(q_mid[:, 4]) >= self.m.wrist_singularity_deg)
        ok[pa[~good], pc[~good]] = False
        return ok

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
        self._candidates()
        self._branch()
        self._states()
        self._feasibility()
        best = None
        rounds = 0
        for rounds in range(1, REPAIR_ROUNDS + 1):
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
            changed = False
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
        if weld is None or not self._edges_ok(i, np.array([a]), np.array([b]), np.ones((1, 1), dtype=bool))[0, 0]:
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
