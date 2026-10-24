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
        idx = np.flatnonzero(c_ok)
        if idx.size and self.cfg.section("process").usable:
            scene = rb.AsBuilt(self.moves, self.starts_work, self.ends_work, self.cfg.process())
            if scene.dep.any():
                fk = rb.forward(self.m.dims, self.c_q[idx])
                segs = scene.link_segments(fk, self.c_tcp[idx], self.to_work, self.capsules, self.m)
                hit, info, *_ = scene.link_hits(segs, self.c_move[idx], np.ones(idx.size, dtype=bool))
                bad = np.flatnonzero(hit)
                self.c_why[idx[bad]] = [f"as-built collision: {info[int(i)]}" for i in bad]
                c_ok[idx[bad]] = False
        self.c_ok = c_ok
        self.banned = np.zeros(len(self.s_cand), dtype=bool)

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
        for i in range(n_moves):
            idx = np.arange(bounds[i], bounds[i + 1])
            c = node[idx].copy()
            if (c >= BANNED).all():
                self.no_pose.append(i)
                c = np.minimum(c, NO_POSE + (c - BANNED).clip(0, 1e5))  # least bad: the check reports it
            if prev_cost is None:
                total = c
                back.append(np.full(len(idx), -1))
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
                edge = np.where(open_ & ~self._edges_ok(i, prev_idx, idx, open_), BANNED, edge)
                tot = prev_cost[:, None] + edge
                arg = np.argmin(tot, axis=0)
                total = tot[arg, np.arange(len(idx))] + c
                back.append(arg)
            prev_cost, prev_idx, prev_c = total, idx, c
        path = np.empty(n_moves, dtype=np.int64)
        k = int(np.argmin(prev_cost))
        for i in range(n_moves - 1, -1, -1):
            path[i] = bounds[i] + k
            if i:
                k = int(back[i][k])
        self.total_cost = float(prev_cost.min())
        return path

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
            path = self._search()
            plan = self._plan_for(path)
            check = rb.check_path(self.tp, plan, self.cfg)
            errors = [i for i in check.view["issues"] if i["severity"] == "error"]
            if best is None or len(errors) < best[2]:
                best = (path, plan, len(errors), check, list(self.no_pose))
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
        path, plan, _, check, no_pose = best  # type: ignore[misc]
        self._report(path, check, rounds, no_pose)
        return plan, check

    def _report(self, path: np.ndarray, check: rb.RobotCheck, rounds: int, no_pose: list[int]) -> None:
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
            "no_pose_moves": len(no_pose),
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
                         "the hard limits (an estimate from $VEL.CP; the controller slows down)")
        view["tradeoffs"] = trade
        problems = []
        for i in no_pose:
            reasons = [self.c_why[c] for c in np.flatnonzero(self.c_move == i) if self.c_why[c]]
            common = max(set(reasons), key=reasons.count) if reasons else "the move before / after forces a jump"
            problems.append({"move": i, "line": self.moves[i].source.line, "reason": common})
        view["no_pose"] = problems[:100]
        check.view["optimiser"] = view
        msg = (f"turn about the wire chosen for {view['free_moves']} move(s) ({TURN_STEP_DEG:g} deg steps, "
               f"{rb.branch_name(self.branch)}, {rounds} search round(s)): " + "; ".join(trade))
        check.diagnostics.insert(1, Diagnostic(Severity.INFO, "ROBOT_POSE_OPTIMISED", msg))
        for p in self._runs(problems):
            first, last, reason = p
            where = f"L{first['line']}" + (f"-L{last['line']}" if last is not first else "")
            check.diagnostics.append(Diagnostic(
                Severity.ERROR, "ROBOT_POSE_INFEASIBLE",
                f"no turn about the wire gives a pose that passes the robot check ({where}): most turns fail with "
                f"{reason}. Change the tool axis (the slicer's tilt), the part's place or the cell; nothing was bent",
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
