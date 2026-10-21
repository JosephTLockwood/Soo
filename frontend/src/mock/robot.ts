// Mock robot simulation for mock mode: a KUKA-style 6-axis arm (a3 offset, spherical wrist),
// solved geometrically (elbow up), plus a crude as-built collision check of the torch against
// beads already deposited. Shapes follow docs/API.md "Robot simulation". MOCK FIXTURE only:
// good enough to exercise the UI, never a real reach or collision check.

import type { CellBox, ConfigView, Move, RobotIssue, RobotSample, RobotView, Severity, Vec3 } from "@/api/types";

export type Dims = { d1: number; a1: number; a2: number; a3: number; d4: number; d6: number };

const DEG = 180 / Math.PI;
/** mock-only: warn when a joint comes this close to a limit */
const NEAR_LIMIT_DEG = 5;
/** torch body radius used by the mock as-built check */
const TORCH_RADIUS_MM = 12;
/** nozzle bottom above the wire tip */
const STICKOUT_MM = 15;

const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a: Vec3, k: number): Vec3 => [a[0] * k, a[1] * k, a[2] * k];
const len = (a: Vec3) => Math.hypot(a[0], a[1], a[2]);
const unit = (a: Vec3): Vec3 => mul(a, 1 / (len(a) || 1));
const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

function num(v: unknown, d: number) {
  return typeof v === "number" && Number.isFinite(v) ? v : d;
}

export interface SolveResult {
  joints: number[];
  points: Vec3[];
  flange_x: Vec3;
  flange_z: Vec3;
  reachable: boolean;
}

/**
 * Forward kinematics of the arm in the robot base frame for A1..A3 and a straight wrist
 * (A4 = A6 = 0): returns [base, A2 centre, A3 centre, wrist, flange]. Used by the tests to
 * pin the geometry (home = flange at (a1 + d4 + d6, 0, d1 + a2 + a3)).
 */
export function forwardArm(j: number[], d: Dims): Vec3[] {
  const a1 = j[0] / DEG;
  const phi1 = -j[1] / DEG; // upper arm elevation
  const psi = phi1 - j[2] / DEG; // d4 axis elevation
  const radial: Vec3 = [Math.cos(a1), Math.sin(a1), 0];
  const along = (phi: number): Vec3 => add(mul(radial, Math.cos(phi)), [0, 0, Math.sin(phi)]);
  const shoulder: Vec3 = add(mul(radial, d.a1), [0, 0, d.d1]);
  const elbow = add(shoulder, mul(along(phi1), d.a2));
  const fore = along(psi);
  const up = along(psi + Math.PI / 2);
  const wrist = add(elbow, add(mul(fore, d.d4), mul(up, d.a3)));
  const tilt = psi - j[4] / DEG;
  const flange = add(wrist, mul(along(tilt), d.d6));
  return [[0, 0, 0], shoulder, elbow, wrist, flange];
}

/**
 * Inverse kinematics for one TCP. The torch is straight along the flange X axis
 * (`torchAxis`, the wire direction in the work frame), `toolLen` mm from flange to TCP.
 */
export function solve(tcp: Vec3, base: Vec3, d: Dims, torchAxis: Vec3, toolLen: number): SolveResult {
  const flange_x = unit(torchAxis);
  const flange = sub(tcp, mul(flange_x, toolLen));
  const wrist = sub(flange, mul(flange_x, d.d6));
  const w = sub(wrist, base);
  const a1 = Math.atan2(w[1], w[0]);
  const radial: Vec3 = [Math.cos(a1), Math.sin(a1), 0];
  const along = (phi: number): Vec3 => add(mul(radial, Math.cos(phi)), [0, 0, Math.sin(phi)]);
  const shoulder = add(base, add(mul(radial, d.a1), [0, 0, d.d1]));
  const rho = Math.hypot(w[0], w[1]) - d.a1;
  const hz = w[2] - d.d1;
  const L1 = d.a2;
  const L2 = Math.hypot(d.a3, d.d4);
  const gamma = Math.atan2(d.a3, d.d4); // the wrist sits above the d4 axis by a3
  let D = Math.hypot(rho, hz);
  const reachable = D <= L1 + L2 - 0.5 && D >= Math.abs(L1 - L2) + 0.5;
  D = Math.min(Math.max(D, Math.abs(L1 - L2) + 0.5), L1 + L2 - 0.5);
  const c = (D * D - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  const q = Math.acos(Math.max(-1, Math.min(1, c)));
  const phi1 = Math.atan2(hz, rho) + Math.atan2(L2 * Math.sin(q), L1 + L2 * Math.cos(q));
  const elbow = add(shoulder, mul(along(phi1), L1));
  // out of reach: draw the arm stretched toward the target
  const toWrist = reachable ? sub(wrist, elbow) : mul(unit(sub(wrist, elbow)), L2);
  const wristDrawn = add(elbow, toWrist);
  const psi = Math.atan2(toWrist[2], dot(toWrist, radial)) - gamma; // d4 axis elevation
  const fore = along(psi);
  const a5 = Math.acos(Math.max(-1, Math.min(1, dot(fore, flange_x)))) * DEG;
  const joints = [a1 * DEG, -phi1 * DEG, (phi1 - psi) * DEG, 0, a5, -a1 * DEG];
  const flangeDrawn = add(wristDrawn, mul(flange_x, d.d6));
  const tcpDrawn = add(flangeDrawn, mul(flange_x, toolLen));
  const flange_z = unit(cross(flange_x, radial));
  return { joints, points: [base, shoulder, elbow, wristDrawn, flangeDrawn, tcpDrawn], flange_x, flange_z, reachable };
}

function cfgSection(cfg: ConfigView, name: string) {
  return cfg.sections.find((s) => s.name === name);
}

/** [cell] boxes are in ROBROOT mm (like the real config); RobotView.cell is in the work frame. */
export function cellBoxes(cfg: ConfigView, base: Vec3 | null): CellBox[] {
  const v = cfgSection(cfg, "cell");
  if (!v || v.status === "unknown" || !base) return [];
  const boxes = v.values.boxes;
  if (!Array.isArray(boxes)) return [];
  return boxes
    .filter((b): b is CellBox => !!b && typeof b === "object" && Array.isArray((b as CellBox).min) && Array.isArray((b as CellBox).max))
    .map((b) => ({ name: b.name, min: add(b.min, base), max: add(b.max, base) }));
}

const notChecked = (reason: string, cfg: ConfigView, base: Vec3 | null): RobotView => ({
  status: "not_checked",
  reason,
  model: null,
  base_in_work: base ? { x: base[0], y: base[1], z: base[2], a: 0, b: 0, c: 0 } : null,
  home_joints: null,
  samples: [],
  issues: [],
  summary: { min_abs_a5_deg: null, joint_ranges_used_deg: null, branch: null, as_built: "not_checked" },
  cell: cellBoxes(cfg, base),
});

interface Deposit {
  p: Vec3;
  move: number;
  bead: number | null;
  layer: number | null;
}

/** Points along every deposit move, bucketed in a coarse grid for neighbour queries. */
function depositGrid(moves: Move[], step: number, cell: number) {
  const grid = new Map<string, Deposit[]>();
  let count = 0;
  const key = (p: Vec3) => `${Math.floor(p[0] / cell)},${Math.floor(p[1] / cell)},${Math.floor(p[2] / cell)}`;
  for (const m of moves) {
    if (!m.deposit || !m.start) continue;
    const L = len(sub(m.end, m.start));
    const n = Math.max(1, Math.ceil(L / step));
    for (let k = 0; k <= n; k++) {
      const p = add(m.start, mul(sub(m.end, m.start), k / n));
      const kk = key(p);
      const list = grid.get(kk);
      const d = { p, move: m.id, bead: m.bead, layer: m.layer };
      if (list) list.push(d);
      else grid.set(kk, [d]);
      count++;
    }
  }
  const near = (p: Vec3, r: number, beforeMove: number, zTol: number): Deposit | null => {
    const cx = Math.floor(p[0] / cell), cy = Math.floor(p[1] / cell), cz = Math.floor(p[2] / cell);
    for (let i = -1; i <= 1; i++)
      for (let j = -1; j <= 1; j++)
        for (let k = -1; k <= 1; k++) {
          const list = grid.get(`${cx + i},${cy + j},${cz + k}`);
          if (!list) continue;
          // only material at or above this torch point counts: what lies below is what we build on
          for (const d of list) if (d.move < beforeMove && d.p[2] + zTol > p[2] && len(sub(d.p, p)) < r) return d;
        }
    return null;
  };
  return { count, near };
}

export function simulateRobot(
  moves: Move[],
  cfg: ConfigView,
  base: Vec3 | null,
  gcodeFailed: boolean,
  torchAxis: Vec3 | null,
): RobotView {
  const sec = cfgSection(cfg, "robot");
  if (!sec) return notChecked("no [robot] section in the config", cfg, base);
  if (sec.status === "unknown") return notChecked("[robot] is unknown", cfg, base);
  if (!base) return notChecked("[base] is unknown, so the robot position is unknown", cfg, base);
  const tool = cfgSection(cfg, "tool");
  if (!tool || tool.status === "unknown" || !torchAxis) return notChecked("[tool] or [orientation] is unknown", cfg, base);
  if (gcodeFailed) return notChecked("G-code errors", cfg, base);
  if (!moves.length) return notChecked("no motion", cfg, base);

  const v = sec.values;
  const dimsRaw = (v.dims ?? {}) as Record<string, unknown>;
  const dims: Dims = {
    d1: num(dimsRaw.d1, 425), a1: num(dimsRaw.a1, 170), a2: num(dimsRaw.a2, 810),
    a3: num(dimsRaw.a3, 210), d4: num(dimsRaw.d4, 837), d6: num(dimsRaw.d6, 80),
  };
  const tf = (tool.values.frame ?? {}) as Record<string, unknown>;
  const toolLen = Math.hypot(num(tf.x, 0), num(tf.y, 0), num(tf.z, 0)) || 300;
  const limits = (Array.isArray(v.joint_limits_deg) ? v.joint_limits_deg : []) as [number, number][];
  const maxSpeed = Array.isArray(v.max_speed_deg_s) ? (v.max_speed_deg_s as number[]) : null;
  const singDeg = num(v.wrist_singularity_deg, 1);
  const warnDeg = num(v.wrist_warning_deg, 5);

  // as-built check needs bead geometry from [process]
  const proc = cfgSection(cfg, "process");
  const procOk = !!proc && proc.status !== "unknown";
  const beadW = num(proc?.values.bead_width_mm, 6);
  const beadH = num(proc?.values.bead_height_mm, 1.8);
  const clearance = num(proc?.values.clearance_mm, 2);
  const hitR = TORCH_RADIUS_MM + beadW / 2 + clearance;
  const grid = procOk ? depositGrid(moves, 3, hitR) : null;
  const asBuilt = procOk && grid!.count <= 400000;

  // samples: each move end, plus every 20 mm along long moves
  const raw: { move: number; s: number; tcp: Vec3; t: number }[] = [];
  let t = 0;
  for (const m of moves) {
    const a = m.start ?? m.end;
    const L = len(sub(m.end, a));
    const n = Math.max(1, Math.ceil(L / 20));
    const v_mm_s = (m.vel_m_s ?? 0.01) * 1000;
    for (let k = 1; k <= n; k++) {
      const s = k / n;
      raw.push({ move: m.id, s, tcp: add(a, mul(sub(m.end, a), s)), t: t + (L * s) / v_mm_s });
    }
    t += L / v_mm_s;
  }
  const stride = Math.max(1, Math.ceil(raw.length / 20000));
  const picked = raw.filter((_, i) => i % stride === 0 || i === raw.length - 1);

  const samples: RobotSample[] = [];
  const found = new Map<string, RobotIssue>();
  const flag = (kind: RobotIssue["kind"], severity: Severity, move: number, message: string, joints: number[], extra: Partial<RobotIssue> = {}) => {
    const key = `${kind}:${move}`;
    const prev = found.get(key);
    if (!prev || (prev.severity !== "error" && severity === "error"))
      found.set(key, { kind, severity, move, line: moves[move]?.line ?? null, message, joints, ...extra });
  };
  let minA5: number | null = null;
  const ranges: [number, number][] = [0, 1, 2, 3, 4, 5].map(() => [Infinity, -Infinity]);
  let prev: { joints: number[]; t: number } | null = null;
  for (const r of picked) {
    const sol = solve(r.tcp, base, dims, torchAxis, toolLen);
    const j = sol.joints.map((x) => Math.round(x * 100) / 100);
    let ok = true;
    if (!sol.reachable) {
      ok = false;
      flag("unreachable", "error", r.move, `Point (${r.tcp.map((x) => x.toFixed(0)).join(", ")}) mm is out of reach of the nominal model`, j);
    }
    j.forEach((a, i) => {
      const lim = limits[i];
      if (lim && (a < lim[0] || a > lim[1])) {
        ok = false;
        flag("joint_limit", "error", r.move, `A${i + 1} = ${a.toFixed(1)}° is outside ${lim[0]}…${lim[1]}°`, j);
      } else if (lim && sol.reachable && (a < lim[0] + NEAR_LIMIT_DEG || a > lim[1] - NEAR_LIMIT_DEG)) {
        flag("joint_limit", "warning", r.move, `A${i + 1} = ${a.toFixed(1)}° is within ${NEAR_LIMIT_DEG}° of its limit (${lim[0]}…${lim[1]}°)`, j);
      }
      ranges[i][0] = Math.min(ranges[i][0], a);
      ranges[i][1] = Math.max(ranges[i][1], a);
    });
    const a5 = Math.abs(j[4]);
    minA5 = minA5 == null ? a5 : Math.min(minA5, a5);
    if (a5 < singDeg) {
      ok = false;
      flag("singularity", "error", r.move, `A5 = ${j[4].toFixed(1)}°: wrist singularity (limit ${singDeg}°)`, j);
    } else if (a5 < warnDeg) {
      flag("singularity", "warning", r.move, `A5 = ${j[4].toFixed(1)}° is close to the wrist singularity (warning below ${warnDeg}°)`, j);
    }
    if (maxSpeed && prev && r.t > prev.t) {
      const dt = r.t - prev.t;
      j.forEach((a, i) => {
        const w = Math.abs(a - prev!.joints[i]) / dt;
        if (maxSpeed[i] && w > maxSpeed[i])
          flag("joint_speed", "warning", r.move, `A${i + 1} would need ${w.toFixed(0)}°/s (limit ${maxSpeed[i]}°/s)`, j);
      });
    }
    if (asBuilt && sol.reachable) {
      // torch body from the tip (or just above the bead being laid) up 150 mm, against earlier beads
      const m = moves[r.move];
      // wire (tip to nozzle) only matters on travel moves: it must not pass through a bead;
      // the nozzle above the stick-out must keep clear of anything at its height
      for (let k = m.deposit ? STICKOUT_MM : 0; k <= 150; k += 3) {
        const p = sub(r.tcp, mul(sol.flange_x, k));
        const radius = k < STICKOUT_MM ? beadW / 2 : hitR;
        const hit = grid!.near(p, radius, m.deposit ? r.move - 1 : r.move, beadH / 2);
        if (hit) {
          ok = false;
          const where = hit.bead != null ? `bead ${hit.bead}${hit.layer != null ? ` (layer ${hit.layer + 1})` : ""}` : "a deposited bead";
          const what = k < STICKOUT_MM ? "The torch tip would pass through" : `The torch nozzle (${k.toFixed(0)} mm above the tip) would hit`;
          flag("collision", "error", r.move, `${what} ${where}, already deposited`, j, {
            bead: hit.bead,
            layer: hit.layer,
          });
          break;
        }
      }
    }
    prev = { joints: j, t: r.t };
    samples.push({ move: r.move, s: r.s, joints: j, points: sol.points, flange_x: sol.flange_x, flange_z: sol.flange_z, ok });
  }

  // consecutive moves with the same problem become one issue
  const sorted = [...found.values()].sort((a, b) => (a.move ?? 0) - (b.move ?? 0));
  const issues: RobotIssue[] = [];
  let last: { issue: RobotIssue; to: number; count: number } | null = null;
  for (const i of sorted) {
    if (last && last.issue.kind === i.kind && last.issue.severity === i.severity && i.move === last.to + 1) {
      last.to = i.move!;
      last.count++;
      continue;
    }
    if (last && last.count > 1) last.issue.message += ` (moves ${last.issue.move}–${last.to})`;
    last = { issue: { ...i }, to: i.move ?? 0, count: 1 };
    issues.push(last.issue);
  }
  if (last && last.count > 1) last.issue.message += ` (moves ${last.issue.move}–${last.to})`;

  return {
    status: "checked",
    reason: null,
    model: {
      name: typeof v.name === "string" ? v.name : "robot",
      status: sec.status,
      source: typeof v.source === "string" ? v.source : "",
      dims_mm: dims,
      joint_limits_deg: limits,
      max_speed_deg_s: maxSpeed,
    },
    base_in_work: { x: base[0], y: base[1], z: base[2], a: 0, b: 0, c: 0 },
    home_joints: Array.isArray(v.home_joints) ? (v.home_joints as number[]) : null,
    samples,
    issues,
    summary: {
      min_abs_a5_deg: minA5,
      joint_ranges_used_deg: ranges.map(([a, b]) => [Math.round(a * 10) / 10, Math.round(b * 10) / 10]),
      branch: "front / elbow up / wrist +",
      as_built: asBuilt ? "checked" : "not_checked",
    },
    cell: cellBoxes(cfg, base),
  };
}
