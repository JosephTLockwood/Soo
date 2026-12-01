import type { RobotIssue, RobotView } from "@/api/types";
import type { MoveTable } from "@/api/tables";

export interface RobotIndex {
  /** cumulative path time (s) at each sample, from move lengths and $VEL.CP */
  times: Float64Array;
  /** first sample index on each move id, -1 when the move has no sample */
  firstSampleOfMove: Int32Array;
  /** sample index of each issue (first sample on the issue move), sorted, unique */
  issueSamples: number[];
  /** severity per entry of issueSamples */
  issueSeverity: ("error" | "warning" | "info")[];
  /** G-code line → sample of the first robot issue on it (Problems → playback) */
  issueSampleByLine: Map<number, number>;
  /** first G-code line of a grouped issue → its last line (only when they differ) */
  issueLastLine: Map<number, number>;
  /** move → bead a collision on that move hits */
  collisionBeadByMove: Map<number, number>;
  /** move → name of the cell box a collision on that move hits */
  collisionBoxByMove: Map<number, string>;
}

/** Cell box named in a collision message, e.g. "collision: forearm vs Weld table (top + legs) (within …)". */
export function collisionBox(issue: RobotIssue, boxes: readonly { name: string }[]): string | null {
  if (issue.kind !== "collision") return null;
  // longest name first, so "Weld table (top + legs)" wins over a shorter prefix
  const names = boxes.map((b) => b.name).sort((a, b) => b.length - a.length);
  return names.find((n) => issue.message.includes(` vs ${n}`) || issue.message.includes(n)) ?? null;
}

/** Bead a collision issue hits: the `bead` field when sent, else "bead N" in the message. */
export function collisionBead(issue: RobotIssue): number | null {
  if (issue.kind !== "collision") return null;
  if (typeof issue.bead === "number") return issue.bead;
  const m = issue.message.match(/\bbead (\d+)/i);
  return m ? Number(m[1]) : null;
}

const FALLBACK_MM_S = 10;
/** playback time per sample of a regrip: display only, not an estimate of the real joint move */
export const REGRIP_SAMPLE_S = 0.05;

export function buildRobotIndex(moves: MoveTable, robot: RobotView | undefined): RobotIndex {
  const samples = robot?.samples;
  const count = samples?.length ?? 0;
  const start = new Float64Array(moves.length);
  const dur = new Float64Array(moves.length);
  let t = 0;
  for (let i = 0; i < moves.length; i++) {
    const k = 3 * i;
    const a = moves.hasStart(i) ? moves.start : moves.end;
    const L = Math.hypot(moves.end[k] - a[k], moves.end[k + 1] - a[k + 1], moves.end[k + 2] - a[k + 2]);
    const v = (Number.isNaN(moves.vel[i]) ? FALLBACK_MM_S / 1000 : moves.vel[i]) * 1000;
    start[i] = t;
    dur[i] = L / v;
    t += dur[i];
  }
  const times = new Float64Array(count);
  const firstSampleOfMove = new Int32Array(moves.length).fill(-1);
  // A regrip (the arm changes posture between beads) has no path length, so its samples would all
  // fall on one instant and the arm would jump. Its real duration depends on the controller's axis
  // speeds, which Soo does not know: for playback only, each of its samples (at most ~40) gets
  // REGRIP_SAMPLE_S, so the joint move can be watched.
  let regripTime = 0;
  for (let i = 0; i < count; i++) {
    const move = samples!.move[i];
    if (samples!.regrip[i]) regripTime += REGRIP_SAMPLE_S;
    times[i] = (move < moves.length ? start[move] + samples!.s[i] * dur[move] : i > 0 ? times[i - 1] - regripTime : 0) + regripTime;
    // the way from HOME lies before the first move's own samples: selecting that move shows the arm on it, not at HOME
    if (move < moves.length && firstSampleOfMove[move] === -1 && !samples!.home[i]) firstSampleOfMove[move] = i;
  }
  const bySample = new Map<number, "error" | "warning" | "info">();
  const issueSampleByLine = new Map<number, number>();
  const collisionBeadByMove = new Map<number, number>();
  const collisionBoxByMove = new Map<number, string>();
  const issueLastLine = new Map<number, number>();
  for (const issue of robot?.issues ?? []) {
    let idx = issue.move != null ? nearestSampleForMove(firstSampleOfMove, issue.move) : -1;
    // prefer the first sample on that move that is actually not ok
    for (let k = idx; k >= 0 && k < count && samples!.move[k] === issue.move; k++)
      if (samples!.ok[k] !== 1) {
        idx = k;
        break;
      }
    if (idx < 0 && issue.line != null)
      for (let k = 0; k < count && idx < 0; k++) {
        const move = samples!.move[k];
        if (move >= 0 && move < moves.length && moves.line[move] === issue.line) idx = k;
      }
    const bead = collisionBead(issue);
    // a grouped issue covers move..last_move
    const lastMove = issue.move != null ? Math.max(issue.move, issue.last_move ?? issue.move) : null;
    if (issue.line != null && issue.last_line != null && issue.last_line !== issue.line)
      issueLastLine.set(issue.line, Math.max(issueLastLine.get(issue.line) ?? 0, issue.last_line));
    if (bead != null && issue.move != null) for (let m = issue.move; m <= lastMove!; m++) collisionBeadByMove.set(m, bead);
    const box = collisionBox(issue, robot?.cell ?? []);
    if (box != null && issue.move != null) for (let m = issue.move; m <= lastMove!; m++) collisionBoxByMove.set(m, box);
    if (idx < 0) continue;
    if (issue.line != null && !issueSampleByLine.has(issue.line)) issueSampleByLine.set(issue.line, idx);
    const prev = bySample.get(idx);
    if (!prev || issue.severity === "error") bySample.set(idx, issue.severity);
  }
  const issueSamples = [...bySample.keys()].sort((a, b) => a - b);
  return {
    times,
    firstSampleOfMove,
    issueSamples,
    issueSeverity: issueSamples.map((i) => bySample.get(i)!),
    issueSampleByLine,
    issueLastLine,
    collisionBeadByMove,
    collisionBoxByMove,
  };
}

/** First sample on a move, or on the next move that has one (decimated runs skip moves). */
export function nearestSampleForMove(firstSampleOfMove: Int32Array, move: number): number {
  for (let m = Math.max(0, move); m < firstSampleOfMove.length; m++) if (firstSampleOfMove[m] >= 0) return firstSampleOfMove[m];
  for (let m = Math.min(move, firstSampleOfMove.length - 1); m >= 0; m--) if (firstSampleOfMove[m] >= 0) return firstSampleOfMove[m];
  return -1;
}

/** Sample index at path time t (last sample whose time is <= t). */
export function sampleAtTime(times: Float64Array, t: number): number {
  let lo = 0;
  let hi = times.length - 1;
  if (hi < 0) return -1;
  if (t <= times[0]) return 0;
  if (t >= times[hi]) return hi;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

export function nextIssue(issueSamples: number[], current: number, dir: 1 | -1): number | null {
  if (dir > 0) return issueSamples.find((i) => i > current) ?? null;
  for (let k = issueSamples.length - 1; k >= 0; k--) if (issueSamples[k] < current) return issueSamples[k];
  return null;
}

/** 0..1 position of a joint value inside its limits (clamped). */
export function limitFraction(value: number, lim: [number, number] | undefined): number {
  if (!lim || lim[1] <= lim[0]) return 0.5;
  return Math.min(1, Math.max(0, (value - lim[0]) / (lim[1] - lim[0])));
}

/** Short status line for the robot check; never claims the program is safe. */
export function robotStatusText(robot: RobotView | undefined): { tone: "bad" | "warn" | "muted"; text: string } {
  if (!robot) return { tone: "muted", text: "Robot check not available from this back end" };
  if (robot.status !== "checked") return { tone: "muted", text: `Robot not checked: ${robot.reason ?? "no reason given"}` };
  const errors = robot.issues.filter((i) => i.severity === "error").length;
  const warnings = robot.issues.filter((i) => i.severity === "warning").length;
  const model = robot.model?.status === "verified" ? "Verified model" : `${(robot.model?.status ?? "mock").toUpperCase()} model · NOT VERIFIED`;
  const tail = errors ? `${errors} error${errors > 1 ? "s" : ""}` : warnings ? `${warnings} warning${warnings > 1 ? "s" : ""}` : "no issues";
  return { tone: errors ? "bad" : "warn", text: `${model} · ${tail}` };
}
