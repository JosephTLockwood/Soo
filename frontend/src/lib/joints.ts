import type { RobotView } from "@/api/types";

export interface JointSeries {
  /** cumulative TCP path length (mm) at each sample (the back end decimates to <= 20000 samples) */
  x: Float64Array;
  /** A1..A6, deg, one array per joint */
  q: Float64Array[];
  ok: Uint8Array;
}

/** The checked path's joints against TCP path length, for the joint readout. */
export function jointSeries(robot: RobotView | null | undefined): JointSeries | null {
  const s = robot?.samples;
  if (!robot || robot.status !== "checked" || !s || s.length < 2) return null;
  const n = s.length;
  const x = new Float64Array(n);
  const q = Array.from({ length: 6 }, () => new Float64Array(n));
  const ok = new Uint8Array(n);
  const stride = s.pointsPer * 3; // the TCP is the last point of each sample
  for (let i = 0; i < n; i++) {
    if (i) {
      const p = (i + 1) * stride - 3;
      const r = p - stride;
      x[i] = x[i - 1] + Math.hypot(s.points[p] - s.points[r], s.points[p + 1] - s.points[r + 1], s.points[p + 2] - s.points[r + 2]);
    }
    for (let j = 0; j < 6; j++) q[j][i] = s.joints[6 * i + j];
    ok[i] = s.ok[i] === 1 ? 1 : 0;
  }
  return { x, q, ok };
}

/** Polyline points "x,y x,y ..." of one joint scaled into a w x h box over [lo, hi] deg. */
export function polyline(xs: Float64Array, ys: Float64Array, w: number, h: number, lo: number, hi: number): string {
  const xmax = xs[xs.length - 1] || 1;
  const span = hi - lo || 1;
  const parts: string[] = [];
  for (let i = 0; i < xs.length; i++) {
    parts.push(`${((xs[i] / xmax) * w).toFixed(1)},${(h - ((ys[i] - lo) / span) * h).toFixed(1)}`);
  }
  return parts.join(" ");
}
