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
  for (let i = 0; i < n; i++) {
    const p = s[i].points[s[i].points.length - 1];
    if (i) {
      const r = s[i - 1].points[s[i - 1].points.length - 1];
      x[i] = x[i - 1] + Math.hypot(p[0] - r[0], p[1] - r[1], p[2] - r[2]);
    }
    for (let j = 0; j < 6; j++) q[j][i] = s[i].joints[j];
    ok[i] = s[i].ok ? 1 : 0;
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
