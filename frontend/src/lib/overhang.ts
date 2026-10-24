import type { Move, PlateView, Vec3 } from "@/api/types";

export interface OverhangPoint {
  /** growth direction from vertical, deg; null: nothing below to weld onto */
  alpha: number | null;
  /** [deposition] limit of the point's weld position; null while [deposition] is unknown */
  limit: number | null;
}

/** The slicer's overhang per welded G-code line (PlateView.overhang); empty for G-code from a file. */
export function overhangByLine(plate: PlateView | null | undefined): Map<number, OverhangPoint> {
  const out = new Map<number, OverhangPoint>();
  const o = plate?.overhang;
  if (!o?.lines) return out;
  o.lines.forEach((line, i) => out.set(line, { alpha: o.alpha_deg[i] ?? null, limit: o.limit_deg[i] ?? null }));
  return out;
}

/** Scale without limits: 0 deg (straight up) .. this. */
export const OVERHANG_SCALE_DEG = 60;

const STOPS: [number, Vec3][] = [
  [0, [0.18, 0.62, 0.52]], // supported: teal
  [0.5, [0.55, 0.75, 0.25]],
  [0.85, [0.95, 0.75, 0.2]], // close to the limit: amber
  [1, [0.98, 0.55, 0.15]],
];
const BEYOND: Vec3 = [0.88, 0.16, 0.16]; // beyond the limit, or nothing below: red

/** Heat colour of one point: up to its limit (or OVERHANG_SCALE_DEG) teal -> amber, beyond it red. */
export function heatColor(p: OverhangPoint | undefined): Vec3 {
  if (!p) return STOPS[0][1];
  if (p.alpha == null) return BEYOND;
  if (p.limit != null && p.alpha > p.limit + 1e-9) return BEYOND;
  const top = p.limit ?? OVERHANG_SCALE_DEG;
  const t = top > 0 ? Math.min(1, Math.max(0, p.alpha / top)) : 1;
  for (let k = 1; k < STOPS.length; k++) {
    const [t1, c1] = STOPS[k];
    const [t0, c0] = STOPS[k - 1];
    if (t <= t1) {
      const f = (t - t0) / (t1 - t0);
      return [c0[0] + f * (c1[0] - c0[0]), c0[1] + f * (c1[1] - c0[1]), c0[2] + f * (c1[2] - c0[2])];
    }
  }
  return STOPS[STOPS.length - 1][1];
}

/** Per-vertex colours (rgb rgb per segment) for weld segments given by their move ids. */
export function heatColors(moveIds: Int32Array, moves: readonly Move[], byLine: Map<number, OverhangPoint>): Float32Array {
  const out = new Float32Array(moveIds.length * 6);
  for (let i = 0; i < moveIds.length; i++) {
    const c = heatColor(byLine.get(moves[moveIds[i]].line));
    out.set(c, i * 6);
    out.set(c, i * 6 + 3);
  }
  return out;
}

/**
 * Short ticks along the tool axis (wire tip up the torch) at the end of every visible weld move that
 * has one, as xyz xyz per tick. Thinned to at most `max` ticks so a dense path stays readable.
 */
export function toolAxisTicks(moves: readonly Move[], visible: (m: Move) => boolean, length: number, max = 4000): Float32Array {
  const withAxis = moves.filter((m) => m.deposit && m.tool_axis && visible(m));
  const step = Math.max(1, Math.ceil(withAxis.length / max));
  const sel = withAxis.filter((_, i) => i % step === 0);
  const out = new Float32Array(sel.length * 6);
  sel.forEach((m, i) => {
    const a = m.tool_axis!;
    out.set(m.end, i * 6);
    out.set([m.end[0] + a[0] * length, m.end[1] + a[1] * length, m.end[2] + a[2] * length], i * 6 + 3);
  });
  return out;
}
