import type { OrientationCandidate } from "@/api/types";

/** The rows the part panel shows: the best turn of each up axis, best first, at most `n`,
 * plus the part's current orientation when it is not among them (so it can be compared).
 * Candidates arrive ranked (slicer.suggest_orientation); one that could not be scored is skipped. */
export function suggestionRows(candidates: OrientationCandidate[], n = 3): OrientationCandidate[] {
  const seen = new Set<string>();
  const best: OrientationCandidate[] = [];
  for (const c of candidates) {
    if (c.error || seen.has(c.up)) continue;
    seen.add(c.up);
    best.push(c);
  }
  const rows = best.slice(0, n);
  const current = candidates.find((c) => c.current && !c.error);
  if (current && !rows.some((r) => r.up === current.up && r.rotate_deg === current.rotate_deg)) rows.push(current);
  return rows;
}

export function unsupportedText(c: OrientationCandidate): string {
  if (!c.unsupported_mm2) return "no unsupported area";
  const layers = c.overhang_layers === 1 ? "1 layer" : `${c.overhang_layers} layers`;
  return `${Math.round(c.unsupported_mm2).toLocaleString("en-US")} mm² unsupported in ${layers}`;
}
