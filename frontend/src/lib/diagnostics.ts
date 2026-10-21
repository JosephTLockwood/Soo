import type { Diagnostic } from "@/api/types";

/** Same stage + code + line → one row (robot issues come one per move, arcs give many moves per line). */
export function groupDiagnostics(ds: readonly Diagnostic[]): { d: Diagnostic; count: number }[] {
  const out: { d: Diagnostic; count: number }[] = [];
  const index = new Map<string, number>();
  for (const d of ds) {
    if (d.line == null) {
      out.push({ d, count: 1 });
      continue;
    }
    const key = `${d.stage}|${d.code}|${d.line}`;
    const at = index.get(key);
    if (at != null) out[at].count++;
    else {
      index.set(key, out.length);
      out.push({ d, count: 1 });
    }
  }
  return out;
}
