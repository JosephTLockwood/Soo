import type { TraceEntry } from "@/api/types";

export interface TraceIndex {
  /** module → krl line → entry */
  byKrl: Map<string, Map<number, TraceEntry>>;
  /** gcode line → entries (any module) */
  byGcode: Map<number, TraceEntry[]>;
}

export function buildTraceIndex(trace: readonly TraceEntry[] | null | undefined): TraceIndex {
  const byKrl = new Map<string, Map<number, TraceEntry>>();
  const byGcode = new Map<number, TraceEntry[]>();
  for (const t of trace ?? []) {
    let m = byKrl.get(t.module);
    if (!m) byKrl.set(t.module, (m = new Map()));
    m.set(t.krl_line, t);
    const g = byGcode.get(t.gcode_line);
    if (g) g.push(t);
    else byGcode.set(t.gcode_line, [t]);
  }
  return { byKrl, byGcode };
}

const TRAILING_LINE_REF = /;\s*L(\d+)\b/;

/**
 * G-code line a KRL line came from. Uses the trace table; falls back to the converter's
 * trailing `; L<n>` comment on motion lines when the table has no entry.
 */
export function gcodeLineForKrl(idx: TraceIndex, module: string, krlLine: number, lineText?: string): number | null {
  const hit = idx.byKrl.get(module)?.get(krlLine);
  if (hit) return hit.gcode_line;
  if (lineText && /^\s*(LIN|CIRC|PTP)\b/i.test(lineText)) {
    const m = lineText.match(TRAILING_LINE_REF);
    if (m) return Number(m[1]);
  }
  return null;
}

/** KRL line numbers in `module` that trace to a G-code line, ascending. */
export function krlLinesForGcode(idx: TraceIndex, gcodeLine: number, module: string): number[] {
  return (idx.byGcode.get(gcodeLine) ?? [])
    .filter((t) => t.module === module)
    .map((t) => t.krl_line)
    .sort((a, b) => a - b);
}

/** First module (in the given order) that contains a line traced to `gcodeLine`. */
export function moduleForGcode(idx: TraceIndex, gcodeLine: number, moduleOrder: readonly string[]): string | null {
  const mods = new Set((idx.byGcode.get(gcodeLine) ?? []).map((t) => t.module));
  return moduleOrder.find((m) => mods.has(m)) ?? null;
}
