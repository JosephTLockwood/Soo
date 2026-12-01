import type { TraceTable } from "@/api/tables";

export interface TraceIndex {
  /** module → krl line → the G-code line it came from */
  byKrl: Map<string, Map<number, number>>;
  /** gcode line → the KRL lines it became (any module) */
  byGcode: Map<number, { module: string; krl_line: number }[]>;
}

export function buildTraceIndex(trace: TraceTable | null | undefined): TraceIndex {
  const byKrl = new Map<string, Map<number, number>>();
  const byGcode = new Map<number, { module: string; krl_line: number }[]>();
  if (!trace) return { byKrl, byGcode };
  const perModule = trace.modules.map((name) => {
    const m = new Map<number, number>();
    byKrl.set(name, m);
    return m;
  });
  for (let i = 0; i < trace.length; i++) {
    const mod = trace.module[i] - 1;
    if (mod < 0) continue;
    const krl_line = trace.krlLine[i];
    const gcode_line = trace.gcodeLine[i];
    perModule[mod].set(krl_line, gcode_line);
    const entry = { module: trace.modules[mod], krl_line };
    const g = byGcode.get(gcode_line);
    if (g) g.push(entry);
    else byGcode.set(gcode_line, [entry]);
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
  if (hit != null) return hit;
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
