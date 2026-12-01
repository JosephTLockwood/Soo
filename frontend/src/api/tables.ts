// The view's large parts as typed columns (docs/API.md "Binary view data"). The back end sends
// the moves, the robot samples, the KRL trace and the slicer's overhang as tables: one column
// per key, each a typed array the response names by content hash. The classes here hold those
// arrays as they arrived (no copy, no per-row objects); `get(i)` makes the record of one row for
// the places that show a single move or sample.
import type { Move, MoveKind, ProcessEvent, RobotSample, TraceEntry, Vec3 } from "./types";

// ---- the wire form

export type BufferDtype = "f64" | "i32" | "u8" | "u16" | "utf8";

/** Bytes named by their SHA-256 (`hash`, served by GET /api/buffers/{hash}) or carried inline (`b64`). */
export interface BufferRef {
  dtype: BufferDtype;
  /** [rows, ...]: the first is the table's row count; utf8: [bytes] */
  shape: number[];
  bytes: number;
  hash?: string;
  b64?: string;
  /** u8 holding true/false: 0 / 1, null 255 */
  flag?: true;
  /** u8 / u16 holding one of these texts: code k is values[k - 1], 0 is null (u16 for more than 255 texts) */
  values?: string[];
}

/** One column: a buffer, nothing but nulls, or (what no typed column holds exactly) the values as JSON. */
export type WireColumn = (BufferRef | { null: true } | { json: unknown[] }) & {
  /** the key is missing (not null) from the records where this column is null */
  optional?: true;
};

export interface WireTable {
  rows: number;
  columns: Record<string, WireColumn>;
}

/** A long text is a utf8 buffer; a short one travels as it is. */
export type WireText = string | BufferRef;

/** null in an i32 column */
export const NULL_I32 = -2147483648;
/** null in a flag column */
export const NULL_U8 = 255;

export function isBufferRef(v: unknown): v is BufferRef {
  return typeof v === "object" && v !== null && typeof (v as BufferRef).dtype === "string" && typeof (v as BufferRef).bytes === "number";
}

/** The bytes of every hash a decode needs (inline buffers carry their own). */
export type Buffers = ReadonlyMap<string, ArrayBuffer>;

function fromBase64(b64: string): ArrayBuffer {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out.buffer;
}

export function refBytes(ref: BufferRef, buffers: Buffers): ArrayBuffer {
  const bytes = ref.b64 != null ? fromBase64(ref.b64) : ref.hash != null ? buffers.get(ref.hash) : undefined;
  if (!bytes) throw new Error(`buffer ${ref.hash ?? "(inline)"} is missing`);
  if (bytes.byteLength !== ref.bytes) throw new Error(`buffer ${ref.hash ?? "(inline)"} has ${bytes.byteLength} bytes, not ${ref.bytes}`);
  return bytes;
}

export function decodeText(text: WireText, buffers: Buffers): string {
  return typeof text === "string" ? text : new TextDecoder("utf-8").decode(refBytes(text, buffers));
}

// Typed arrays read in the machine's byte order; the buffers are little-endian, as is every
// platform Soo runs on (x86, ARM). Anything else must not show wrong numbers quietly.
const LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1;

type Decoded =
  | { kind: "f64"; data: Float64Array; width: number }
  | { kind: "i32"; data: Int32Array }
  | { kind: "flag"; data: Uint8Array }
  | { kind: "enum"; data: Uint8Array | Uint16Array; values: string[] }
  | { kind: "u8"; data: Uint8Array }
  | { kind: "null" }
  | { kind: "json"; data: unknown[] };

function decodeColumn(col: WireColumn | undefined, rows: number, buffers: Buffers): Decoded {
  if (!col || "null" in col) return { kind: "null" };
  if ("json" in col) return { kind: "json", data: col.json };
  if (!LITTLE_ENDIAN) throw new Error("binary view data needs a little-endian machine");
  if (col.shape[0] !== rows) throw new Error(`a column has ${col.shape[0]} rows, its table ${rows}`);
  const bytes = refBytes(col, buffers);
  const cells = col.shape.reduce((a, b) => a * b, 1);
  const size = { f64: 8, i32: 4, u16: 2, u8: 1, utf8: 1 }[col.dtype];
  if (cells * size !== bytes.byteLength) throw new Error(`a ${col.dtype} column of shape [${col.shape}] has ${bytes.byteLength} bytes`);
  if (col.dtype === "u16") {
    if (!col.values) throw new Error("a u16 column without values");
    return { kind: "enum", data: new Uint16Array(bytes), values: col.values };
  }
  if (col.dtype === "f64") return { kind: "f64", data: new Float64Array(bytes), width: col.shape.slice(1).reduce((a, b) => a * b, 1) };
  if (col.dtype === "i32") return { kind: "i32", data: new Int32Array(bytes) };
  if (col.dtype === "u8") {
    const data = new Uint8Array(bytes);
    return col.flag ? { kind: "flag", data } : col.values ? { kind: "enum", data, values: col.values } : { kind: "u8", data };
  }
  throw new Error(`a ${col.dtype} buffer is not a column`);
}

const isNum = (v: unknown): v is number => typeof v === "number";

/** A column of numbers, `width` per row; NaN = null. */
function f64(d: Decoded, rows: number, width = 1): Float64Array {
  if (d.kind === "f64") {
    if (d.width !== width) throw new Error(`a column has ${d.width} numbers per row, ${width} expected`);
    return d.data;
  }
  const out = new Float64Array(rows * width).fill(NaN);
  if (d.kind === "i32") {
    if (width === 1) for (let i = 0; i < rows; i++) if (d.data[i] !== NULL_I32) out[i] = d.data[i];
  } else if (d.kind === "json") {
    for (let i = 0; i < rows; i++) {
      const v = d.data[i];
      if (v == null) continue;
      const flat = Array.isArray(v) ? (v as unknown[]).flat(Infinity) : [v];
      if (flat.length !== width || !flat.every(isNum)) throw new Error(`row ${i} of a column is not ${width} number(s)`);
      out.set(flat as number[], i * width);
    }
  }
  return out;
}

/** A column of whole numbers; NULL_I32 = null. */
function i32(d: Decoded, rows: number): Int32Array {
  if (d.kind === "i32") return d.data;
  const out = new Int32Array(rows).fill(NULL_I32);
  const src = d.kind === "f64" && d.width === 1 ? d.data : d.kind === "json" ? d.data : null;
  if (src) for (let i = 0; i < rows; i++) if (isNum(src[i]) && Number.isInteger(src[i])) out[i] = src[i] as number;
  return out;
}

/** A column of flags: 0 / 1, NULL_U8 = null. */
function flags(d: Decoded, rows: number): Uint8Array {
  if (d.kind === "flag") return d.data;
  const out = new Uint8Array(rows).fill(NULL_U8);
  if (d.kind === "json") for (let i = 0; i < rows; i++) if (typeof d.data[i] === "boolean") out[i] = d.data[i] ? 1 : 0;
  return out;
}

/** Fills `out` with the column's names as codes into `names`: code k is names[k - 1], 0 = null or a name not in `names`. */
function fillCodes<A extends Uint8Array | Uint32Array>(out: A, d: Decoded, names: readonly string[]): A {
  const code = new Map<unknown, number>(names.map((name, i) => [name, i + 1]));
  if (d.kind === "enum") {
    const map = [0, ...d.values.map((v) => code.get(v) ?? 0)];
    for (let i = 0; i < out.length; i++) out[i] = map[d.data[i]] ?? 0;
  } else if (d.kind === "json") {
    for (let i = 0; i < out.length; i++) out[i] = code.get(d.data[i]) ?? 0;
  }
  return out;
}

/** A column over a fixed, short list of names (a move's kind, a sample's regrip), one byte per row. */
function codes<T extends string>(d: Decoded, rows: number, names: readonly T[]): Uint8Array {
  if (names.length > 255) throw new Error("more than 255 names do not fit a byte");
  return fillCodes(new Uint8Array(rows), d, names);
}

/** A column over the names it happens to hold (the KRL modules of a trace: any number of them). */
function named(d: Decoded, rows: number): { names: string[]; data: Uint32Array } {
  const names = d.kind === "enum" ? d.values : d.kind === "json" ? [...new Set(d.data.filter((v): v is string => typeof v === "string"))] : [];
  return { names, data: fillCodes(new Uint32Array(rows), d, names) };
}

/** The values of a column as JSON would have had them (null where there is none). */
function values(d: Decoded, rows: number): unknown[] {
  switch (d.kind) {
    case "null":
      return new Array(rows).fill(null);
    case "json":
      return d.data;
    case "flag":
      return Array.from(d.data, (v) => (v === NULL_U8 ? null : v === 1));
    case "enum":
      return Array.from(d.data, (v) => (v === 0 ? null : d.values[v - 1]));
    case "u8":
      return Array.from(d.data);
    case "i32":
      return Array.from(d.data, (v) => (v === NULL_I32 ? null : v));
    case "f64": {
      if (d.width === 1) return Array.from(d.data, (v) => (Number.isNaN(v) ? null : v));
      const out: unknown[] = [];
      for (let i = 0; i < rows; i++) {
        const row = Array.from(d.data.subarray(i * d.width, (i + 1) * d.width));
        out.push(row.every(Number.isNaN) ? null : row);
      }
      return out;
    }
  }
}

/** A small table as records (the events): rows of {key: value}, an optional key left out where it is null. */
export function tableRecords<T>(table: WireTable, buffers: Buffers): T[] {
  const cols = Object.entries(table.columns).map(([k, c]) => [k, values(decodeColumn(c, table.rows, buffers), table.rows), !!c.optional] as const);
  const out: Record<string, unknown>[] = [];
  for (let i = 0; i < table.rows; i++) {
    const r: Record<string, unknown> = {};
    for (const [k, v, optional] of cols) if (!(optional && v[i] == null)) r[k] = v[i];
    out.push(r);
  }
  return out as T[];
}

function columnsOf(table: WireTable, buffers: Buffers) {
  return (name: string) => decodeColumn(table.columns[name], table.rows, buffers);
}

const vec3 = (a: Float64Array, i: number): Vec3 => [a[3 * i], a[3 * i + 1], a[3 * i + 2]];
const num = (v: number): number | null => (Number.isNaN(v) ? null : v);

// ---- moves

export const MOVE_KINDS: readonly MoveKind[] = ["rapid", "linear", "arc"];

/** ProgramView.moves: row i is the move with id i. */
export class MoveTable {
  readonly length: number;
  /** G-code source line */
  readonly line: Int32Array;
  /** MOVE_KINDS[kind[i] - 1] */
  readonly kind: Uint8Array;
  /** 1 = weld move */
  readonly deposit: Uint8Array;
  /** bead / layer index; negative (NULL_I32) = none */
  readonly bead: Int32Array;
  readonly layer: Int32Array;
  /** xyz per move, work-frame mm; start is NaN for a move without one (the first) */
  readonly start: Float64Array;
  readonly end: Float64Array;
  /** NaN = none */
  readonly feed: Float64Array;
  readonly vel: Float64Array;
  /** tool axis xyz per move, NaN = the constant [orientation]; null when no move has one */
  readonly toolAxis: Float64Array | null;
  readonly turn: Float64Array;

  constructor(n: number, c: Omit<MoveTable, "length" | "get" | "hasStart" | "isRapid">) {
    this.length = n;
    this.line = c.line;
    this.kind = c.kind;
    this.deposit = c.deposit;
    this.bead = c.bead;
    this.layer = c.layer;
    this.start = c.start;
    this.end = c.end;
    this.feed = c.feed;
    this.vel = c.vel;
    this.toolAxis = c.toolAxis;
    this.turn = c.turn;
  }

  static decode(table: WireTable, buffers: Buffers): MoveTable {
    const n = table.rows;
    const col = columnsOf(table, buffers);
    const axis = col("tool_axis");
    return new MoveTable(n, {
      line: i32(col("line"), n),
      kind: codes(col("kind"), n, MOVE_KINDS),
      deposit: flags(col("deposit"), n),
      bead: i32(col("bead"), n),
      layer: i32(col("layer"), n),
      start: f64(col("start"), n, 3),
      end: f64(col("end"), n, 3),
      feed: f64(col("feed_mm_min"), n),
      vel: f64(col("vel_m_s"), n),
      toolAxis: axis.kind === "null" ? null : f64(axis, n, 3),
      turn: f64(col("turn_deg"), n),
    });
  }

  /** From records (tests, and a back end's plain list). */
  static from(moves: readonly Omit<Move, "id">[]): MoveTable {
    const n = moves.length;
    const t = new MoveTable(n, {
      line: new Int32Array(n),
      kind: new Uint8Array(n),
      deposit: new Uint8Array(n),
      bead: new Int32Array(n).fill(NULL_I32),
      layer: new Int32Array(n).fill(NULL_I32),
      start: new Float64Array(3 * n).fill(NaN),
      end: new Float64Array(3 * n),
      feed: new Float64Array(n).fill(NaN),
      vel: new Float64Array(n).fill(NaN),
      toolAxis: moves.some((m) => m.tool_axis) ? new Float64Array(3 * n).fill(NaN) : null,
      turn: new Float64Array(n).fill(NaN),
    });
    moves.forEach((m, i) => {
      t.line[i] = m.line;
      t.kind[i] = MOVE_KINDS.indexOf(m.kind) + 1;
      t.deposit[i] = m.deposit ? 1 : 0;
      if (m.bead != null) t.bead[i] = m.bead;
      if (m.layer != null) t.layer[i] = m.layer;
      if (m.start) t.start.set(m.start, 3 * i);
      t.end.set(m.end, 3 * i);
      if (m.feed_mm_min != null) t.feed[i] = m.feed_mm_min;
      if (m.vel_m_s != null) t.vel[i] = m.vel_m_s;
      if (m.tool_axis) t.toolAxis!.set(m.tool_axis, 3 * i);
      if (m.turn_deg != null) t.turn[i] = m.turn_deg;
    });
    return t;
  }

  hasStart(i: number): boolean {
    return !Number.isNaN(this.start[3 * i]);
  }

  isRapid(i: number): boolean {
    return this.kind[i] === 1;
  }

  /** The move of row i as a record; undefined outside the table. */
  get(i: number): Move | undefined {
    if (!(i >= 0 && i < this.length)) return undefined;
    const axis = this.toolAxis && !Number.isNaN(this.toolAxis[3 * i]) ? vec3(this.toolAxis, i) : null;
    return {
      id: i,
      line: this.line[i],
      kind: MOVE_KINDS[this.kind[i] - 1] ?? "linear",
      deposit: this.deposit[i] === 1,
      bead: this.bead[i] < 0 ? null : this.bead[i],
      layer: this.layer[i] < 0 ? null : this.layer[i],
      start: this.hasStart(i) ? vec3(this.start, i) : null,
      end: vec3(this.end, i),
      feed_mm_min: num(this.feed[i]),
      vel_m_s: num(this.vel[i]),
      tool_axis: axis,
      turn_deg: num(this.turn[i]),
    };
  }
}

// ---- robot samples

const REGRIPS = ["lift", "ptp", "lower"] as const;
const HOMES = ["start", "end"] as const;

/** RobotView.samples, ordered along the path. */
export class SampleTable {
  readonly length: number;
  /** Move id each sample lies on */
  readonly move: Int32Array;
  /** 0..1 along that move */
  readonly s: Float64Array;
  /** A1..A6 per sample, deg */
  readonly joints: Float64Array;
  /** `pointsPer` points xyz per sample, work-frame mm: base, A2, A3, wrist centre, flange centre, TCP */
  readonly points: Float64Array;
  readonly pointsPer: number;
  /** unit vectors xyz per sample */
  readonly flangeX: Float64Array;
  readonly flangeZ: Float64Array;
  /** 1 = no issue at this sample */
  readonly ok: Uint8Array;
  /** 0 = on the path; 1 lift, 2 ptp, 3 lower: a sample of a regrip after its move */
  readonly regrip: Uint8Array;
  /** 0, or 1 start / 2 end: a sample of the way from HOME before the first move / to HOME after the last */
  readonly home: Uint8Array;

  constructor(n: number, c: Omit<SampleTable, "length" | "get" | "tcp" | "moveOf">) {
    this.length = n;
    this.move = c.move;
    this.s = c.s;
    this.joints = c.joints;
    this.points = c.points;
    this.pointsPer = c.pointsPer;
    this.flangeX = c.flangeX;
    this.flangeZ = c.flangeZ;
    this.ok = c.ok;
    this.regrip = c.regrip;
    this.home = c.home;
  }

  static decode(table: WireTable, buffers: Buffers): SampleTable {
    const n = table.rows;
    const col = columnsOf(table, buffers);
    const pts = table.columns.points;
    const per = pts && "shape" in pts && pts.shape.length === 3 ? pts.shape[1] : 6;
    return new SampleTable(n, {
      move: i32(col("move"), n),
      s: f64(col("s"), n),
      joints: f64(col("joints"), n, 6),
      points: f64(col("points"), n, per * 3),
      pointsPer: per,
      flangeX: f64(col("flange_x"), n, 3),
      flangeZ: f64(col("flange_z"), n, 3),
      ok: flags(col("ok"), n),
      regrip: codes(col("regrip"), n, REGRIPS),
      home: codes(col("home"), n, HOMES),
    });
  }

  /** From records (tests). */
  static from(samples: readonly RobotSample[]): SampleTable {
    const n = samples.length;
    const per = samples[0]?.points.length ?? 6;
    const t = new SampleTable(n, {
      move: new Int32Array(n),
      s: new Float64Array(n),
      joints: new Float64Array(6 * n),
      points: new Float64Array(3 * per * n),
      pointsPer: per,
      flangeX: new Float64Array(3 * n),
      flangeZ: new Float64Array(3 * n),
      ok: new Uint8Array(n),
      regrip: new Uint8Array(n),
      home: new Uint8Array(n),
    });
    samples.forEach((s, i) => {
      t.move[i] = s.move;
      t.s[i] = s.s;
      t.joints.set(s.joints, 6 * i);
      t.points.set(s.points.flat(), 3 * per * i);
      t.flangeX.set(s.flange_x, 3 * i);
      t.flangeZ.set(s.flange_z, 3 * i);
      t.ok[i] = s.ok ? 1 : 0;
      t.regrip[i] = s.regrip ? REGRIPS.indexOf(s.regrip) + 1 : 0;
      t.home[i] = s.home ? HOMES.indexOf(s.home) + 1 : 0;
    });
    return t;
  }

  /** The move sample i lies on; -1 outside the table. */
  moveOf(i: number): number {
    return i >= 0 && i < this.length ? this.move[i] : -1;
  }

  /** The TCP (the last point) of sample i. */
  tcp(i: number): Vec3 {
    const o = (i * this.pointsPer + this.pointsPer - 1) * 3;
    return [this.points[o], this.points[o + 1], this.points[o + 2]];
  }

  /** The sample of row i as a record; undefined outside the table. */
  get(i: number): RobotSample | undefined {
    if (!(i >= 0 && i < this.length)) return undefined;
    const points: Vec3[] = [];
    for (let k = 0; k < this.pointsPer; k++) points.push(vec3(this.points, i * this.pointsPer + k));
    const s: RobotSample = {
      move: this.move[i],
      s: this.s[i],
      joints: Array.from(this.joints.subarray(6 * i, 6 * i + 6)),
      points,
      flange_x: vec3(this.flangeX, i),
      flange_z: vec3(this.flangeZ, i),
      ok: this.ok[i] === 1,
    };
    if (this.regrip[i]) s.regrip = REGRIPS[this.regrip[i] - 1];
    if (this.home[i]) s.home = HOMES[this.home[i] - 1];
    return s;
  }
}

// ---- KRL trace

/** ProgramView.krl.trace: which KRL line came from which G-code line. */
export class TraceTable {
  readonly length: number;
  /** modules[module[i] - 1] is the KRL module of entry i (any number of them) */
  readonly module: Uint32Array;
  readonly modules: readonly string[];
  /** 1-based line in that module's .src */
  readonly krlLine: Int32Array;
  /** 1-based G-code source line */
  readonly gcodeLine: Int32Array;
  /** whats[what[i] - 1]: "LIN", "trigger_on", ... */
  readonly what: Uint32Array;
  readonly whats: readonly string[];

  constructor(n: number, c: Omit<TraceTable, "length" | "get">) {
    this.length = n;
    this.module = c.module;
    this.modules = c.modules;
    this.krlLine = c.krlLine;
    this.gcodeLine = c.gcodeLine;
    this.what = c.what;
    this.whats = c.whats;
  }

  static decode(table: WireTable, buffers: Buffers): TraceTable {
    const n = table.rows;
    const col = columnsOf(table, buffers);
    const module = named(col("module"), n);
    const what = named(col("what"), n);
    return new TraceTable(n, {
      module: module.data,
      modules: module.names,
      krlLine: i32(col("krl_line"), n),
      gcodeLine: i32(col("gcode_line"), n),
      what: what.data,
      whats: what.names,
    });
  }

  /** From records (tests). */
  static from(trace: readonly TraceEntry[]): TraceTable {
    const modules = [...new Set(trace.map((t) => t.module))];
    const whats = [...new Set(trace.map((t) => t.what))];
    const moduleCode = new Map(modules.map((m, i) => [m, i + 1]));
    const whatCode = new Map(whats.map((w, i) => [w, i + 1]));
    return new TraceTable(trace.length, {
      module: Uint32Array.from(trace, (t) => moduleCode.get(t.module)!),
      modules,
      krlLine: Int32Array.from(trace, (t) => t.krl_line),
      gcodeLine: Int32Array.from(trace, (t) => t.gcode_line),
      what: Uint32Array.from(trace, (t) => whatCode.get(t.what)!),
      whats,
    });
  }

  get(i: number): TraceEntry | undefined {
    if (!(i >= 0 && i < this.length)) return undefined;
    return { module: this.modules[this.module[i] - 1], krl_line: this.krlLine[i], gcode_line: this.gcodeLine[i], what: this.whats[this.what[i] - 1] };
  }
}

// ---- the slicer's overhang

/** PlateView.overhang: per welded G-code line, the overhang at its end point (heat map). */
export class OverhangTable {
  readonly length: number;
  readonly lines: Int32Array;
  /** growth direction from vertical, deg; NaN = nothing below to weld onto */
  readonly alpha: Float64Array;
  /** [deposition] limit of the point's weld position; NaN while [deposition] is unknown */
  readonly limit: Float64Array;

  constructor(lines: Int32Array, alpha: Float64Array, limit: Float64Array) {
    this.length = lines.length;
    this.lines = lines;
    this.alpha = alpha;
    this.limit = limit;
  }

  static decode(table: WireTable, buffers: Buffers): OverhangTable {
    const n = table.rows;
    const col = columnsOf(table, buffers);
    return new OverhangTable(i32(col("lines"), n), f64(col("alpha_deg"), n), f64(col("limit_deg"), n));
  }

  /** From the plain lists (tests). */
  static from(o: { lines: number[]; alpha_deg: (number | null)[]; limit_deg: (number | null)[] }): OverhangTable {
    return new OverhangTable(
      Int32Array.from(o.lines),
      Float64Array.from(o.alpha_deg, (v) => v ?? NaN),
      Float64Array.from(o.limit_deg, (v) => v ?? NaN),
    );
  }
}

export function decodeEvents(table: WireTable, buffers: Buffers): ProcessEvent[] {
  return tableRecords<ProcessEvent>(table, buffers);
}

/** Every buffer a wire view names by hash, anywhere in it. */
export function collectHashes(node: unknown, into: Map<string, BufferRef> = new Map()): Map<string, BufferRef> {
  if (Array.isArray(node)) for (const v of node) collectHashes(v, into);
  else if (isBufferRef(node)) {
    if (node.hash) into.set(node.hash, node);
  } else if (typeof node === "object" && node !== null) for (const v of Object.values(node)) collectHashes(v, into);
  return into;
}
