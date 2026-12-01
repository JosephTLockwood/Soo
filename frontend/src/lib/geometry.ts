import type { Bounds, Move, ProcessEvent, Vec3 } from "@/api/types";
import type { MoveTable } from "@/api/tables";

export type Category = "weld" | "travel" | "rapid";

/** Weld = deposit move (any kind). Rapid = G0. Everything else = non-weld G1/G2/G3 travel. */
export function categoryOf(m: Pick<Move, "deposit" | "kind">): Category {
  if (m.deposit) return "weld";
  return m.kind === "rapid" ? "rapid" : "travel";
}

/** categoryOf for row i of the move table. */
export function categoryAt(moves: MoveTable, i: number): Category {
  return moves.deposit[i] === 1 ? "weld" : moves.isRapid(i) ? "rapid" : "travel";
}

/**
 * Layer used for filtering. Deposit moves use their own layer. Non-deposit moves have
 * layer=null in the contract, so they are attached to the layer of the NEXT deposit move
 * (the travel that leads into it); trailing moves after the last bead use the previous one.
 * Returns -1 for every move when the program has no deposit moves at all.
 */
export function effectiveLayers(moves: Pick<MoveTable, "layer" | "length">): Int32Array {
  const layer = moves.layer; // negative = none
  const out = new Int32Array(moves.length).fill(-1);
  let next = -1;
  for (let i = moves.length - 1; i >= 0; i--) {
    if (layer[i] >= 0) next = layer[i];
    out[i] = next;
  }
  let prev = -1;
  for (let i = 0; i < moves.length; i++) {
    if (layer[i] >= 0) prev = layer[i];
    else if (out[i] === -1) out[i] = prev;
  }
  return out;
}

export interface PathFilter {
  /** Highest layer shown (inclusive); null = all layers. */
  layerMax: number | null;
  /** Show only `layerMax`. */
  layerOnly: boolean;
  showTravel: boolean;
  showRapids: boolean;
}

export const ALL_VISIBLE: PathFilter = { layerMax: null, layerOnly: false, showTravel: true, showRapids: true };

export function layerVisible(eff: number, f: PathFilter): boolean {
  if (f.layerMax == null) return true;
  if (eff < 0) return !f.layerOnly;
  return f.layerOnly ? eff === f.layerMax : eff <= f.layerMax;
}

export function moveVisible(m: Pick<Move, "deposit" | "kind" | "start">, eff: number, f: PathFilter): boolean {
  if (!m.start) return false;
  const cat = categoryOf(m);
  if (cat === "travel" && !f.showTravel) return false;
  if (cat === "rapid" && !f.showRapids) return false;
  return layerVisible(eff, f);
}

/** moveVisible for row i of the move table. */
export function moveVisibleAt(moves: MoveTable, i: number, eff: number, f: PathFilter): boolean {
  if (!moves.hasStart(i)) return false;
  if (moves.deposit[i] !== 1 && (moves.isRapid(i) ? !f.showRapids : !f.showTravel)) return false;
  return layerVisible(eff, f);
}

export interface SegmentBuffer {
  /** xyz xyz per segment */
  positions: Float32Array;
  /** move id per segment */
  moveIds: Int32Array;
  /** per-vertex shade (≤1) as rgb, weld only: lower Z = darker */
  shades: Float32Array | null;
  count: number;
}

export interface PathGeometry {
  weld: SegmentBuffer;
  travel: SegmentBuffer;
  rapid: SegmentBuffer;
  /** All visible segments, for picking: segment index → pick.moveIds[index]. */
  pick: SegmentBuffer;
}

function emptyBuffer(n: number, withShade: boolean): SegmentBuffer {
  return {
    positions: new Float32Array(n * 6),
    moveIds: new Int32Array(n),
    shades: withShade ? new Float32Array(n * 6) : null,
    count: 0,
  };
}

function shrink(b: SegmentBuffer): SegmentBuffer {
  return {
    positions: b.positions.slice(0, b.count * 6),
    moveIds: b.moveIds.slice(0, b.count),
    shades: b.shades ? b.shades.slice(0, b.count * 6) : null,
    count: b.count,
  };
}

function push(b: SegmentBuffer, moves: MoveTable, i: number) {
  const o = b.count * 6;
  const k = 3 * i;
  b.positions[o] = moves.start[k];
  b.positions[o + 1] = moves.start[k + 1];
  b.positions[o + 2] = moves.start[k + 2];
  b.positions[o + 3] = moves.end[k];
  b.positions[o + 4] = moves.end[k + 1];
  b.positions[o + 5] = moves.end[k + 2];
  b.moveIds[b.count] = i;
  b.count++;
}

/**
 * One merged buffer per category (+ a combined pick buffer), filtered by layer and
 * visibility toggles. O(n), no per-move objects.
 */
export function buildPathGeometry(
  moves: MoveTable,
  eff: Int32Array,
  filter: PathFilter,
  zRange?: { min: number; max: number },
): PathGeometry {
  const { start, end, layer } = moves;
  const n = moves.length;
  const weld = emptyBuffer(n, true);
  const travel = emptyBuffer(n, false);
  const rapid = emptyBuffer(n, false);
  const pick = emptyBuffer(n, false);
  const zMin = zRange?.min ?? 0;
  const zSpan = Math.max(1e-6, (zRange?.max ?? 1) - zMin);
  // Fake lighting so stacked beads read as a solid: lower layers darker, alternate layers
  // slightly different, and segment direction against a fixed light in XY.
  const shade = (z: number) => 0.55 + 0.45 * Math.min(1, Math.max(0, (z - zMin) / zSpan));
  for (let i = 0; i < n; i++) {
    if (!moveVisibleAt(moves, i, eff[i], filter)) continue;
    const cat = categoryAt(moves, i);
    const b = cat === "weld" ? weld : cat === "travel" ? travel : rapid;
    if (b.shades) {
      const o = b.count * 6;
      const k = 3 * i;
      const dx = end[k] - start[k], dy = end[k + 1] - start[k + 1];
      const len = Math.hypot(dx, dy);
      const lit = (len > 1e-9 ? 0.8 + 0.2 * Math.abs((dx * 0.8 + dy * 0.6) / len) : 1) * ((layer[i] >= 0 ? layer[i] : 0) % 2 ? 0.9 : 1);
      const s0 = shade(start[k + 2]) * lit;
      const s1 = shade(end[k + 2]) * lit;
      b.shades[o] = b.shades[o + 1] = b.shades[o + 2] = s0;
      b.shades[o + 3] = b.shades[o + 4] = b.shades[o + 5] = s1;
    }
    push(b, moves, i);
    push(pick, moves, i);
  }
  return { weld: shrink(weld), travel: shrink(travel), rapid: shrink(rapid), pick: shrink(pick) };
}

/** Segments for an explicit set of move ids (selection / hover highlight). */
export function segmentsForMoves(moves: MoveTable, ids: ArrayLike<number>): Float32Array {
  const out = new Float32Array(ids.length * 6);
  let k = 0;
  for (let j = 0; j < ids.length; j++) {
    const id = ids[j];
    if (!(id >= 0 && id < moves.length) || !moves.hasStart(id)) continue;
    out.set(moves.start.subarray(3 * id, 3 * id + 3), k);
    out.set(moves.end.subarray(3 * id, 3 * id + 3), k + 3);
    k += 6;
  }
  return out.slice(0, k);
}

/** Ids of the weld moves of one bead. */
export function movesOfBead(moves: MoveTable, bead: number): number[] {
  const out: number[] = [];
  for (let i = 0; i < moves.length; i++) if (moves.deposit[i] === 1 && moves.bead[i] === bead) out.push(i);
  return out;
}

export function movesByLine(moves: MoveTable): Map<number, number[]> {
  const map = new Map<number, number[]>();
  for (let i = 0; i < moves.length; i++) {
    const l = map.get(moves.line[i]);
    if (l) l.push(i);
    else map.set(moves.line[i], [i]);
  }
  return map;
}

export interface EventPoint {
  kind: "deposit_on" | "deposit_off";
  line: number;
  pos: Vec3;
  layer: number;
}

/** Deposit on/off markers, placed at the end of the move just before the event. */
export function eventPoints(moves: MoveTable, events: readonly ProcessEvent[], eff: Int32Array): EventPoint[] {
  const at = (a: Float64Array, i: number): Vec3 => [a[3 * i], a[3 * i + 1], a[3 * i + 2]];
  const out: EventPoint[] = [];
  for (const ev of events) {
    if (ev.kind !== "deposit_on" && ev.kind !== "deposit_off") continue;
    let pos: Vec3 | null = null;
    let layer = -1;
    if (ev.after_move != null && ev.after_move >= 0 && ev.after_move < moves.length) {
      pos = at(moves.end, ev.after_move);
      const next = ev.after_move + 1;
      layer = ev.kind === "deposit_on" && next < moves.length ? eff[next] : eff[ev.after_move];
    } else if (moves.length) {
      pos = moves.hasStart(0) ? at(moves.start, 0) : at(moves.end, 0);
      layer = eff[0];
    }
    if (pos) out.push({ kind: ev.kind, line: ev.line, pos, layer });
  }
  return out;
}

/**
 * Screen-space picking: nearest visible segment to the pointer within `tolPx`.
 * `viewProj` is column-major (THREE.Matrix4.elements). Returns the segment index or -1.
 * Candidates within 1 px of each other prefer the one nearer the camera.
 */
export function pickSegment(
  positions: Float32Array,
  viewProj: ArrayLike<number>,
  width: number,
  height: number,
  px: number,
  py: number,
  tolPx = 6,
): number {
  const e = viewProj;
  let best = -1;
  let bestD = Infinity;
  let bestZ = Infinity;
  const n = positions.length / 6;
  for (let i = 0; i < n; i++) {
    const o = i * 6;
    const ax = positions[o], ay = positions[o + 1], az = positions[o + 2];
    const bx = positions[o + 3], by = positions[o + 4], bz = positions[o + 5];
    const aw = e[3] * ax + e[7] * ay + e[11] * az + e[15];
    const bw = e[3] * bx + e[7] * by + e[11] * bz + e[15];
    if (aw <= 1e-6 || bw <= 1e-6) continue; // behind the camera
    const asx = (((e[0] * ax + e[4] * ay + e[8] * az + e[12]) / aw) * 0.5 + 0.5) * width;
    const asy = (0.5 - ((e[1] * ax + e[5] * ay + e[9] * az + e[13]) / aw) * 0.5) * height;
    const bsx = (((e[0] * bx + e[4] * by + e[8] * bz + e[12]) / bw) * 0.5 + 0.5) * width;
    const bsy = (0.5 - ((e[1] * bx + e[5] * by + e[9] * bz + e[13]) / bw) * 0.5) * height;
    if (px < Math.min(asx, bsx) - tolPx || px > Math.max(asx, bsx) + tolPx) continue;
    if (py < Math.min(asy, bsy) - tolPx || py > Math.max(asy, bsy) + tolPx) continue;
    const dx = bsx - asx, dy = bsy - asy;
    const len2 = dx * dx + dy * dy;
    let t = len2 > 0 ? ((px - asx) * dx + (py - asy) * dy) / len2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const cx = asx + t * dx - px, cy = asy + t * dy - py;
    const d = Math.sqrt(cx * cx + cy * cy);
    if (d > tolPx) continue;
    const az2 = (e[2] * ax + e[6] * ay + e[10] * az + e[14]) / aw;
    const bz2 = (e[2] * bx + e[6] * by + e[10] * bz + e[14]) / bw;
    const z = az2 + t * (bz2 - az2);
    if (best === -1 || d < bestD - 1 || (Math.abs(d - bestD) <= 1 && z < bestZ)) {
      best = i;
      bestD = d;
      bestZ = z;
    }
  }
  return best;
}

export function unionBounds(...bs: (Bounds | null | undefined)[]): Bounds | null {
  let out: Bounds | null = null;
  for (const b of bs) {
    if (!b) continue;
    if (!out) out = { min: [...b.min] as Vec3, max: [...b.max] as Vec3 };
    else
      for (let k = 0; k < 3; k++) {
        out.min[k] = Math.min(out.min[k], b.min[k]);
        out.max[k] = Math.max(out.max[k], b.max[k]);
      }
  }
  return out;
}

export function boundsOfPoints(points: readonly Vec3[]): Bounds | null {
  if (!points.length) return null;
  const min: Vec3 = [Infinity, Infinity, Infinity];
  const max: Vec3 = [-Infinity, -Infinity, -Infinity];
  for (const p of points)
    for (let k = 0; k < 3; k++) {
      min[k] = Math.min(min[k], p[k]);
      max[k] = Math.max(max[k], p[k]);
    }
  return { min, max };
}

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a: Vec3): Vec3 => {
  const l = Math.hypot(a[0], a[1], a[2]) || 1;
  return [a[0] / l, a[1] / l, a[2] / l];
};

/**
 * Camera placement that frames a box when looking along `-dir` (dir points from the target
 * to the camera). Projects the 8 corners onto the view basis so flat parts frame tightly.
 */
export function fitView(box: Bounds, dir: Vec3, up: Vec3, vfovDeg: number, aspect: number, padding = 1.15) {
  const center: Vec3 = [(box.min[0] + box.max[0]) / 2, (box.min[1] + box.max[1]) / 2, (box.min[2] + box.max[2]) / 2];
  const f = norm(dir);
  let r = cross(up, f);
  if (Math.hypot(r[0], r[1], r[2]) < 1e-6) r = cross([0, 1, 0], f);
  r = norm(r);
  const u = cross(f, r);
  let w = 1, h = 1, d = 0;
  for (let i = 0; i < 8; i++) {
    const c: Vec3 = [i & 1 ? box.max[0] : box.min[0], i & 2 ? box.max[1] : box.min[1], i & 4 ? box.max[2] : box.min[2]];
    const v = sub(c, center);
    w = Math.max(w, Math.abs(dot(v, r)));
    h = Math.max(h, Math.abs(dot(v, u)));
    d = Math.max(d, dot(v, f));
  }
  const t = Math.tan(((vfovDeg / 2) * Math.PI) / 180);
  const distance = Math.max(h / t, w / (t * aspect)) * padding + d;
  const position: Vec3 = [center[0] + f[0] * distance, center[1] + f[1] * distance, center[2] + f[2] * distance];
  return { center, position, distance, halfWidth: w, halfHeight: h };
}
