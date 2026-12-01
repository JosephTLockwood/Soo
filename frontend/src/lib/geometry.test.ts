import * as THREE from "three";
import { describe, expect, it } from "vitest";
import type { Move, ProcessEvent, Vec3 } from "@/api/types";
import { MoveTable } from "@/api/tables";
import {
  ALL_VISIBLE,
  buildPathGeometry,
  categoryOf,
  effectiveLayers,
  eventPoints,
  fitView,
  movesByLine,
  pickSegment,
  segmentsForMoves,
} from "./geometry";

let nextId = 0;
function mv(p: Partial<Move> & { end: Vec3 }): Move {
  return {
    id: nextId++,
    line: p.line ?? nextId,
    kind: p.kind ?? "linear",
    deposit: p.deposit ?? false,
    bead: p.bead ?? null,
    layer: p.layer ?? null,
    start: p.start === undefined ? [0, 0, 0] : p.start,
    end: p.end,
    feed_mm_min: p.feed_mm_min ?? 600,
    vel_m_s: p.vel_m_s ?? 0.01,
  };
}

/** Two layers: approach rapid, plunge, 2 weld moves, lift, travel, plunge, 2 weld (arc) moves, retract. */
function program(): MoveTable {
  return MoveTable.from(records());
}

function records(): Move[] {
  nextId = 0;
  return [
    mv({ kind: "rapid", start: null, end: [0, 0, 10], line: 3 }),
    mv({ start: [0, 0, 10], end: [0, 0, 1], line: 4 }),
    mv({ deposit: true, layer: 0, bead: 1, start: [0, 0, 1], end: [10, 0, 1], line: 6 }),
    mv({ deposit: true, layer: 0, bead: 1, start: [10, 0, 1], end: [10, 10, 1], line: 7 }),
    mv({ kind: "rapid", start: [10, 10, 1], end: [10, 10, 5], line: 9 }),
    mv({ start: [10, 10, 5], end: [0, 0, 3], line: 10 }),
    mv({ deposit: true, layer: 1, bead: 2, kind: "arc", start: [0, 0, 3], end: [5, 1, 3], line: 12 }),
    mv({ deposit: true, layer: 1, bead: 2, kind: "arc", start: [5, 1, 3], end: [10, 0, 3], line: 12 }),
    mv({ kind: "rapid", start: [10, 0, 3], end: [10, 0, 20], line: 14 }),
  ];
}

describe("categoryOf", () => {
  it("only deposit moves are welds, whatever their kind", () => {
    expect(categoryOf({ deposit: true, kind: "arc" })).toBe("weld");
    expect(categoryOf({ deposit: true, kind: "linear" })).toBe("weld");
    expect(categoryOf({ deposit: false, kind: "linear" })).toBe("travel");
    expect(categoryOf({ deposit: false, kind: "arc" })).toBe("travel");
    expect(categoryOf({ deposit: false, kind: "rapid" })).toBe("rapid");
  });
});

describe("effectiveLayers", () => {
  it("attaches travel to the next deposit layer, trailing moves to the last", () => {
    expect(Array.from(effectiveLayers(program()))).toEqual([0, 0, 0, 0, 1, 1, 1, 1, 1]);
  });
  it("is -1 everywhere without deposit moves", () => {
    expect(Array.from(effectiveLayers(MoveTable.from([mv({ end: [0, 0, 0] }), mv({ end: [1, 0, 0] })])))).toEqual([-1, -1]);
  });
});

describe("buildPathGeometry", () => {
  const moves = program();
  const eff = effectiveLayers(moves);

  it("splits into one merged buffer per category and skips the start-less first move", () => {
    const g = buildPathGeometry(moves, eff, ALL_VISIBLE);
    expect(g.weld.count).toBe(4);
    expect(g.travel.count).toBe(2);
    expect(g.rapid.count).toBe(2); // first rapid has no start
    expect(g.weld.positions).toHaveLength(4 * 6);
    expect(Array.from(g.weld.moveIds)).toEqual([2, 3, 6, 7]);
    expect(Array.from(g.travel.moveIds)).toEqual([1, 5]);
    expect(g.weld.shades).toHaveLength(4 * 6);
    expect(g.travel.shades).toBeNull();
    expect(Array.from(g.weld.positions.subarray(0, 6))).toEqual([0, 0, 1, 10, 0, 1]);
  });

  it("pick buffer maps segment index → move id for every visible segment", () => {
    const g = buildPathGeometry(moves, eff, ALL_VISIBLE);
    expect(g.pick.count).toBe(8);
    expect(Array.from(g.pick.moveIds)).toEqual([1, 2, 3, 4, 5, 6, 7, 8]);
    for (let i = 0; i < g.pick.count; i++) {
      const m = moves.get(g.pick.moveIds[i])!;
      expect(m).toEqual({ ...records()[m.id], tool_axis: null, turn_deg: null }); // the table gives the record back
      expect(Array.from(g.pick.positions.subarray(i * 6, i * 6 + 6))).toEqual([...m.start!, ...m.end]);
    }
  });

  it("filters by highest layer and by 'only this layer'", () => {
    const upTo0 = buildPathGeometry(moves, eff, { ...ALL_VISIBLE, layerMax: 0 });
    expect(Array.from(upTo0.pick.moveIds)).toEqual([1, 2, 3]);
    const only1 = buildPathGeometry(moves, eff, { ...ALL_VISIBLE, layerMax: 1, layerOnly: true });
    expect(Array.from(only1.pick.moveIds)).toEqual([4, 5, 6, 7, 8]);
    const all = buildPathGeometry(moves, eff, { ...ALL_VISIBLE, layerMax: 1 });
    expect(all.pick.count).toBe(8);
  });

  it("hides travel and rapids when toggled off (welds always stay)", () => {
    const g = buildPathGeometry(moves, eff, { ...ALL_VISIBLE, showTravel: false, showRapids: false });
    expect(g.travel.count).toBe(0);
    expect(g.rapid.count).toBe(0);
    expect(Array.from(g.pick.moveIds)).toEqual([2, 3, 6, 7]);
  });

  it("shades lower layers darker", () => {
    const g = buildPathGeometry(moves, eff, ALL_VISIBLE, { min: 1, max: 3 });
    const low = g.weld.shades![0];
    const high = g.weld.shades![2 * 6];
    expect(low).toBeLessThan(high);
    expect(high).toBeLessThanOrEqual(1);
  });
});

describe("selection helpers", () => {
  it("groups moves by G-code line (arcs give several moves)", () => {
    const m = movesByLine(program());
    expect(m.get(12)).toEqual([6, 7]);
    expect(m.get(6)).toEqual([2]);
  });
  it("builds highlight segments for move ids", () => {
    const moves = program();
    expect(Array.from(segmentsForMoves(moves, [6, 7]))).toEqual([0, 0, 3, 5, 1, 3, 5, 1, 3, 10, 0, 3]);
    expect(segmentsForMoves(moves, [0])).toHaveLength(0); // no start
  });
});

describe("eventPoints", () => {
  it("places on/off at the end of the move before the event, with its layer", () => {
    const moves = program();
    const eff = effectiveLayers(moves);
    const events: ProcessEvent[] = [
      { line: 5, kind: "deposit_on", bead: 1, after_move: 1 },
      { line: 8, kind: "deposit_off", bead: 1, after_move: 3 },
      { line: 11, kind: "deposit_on", bead: 2, after_move: 5 },
      { line: 13, kind: "dwell", bead: null, seconds: 1, after_move: 7 },
    ];
    const pts = eventPoints(moves, events, eff);
    expect(pts.map((p) => [p.kind, p.pos, p.layer])).toEqual([
      ["deposit_on", [0, 0, 1], 0],
      ["deposit_off", [10, 10, 1], 0],
      ["deposit_on", [0, 0, 3], 1],
    ]);
  });
});

describe("pickSegment", () => {
  function camera(pos: Vec3, target: Vec3, w = 800, h = 600) {
    const cam = new THREE.PerspectiveCamera(40, w / h, 0.1, 1000);
    cam.up.set(0, 0, 1);
    cam.position.set(...pos);
    cam.lookAt(...target);
    cam.updateMatrixWorld();
    return new THREE.Matrix4().multiplyMatrices(cam.projectionMatrix, cam.matrixWorldInverse).elements;
  }
  // Top view onto the XY plane: two horizontal segments, one at y=0 and one at y=20.
  const positions = new Float32Array([-10, 0, 0, 10, 0, 0, -10, 20, 0, 10, 20, 0]);
  const vp = camera([0, 10, 100], [0, 10, 0]);

  it("returns the segment under the pointer", () => {
    // project the midpoint of segment 1 to find its pixel
    const p = new THREE.Vector3(0, 20, 0).applyMatrix4(new THREE.Matrix4().fromArray(vp));
    const px = (p.x * 0.5 + 0.5) * 800;
    const py = (0.5 - p.y * 0.5) * 600;
    expect(pickSegment(positions, vp, 800, 600, px, py, 6)).toBe(1);
    expect(pickSegment(positions, vp, 800, 600, px, py + 3, 6)).toBe(1);
  });

  it("returns -1 when nothing is within tolerance", () => {
    expect(pickSegment(positions, vp, 800, 600, 400, 300, 4)).toBe(-1);
  });

  it("ignores segments behind the camera", () => {
    const behind = new Float32Array([-10, 10, 200, 10, 10, 200]);
    expect(pickSegment(behind, vp, 800, 600, 400, 300, 50)).toBe(-1);
  });

  it("prefers the nearer of two overlapping segments", () => {
    const stacked = new Float32Array([-10, 10, 0, 10, 10, 0, -10, 10, 5, 10, 10, 5]);
    expect(pickSegment(stacked, vp, 800, 600, 400, 300, 6)).toBe(1);
  });
});

describe("fitView", () => {
  it("centres on the box and backs off along dir", () => {
    const v = fitView({ min: [0, 0, 0], max: [100, 50, 10] }, [0, 0, 1], [0, 1, 0], 40, 1.5);
    expect(v.center).toEqual([50, 25, 5]);
    expect(v.position[0]).toBeCloseTo(50);
    expect(v.position[2]).toBeGreaterThan(100);
  });
});
