import { describe, expect, it } from "vitest";
import type { Move } from "@/api/types";
import { MoveTable, OverhangTable, SampleTable } from "@/api/tables";
import { heatColor, heatColors, overhangByLine, toolAxisTicks } from "./overhang";
import { jointSeries, polyline } from "./joints";

const move = (id: number, line: number, extra: Partial<Move> = {}): Move =>
  ({ id, line, kind: "linear", deposit: true, bead: 1, layer: 0, start: [0, 0, 0], end: [id, 0, 0], feed_mm_min: 480, vel_m_s: 0.008, ...extra }) as Move;

describe("overhang heat map", () => {
  it("reads the slicer's per-line overhang", () => {
    const m = overhangByLine(OverhangTable.from({ lines: [7, 8], alpha_deg: [12, null], limit_deg: [20, 50] }));
    expect(m.get(7)).toEqual({ alpha: 12, limit: 20 });
    expect(m.get(8)).toEqual({ alpha: null, limit: 50 });
    expect(overhangByLine(null).size).toBe(0);
  });
  it("is red beyond the limit and for nothing below, teal when supported", () => {
    const red = heatColor({ alpha: 55, limit: 50 });
    expect(red[0]).toBeGreaterThan(0.8);
    expect(heatColor({ alpha: null, limit: 50 })).toEqual(red);
    const ok = heatColor({ alpha: 0, limit: 50 });
    expect(ok[1]).toBeGreaterThan(ok[0]);
    const near = heatColor({ alpha: 49, limit: 50 });
    expect(near[0]).toBeGreaterThan(near[2]); // amber
  });
  it("colours each segment by its move's line", () => {
    const moves = MoveTable.from([move(0, 5), move(1, 6)]);
    const c = heatColors(new Int32Array([1]), moves, new Map([[6, { alpha: 80, limit: 50 }]]));
    expect(c.length).toBe(6);
    expect(c[0]).toBeGreaterThan(0.8);
  });
});

describe("tool axis ticks", () => {
  it("draws one tick per weld move with an axis, along the axis", () => {
    const moves = MoveTable.from([move(0, 5, { tool_axis: [0, 0, 1] }), move(1, 6), move(2, 7, { tool_axis: [0.6, 0, 0.8], deposit: false })]);
    const t = toolAxisTicks(moves, () => true, 10);
    expect(Array.from(t)).toEqual([0, 0, 0, 0, 0, 10]);
  });
  it("thins dense paths", () => {
    const moves = MoveTable.from(Array.from({ length: 100 }, (_, i) => move(i, i, { tool_axis: [0, 0, 1] })));
    expect(toolAxisTicks(moves, () => true, 5, 10).length / 6).toBe(10);
  });
});

describe("joint readout", () => {
  it("puts the joints on path length", () => {
    const sample = (x: number, a5: number) => ({
      move: 0,
      s: 1,
      joints: [0, -90, 90, 0, a5, 0],
      points: [[0, 0, 0], [x, 0, 0]],
      flange_x: [1, 0, 0],
      flange_z: [0, 0, 1],
      ok: true,
    });
    const robot = { status: "checked", samples: SampleTable.from([sample(0, 40), sample(3, 30), sample(7, 20)] as never) } as never;
    const s = jointSeries(robot)!;
    expect(Array.from(s.x)).toEqual([0, 3, 7]);
    expect(Array.from(s.q[4])).toEqual([40, 30, 20]);
    expect(polyline(s.x, s.q[4], 70, 10, 0, 40)).toBe("0.0,0.0 30.0,2.5 70.0,5.0");
    expect(jointSeries({ status: "not_checked", samples: SampleTable.from([]) } as never)).toBeNull();
  });
});
