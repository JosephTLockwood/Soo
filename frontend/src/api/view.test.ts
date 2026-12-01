import { describe, expect, it, vi } from "vitest";
import { ApiError, createApi, type Transport } from "./client";
import { collectHashes, MoveTable, NULL_I32, SampleTable, tableRecords, TraceTable, type BufferRef, type WireColumn, type WireTable } from "./tables";
import type { WireSessionView } from "./types";
import { ViewHydrator } from "./view";

// ---- a back end in miniature: buffers by "hash", as the server names them

const store = new Map<string, ArrayBuffer>();
let seq = 0;

function put(dtype: BufferRef["dtype"], shape: number[], data: ArrayBufferView, extra: Partial<BufferRef> = {}): BufferRef {
  const bytes = data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength) as ArrayBuffer;
  const key = `${dtype}:${Array.from(new Uint8Array(bytes)).join(",")}`;
  let hash = [...store.keys()].find((h) => h.endsWith(`|${key}`));
  if (!hash) {
    hash = `h${seq++}|${key}`;
    store.set(hash, bytes);
  }
  return { dtype, shape, bytes: bytes.byteLength, hash, ...extra };
}

const f64 = (rows: number[][] | number[]): BufferRef => {
  const flat = (rows as unknown[]).flat() as number[];
  const width = Array.isArray(rows[0]) ? [(rows[0] as number[]).length] : [];
  return put("f64", [rows.length, ...width], new Float64Array(flat));
};
const i32 = (v: number[]) => put("i32", [v.length], new Int32Array(v));
const flag = (v: number[]) => put("u8", [v.length], new Uint8Array(v), { flag: true });
const names = (v: number[], values: string[]) => put("u8", [v.length], new Uint8Array(v), { values });
const utf8 = (text: string) => {
  const b = new TextEncoder().encode(text);
  return put("utf8", [b.length], b);
};

/** Three moves: a rapid without a start, then two welds of bead 1. */
function movesTable(endX = 10): WireTable {
  return {
    rows: 3,
    columns: {
      id: i32([0, 1, 2]),
      line: i32([3, 5, 6]),
      kind: names([2, 1, 1], ["linear", "rapid"]),
      deposit: flag([0, 1, 1]),
      bead: i32([NULL_I32, 1, 1]),
      layer: i32([NULL_I32, 0, 0]),
      start: f64([[NaN, NaN, NaN], [0, 0, 5], [0.1234, 0, 5]]),
      end: f64([[0, 0, 5], [0.1234, 0, 5], [endX, 0, 5]]),
      feed_mm_min: f64([NaN, 600, 600]),
      vel_m_s: f64([0.05, 0.01, 0.01]),
      tool_axis: { null: true },
      turn_deg: { null: true },
    },
  };
}

function samplesTable(): WireTable {
  return {
    rows: 2,
    columns: {
      move: i32([1, 1]),
      s: f64([0.5, 1]),
      joints: f64([[0, -90, 90, 0, 45, 0], [1, -90, 90, 0, 45, 0]]),
      points: put("f64", [2, 2, 3], new Float64Array([0, 0, 0, 1, 2, 3, 0, 0, 0, 4, 5, 6])),
      flange_x: f64([[1, 0, 0], [1, 0, 0]]),
      flange_z: f64([[0, 0, 1], [0, 0, 1]]),
      ok: flag([1, 0]),
      regrip: { ...names([0, 2], ["lift", "ptp"]), optional: true },
    },
  };
}

function wire(viewId: string, opts: { path?: string; endX?: number } = {}): WireSessionView {
  return {
    config: { path: opts.path ?? null, dirty: false, sha256: "c", sections: [], gcode: {} as never, krl: {} as never, diagnostics: [] },
    program: {
      view_id: viewId,
      name: "p.gcode",
      path: null,
      sha256: "s",
      text: utf8("G21\nG1 X1\n"),
      line_count: 2,
      ok: true,
      stage_failed: null,
      analysis: "done",
      diagnostics: [],
      moves: movesTable(opts.endX),
      events: { rows: 1, columns: { line: i32([4]), kind: names([1], ["deposit_on"]), bead: i32([1]), after_move: i32([0]), seconds: { null: true, optional: true } } },
      layers: [],
      stats: { moves: 3, beads: 1, layers: 1, weld_length_mm: 10, travel_length_mm: 0, est_time_s: null },
      bounds: null,
      scene: { work_volume: null, robot_base_in_work: null, torch_axis_in_work: null },
      krl: {
        modules: [{ name: "A3D_P", role: "main", src: utf8("DEF A3D_P()\nEND\n"), dat: "DEFDAT A3D_P\nENDDAT\n" }],
        trace: { rows: 2, columns: { module: names([1, 1], ["A3D_P"]), krl_line: i32([7, 8]), gcode_line: i32([5, 6]), what: names([1, 1], ["LIN"]) } },
      },
      checks: {},
      production_blockers: [],
      robot: { status: "checked", reason: null, model: null, base_in_work: null, home_joints: null, samples: samplesTable(), issues: [], summary: {} as never, cell: [] },
    },
    plate: null,
    robot_preview: null,
  };
}

function hydrator() {
  const fetchBuffer = vi.fn(async (hash: string) => {
    const b = store.get(hash);
    if (!b) throw new ApiError(404, "no such buffer");
    return b;
  });
  return { h: new ViewHydrator(fetchBuffer), fetchBuffer };
}

describe("a session view from the wire", () => {
  it("fetches each buffer the view names once and decodes the tables", async () => {
    const { h, fetchBuffer } = hydrator();
    const w = wire("v1");
    const s = await h.hydrate(w);
    expect(fetchBuffer).toHaveBeenCalledTimes(collectHashes(w).size);
    const p = s.program!;
    expect(p.text).toBe("G21\nG1 X1\n");
    expect(p.krl!.modules[0].src).toBe("DEF A3D_P()\nEND\n");
    expect(p.krl!.modules[0].dat).toBe("DEFDAT A3D_P\nENDDAT\n");
    expect(p.moves).toBeInstanceOf(MoveTable);
    expect(p.moves.length).toBe(3);
    // the numbers are the doubles the back end had: nothing is rounded to float32
    expect(p.moves.get(2)).toEqual({
      id: 2, line: 6, kind: "linear", deposit: true, bead: 1, layer: 0, start: [0.1234, 0, 5], end: [10, 0, 5],
      feed_mm_min: 600, vel_m_s: 0.01, tool_axis: null, turn_deg: null,
    });
    expect(p.moves.get(0)).toMatchObject({ kind: "rapid", deposit: false, bead: null, layer: null, start: null, feed_mm_min: null });
    expect(p.moves.toolAxis).toBeNull();
    expect(p.moves.get(3)).toBeUndefined();
    expect(p.events).toEqual([{ line: 4, kind: "deposit_on", bead: 1, after_move: 0 }]);
    const samples = p.robot!.samples;
    expect(samples).toBeInstanceOf(SampleTable);
    expect(samples.get(1)).toEqual({
      move: 1, s: 1, joints: [1, -90, 90, 0, 45, 0], points: [[0, 0, 0], [4, 5, 6]], flange_x: [1, 0, 0], flange_z: [0, 0, 1], ok: false, regrip: "ptp",
    });
    expect(samples.get(0)!.regrip).toBeUndefined();
    expect(samples.tcp(1)).toEqual([4, 5, 6]);
    expect(samples.moveOf(5)).toBe(-1);
    expect(p.krl!.trace).toBeInstanceOf(TraceTable);
    expect(p.krl!.trace.get(1)).toEqual({ module: "A3D_P", krl_line: 8, gcode_line: 6, what: "LIN" });
  });

  it("an unchanged program costs nothing: no fetch, and the same objects", async () => {
    const { h, fetchBuffer } = hydrator();
    const first = await h.hydrate(wire("v1"));
    fetchBuffer.mockClear();
    const saved = await h.hydrate(wire("v1", { path: "C:/cell.toml" })); // e.g. after a save
    expect(fetchBuffer).not.toHaveBeenCalled();
    expect(saved.config.path).toBe("C:/cell.toml");
    expect(saved.program).toBe(first.program); // what the 3D view drew for it stays
  });

  it("a changed view fetches only the buffers it does not hold", async () => {
    const { h, fetchBuffer } = hydrator();
    const first = await h.hydrate(wire("v1"));
    fetchBuffer.mockClear();
    const next = await h.hydrate(wire("v2", { endX: 20 })); // one column differs
    expect(fetchBuffer).toHaveBeenCalledTimes(1);
    expect(next.program).not.toBe(first.program);
    expect(next.program!.moves.get(2)!.end).toEqual([20, 0, 5]);
    expect(next.program!.robot!.samples).toBe(first.program!.robot!.samples); // decoded once
    expect(next.program!.krl!.trace).toBe(first.program!.krl!.trace);
  });

  it("holds the buffers of the last view only", async () => {
    const { h } = hydrator();
    const a = wire("v1");
    await h.hydrate(a);
    expect(h.heldHashes().sort()).toEqual([...collectHashes(a).keys()].sort());
    const b = wire("v2", { endX: 30 });
    await h.hydrate(b);
    expect(h.heldHashes().sort()).toEqual([...collectHashes(b).keys()].sort());
    await h.hydrate({ ...b, program: null });
    expect(h.heldHashes()).toEqual([]);
  });

  it("two responses that name the same new buffer fetch it once", async () => {
    const { h, fetchBuffer } = hydrator();
    await Promise.all([h.hydrate(wire("v1")), h.hydrate(wire("v1"))]);
    expect(fetchBuffer).toHaveBeenCalledTimes(collectHashes(wire("v1")).size);
  });

  it("passes a view without a program through", async () => {
    const { h, fetchBuffer } = hydrator();
    const s = await h.hydrate({ ...wire("v1"), program: null });
    expect(s.program).toBeNull();
    expect(fetchBuffer).not.toHaveBeenCalled();
  });
});

describe("columns", () => {
  it("reads inline buffers, JSON columns and all-null columns", () => {
    const b64 = btoa(String.fromCharCode(...new Uint8Array(new Int32Array([7, NULL_I32]).buffer)));
    const table: WireTable = {
      rows: 2,
      columns: {
        n: { dtype: "i32", shape: [2], bytes: 8, b64 },
        odd: { json: [{ a: 1 }, null] },
        none: { null: true },
        maybe: { json: ["x", null], optional: true } as WireColumn,
      },
    };
    expect(tableRecords(table, new Map())).toEqual([
      { n: 7, odd: { a: 1 }, none: null, maybe: "x" },
      { n: null, odd: null, none: null },
    ]);
  });

  it("a move table copes with columns that arrive as JSON", () => {
    const t = MoveTable.decode(
      { rows: 1, columns: { line: { json: [4] }, kind: { json: ["arc"] }, deposit: { json: [true] }, end: { json: [[1, 2, 3]] }, start: { null: true } } },
      new Map(),
    );
    expect(t.get(0)).toMatchObject({ line: 4, kind: "arc", deposit: true, start: null, end: [1, 2, 3], bead: null, vel_m_s: null });
  });

  it("refuses a buffer of the wrong size", () => {
    const table: WireTable = { rows: 2, columns: { line: { dtype: "i32", shape: [2], bytes: 8, hash: "x" } } };
    expect(() => MoveTable.decode(table, new Map([["x", new ArrayBuffer(4)]]))).toThrow(/4 bytes/);
    expect(() => MoveTable.decode(table, new Map())).toThrow(/missing/);
  });
});

describe("api: a buffer the back end no longer has", () => {
  it("asks for the session as it is now", async () => {
    const stale = wire("old");
    const lost = stale.program!.moves.columns.line as BufferRef;
    const fresh = wire("new", { endX: 40 });
    const request = vi.fn(async (_m: string, path: string) => (path === "/api/config/save" ? stale : fresh));
    let dropped = true; // the stale view's buffer is gone until the session is asked for again
    const t: Transport = {
      request: request as unknown as Transport["request"],
      buffer: async (hash) => {
        if (dropped && hash === lost.hash) throw new ApiError(404, "no such buffer");
        return store.get(hash)!;
      },
    };
    request.mockImplementationOnce(async () => stale).mockImplementationOnce(async () => ((dropped = false), fresh));
    const s = await createApi(t).saveConfig();
    expect(request.mock.calls.map((c) => c[1])).toEqual(["/api/config/save", "/api/session"]);
    expect(s.program!.view_id).toBe("new");
  });
});
