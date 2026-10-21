import { describe, expect, it } from "vitest";
import { fixtureConfig, sampleErrorGcode, samplePartGcode } from "./fixtures";
import { analyse } from "./sim";
import { createMockTransport } from "./backend";
import { createApi, ApiError } from "@/api/client";
import { categoryOf } from "@/lib/geometry";

const SQUARE = `G21
G90
G0 X10 Y10 Z5
G1 Z1 F600
M100        ; deposition start (temporary ARC3D marker)
G1 X50 Y10 F600
G1 X50 Y50
G1 X10 Y50
G1 X10 Y10
M101        ; deposition stop
G0 Z5
`;

describe("mock simulator", () => {
  it("reproduces the brief's square", () => {
    const p = analyse("square.gcode", SQUARE, fixtureConfig());
    expect(p.ok).toBe(true);
    expect(p.moves.map((m) => categoryOf(m))).toEqual(["rapid", "travel", "weld", "weld", "weld", "weld", "rapid"]);
    expect(p.moves[0].start).toBeNull();
    expect(p.events.map((e) => [e.kind, e.after_move])).toEqual([
      ["deposit_on", 1],
      ["deposit_off", 5],
    ]);
    expect(p.stats.weld_length_mm).toBeCloseTo(160);
    expect(p.stats.travel_length_mm).toBeCloseTo(8);
    expect(p.moves[2].vel_m_s).toBeCloseTo(0.01);
    expect(p.krl?.modules[0].name).toBe("A3D_SQUARE");
    expect(p.krl?.modules[0].src).toMatch(/MOCK \/ PREVIEW - OFFLINE-GENERATED, UNVERIFIED KRL/);
    expect(p.krl?.trace.filter((t) => t.what === "LIN")).toHaveLength(7);
  });

  it("builds a multi-layer part with linearised arcs ending exactly on the arc endpoint", () => {
    const p = analyse("wall.gcode", samplePartGcode(4), fixtureConfig());
    expect(p.ok).toBe(true);
    expect(p.layers).toHaveLength(4);
    expect(p.stats.beads).toBe(8);
    const arcs = p.moves.filter((m) => m.kind === "arc");
    expect(arcs.length).toBeGreaterThan(8 * 4);
    for (const m of p.moves.slice(1)) expect(m.start).not.toBeNull();
    // consecutive moves are connected
    for (let i = 1; i < p.moves.length; i++) expect(p.moves[i].start).toEqual(p.moves[i - 1].end);
  });

  it("fails loudly on the error sample", () => {
    const p = analyse("bad.gcode", sampleErrorGcode(), fixtureConfig());
    expect(p.ok).toBe(false);
    expect(p.stage_failed).toBe("gcode");
    expect(p.krl).toBeNull();
    const codes = p.diagnostics.map((d) => d.code);
    for (const c of ["GC_RAPID_WHILE_DEPOSITING", "GC_UNSUPPORTED_M", "GC_INCREMENTAL", "GC_UNSUPPORTED_WORD", "GC_DWELL_UNITS_UNKNOWN"])
      expect(codes).toContain(c);
    expect(p.diagnostics.every((d) => d.line == null || d.text != null)).toBe(true);
    expect(p.moves.every((m) => m.vel_m_s === null)).toBe(true);
  });
});

describe("mock transport", () => {
  it("rejects verified without sign-off (422) and blocks production (409)", async () => {
    const api = createApi(createMockTransport({ fixture: "part", latencyMs: 0 }));
    const s = await api.session();
    const tool = s.config.sections.find((x) => x.name === "tool")!;
    const e = await api
      .putSection("tool", { status: "verified", values: tool.values, note: "", verified_by: null, verified_on: null })
      .catch((x) => x);
    expect(e).toBeInstanceOf(ApiError);
    expect(e.status).toBe(422);
    expect(e.diagnostics.length).toBeGreaterThan(0);
    const ok = await api.putSection("tool", { status: "verified", values: tool.values, note: "", verified_by: "X", verified_on: "2026-10-01" });
    expect(ok.config.dirty).toBe(true);
    expect(ok.config.sections.find((x) => x.name === "tool")!.status).toBe("verified");
    // changing verified values needs reverify (only the verify dialog sends it)
    const changed = { ...tool.values, frame: { ...(tool.values.frame as object), x: 401 } };
    const e2 = await api
      .putSection("tool", { status: "verified", values: changed, note: "", verified_by: "X", verified_on: "2026-10-01" })
      .catch((x) => x);
    expect(e2.status).toBe(422);
    const re = await api.putSection("tool", { status: "verified", values: changed, note: "", verified_by: "X", verified_on: "2026-10-02", reverify: true });
    expect((re.config.sections.find((x) => x.name === "tool")!.values.frame as { x: number }).x).toBe(401);
    const e3 = await api
      .putSection("tool", { status: "mock", values: changed, note: "two\nlines", verified_by: null, verified_on: null })
      .catch((x) => x);
    expect(e3.status).toBe(422);
    const blocked = await api.exportKrl({ mode: "production", out_dir: "C:/out" }).catch((x) => x);
    expect(blocked.status).toBe(409);
    expect(blocked.reasons.length).toBeGreaterThan(0);
    const dlg = await api.dialog("choose_folder").catch((x) => x);
    expect(dlg.status).toBe(501);
  });
});

describe("mock robot fixtures", () => {
  it("checks the clean part against the nominal model", async () => {
    const p = (await createApi(createMockTransport({ fixture: "part", latencyMs: 0 })).session()).program!;
    expect(p.robot?.status).toBe("checked");
    expect(p.robot?.model?.status).toBe("mock");
    expect(p.robot!.samples.length).toBeGreaterThan(100);
    expect(p.robot!.samples.length).toBeLessThanOrEqual(20000);
    expect(p.robot!.samples[0].points).toHaveLength(6);
    expect(p.checks.reachability).toMatch(/NOT VERIFIED/);
  });

  it("reports reach errors as a robot-stage failure", async () => {
    const p = (await createApi(createMockTransport({ fixture: "robot", latencyMs: 0 })).session()).program!;
    expect(p.ok).toBe(false);
    expect(p.stage_failed).toBe("robot");
    expect(p.robot!.issues.some((i) => i.kind === "unreachable" && i.severity === "error")).toBe(true);
    // as-built: the travel move across the finished square hits a deposited bead
    const hit = p.robot!.issues.find((i) => i.kind === "collision");
    expect(hit?.message).toMatch(/bead \d+ \(layer \d+\)/);
    expect(p.robot!.summary.as_built).toBe("checked");
    expect(p.diagnostics.some((d) => d.stage === "robot")).toBe(true);
    expect(p.robot!.samples.some((s) => !s.ok)).toBe(true);
  });

  it("does not check a program with G-code errors", async () => {
    const p = (await createApi(createMockTransport({ fixture: "errors", latencyMs: 0 })).session()).program!;
    expect(p.robot?.status).toBe("not_checked");
    expect(p.robot?.reason).toBe("G-code errors");
    expect(p.robot?.samples).toHaveLength(0);
  });
});

describe("mock kinematics", () => {
  it("matches the CAD home pose", async () => {
    const { forwardArm, solve } = await import("./robot");
    const d = { d1: 425, a1: 170, a2: 810, a3: 210, d4: 837, d6: 80 };
    expect(forwardArm([0, -90, 90, 0, 0, 0], d)[4].map((v) => Math.round(v))).toEqual([1087, 0, 1445]);
    const s = solve([1187, 0, 1445], [0, 0, 0], d, [1, 0, 0], 100);
    expect(s.joints.map((v) => Math.round(v))).toEqual([0, -90, 90, 0, 0, -0]);
  });
});
