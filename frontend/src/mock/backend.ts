// In-browser mock of the FastAPI back end (docs/API.md), for UI work and screenshots.
// Same status codes and payload shapes as the contract, plus a little latency.

import { ApiError, type Transport } from "@/api/client";
import type { ConfigView, Diagnostic, ExportRequest, RobotEntry, SectionUpdate, SessionView, SettingsUpdate, TorchEntry } from "@/api/types";
import { validateKrlName } from "@/lib/krlName";
import { bigPartGcode, fixtureConfig, robotReachGcode, sampleErrorGcode, samplePartGcode } from "./fixtures";
import { analyse } from "./sim";

export interface MockOptions {
  /** Pretend to be the desktop shell (dialogs return paths instead of 501). */
  desktop?: boolean;
  /** Program to preload: "part" | "errors" | "big" | none. */
  fixture?: string | null;
  latencyMs?: number;
}

const clone = <T,>(v: T): T => structuredClone(v);

// Two robot library entries with the real catalog numbers (no meshes in mock mode).
// Demo torch (the cell CAD's torch values, docs/cell_cad_findings.md section 10). Packs can't be
// imported in demo mode: there is no back end to validate or store them.
const MOCK_TORCHES: TorchEntry[] = [
  {
    id: "fronius_mtb500i_w_r45_l209_h107",
    name: "Fronius MTB 500i W R/45°/L209/H107, CrashBox /i PAP XL",
    status: "NOMINAL FROM CAD - NOT A MEASURED TCP",
    source: { file: "Weld_Torch.step" },
    tcp_kuka: { x: 107, y: 0, z: 306.6, a: 0, b: -45, c: 0 },
    capsules_kuka: [
      { name: "body", a: [0, 0, 0], b: [0, 0, 100], radius: 58 },
      { name: "neck", a: [0, 0, 100], b: [51.85, 0, 251.45], radius: 36 },
      { name: "nozzle", a: [51.85, 0, 251.45], b: [94.98, 0, 294.58], radius: 13 },
    ],
    tcp_nominal: { x: 306.6, y: 0, z: -107, a: 0, b: 45, c: 0 },
    capsules: [
      { name: "body", a: [0, 0, 0], b: [100, 0, 0], radius: 58 },
      { name: "neck", a: [100, 0, 0], b: [251.45, 0, -51.85], radius: 36 },
      { name: "nozzle", a: [251.45, 0, -51.85], b: [294.58, 0, -94.98], radius: 13 },
    ],
    torch_axis: "+X",
    official: false,
    custom: false,
    mesh_url: null,
  },
];
const NO_PACKS = () => new ApiError(501, "Importing packs needs the Soo back end; demo mode has none");

const MOCK_ROBOTS: RobotEntry[] = [
  {
    id: "kr6_r1840_2_arc_hw_cell", name: "KR 6 R1840-2 arc HW", family: "ARC3D cell", official: false, arc: true, reach_mm: 1840,
    source: "Dims: cell CAD, matching KUKA datasheet 0000-355-822 V3.1; limits and speeds: same datasheet. Not in KUKA's ROS descriptions, so no meshes",
    has_meshes: false,
    dims_mm: { d1: 425, a1: 170, a2: 810, a3: 210, d4: 837, d6: 80 },
    joint_limits_deg: [[-170, 170], [-185, 65], [-119, 181], [-165, 165], [-115, 140], [-350, 350]],
    max_speed_deg_s: [220, 210, 270, 430, 430, 628], home_joints: [0, -90, 90, 0, 0, 0],
    link_radius_mm: { base: 236, upper_arm: 221, forearm: 275, wrist: 56 },
    meshes: null, source_url: null, validation: null, urdf: null, mesh_base_url: null,
  },
  {
    id: "kr8_r1440_2_arc_hw", name: "KR 8 R1440-2 arc HW", family: "KR CYBERTECH", official: true, arc: true, reach_mm: 1440,
    source: "KUKA kuka_robot_descriptions (mock copy)", has_meshes: false,
    dims_mm: { d1: 425, a1: 170, a2: 610, a3: 210, d4: 627, d6: 80 },
    joint_limits_deg: [[-170, 170], [-185, 65], [-119, 181], [-165, 165], [-115, 140], [-350, 350]],
    max_speed_deg_s: [220, 210, 270, 430, 430, 628.571], home_joints: null, link_radius_mm: {},
    meshes: null, source_url: null, validation: { poses: 204, max_position_error_mm: 0, max_rotation_error_deg: 0, passed: true },
    urdf: null, mesh_base_url: null,
  },
];

function cfgDiag(code: string, message: string): Diagnostic {
  return { severity: "error", code, message, line: null, text: null, stage: "config" };
}

function isNum(v: unknown): v is number {
  return typeof v === "number" && Number.isFinite(v);
}

/** Section validation, roughly what the Python config loader enforces. */
function validateSection(name: string, u: SectionUpdate): Diagnostic[] {
  const out: Diagnostic[] = [];
  const v = u.values ?? {};
  if (u.status === "verified") {
    if (!u.verified_by?.trim()) out.push(cfgDiag("CFG_VERIFIED_BY_MISSING", `[${name}] verified needs verified_by`));
    if (!u.verified_on || !/^\d{4}-\d{2}-\d{2}$/.test(u.verified_on))
      out.push(cfgDiag("CFG_VERIFIED_ON_MISSING", `[${name}] verified needs verified_on as an ISO date (YYYY-MM-DD)`));
  }
  if (u.status === "unknown") return out;
  const frame = (key: string, what: string) => {
    const f = v[key] as Record<string, unknown> | undefined;
    const missing = ["x", "y", "z", "a", "b", "c"].filter((k) => !isNum(f?.[k]));
    if (missing.length) out.push(cfgDiag("CFG_FRAME_INCOMPLETE", `[${name}] ${what} is missing ${missing.join(", ").toUpperCase()}`));
  };
  switch (name) {
    case "markers": {
      const on = String(v.deposit_on ?? "").trim().toUpperCase();
      const off = String(v.deposit_off ?? "").trim().toUpperCase();
      for (const [k, w] of [["deposit_on", on], ["deposit_off", off]] as const)
        if (!/^M\d{1,4}$/.test(w)) out.push(cfgDiag("CFG_MARKER_FORMAT", `[markers] ${k} must be an M-code like M100 (got "${w}")`));
      if (on && on === off) out.push(cfgDiag("CFG_MARKER_SAME", "[markers] deposit_on and deposit_off must differ"));
      if (["M2", "M30", "M3", "M4", "M5"].includes(on) || ["M2", "M30", "M3", "M4", "M5"].includes(off))
        out.push(cfgDiag("CFG_MARKER_RESERVED", "[markers] M2/M30/M3/M4/M5 have other meanings and cannot be markers"));
      break;
    }
    case "tool":
      if (!["+X", "-X", "+Y", "-Y", "+Z", "-Z"].includes(String(v.torch_axis)))
        out.push(cfgDiag("CFG_TORCH_AXIS", "[tool] torch_axis must be one of +X -X +Y -Y +Z -Z"));
      frame("frame", "frame");
      break;
    case "base":
    case "work_frame":
      frame("frame", "frame");
      break;
    case "orientation":
      for (const k of ["a", "b", "c"]) if (!isNum(v[k])) out.push(cfgDiag("CFG_NUMBER", `[orientation] ${k.toUpperCase()} must be a number (deg)`));
      break;
    case "speeds": {
      const keys = ["weld_min_m_s", "weld_max_m_s", "travel_m_s", "travel_max_m_s"];
      for (const k of keys) {
        if (!isNum(v[k])) out.push(cfgDiag("CFG_NUMBER", `[speeds] ${k} must be a number (m/s)`));
        else if ((v[k] as number) <= 0) out.push(cfgDiag("CFG_SPEED_POSITIVE", `[speeds] ${k} must be > 0`));
        else if ((v[k] as number) > 2) out.push(cfgDiag("CFG_SPEED_UNITS", `[speeds] ${k} = ${v[k]} m/s is implausible; values are m/s, not mm/min`));
      }
      if (isNum(v.weld_min_m_s) && isNum(v.weld_max_m_s) && v.weld_min_m_s >= v.weld_max_m_s)
        out.push(cfgDiag("CFG_SPEED_RANGE", "[speeds] weld_min_m_s must be below weld_max_m_s"));
      if (isNum(v.travel_m_s) && isNum(v.travel_max_m_s) && v.travel_m_s > v.travel_max_m_s)
        out.push(cfgDiag("CFG_SPEED_RANGE", "[speeds] travel_m_s must not exceed travel_max_m_s"));
      break;
    }
    case "limits": {
      const a = v.work_volume_min, b = v.work_volume_max;
      const ok = (x: unknown) => Array.isArray(x) && x.length === 3 && x.every(isNum);
      if (!ok(a) || !ok(b)) out.push(cfgDiag("CFG_VOLUME", "[limits] work_volume_min/max need X, Y and Z (mm)"));
      else if ((a as number[]).some((m, k) => m >= (b as number[])[k]))
        out.push(cfgDiag("CFG_VOLUME", "[limits] each min must be below its max"));
      break;
    }
    case "weld":
      if (v.interface !== "mock") out.push(cfgDiag("CFG_WELD_IFACE", `[weld] interface "${String(v.interface)}" is not implemented; only "mock" exists`));
      break;
  }
  return out;
}

export function createMockTransport(opts: MockOptions = {}): Transport {
  let config: ConfigView = fixtureConfig();
  let programSrc: { name: string; text: string; path: string | null } | null = null;
  const fx = opts.fixture;
  if (fx === "part" || fx === "1" || fx === "") programSrc = { name: "wall_rounded_rect.gcode", text: samplePartGcode(), path: null };
  else if (fx === "errors") programSrc = { name: "bracket_errors.gcode", text: sampleErrorGcode(), path: null };
  else if (fx === "big") programSrc = { name: "perf_100k.gcode", text: bigPartGcode(), path: null };
  else if (fx === "robot") {
    // Robot demo: the pedestal sits further from the table, so part of the path is out of reach.
    programSrc = { name: "reach_test.gcode", text: robotReachGcode(), path: null };
    config = {
      ...config,
      sections: config.sections.map((sec) =>
        sec.name === "base"
          ? { ...sec, values: { frame: { x: 1160, y: -863.6, z: 419.1, a: 0, b: 0, c: 0 } }, note: "MOCK FIXTURE: pedestal moved 285 mm away from the table (reach demo)." }
          : sec.name === "cell"
            ? {
                // the table did not move: in ROBROOT coordinates it is now 285 mm further out
                ...sec,
                values: {
                  boxes: (sec.values.boxes as { name: string; min: number[]; max: number[] }[]).map((b) =>
                    /table/i.test(b.name) ? { ...b, min: [b.min[0] + 285.2, ...b.min.slice(1)], max: [b.max[0] + 285.2, ...b.max.slice(1)] } : b,
                  ),
                },
              }
            : sec,
      ),
    };
  }

  const session = (): SessionView => {
    const program = programSrc ? analyse(programSrc.name, programSrc.text, config) : null;
    if (program && programSrc) program.path = programSrc.path;
    return clone({ config, program });
  };
  const touch = () => {
    config = { ...config, dirty: true, sha256: Math.random().toString(16).slice(2).padEnd(64, "0").slice(0, 64) };
  };
  const notDesktop = () => new ApiError(501, "Native dialogs are only available in the desktop app");

  const handlers: Record<string, (body: any, path: string) => unknown> = {
    "GET /api/health": () => ({ app: "arc3d-krl", version: "0.1.0-mock", desktop: !!opts.desktop }),
    "GET /api/session": () => session(),
    "GET /api/progress": () => ({ active: false }),
    "POST /api/program/analyse": () => session(),
    "POST /api/config/open": (b: { path: string }) => {
      if (!b?.path) throw new ApiError(422, "path is required");
      if (!/\.toml$/i.test(b.path)) throw new ApiError(404, `File not found: ${b.path}`);
      config = { ...fixtureConfig(), path: b.path };
      return session();
    },
    "PUT /api/config/sections": (b: SectionUpdate, path: string) => {
      const name = decodeURIComponent(path.split("/").pop() ?? "");
      const idx = config.sections.findIndex((s) => s.name === name);
      if (idx < 0) throw new ApiError(404, `No config section [${name}]`);
      const diags = validateSection(name, b);
      const CONTROL = /[\u0000-\u001f\u007f-\u009f\u2028\u2029]/;
      if (CONTROL.test(b.note ?? "") || CONTROL.test(b.verified_by ?? ""))
        diags.push(cfgDiag("CFG_TEXT", `[${name}] note and verified_by must be one line without control characters`));
      const cur = config.sections[idx];
      const reverify = b.reverify === true;
      if (cur.status === "verified" && b.status === "verified" && JSON.stringify(cur.values) !== JSON.stringify(b.values ?? {}) && !reverify)
        diags.push(cfgDiag("CFG_VERIFIED_CHANGED", `[${name}] is verified: set it to mock before changing its values`));
      if (diags.length) throw new ApiError(422, diags[0].message, { diagnostics: diags, body: { status: "errors", diagnostics: diags } });
      const sections = config.sections.slice();
      sections[idx] = {
        ...sections[idx],
        status: b.status,
        values: clone(b.values ?? {}),
        note: b.note ?? "",
        verified_by: b.status === "verified" ? b.verified_by : null,
        verified_on: b.status === "verified" ? b.verified_on : null,
      };
      config = { ...config, sections };
      touch();
      return session();
    },
    "PUT /api/config/settings": (b: SettingsUpdate) => {
      const g = { ...config.gcode, ...(b.gcode ?? {}) };
      const k = { ...config.krl, ...(b.krl ?? {}) };
      const diags: Diagnostic[] = [];
      if (!(g.arc_chord_tolerance_mm > 0 && g.arc_chord_tolerance_mm <= 1))
        diags.push(cfgDiag("CFG_ARC_TOL", "[gcode] arc_chord_tolerance_mm must be > 0 and ≤ 1 mm"));
      if (!Number.isInteger(k.max_motions_per_module) || k.max_motions_per_module < 10 || k.max_motions_per_module > 50000)
        diags.push(cfgDiag("CFG_MAX_MOTIONS", "[krl] max_motions_per_module must be a whole number 10–50000"));
      if (diags.length) throw new ApiError(422, diags[0].message, { diagnostics: diags });
      config = { ...config, gcode: g, krl: k };
      touch();
      return session();
    },
    "POST /api/config/save": (b: { path?: string }) => {
      const p = b?.path ?? config.path;
      if (!p) throw new ApiError(422, "No path: use Save as");
      config = { ...config, path: p, dirty: false };
      return session();
    },
    "GET /api/config/toml": () => ({ text: "# mock\n" }),
    "GET /api/robots": () => ({
      source: { repo: "https://github.com/kuka-ros/kuka_robot_descriptions", commit: "mock", license: "Apache-2.0", url: "" },
      robots: MOCK_ROBOTS.map(({ id, name, family, official, arc, reach_mm, source, has_meshes }) => ({ id, name, family, official, arc, reach_mm, source, has_meshes })),
    }),
    "GET /api/torches": () => ({ torches: clone(MOCK_TORCHES) }),
    "GET /api/packs": () => ({ library: null, packs: { robot: [], torch: [], cell: [] }, problems: [] }),
    "POST /api/model/import": () => {
      throw new ApiError(501, "Slicing STEP/STL parts needs the Soo back end (demo data has none)");
    },
    "POST /api/packs/import": () => {
      throw NO_PACKS();
    },
    "DELETE /api/packs/:kind/:id": () => {
      throw NO_PACKS();
    },
    "POST /api/cell/apply-pack": () => {
      throw NO_PACKS();
    },
    "GET /api/robots/:id": (_b: unknown, path: string) => {
      const r = MOCK_ROBOTS.find((x) => x.id === decodeURIComponent(path.split("/").pop() ?? ""));
      if (!r) throw new ApiError(404, "no such robot in the library");
      return clone(r);
    },
    "POST /api/program/open": (b: { path: string }) => {
      const p = String(b?.path ?? "");
      const name = p.split(/[\\/]/).pop() ?? p;
      if (!/\.(gcode|nc|txt|ngc|tap)$/i.test(name)) throw new ApiError(404, `File not found: ${p}`);
      programSrc = { name, path: p, text: /err/i.test(name) ? sampleErrorGcode() : samplePartGcode() };
      return session();
    },
    "POST /api/program/text": (b: { name: string; text: string }) => {
      programSrc = { name: b.name || "untitled.gcode", text: b.text ?? "", path: null };
      return session();
    },
    "POST /api/export": (b: ExportRequest) => {
      const s = session();
      const p = s.program;
      if (!p) throw new ApiError(422, "No program loaded");
      if (!b.out_dir?.trim()) throw new ApiError(422, "out_dir is required");
      const name = b.name ?? "";
      const nameErr = name ? validateKrlName(name) : null;
      if (nameErr) throw new ApiError(422, `Module name: ${nameErr}`);
      if (!p.ok) {
        const diags = p.diagnostics.filter((d) => d.severity === "error");
        throw new ApiError(422, "Program has errors", { diagnostics: diags, body: { status: "errors", diagnostics: diags } });
      }
      if (b.mode === "production" && p.production_blockers.length)
        throw new ApiError(409, "Production export blocked", { reasons: p.production_blockers, body: { status: "blocked", reasons: p.production_blockers } });
      const mods = p.krl?.modules ?? [];
      const main = name || mods[0]?.name || "A3D_PROGRAM";
      const dir = `${b.out_dir.replace(/[\\/]+$/, "")}\\${main}`;
      const files = [
        ...mods.flatMap((m) => {
          const n = m.role === "main" ? main : m.name;
          return [`${dir}\\${n}.src`, `${dir}\\${n}.dat`];
        }),
        `${dir}\\${main}_report.md`,
        `${dir}\\${main}_report.json`,
        `${dir}\\${main}_config_used.toml`,
      ];
      return { status: "written", out_dir: dir, files, report: { output_class: "OFFLINE-GENERATED, UNVERIFIED KRL", mode: b.mode, robot_ready: false } };
    },
    "POST /api/dialog": (b: { kind: string }) => {
      if (!opts.desktop) throw notDesktop();
      const paths: Record<string, string> = {
        open_gcode: "C:\\ARC3D\\parts\\wall_rounded_rect.gcode",
        open_config: "C:\\ARC3D\\config\\mock_cell.toml",
        save_config: "C:\\ARC3D\\config\\cell_edited.toml",
        choose_folder: "C:\\ARC3D\\out",
      };
      return { path: paths[b.kind] ?? null };
    },
    "POST /api/reveal": () => {
      if (!opts.desktop) throw notDesktop();
      return {};
    },
  };

  const latency = opts.latencyMs ?? 140;
  return {
    async request<T>(method: string, path: string, body?: unknown): Promise<T> {
      await new Promise((r) => setTimeout(r, latency * (0.6 + Math.random() * 0.8)));
      const bare = path.split("?")[0];
      const key = bare.startsWith("/api/config/sections/")
        ? `${method} /api/config/sections`
        : bare.startsWith("/api/robots/")
          ? `${method} /api/robots/:id`
          : method === "DELETE" && bare.startsWith("/api/packs/")
            ? `${method} /api/packs/:kind/:id`
            : `${method} ${bare}`;
      const h = handlers[key];
      if (!h) throw new ApiError(404, `Mock: no handler for ${key}`);
      return h(body, path) as T;
    },
  };
}
