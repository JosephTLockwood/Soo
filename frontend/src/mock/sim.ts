// A small stand-in for the Python converter so mock mode works with ANY dropped file.
// It follows the same rules (explicit markers, fail loudly, traceability) closely enough
// for UI work. It is NOT the converter and its KRL is never exported anywhere.

import type {
  Bounds,
  ConfigSection,
  ConfigView,
  Diagnostic,
  KrlModule,
  Layer,
  Move,
  ProcessEvent,
  ProgramView,
  Stage,
  TraceEntry,
  Vec3,
} from "@/api/types";
import { defaultModuleName } from "@/lib/krlName";
import { simulateRobot } from "./robot";

type Frame = { x: number; y: number; z: number; a: number; b: number; c: number };

function section(cfg: ConfigView, name: string): ConfigSection | undefined {
  return cfg.sections.find((s) => s.name === name);
}

function usable(cfg: ConfigView, name: string): Record<string, unknown> | null {
  const s = section(cfg, name);
  return s && s.status !== "unknown" ? s.values : null;
}

function numOr(v: unknown, d: number): number {
  return typeof v === "number" && Number.isFinite(v) ? v : d;
}

function frameOf(v: unknown): Frame | null {
  if (!v || typeof v !== "object") return null;
  const o = v as Record<string, unknown>;
  return { x: numOr(o.x, 0), y: numOr(o.y, 0), z: numOr(o.z, 0), a: numOr(o.a, 0), b: numOr(o.b, 0), c: numOr(o.c, 0) };
}

function vec(v: unknown): Vec3 | null {
  return Array.isArray(v) && v.length === 3 && v.every((x) => typeof x === "number") ? (v as Vec3) : null;
}

/** KUKA ABC (Z-Y'-X'') rotation applied to a vector. */
function rotateAbc(v: Vec3, a: number, b: number, c: number): Vec3 {
  const r = Math.PI / 180;
  const [ca, sa, cb, sb, cc, sc] = [Math.cos(a * r), Math.sin(a * r), Math.cos(b * r), Math.sin(b * r), Math.cos(c * r), Math.sin(c * r)];
  const m = [
    [ca * cb, ca * sb * sc - sa * cc, ca * sb * cc + sa * sc],
    [sa * cb, sa * sb * sc + ca * cc, sa * sb * cc - ca * sc],
    [-sb, cb * sc, cb * cc],
  ];
  const out = m.map((row) => row[0] * v[0] + row[1] * v[1] + row[2] * v[2]);
  return out.map((x) => (Math.abs(x) < 1e-12 ? 0 : x)) as Vec3;
}

const AXIS_VEC: Record<string, Vec3> = {
  "+X": [1, 0, 0], "-X": [-1, 0, 0], "+Y": [0, 1, 0], "-Y": [0, -1, 0], "+Z": [0, 0, 1], "-Z": [0, 0, -1],
};

const dist = (a: Vec3, b: Vec3) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const f3 = (v: number) => v.toFixed(3);

const SUPPORTED_G = new Set([0, 1, 2, 3, 4, 17, 20, 21, 90, 91, 94]);

export function analyse(name: string, text: string, cfg: ConfigView): ProgramView {
  const diags: Diagnostic[] = [];
  const lines = text.split(/\r\n|\r|\n/);
  if (lines.length && lines[lines.length - 1] === "") lines.pop();
  const src = (n: number) => lines[n - 1] ?? null;
  const diag = (severity: Diagnostic["severity"], stage: Stage, code: string, message: string, line: number | null) =>
    diags.push({ severity, stage, code, message, line, text: line ? src(line) : null });

  // ---- config stage
  for (const d of cfg.diagnostics) diags.push({ ...d, stage: "config" });
  for (const s of cfg.sections) {
    if (s.required_for_mock && s.status === "unknown")
      diag("error", "config", "CFG_REQUIRED_UNKNOWN", `Config [${s.name}] is 'unknown' but mock output needs a value`, null);
  }

  const markers = usable(cfg, "markers");
  const onWord = typeof markers?.deposit_on === "string" ? markers.deposit_on.toUpperCase() : null;
  const offWord = typeof markers?.deposit_off === "string" ? markers.deposit_off.toUpperCase() : null;
  const tol = Math.max(0.001, cfg.gcode.arc_chord_tolerance_mm || 0.05);

  // ---- G-code stage
  const moves: Move[] = [];
  const events: ProcessEvent[] = [];
  let units: "mm" | "inch" | null = null;
  let unitsWarned = false;
  let incremental = false;
  let mode = -1;
  let feed: number | null = null;
  let pos: Vec3 | null = null;
  let depositing = false;
  let bead = 0;
  let ended = false;

  const addMove = (line: number, kind: Move["kind"], end: Vec3, start: Vec3 | null, deposit: boolean) => {
    moves.push({
      id: moves.length,
      line,
      kind,
      deposit,
      bead: deposit ? bead : null,
      layer: null,
      start,
      end,
      feed_mm_min: kind === "rapid" ? null : feed,
      vel_m_s: null,
    });
  };

  for (let i = 0; i < lines.length; i++) {
    const ln = i + 1;
    let code = lines[i].replace(/\([^)]*\)/g, " ");
    const sc = code.indexOf(";");
    if (sc >= 0) code = code.slice(0, sc);
    code = code.trim();
    if (!code || code === "%") continue;
    if (ended) {
      diag("warning", "gcode", "GC_AFTER_PROGRAM_END", "Line after M2/M30 is ignored", ln);
      continue;
    }
    const words: { L: string; v: number; raw: string }[] = [];
    const rest = code.replace(/([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))/g, (m, L: string, v: string) => {
      words.push({ L: L.toUpperCase(), v: Number(v), raw: m.replace(/\s+/g, "").toUpperCase() });
      return " ";
    });
    if (rest.trim()) {
      diag("error", "gcode", "GC_SYNTAX", `Cannot read "${rest.trim()}" (expected letter + number words)`, ln);
      continue;
    }
    const axes: Partial<Record<"X" | "Y" | "Z" | "I" | "J", number>> = {};
    let motion: number | null = null;
    let dwellP: number | null = null;
    let isDwell = false;
    let lineBad = false;
    const mWords: string[] = [];
    let lineFeed: number | null = null;
    for (const w of words) {
      switch (w.L) {
        case "G": {
          const g = w.v;
          if (!Number.isInteger(g) || !SUPPORTED_G.has(g)) {
            diag("error", "gcode", "GC_UNSUPPORTED_G", `G${g} is not supported; it could change motion state`, ln);
            lineBad = true;
          } else if (g <= 3) motion = g;
          else if (g === 4) isDwell = true;
          else if (g === 20) {
            units = "inch";
            diag("error", "gcode", "GC_INCH_UNITS", "G20 (inch) is not supported; post the program in mm (G21)", ln);
            lineBad = true;
          } else if (g === 21) units = "mm";
          else if (g === 90) incremental = false;
          else if (g === 91) {
            incremental = true;
            diag("error", "gcode", "GC_INCREMENTAL", "G91 incremental positioning is not supported; NX output must be absolute (G90)", ln);
            lineBad = true;
          }
          break;
        }
        case "M":
          mWords.push(w.raw.replace(/^M0+(\d)/, "M$1"));
          break;
        case "X": case "Y": case "Z": case "I": case "J":
          axes[w.L] = w.v;
          break;
        case "F":
          lineFeed = w.v;
          break;
        case "P":
          dwellP = w.v;
          break;
        case "N":
          break;
        case "E":
          diag("error", "gcode", "GC_UNSUPPORTED_WORD", "E (extruder) words are not used for welding and are never read as deposition", ln);
          lineBad = true;
          break;
        case "S":
          diag("error", "gcode", "GC_UNSUPPORTED_WORD", "S (spindle speed) is not supported; welding is switched only by the configured markers", ln);
          lineBad = true;
          break;
        case "R":
          diag("error", "gcode", "GC_UNSUPPORTED_WORD", "R-format arcs are not supported; use I/J centre format", ln);
          lineBad = true;
          break;
        default:
          diag("error", "gcode", "GC_UNSUPPORTED_WORD", `Word ${w.L} is not supported (could affect motion or process state)`, ln);
          lineBad = true;
      }
    }

    if (lineFeed != null) {
      if (motion === 0 || (motion === null && mode === 0 && Object.keys(axes).length))
        diag("warning", "gcode", "GC_FEED_ON_RAPID", `F${lineFeed} on a rapid line: stored as the modal feed, not used for G0`, ln);
      feed = lineFeed;
    }

    // M words
    for (const m of mWords) {
      if (onWord && m === onWord) {
        if (Object.keys(axes).length || motion != null) {
          diag("error", "gcode", "GC_MARKER_WITH_MOTION", `${m} shares a line with motion; put deposition markers on their own line`, ln);
          lineBad = true;
        } else if (depositing) {
          diag("error", "gcode", "GC_DEPOSIT_ALREADY_ON", `${m}: deposition is already on (bead ${bead})`, ln);
        } else {
          depositing = true;
          bead++;
          events.push({ line: ln, kind: "deposit_on", bead, after_move: moves.length ? moves.length - 1 : null });
        }
      } else if (offWord && m === offWord) {
        if (!depositing) diag("error", "gcode", "GC_DEPOSIT_NOT_ON", `${m}: deposition is not on`, ln);
        else {
          depositing = false;
          events.push({ line: ln, kind: "deposit_off", bead, after_move: moves.length ? moves.length - 1 : null });
        }
      } else if (m === "M2" || m === "M30") {
        ended = true;
      } else {
        const why = /^M[345]$/.test(m) ? " (spindle code)" : /^M[789]$/.test(m) ? " (coolant code)" : "";
        diag("error", "gcode", "GC_UNSUPPORTED_M", `${m} is not a configured marker${why}; unknown M-codes could change process state`, ln);
        lineBad = true;
      }
    }

    if (isDwell) {
      if (dwellP == null) diag("error", "gcode", "GC_DWELL_NO_P", "G4 without P", ln);
      else if (cfg.gcode.dwell_p_units === "unknown")
        diag("error", "gcode", "GC_DWELL_UNITS_UNKNOWN", `G4 P${dwellP}: dwell P units are not configured ([gcode] dwell_p_units = "unknown")`, ln);
      else {
        const seconds = cfg.gcode.dwell_p_units === "ms" ? dwellP / 1000 : dwellP;
        events.push({ line: ln, kind: "dwell", bead: depositing ? bead : null, seconds, after_move: moves.length ? moves.length - 1 : null });
      }
      continue;
    }

    if (motion != null) mode = motion;
    const hasXYZ = axes.X != null || axes.Y != null || axes.Z != null;
    if (!hasXYZ) continue;
    if (lineBad && incremental) continue;
    if (mode < 0) {
      diag("error", "gcode", "GC_NO_MOTION_MODE", "Coordinates without an active G0/G1/G2/G3", ln);
      continue;
    }
    if (incremental) {
      diag("error", "gcode", "GC_INCREMENTAL", "Motion in G91 incremental mode skipped", ln);
      continue;
    }
    if (units == null && !cfg.gcode.assume_mm_if_no_units && !unitsWarned) {
      diag("error", "gcode", "GC_NO_UNITS", "Motion before G21: units unknown ([gcode] assume_mm_if_no_units = false)", ln);
      unitsWarned = true;
    }
    if (!pos) {
      if (axes.X == null || axes.Y == null || axes.Z == null) {
        diag("error", "gcode", "GC_FIRST_MOVE_INCOMPLETE", "First move must give X, Y and Z (robot start pose is unknown)", ln);
        pos = [axes.X ?? 0, axes.Y ?? 0, axes.Z ?? 0];
        continue;
      }
    }
    const end: Vec3 = [axes.X ?? pos![0], axes.Y ?? pos![1], axes.Z ?? pos![2]];
    if (mode === 0) {
      if (depositing)
        diag("error", "gcode", "GC_RAPID_WHILE_DEPOSITING", `G0 rapid while deposition is on (bead ${bead}); the arc is never on during a rapid`, ln);
      addMove(ln, "rapid", end, pos, false);
    } else {
      if (feed == null) diag("error", "gcode", "GC_NO_FEED", "G1/G2/G3 without a feed rate F", ln);
      if (mode === 1 || !pos) addMove(ln, "linear", end, pos, depositing);
      else {
        // arc in G17: linearise within chord tolerance
        if (axes.I == null && axes.J == null) {
          diag("error", "gcode", "GC_ARC_NO_CENTRE", `G${mode} without I/J`, ln);
          pos = end;
          continue;
        }
        const c: Vec3 = [pos[0] + (axes.I ?? 0), pos[1] + (axes.J ?? 0), pos[2]];
        const r0 = Math.hypot(pos[0] - c[0], pos[1] - c[1]);
        const r1 = Math.hypot(end[0] - c[0], end[1] - c[1]);
        if (Math.abs(r0 - r1) > 0.01) {
          diag("error", "gcode", "GC_ARC_RADIUS_MISMATCH", `Arc start radius ${r0.toFixed(3)} mm ≠ end radius ${r1.toFixed(3)} mm`, ln);
          pos = end;
          continue;
        }
        const a0 = Math.atan2(pos[1] - c[1], pos[0] - c[0]);
        const a1 = Math.atan2(end[1] - c[1], end[0] - c[0]);
        const cw = mode === 2;
        let sweep = a1 - a0;
        if (cw) { if (sweep >= -1e-9) sweep -= Math.PI * 2; }
        else if (sweep <= 1e-9) sweep += Math.PI * 2;
        const step = 2 * Math.acos(Math.max(-1, 1 - tol / Math.max(r0, tol)));
        const n = Math.max(1, Math.ceil(Math.abs(sweep) / step));
        let prev = pos;
        for (let k = 1; k <= n; k++) {
          const t = a0 + (sweep * k) / n;
          const p: Vec3 = k === n ? end : [c[0] + r0 * Math.cos(t), c[1] + r0 * Math.sin(t), pos[2] + ((end[2] - pos[2]) * k) / n];
          addMove(ln, "arc", p, prev, depositing);
          prev = p;
        }
      }
    }
    pos = end;
  }
  if (depositing) diag("error", "gcode", "GC_DEPOSIT_LEFT_ON", `Program ends with deposition still on (bead ${bead})`, null);

  // ---- layers
  const zKeys = [...new Set(moves.filter((m) => m.deposit).map((m) => Math.round(m.end[2] * 1000) / 1000))].sort((a, b) => a - b);
  const layerOf = new Map(zKeys.map((z, i) => [z, i]));
  const layers: Layer[] = zKeys.map((z, i) => ({ index: i, z, beads: [], move_count: 0, weld_length_mm: 0 }));
  for (const m of moves) {
    if (!m.deposit) continue;
    const li = layerOf.get(Math.round(m.end[2] * 1000) / 1000)!;
    m.layer = li;
    const L = layers[li];
    L.move_count++;
    if (m.start) L.weld_length_mm += dist(m.start, m.end);
    if (m.bead != null && !L.beads.includes(m.bead)) L.beads.push(m.bead);
  }

  // ---- plan stage
  const gcodeFailed = diags.some((d) => d.stage === "gcode" && d.severity === "error");
  const speeds = usable(cfg, "speeds");
  const limits = usable(cfg, "limits");
  const vmin = vec(limits?.work_volume_min);
  const vmax = vec(limits?.work_volume_max);
  const workVolume: Bounds | null = vmin && vmax ? { min: vmin, max: vmax } : null;
  let planRan = false;
  if (!gcodeFailed && speeds) {
    planRan = true;
    const wmin = numOr(speeds.weld_min_m_s, 0), wmax = numOr(speeds.weld_max_m_s, Infinity);
    const travel = numOr(speeds.travel_m_s, 0.05), tmax = numOr(speeds.travel_max_m_s, Infinity);
    const reported = new Set<number>();
    for (const m of moves) {
      if (m.kind === "rapid") m.vel_m_s = travel;
      else if (m.feed_mm_min != null) {
        const v = m.feed_mm_min / 60000;
        if (m.deposit) {
          m.vel_m_s = v;
          if ((v < wmin || v > wmax) && !reported.has(m.line)) {
            reported.add(m.line);
            diag("error", "plan", "PLAN_WELD_SPEED", `Weld speed ${v.toFixed(4)} m/s (F${m.feed_mm_min}) is outside [speeds] ${wmin}–${wmax} m/s`, m.line);
          }
        } else {
          m.vel_m_s = Math.min(v, tmax);
          if (v > tmax && !reported.has(m.line)) {
            reported.add(m.line);
            diag("warning", "plan", "PLAN_TRAVEL_CLAMPED", `Travel F${m.feed_mm_min} is ${v.toFixed(3)} m/s; limited to travel_max ${tmax} m/s`, m.line);
          }
        }
      }
    }
    if (workVolume) {
      let outside = 0;
      for (const m of moves) {
        const p = m.end;
        const ok = p.every((v, k) => v >= workVolume.min[k] - 1e-6 && v <= workVolume.max[k] + 1e-6);
        if (!ok) {
          outside++;
          if (outside <= 20)
            diag("error", "plan", "PLAN_OUTSIDE_WORK_VOLUME", `Point (${p.map((v) => v.toFixed(1)).join(", ")}) mm is outside [limits]`, m.line);
        }
      }
      if (outside > 20) diag("error", "plan", "PLAN_OUTSIDE_WORK_VOLUME", `${outside - 20} more points outside [limits]`, null);
    }
  }


  // ---- stats / bounds
  let weld = 0, travelLen = 0, time = 0, timeKnown = planRan;
  const min: Vec3 = [Infinity, Infinity, Infinity], max: Vec3 = [-Infinity, -Infinity, -Infinity];
  for (const m of moves) {
    for (const p of [m.start, m.end]) if (p) for (let k = 0; k < 3; k++) { min[k] = Math.min(min[k], p[k]); max[k] = Math.max(max[k], p[k]); }
    if (!m.start) continue;
    const d = dist(m.start, m.end);
    if (m.deposit) weld += d;
    else travelLen += d;
    if (m.vel_m_s) time += d / (m.vel_m_s * 1000);
    else timeKnown = false;
  }

  // ---- scene
  const base = frameOf(usable(cfg, "base")?.frame);
  const work = frameOf(usable(cfg, "work_frame")?.frame);
  const orient = usable(cfg, "orientation");
  const tool = usable(cfg, "tool");
  const robotBase: Vec3 | null = base ? [-(base.x + (work?.x ?? 0)), -(base.y + (work?.y ?? 0)), -(base.z + (work?.z ?? 0))] : null;
  const axisVec = typeof tool?.torch_axis === "string" ? AXIS_VEC[tool.torch_axis] : undefined;

  const torchAxis = orient && axisVec ? rotateAbc(axisVec, numOr(orient.a, 0), numOr(orient.b, 0), numOr(orient.c, 0)) : null;

  // ---- robot stage (v1.1): mock kinematics, see mock/robot.ts
  const robot = simulateRobot(moves, cfg, robotBase, gcodeFailed, torchAxis);
  for (const i of robot.issues)
    diag(i.severity, "robot", `ROBOT_${i.kind.toUpperCase()}`, i.message, i.line);

  const hasErr = (st: Stage) => diags.some((d) => d.stage === st && d.severity === "error");
  const stage_failed: Stage | null = hasErr("config")
    ? "config"
    : hasErr("gcode")
      ? "gcode"
      : hasErr("plan")
        ? "plan"
        : hasErr("robot")
          ? "robot"
          : null;
  const ok = stage_failed === null;
  const robotCheck = (kinds: string[]) => {
    if (robot.status !== "checked") return `NOT CHECKED (${robot.reason})`;
    if (robot.issues.some((i) => kinds.includes(i.kind) && i.severity === "error")) return "FAILED";
    const warn = robot.issues.some((i) => kinds.includes(i.kind));
    const model = robot.model?.status === "verified" ? "verified model" : "nominal model, NOT VERIFIED";
    return `passed${warn ? " with warnings" : ""} (${model})`;
  };

  const statuses = cfg.sections.map((s) => [s.name, s.status] as const);
  const production_blockers = [
    ...statuses.filter(([, st]) => st !== "verified").map(([n, st]) => `config [${n}] is '${st}', must be 'verified'`),
    "production weld on/off output is not implemented (KUKA-Fronius interface and signal map undecided)",
    robot.status === "checked" && robot.model?.status === "verified"
      ? null
      : robot.status === "checked"
        ? "reachability / singularity checked only against a nominal, unverified robot model"
        : `reachability / singularity check has not run (${robot.reason})`,
    "collision check against the cell geometry and the arm has not run (only the torch against deposited beads, mock)",
    "approach from home to the first point is not planned (not implemented)",
    "G-code parser not yet validated against a real NX postprocessor sample",
  ].filter((b): b is string => !!b);

  const checks: Record<string, string> = {
    gcode_parse: hasErr("gcode") ? `FAILED (${diags.filter((d) => d.stage === "gcode" && d.severity === "error").length} errors)` : "passed",
    speed_limits: !planRan ? "NOT RUN (earlier stage failed)" : diags.some((d) => d.code === "PLAN_WELD_SPEED") ? "FAILED" : "passed (against config values)",
    work_volume: !planRan || !workVolume ? "NOT RUN" : diags.some((d) => d.code === "PLAN_OUTSIDE_WORK_VOLUME") ? "FAILED" : "passed (against config values)",
    reachability: robotCheck(["unreachable"]),
    joint_limits: robotCheck(["joint_limit"]),
    singularities: robotCheck(["singularity", "config_change"]),
    collisions: robot.status === "checked" && robot.summary.as_built === "checked" ? robotCheck(["collision"]) : robot.status === "checked" ? "NOT CHECKED ([process] is unknown)" : `NOT CHECKED (${robot.reason})`,
    joint_speed: robot.status !== "checked" ? `NOT CHECKED (${robot.reason})` : robot.model?.max_speed_deg_s ? robotCheck(["joint_speed"]) : "NOT CHECKED ([robot] max_speed_deg_s not set)",
    weld_io: "MOCK (no I/O switched)",
  };

  const program: ProgramView = {
    name,
    path: null,
    sha256: fakeSha(text),
    text,
    line_count: lines.length,
    ok,
    stage_failed,
    diagnostics: diags,
    moves,
    events,
    layers,
    stats: {
      moves: moves.length,
      beads: bead,
      layers: layers.length,
      weld_length_mm: weld,
      travel_length_mm: travelLen,
      est_time_s: timeKnown && moves.length ? time : null,
    },
    bounds: moves.length ? { min, max } : null,
    scene: { work_volume: workVolume, robot_base_in_work: robotBase, torch_axis_in_work: torchAxis },
    krl: null,
    checks,
    production_blockers,
    robot,
  };
  if (ok) program.krl = generateKrl(program, cfg, lines, { work, orient: orient ? [numOr(orient.a, 0), numOr(orient.b, 0), numOr(orient.c, 0)] : [0, 0, 0] });
  return program;
}

function fakeSha(text: string): string {
  // FNV-1a, repeated to 64 hex chars. Display only.
  let h = 0x811c9dc5;
  for (let i = 0; i < text.length; i++) h = Math.imul(h ^ text.charCodeAt(i), 0x01000193) >>> 0;
  let out = "";
  for (let k = 0; k < 8; k++) {
    h = Math.imul(h ^ (k * 0x9e3779b9), 0x01000193) >>> 0;
    out += h.toString(16).padStart(8, "0");
  }
  return out;
}

function generateKrl(
  p: ProgramView,
  cfg: ConfigView,
  lines: string[],
  opts: { work: Frame | null; orient: [number, number, number] },
): { modules: KrlModule[]; trace: TraceEntry[] } {
  const name = defaultModuleName(p.name);
  const max = Math.max(1, cfg.krl.max_motions_per_module);
  const chunks: Move[][] = [];
  for (let i = 0; i < p.moves.length; i += max) chunks.push(p.moves.slice(i, i + max));
  const split = chunks.length > 1;
  const trace: TraceEntry[] = [];
  const mockSecs = cfg.sections.filter((s) => s.status === "mock").map((s) => s.name).sort();
  const unknownSecs = cfg.sections.filter((s) => s.status === "unknown").map((s) => s.name).sort();
  const verifiedSecs = cfg.sections.filter((s) => s.status === "verified").map((s) => s.name).sort();
  const base = frameOf(section(cfg, "base")?.values.frame) ?? { x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 };
  const tool = frameOf(section(cfg, "tool")?.values.frame) ?? { x: 0, y: 0, z: 0, a: 0, b: 0, c: 0 };
  const fr = (f: Frame) => `{X ${f3(f.x)},Y ${f3(f.y)},Z ${f3(f.z)},A ${f3(f.a)},B ${f3(f.b)},C ${f3(f.c)}}`;
  const w = opts.work ?? { x: 0, y: 0, z: 0 };
  const [A, B, C] = opts.orient;
  const evAfter = new Map<number, ProcessEvent[]>();
  for (const e of p.events) {
    const k = e.after_move ?? -1;
    evAfter.set(k, [...(evAfter.get(k) ?? []), e]);
  }
  const srcText = (ln: number) => (lines[ln - 1] ?? "").replace(/;.*$/, "").replace(/\([^)]*\)/g, "").trim().replace(/\s+/g, " ");

  const header = (title: string) => [
    "&ACCESS RVP",
    "&REL 1",
    `DEF ${title}( )`,
    ";====================================================================",
    "; MOCK / PREVIEW - OFFLINE-GENERATED, UNVERIFIED KRL",
    "; NOT ROBOT-READY. Do not run on the real cell or with the arc enabled.",
    `; Config sections with MOCK example values: ${mockSecs.join(", ") || "none"}`,
    `; Config sections UNKNOWN (not used):       ${unknownSecs.join(", ") || "none"}`,
    `; Config sections VERIFIED:                 ${verifiedSecs.join(", ") || "none"}`,
    "; Reachability / singularities: NOT CHECKED",
    "; Collisions:                   NOT CHECKED",
    "; Weld on/off: MOCK flag ARC3D_MOCK_ARC via TRIGGER, no I/O is switched",
    ";--------------------------------------------------------------------",
    `; Source : ${p.name}`,
    `;          sha256 ${p.sha256}`,
    `; Config : ${cfg.path ? cfg.path.split(/[\\/]/).pop() : "(unsaved)"}`,
    `;          sha256 ${cfg.sha256}`,
    "; By     : arc3d-krl MOCK FRONT-END SIMULATOR (demo data, not the converter)",
    `; Beads ${p.stats.beads}, moves ${p.stats.moves}, weld ${p.stats.weld_length_mm.toFixed(1)} mm, travel ${p.stats.travel_length_mm.toFixed(1)} mm`,
    "; Trailing ';Lnn' on each LIN = source line in the G-code file.",
    ";====================================================================",
  ];

  const pathLines = (mod: string, out: string[], ms: Move[]) => {
    let vel: number | null = null;
    for (const m of ms) {
      if (m.vel_m_s != null && m.vel_m_s !== vel) {
        vel = m.vel_m_s;
        const why = m.kind === "rapid" ? "travel (config)" : `F${m.feed_mm_min} mm/min`;
        out.push(`$VEL.CP=${vel.toFixed(6)} ; m/s <- ${why}`);
      }
      for (const e of evAfter.get(m.id - 1) ?? []) {
        if (e.kind !== "deposit_on") continue;
        out.push(`; L${e.line} ${srcText(e.line)} -> bead ${e.bead} START: MOCK arc-on flag at the START point of the next LIN (no I/O)`);
        out.push("TRIGGER WHEN DISTANCE=0 DELAY=0 DO ARC3D_MOCK_ARC=TRUE");
        trace.push({ module: mod, krl_line: out.length, gcode_line: e.line, what: "TRIGGER" });
      }
      for (const e of evAfter.get(m.id) ?? []) {
        if (e.kind !== "deposit_off") continue;
        out.push(`; L${e.line} ${srcText(e.line)} -> bead ${e.bead} END: MOCK arc-off flag at the END point of the next LIN (no I/O)`);
        out.push("TRIGGER WHEN DISTANCE=1 DELAY=0 DO ARC3D_MOCK_ARC=FALSE");
        trace.push({ module: mod, krl_line: out.length, gcode_line: e.line, what: "TRIGGER" });
      }
      const [x, y, z] = m.end;
      const tag = m.deposit ? `weld b${m.bead}` : m.kind === "rapid" ? "rapid" : "travel";
      out.push(`LIN {X ${f3(x + w.x)},Y ${f3(y + w.y)},Z ${f3(z + w.z)},A ${f3(A)},B ${f3(B)},C ${f3(C)}} ; L${m.line} ${srcText(m.line)} | ${tag}${m.kind === "arc" ? " (arc piece)" : ""}`);
      trace.push({ module: mod, krl_line: out.length, gcode_line: m.line, what: "LIN" });
    }
  };

  const main: string[] = header(name);
  main.push(
    ";--- INIT ---------------------------------------------------------",
    "BAS(#INITMOV,0)",
    "; MOCK output: stop here so nobody runs this on the real cell by accident.",
    "HALT",
    `$BASE=${fr(base)} ; MOCK: example base, NOT calibrated`,
    `$TOOL=${fr(tool)} ; MOCK: example TCP, NOT measured`,
    "; $LOAD is NOT set: tool load data must come from a verified measurement.",
    "$IPO_MODE=#BASE",
    "ARC3D_MOCK_ARC=FALSE",
    "; BCO run at the current pose (no motion). The path from here to the first",
    "; point is NOT planned: in production this must be a verified approach.",
    "PTP $AXIS_ACT",
    ";--- PATH ---------------------------------------------------------",
  );
  const modules: KrlModule[] = [];
  const partNames = chunks.map((_, i) => `${name.slice(0, 20)}_P${String(i + 1).padStart(2, "0")}`);
  if (!split) pathLines(name, main, chunks[0] ?? []);
  else partNames.forEach((pn, i) => main.push(`${pn}( ) ; part ${i + 1}/${chunks.length}, ${chunks[i].length} motions`));
  main.push(";--- END ----------------------------------------------------------", "ARC3D_MOCK_ARC=FALSE", "END");
  const dat = (n: string, isMain: boolean) =>
    [
      "&ACCESS RVP",
      "&REL 1",
      `DEFDAT ${n}${split && isMain ? " PUBLIC" : ""}`,
      `; MOCK / PREVIEW - OFFLINE-GENERATED, UNVERIFIED KRL. See ${name}.src header.`,
      ...(isMain
        ? ["; ARC3D_MOCK_ARC stands in for the arc-on signal. It switches nothing.", `DECL ${split ? "GLOBAL " : ""}BOOL ARC3D_MOCK_ARC=FALSE`]
        : []),
      "ENDDAT",
    ].join("\n");
  modules.push({ name, role: "main", src: main.join("\n"), dat: dat(name, true) });
  if (split)
    chunks.forEach((ms, i) => {
      const pn = partNames[i];
      const out = ["&ACCESS RVP", "&REL 1", `DEF ${pn}( )`, `; MOCK / PREVIEW - OFFLINE-GENERATED, UNVERIFIED KRL. Part ${i + 1}/${chunks.length} of ${name}.`];
      pathLines(pn, out, ms);
      out.push("END");
      modules.push({ name: pn, role: "part", src: out.join("\n"), dat: dat(pn, false) });
    });
  return { modules, trace };
}
