// Hand-written fixture data for mock mode (VITE_MOCK=1 or ?mock=1).
// Shapes follow docs/API.md. Values mirror config/mock_cell.toml, with one section marked
// verified so all three statuses are on screen. NOTHING HERE IS MEASURED CELL DATA.

import type { ConfigSection, ConfigView } from "@/api/types";

const frame = (x: number, y: number, z: number, a = 0, b = 0, c = 0) => ({ x, y, z, a, b, c });

export function fixtureSections(): ConfigSection[] {
  const s = (
    name: string,
    title: string,
    description: string,
    status: ConfigSection["status"],
    values: Record<string, unknown>,
    note: string,
    required_for_mock = true,
    verified?: [string, string],
  ): ConfigSection => ({
    name,
    title,
    description,
    status,
    values,
    note,
    verified_by: verified?.[0] ?? null,
    verified_on: verified?.[1] ?? null,
    required_for_mock,
    required_for_production: true,
  });
  return [
    s(
      "markers",
      "Deposition markers",
      "G-code words that switch deposition on and off. Nothing else starts the arc.",
      "mock",
      { deposit_on: "M100", deposit_off: "M101" },
      "Temporary test markers from the brief; real NX convention not decided",
    ),
    s(
      "tool",
      "Tool (TCP)",
      "Measured TCP of the torch wire tip on the flange, and which tool axis points along the wire.",
      "mock",
      { torch_axis: "+X", frame: frame(400, 0, 0) },
      "Placeholder TCP. The real TCP must be measured on the robot (not derived from catalogue 209 mm / 45 deg).",
    ),
    s(
      "load",
      "Tool load",
      "Mass, centre of gravity and inertia of torch + CrashBox + hosepack ($LOAD).",
      "unknown",
      {},
      "Torch + CrashBox + hosepack load data not determined. Mock output never sets $LOAD.",
      false,
    ),
    s(
      "base",
      "Base (table frame)",
      "Weld-table frame in robot world coordinates, from a 3-point base calibration.",
      "mock",
      { frame: frame(874.8, -863.6, 419.1) },
      "NOMINAL FROM CAD, NOT CALIBRATED: weld-table corner nearest the robot's -Y side. The real BASE comes from a 3-point base calibration on the table.",
    ),
    s(
      "work_frame",
      "Work frame (G-code origin)",
      "Where the G-code origin sits in the BASE frame.",
      "mock",
      { frame: frame(0, 0, 0) },
      "G-code origin expressed in BASE. Placeholder: identity.",
    ),
    s(
      "orientation",
      "Torch orientation",
      "Constant torch orientation in the work frame, KUKA A/B/C. Not the NX A/B/C words.",
      "mock",
      { a: 0, b: 90, c: 0 },
      "B=90 turns tool +X to point straight down.",
    ),
    s(
      "home",
      "Home position",
      "HOME axis angles A1–A6 for the approach and retreat.",
      "unknown",
      {},
      "HOME axis values not known. Mock output does not move to a home position.",
      false,
    ),
    s(
      "speeds",
      "Speeds",
      "Allowed $VEL.CP ranges for welding and for non-weld travel.",
      "mock",
      { weld_min_m_s: 0.002, weld_max_m_s: 0.02, travel_m_s: 0.05, travel_max_m_s: 0.25 },
      "Example limits, not qualified weld parameters.",
    ),
    s(
      "limits",
      "Work volume limits",
      "Allowed print volume in the work frame. Every point is checked against it.",
      "verified",
      { work_volume_min: [0, 0, 0], work_volume_max: [609.6, 914.4, 400] },
      "Table top measured with tape against drawing Weldtable.asm; Z max agreed with the team.",
      true,
      ["A. Rivera", "2026-10-14"],
    ),
    s(
      "weld",
      "Weld interface",
      "How weld on/off reaches the Fronius power source.",
      "mock",
      { interface: "mock" },
      "Only the mock interface exists: a BOOL flag, no I/O.",
    ),
    s(
      "process",
      "Process (bead)",
      "Nominal bead size and torch clearance, used for the as-built collision check.",
      "mock",
      { bead_width_mm: 6, bead_height_mm: 1.8, clearance_mm: 2 },
      "Example bead from the sample part, not a qualified weld parameter.",
      false,
    ),
    s(
      "robot",
      "Robot model",
      "Kinematic model used to check reach, joint limits and the wrist singularity.",
      "mock",
      {
        name: "KR 6 R1840-2 arc HW",
        source: "Nominal from the cell CAD (home flange at 1087, 0, 1445 mm). Not verified.",
        dims: { d1: 425, a1: 170, a2: 810, a3: 210, d4: 837, d6: 80 },
        joint_limits_deg: [
          [-170, 170],
          [-190, 45],
          [-120, 156],
          [-185, 185],
          [-120, 120],
          [-350, 350],
        ],
        max_speed_deg_s: [220, 210, 270, 380, 380, 615],
        home_joints: [0, -90, 90, 0, 90, 0],
        wrist_singularity_deg: 1,
        wrist_warning_deg: 5,
      },
      "Nominal model for preview. Not verified against the real robot.",
      false,
    ),
    s(
      "cell",
      "Cell geometry",
      "Simplified boxes (table, pedestal, reamer) in robot base (ROBROOT) mm, for display and collision checks.",
      "mock",
      {
        boxes: [
          { name: "Weld table (top + legs)", min: [874.8, -863.6, -473.1], max: [1484.4, 50.8, 419.1] },
          { name: "Pedestal", min: [-306.3, -304.8, -469.9], max: [303.3, 304.8, 0] },
          { name: "Reamer (Robacta)", min: [-114.2, -1140.3, -469.9], max: [155.8, -854.2, 555.1] },
        ],
      },
      "NOMINAL FROM CAD, NOT VERIFIED: simplified boxes in ROBROOT mm.",
      false,
    ),
  ];
}

export function fixtureConfig(): ConfigView {
  return {
    path: null, // like the back end's built-in mock config
    dirty: false,
    sha256: "9dee7846231520245d3fad50ecf3326adfdd435a29c29a2c8a3ec127fe4ccacc",
    sections: fixtureSections(),
    gcode: { assume_mm_if_no_units: false, arc_chord_tolerance_mm: 0.05, dwell_p_units: "unknown" },
    krl: { max_motions_per_module: 5000 },
    diagnostics: [],
  };
}

const f3 = (v: number) => Number(v.toFixed(3)).toString();

/** A clean multi-layer part: rounded-rectangle wall, two beads per layer, G2/G3 corners. */
export function samplePartGcode(layers = 16): string {
  const out: string[] = [
    "; ARC3D sample - rounded-rectangle wall, 2 beads per layer",
    "; MOCK FIXTURE written by hand, NOT real NX output",
    "G21",
    "G90",
    "G17",
    "G94",
    "G0 X230 Y400 Z40 F3000",
  ];
  const cx = 300, cy = 450;
  const contour = (w: number, h: number, r: number, ccw: boolean) => {
    const x0 = cx - w / 2, x1 = cx + w / 2, y0 = cy - h / 2, y1 = cy + h / 2;
    if (ccw) {
      out.push(`G1 X${f3(x1 - r)} Y${f3(y0)} F480`);
      out.push(`G3 X${f3(x1)} Y${f3(y0 + r)} I0 J${f3(r)}`);
      out.push(`G1 Y${f3(y1 - r)}`);
      out.push(`G3 X${f3(x1 - r)} Y${f3(y1)} I${f3(-r)} J0`);
      out.push(`G1 X${f3(x0 + r)}`);
      out.push(`G3 X${f3(x0)} Y${f3(y1 - r)} I0 J${f3(-r)}`);
      out.push(`G1 Y${f3(y0 + r)}`);
      out.push(`G3 X${f3(x0 + r)} Y${f3(y0)} I${f3(r)} J0`);
    } else {
      out.push(`G2 X${f3(x0)} Y${f3(y0 + r)} I0 J${f3(r)} F480`);
      out.push(`G1 Y${f3(y1 - r)}`);
      out.push(`G2 X${f3(x0 + r)} Y${f3(y1)} I${f3(r)} J0`);
      out.push(`G1 X${f3(x1 - r)}`);
      out.push(`G2 X${f3(x1)} Y${f3(y1 - r)} I0 J${f3(-r)}`);
      out.push(`G1 Y${f3(y0 + r)}`);
      out.push(`G2 X${f3(x1 - r)} Y${f3(y0)} I${f3(-r)} J0`);
      out.push(`G1 X${f3(x0 + r)}`);
    }
  };
  for (let k = 0; k < layers; k++) {
    const z = 1.6 + k * 1.8;
    const W = 150, H = 96, R = 20, off = 4.6;
    out.push(`; ---- layer ${k + 1} / ${layers}  Z${f3(z)}`);
    // outer bead, CCW, starts on the bottom edge
    out.push(`G0 X${f3(cx - W / 2 + R)} Y${f3(cy - H / 2)} Z${f3(z + 8)}`);
    out.push(`G1 Z${f3(z)} F900`);
    out.push("M100 ; deposition start");
    contour(W, H, R, true);
    out.push("M101 ; deposition stop");
    out.push(`G1 Z${f3(z + 3)} F900`);
    // inner bead, CW, also starts on the bottom edge
    const w = W - 2 * off, h = H - 2 * off, r = R - off;
    out.push(`G1 X${f3(cx - w / 2 + r)} Y${f3(cy - h / 2)} F2400`);
    out.push(`G1 Z${f3(z)} F900`);
    out.push("M100");
    contour(w, h, r, false);
    out.push("M101");
    out.push(`G0 Z${f3(z + 8)}`);
  }
  out.push("G0 Z80");
  out.push("M30");
  return out.join("\n") + "\n";
}

/** A file with G-code-stage errors and warnings, for the Problems tab. */
export function sampleErrorGcode(): string {
  return [
    "; ARC3D sample with problems - MOCK FIXTURE",
    "G21",
    "G90",
    "G0 X240 Y380 Z12",
    "G1 Z1.6 F900",
    "M100 ; deposition start",
    "G1 X360 Y380 F480",
    "G1 X360 Y500",
    "G0 X240 Y500          ; rapid while depositing",
    "G1 X240 Y380",
    "M101",
    "G0 Z8 F3000           ; F on a rapid is ignored",
    "M3 S1200              ; spindle on (lathe/mill leftover)",
    "G1 X260 Y400 Z1.6 F900",
    "M100",
    "G1 X340 Y400 F480",
    "G91                   ; incremental mode",
    "G1 X10",
    "G90",
    "G1 X340 Y480 E0.42    ; extruder word",
    "G4 P500               ; dwell, P units not configured",
    "G1 X260 Y480",
    "G1 X260 Y400",
    "M101",
    "G0 Z40",
    "M30",
  ].join("\n") + "\n";
}

/**
 * Robot demo (?mock=1&fixture=robot): six reachable layers near the middle of the table,
 * then a bead that runs toward the far corner and leaves the robot's reach.
 */
export function robotReachGcode(): string {
  const out = ["; ARC3D robot reach demo - MOCK FIXTURE", "G21", "G90", "G0 X140 Y300 Z30"];
  for (let k = 0; k < 6; k++) {
    const z = 1.6 + k * 1.8;
    out.push(`; layer ${k + 1}`, `G0 X140 Y300 Z${f3(z + 6)}`, `G1 Z${f3(z)} F900`, "M100");
    out.push("G1 X260 Y300 F480", "G1 X260 Y420", "G1 X140 Y420", "G1 X140 Y300");
    out.push("M101", `G0 Z${f3(z + 6)}`);
  }
  out.push("; travel out of the square without lifting: the torch crosses the wall", "G0 X200 Y360 Z12", "G1 Z9 F900", "G1 X320 Y360 F2400");
  out.push("; reach test bead toward the far corner", "G0 X300 Y280 Z12", "G1 Z1.6 F900", "M100");
  out.push("G1 X590 Y30 F480", "G1 X590 Y140", "M101", "G0 Z40", "G0 X140 Y300 Z60", "M30");
  return out.join("\n") + "\n";
}

/** Large program for performance checks (?mock=1&fixture=big): ~100k moves. */
export function bigPartGcode(layers = 150): string {
  const out: string[] = ["; ARC3D perf fixture - MOCK", "G21", "G90", "G0 X300 Y450 Z60"];
  const cx = 300, cy = 450;
  for (let k = 0; k < layers; k++) {
    const z = 1.5 + k * 1.6;
    const R = 120 + 18 * Math.sin(k / 9);
    const n = 600;
    out.push(`G0 X${f3(cx + R)} Y${f3(cy)} Z${f3(z + 6)}`);
    out.push(`G1 Z${f3(z)} F900`);
    out.push("M100");
    for (let i = 1; i <= n; i++) {
      const t = (i / n) * Math.PI * 2;
      const rr = R + 6 * Math.sin(t * 8 + k * 0.3);
      out.push(`G1 X${f3(cx + rr * Math.cos(t))} Y${f3(cy + rr * Math.sin(t))}${i === 1 ? " F480" : ""}`);
    }
    out.push("M101");
    out.push(`G1 Z${f3(z + 2)} F900`);
    // zig-zag infill as a separate bead
    const rows = 40;
    out.push(`G1 X${f3(cx - 80)} Y${f3(cy - 80)} F3000`);
    out.push(`G1 Z${f3(z)} F900`);
    out.push("M100");
    for (let j = 0; j <= rows; j++) {
      const y = cy - 80 + (160 * j) / rows;
      const xa = j % 2 === 0 ? cx - 80 : cx + 80;
      const xb = j % 2 === 0 ? cx + 80 : cx - 80;
      out.push(`G1 X${f3(xa)} Y${f3(y)}${j === 0 ? " F480" : ""}`);
      out.push(`G1 X${f3(xb)} Y${f3(y)}`);
    }
    out.push("M101");
    out.push(`G0 Z${f3(z + 6)}`);
  }
  out.push("M30");
  return out.join("\n") + "\n";
}
