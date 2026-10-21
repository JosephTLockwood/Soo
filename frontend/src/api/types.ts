// Types from docs/API.md (v1 contract). Keep in sync with the back end.

export type Vec3 = [number, number, number];
export type Status = "unknown" | "mock" | "verified";
export type Severity = "error" | "warning" | "info";
export type Stage = "config" | "gcode" | "plan" | "robot";

export interface Diagnostic {
  severity: Severity;
  code: string;
  message: string;
  line: number | null;
  text: string | null;
  stage?: Stage;
}

export interface ConfigSection {
  name: string;
  title: string;
  description: string;
  status: Status;
  note: string;
  verified_by: string | null;
  verified_on: string | null;
  values: Record<string, unknown>;
  required_for_mock: boolean;
  required_for_production: boolean;
}

export interface GcodeSettings {
  assume_mm_if_no_units: boolean;
  arc_chord_tolerance_mm: number;
  dwell_p_units: "unknown" | "s" | "ms";
}

export interface KrlSettings {
  max_motions_per_module: number;
}

export interface ConfigView {
  path: string | null;
  dirty: boolean;
  sha256: string;
  sections: ConfigSection[];
  gcode: GcodeSettings;
  krl: KrlSettings;
  diagnostics: Diagnostic[];
}

export type MoveKind = "rapid" | "linear" | "arc";

export interface Move {
  id: number;
  line: number;
  kind: MoveKind;
  deposit: boolean;
  bead: number | null;
  layer: number | null;
  start: Vec3 | null;
  end: Vec3;
  feed_mm_min: number | null;
  vel_m_s: number | null;
}

export interface ProcessEvent {
  line: number;
  kind: "deposit_on" | "deposit_off" | "dwell";
  bead: number | null;
  seconds?: number;
  after_move: number | null;
}

export interface Layer {
  index: number;
  z: number;
  beads: number[];
  move_count: number;
  weld_length_mm: number;
}

export interface KrlModule {
  name: string;
  src: string;
  dat: string;
  role: "main" | "part";
}

export interface TraceEntry {
  module: string;
  krl_line: number;
  gcode_line: number;
  what: string;
}

export interface Bounds {
  min: Vec3;
  max: Vec3;
}

export interface ProgramStats {
  moves: number;
  beads: number;
  layers: number;
  weld_length_mm: number;
  travel_length_mm: number;
  est_time_s: number | null;
}

export interface ProgramView {
  name: string;
  path: string | null;
  sha256: string;
  text: string;
  line_count: number;
  ok: boolean;
  stage_failed: null | Stage;
  diagnostics: Diagnostic[];
  moves: Move[];
  events: ProcessEvent[];
  layers: Layer[];
  stats: ProgramStats;
  bounds: Bounds | null;
  scene: {
    work_volume: Bounds | null;
    robot_base_in_work: Vec3 | null;
    torch_axis_in_work: Vec3 | null;
  };
  krl: { modules: KrlModule[]; trace: TraceEntry[] } | null;
  checks: Record<string, string>;
  production_blockers: string[];
  /** v1.1 robot simulation. Optional so an older back end without it still works. */
  robot?: RobotView;
}

export interface SessionView {
  config: ConfigView;
  program: ProgramView | null;
}

export interface Health {
  app: string;
  version: string;
  desktop: boolean;
}

export interface SectionUpdate {
  status: Status;
  values: Record<string, unknown>;
  note: string;
  verified_by: string | null;
  verified_on: string | null;
  /** only from the verify dialog: confirms changed values of an already verified section */
  reverify?: boolean;
}

export interface SettingsUpdate {
  gcode?: Partial<GcodeSettings>;
  krl?: Partial<KrlSettings>;
}

export type ExportMode = "mock" | "production";

export interface ExportRequest {
  mode: ExportMode;
  out_dir: string;
  name?: string;
}

export interface ExportResult {
  status: "written";
  out_dir: string;
  files: string[];
  report: unknown;
}

export type DialogKind = "open_gcode" | "open_config" | "save_config" | "choose_folder";

// ---- Robot simulation (v1.1 addition, docs/API.md "Robot simulation")

export interface RobotSample {
  /** Move.id this sample lies on */
  move: number;
  /** 0..1 position along that move */
  s: number;
  /** A1..A6 in degrees, KUKA conventions */
  joints: number[];
  /** work frame mm: [base, A2 axis centre, A3 axis centre, wrist centre, flange centre, TCP] */
  points: Vec3[];
  flange_x: Vec3;
  flange_z: Vec3;
  ok: boolean;
}

export type RobotIssueKind = "unreachable" | "joint_limit" | "singularity" | "config_change" | "joint_speed" | "collision";

export interface RobotIssue {
  kind: RobotIssueKind;
  severity: Severity;
  move: number | null;
  /** first G-code line when grouped */
  line: number | null;
  /** grouped issues: consecutive moves with the same kind end here */
  last_move?: number;
  last_line?: number;
  message: string;
  joints?: number[];
  /** collision only, if the back end sends it (otherwise named in the message) */
  bead?: number | null;
  layer?: number | null;
}

export interface RobotModel {
  name: string;
  status: Status;
  source: string;
  dims_mm: { d1: number; a1: number; a2: number; a3: number; d4: number; d6: number };
  joint_limits_deg: [number, number][];
  /** null = joint speed check not run */
  max_speed_deg_s: number[] | null;
}

export interface CellBox {
  name: string;
  min: Vec3;
  max: Vec3;
}

export interface RobotView {
  status: "checked" | "not_checked";
  /** why not checked, e.g. "[robot] is unknown", "G-code errors" */
  reason: string | null;
  model: RobotModel | null;
  /** ROBROOT in the work frame */
  base_in_work: { x: number; y: number; z: number; a: number; b: number; c: number } | null;
  home_joints: number[] | null;
  /** ordered along the path; decimated to <= 20000 */
  samples: RobotSample[];
  issues: RobotIssue[];
  summary: {
    min_abs_a5_deg: number | null;
    joint_ranges_used_deg: [number, number][] | null;
    branch: string | null;
    /** collision check against beads already deposited at each moment */
    as_built: "checked" | "not_checked";
  };
  cell: CellBox[];
}
