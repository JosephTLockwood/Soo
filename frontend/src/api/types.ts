// Types from docs/API.md (v1 contract). Keep in sync with the back end.
//
// SessionView and what it holds are the view as the app uses it. On the wire its large parts are
// tables and buffers (WireSessionView at the end of this file, docs/API.md "Binary view data");
// api/client.ts turns one into the other.
import type { MoveTable, OverhangTable, SampleTable, TraceTable, WireTable, WireText } from "./tables";

export type Vec3 = [number, number, number];
export type Status = "unknown" | "mock" | "verified";
export type Severity = "error" | "warning" | "info";
/** "slice": what the slicer found when the program was made from a STEP/STL part */
export type Stage = "config" | "gcode" | "plan" | "robot" | "slice";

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
  bead_motion: "lin" | "spline";
  part_halt: boolean;
  /** the program goes to [home] first, then to above the first point and straight down (only where the robot check passes it) */
  home_at_start: boolean;
  /** after the last point: straight up, then a joint move to [home] (only where the robot check passes it) */
  home_at_end: boolean;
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
  /** tool axis at the end of the move (work frame, wire tip up the torch: TX TY TZ); null = the constant [orientation] */
  tool_axis?: Vec3 | null;
  /** turn about the tool axis the KRL uses (given by TR, or chosen by the pose optimiser) */
  turn_deg?: number | null;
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
  /** "pending": read and planned, but the robot planning (pose search, robot check) and the KRL
   * preview have not run yet; POST /api/program/analyse runs them. Absent from older back ends. */
  analysis?: "done" | "pending";
  diagnostics: Diagnostic[];
  /** row i is the move with id i: columns, and get(i) for one Move */
  moves: MoveTable;
  events: ProcessEvent[];
  layers: Layer[];
  stats: ProgramStats;
  bounds: Bounds | null;
  scene: {
    work_volume: Bounds | null;
    robot_base_in_work: Vec3 | null;
    torch_axis_in_work: Vec3 | null;
  };
  krl: { modules: KrlModule[]; trace: TraceTable } | null;
  checks: Record<string, string>;
  production_blockers: string[];
  /** v1.1 robot simulation. Optional so an older back end without it still works. */
  robot?: RobotView;
  /** equal ids are the same program view (the back end's hash of it); absent on a view the app made itself */
  view_id?: string;
}

export type UpAxis = "+Z" | "-Z" | "+Y" | "-Y" | "+X" | "-X";

export interface SliceSettings {
  layer_height_mm: number;
  bead_width_mm: number;
  /** centre-to-centre distance of neighbouring beads in one layer, % of the bead width */
  step_over_pct: number;
  /** the same in mm (derived from step_over_pct; read only) */
  step_over_mm: number;
  perimeters: number;
  infill: boolean;
  infill_angle_deg: number;
  weld_feed_mm_min: number;
  max_overhang_deg: number;
  seam_step_deg: number;
  /** tilt the torch into overhangs (needs a usable [deposition] in the config) */
  tilt_torch: boolean;
}

export interface PlatePart {
  id: string;
  name: string;
  sha256: string;
  up: UpAxis;
  rotate_deg: number;
  /** footprint centre in the G-code frame */
  x_mm: number;
  y_mm: number;
  size_mm: Vec3;
  triangles: number;
  bodies: number;
  notes: string[];
}

/** One up axis + turn scored by slicer.suggest_orientation (best first). */
export interface OrientationCandidate {
  up: UpAxis;
  rotate_deg: number;
  rank: number;
  /** summed over every layer the slicer would flag SLICE_OVERHANG; absent with `error` */
  unsupported_mm2?: number;
  worst_layer_mm2?: number;
  overhang_layers?: number;
  first_overhang_layer?: number | null;
  height_mm: number;
  layers?: number;
  footprint_mm?: [number, number];
  /** the first layer's section; `starts` false: too small for any bead (a part standing on a tip), ranked last */
  first_layer_mm2?: number;
  starts?: boolean;
  /** null: no [limits] work volume to check against */
  fits?: boolean | null;
  current?: boolean;
  error?: string;
}

export interface OrientationSuggestion {
  part_id: string;
  candidates: OrientationCandidate[];
  volume_checked: boolean;
  max_overhang_deg: number;
}

export type PartUpdate = Partial<Pick<PlatePart, "up" | "rotate_deg" | "x_mm" | "y_mm">>;

/** Parts dropped in as STEP/STL; the program is the G-code the slicer made from them. */
/** Where the plate's bead width / layer height come from. "config": the config's Bead size
 * ([process]), which the robot check's as-built model uses too; "slicer": [process] is unknown,
 * the slicer keeps its own bead and the as-built check is not run. in_sync is false only when
 * the config's bead could not be sliced. */
export interface PlateBead {
  source: "config" | "slicer";
  config_status: "unknown" | "mock" | "verified";
  in_sync: boolean;
}

export interface PlateView {
  settings: SliceSettings;
  /** optional: an older back end has no single bead source */
  bead?: PlateBead;
  parts: PlatePart[];
  stats: {
    layers: number;
    height_mm: number;
    printed_height_mm: number;
    beads: number;
    weld_length_mm: number;
    /** "tilt": the torch follows overhangs per [deposition]; "vertical": constant torch */
    torch?: "tilt" | "vertical";
    tilted_beads?: number;
    max_tilt_deg?: number;
    /** beads beyond the [deposition] overhang limit of their weld position, or with nothing to weld onto */
    flagged_beads?: number;
  };
  up_axes: UpAxis[];
  /** per welded G-code line: overhang at its end point and the [deposition] limit of its weld position (heat map) */
  overhang?: OverhangTable;
}

export interface SessionView {
  config: ConfigView;
  program: ProgramView | null;
  /** null unless the program was sliced from parts */
  plate?: PlateView | null;
  /** the robot at HOME in its cell, for the 3D view before a program loads; null without [robot], [base], [work_frame] */
  robot_preview?: RobotPreview | null;
}

/** GET /api/progress: what the running job is doing; {active: false} when idle. */
export type ProgressPhase = "read" | "slice" | "plan" | "poses" | "check";

export interface Progress {
  active: boolean;
  phase?: ProgressPhase | null;
  label?: string;
  done?: number;
  total?: number;
  /** done / total, or null when the phase has no count */
  fraction?: number | null;
  /** the robot planning's repair round, of at most `rounds` (it stops at the first clean one); null outside it */
  round?: number | null;
  rounds?: number | null;
  elapsed_s?: number;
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

export type DialogKind = "open_gcode" | "open_config" | "save_config" | "choose_folder" | "open_pack";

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
  /** set on the samples of a regrip after this move (the arm changes posture between beads): its lift, joint move or way down */
  regrip?: "lift" | "ptp" | "lower";
  /** set (with `regrip`) on the samples of the way from HOME before the first move / to HOME after the last one */
  home?: "start" | "end";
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
  /** joint limit errors that follow from an earlier move without a workable pose (still errors) */
  consequence_of?: { move: number; line: number };
}

export interface RobotModel {
  name: string;
  status: Status;
  source: string;
  dims_mm: { d1: number; a1: number; a2: number; a3: number; d4: number; d6: number };
  joint_limits_deg: [number, number][];
  /** |A5| below this is an error / a warning (older back ends omit them) */
  wrist_singularity_deg?: number;
  wrist_warning_deg?: number;
  /** null = joint speed check not run */
  max_speed_deg_s: number[] | null;
  /** robot library entry the [robot] values came from (optional: older back ends omit it) */
  catalog_id?: string | null;
  /** "/robot-assets/<id>/" when the library has meshes for it and the dims are still the library's */
  mesh_base_url?: string | null;
  /** "/torch-assets/<id>/visual.glb": [tool] torch_model's mesh in the flange frame (mm); null = draw the flange -> TCP line */
  torch_mesh_url?: string | null;
}

// ---- Robot library (docs/API.md "Robot library")

export interface RobotSummary {
  id: string;
  name: string;
  family: string;
  /** false = not from KUKA's ROS descriptions (the cell's own robot: CAD dims + KUKA datasheet) */
  official: boolean;
  arc: boolean;
  /** rated reach from the model name, mm */
  reach_mm: number | null;
  source: string;
  has_meshes: boolean;
  /** imported from a .soopack (user data dir), not part of Soo's library (older back ends omit it) */
  custom?: boolean;
}

export interface RobotList {
  source: { repo: string; commit: string; license: string; url: string };
  robots: RobotSummary[];
}

export interface UrdfJoint {
  name: string;
  parent: string;
  child: string;
  xyz_mm: Vec3;
  rpy: Vec3;
  /** null for fixed joints */
  axis: Vec3 | null;
}

export interface RobotEntry extends RobotSummary {
  dims_mm: RobotModel["dims_mm"];
  joint_limits_deg: [number, number][];
  max_speed_deg_s: number[] | null;
  home_joints: number[] | null;
  link_radius_mm: Record<string, number>;
  meshes: { file: string; triangles: number; bytes: number } | null;
  source_url: string | null;
  validation: { poses: number; max_position_error_mm: number; max_rotation_error_deg: number; passed: boolean } | null;
  notes?: string[];
  /** chain the viewer poses the link meshes with (mm, rad); null without meshes */
  urdf: {
    root: string;
    root_in_base: { xyz_mm: Vec3; rpy: Vec3 };
    joints: UrdfJoint[];
    /** URDF joint value (rad) = sign * KUKA axis value (rad) + offset */
    joint_map: { sign: number; offset_deg: number }[];
  } | null;
  mesh_base_url: string | null;
  /** imported packs only: where and when the pack was made / imported */
  pack?: PackInfo;
}

export interface CellBox {
  name: string;
  min: Vec3;
  max: Vec3;
}

export interface RobotView {
  /** "preview": SessionView.robot_preview, the robot at HOME (one sample, no checks) */
  status: "checked" | "not_checked" | "preview";
  /** why not checked, e.g. "[robot] is unknown", "G-code errors" */
  reason: string | null;
  model: RobotModel | null;
  /** ROBROOT in the work frame */
  base_in_work: { x: number; y: number; z: number; a: number; b: number; c: number } | null;
  home_joints: number[] | null;
  /** ordered along the path; decimated to <= 20000: columns, and get(i) for one RobotSample */
  samples: SampleTable;
  issues: RobotIssue[];
  summary: {
    min_abs_a5_deg: number | null;
    joint_ranges_used_deg: [number, number][] | null;
    branch: string | null;
    /** collision check against beads already deposited at each moment */
    as_built: "checked" | "not_checked";
  };
  cell: CellBox[];
  /** display mesh of the imported cell pack [cell] came from (ROBROOT mm), or null */
  cell_mesh_url?: string | null;
  /** the turn about the wire chosen per move (poses.py); absent when the G-code fixes every turn */
  optimiser?: PoseOptimiser;
}

export interface PoseOptimiser {
  /** fixed: every turn was given in the G-code; only the arm's posture (configuration, regrips) was planned */
  status: "optimised" | "fixed" | "not_run";
  reason?: string;
  free_moves: number;
  turn_step_deg?: number;
  branch?: string;
  rounds?: number;
  /** stretches planned in one arm configuration each (a bead with the travel to and from it) */
  chains?: number;
  /** joint moves between beads where the arm changes posture (lift, PTP, lower) */
  regrips?: number;
  searches?: number;
  /** moves the robot check fails although the search had followed them: must be 0 */
  check_disagrees_moves?: number;
  moved_from_configured_turn?: number;
  min_abs_a5_deg?: number;
  configured_turn_min_abs_a5_deg?: number | null;
  configured_turn_infeasible_moves?: number;
  tightest_joint?: string;
  tightest_margin_deg?: number;
  max_turn_step_deg?: number;
  tradeoffs?: string[];
  /** moves where no turn passes the robot check, or no pair of poses joins them to the move before (errors at their lines) */
  no_pose?: { move: number; line: number; reason: string }[];
  /** joint limit errors marked as following from one of those moves */
  consequence_errors?: number;
}

// ---- Packs (docs/PACKS.md, docs/API.md "Packs")

export type PackKind = "robot" | "torch" | "cell";

export interface PackInfo {
  format_version: number;
  created: string;
  created_by: { tool: string; version: string };
  installed_on: string;
  file_name: string | null;
  sha256: string;
}

export interface PackSummary {
  kind: PackKind;
  id: string;
  name: string;
  source: string;
  created: string;
  created_by: { tool: string; version: string };
  installed_on: string;
  file_name: string | null;
  sha256: string;
  has_mesh: boolean;
  custom: true;
  official: false;
}

export interface PackList {
  /** the library folder in the user's data dir; null when the session has none */
  library: string | null;
  packs: Record<PackKind, PackSummary[]>;
  /** stored packs that no longer validate (not used) */
  problems: { kind: PackKind; folder: string; reasons: string[] }[];
}

export interface TorchCapsule {
  name: string;
  a: Vec3;
  b: Vec3;
  radius: number;
}

export interface Frame6 {
  x: number;
  y: number;
  z: number;
  a: number;
  b: number;
  c: number;
}

export interface TorchEntry {
  id: string;
  name: string;
  status: string;
  source: unknown;
  /** nominal TCP (from CAD, never measured) in KUKA's $FLANGE frame (Z out of the flange): what [tool] frame takes */
  tcp_kuka: Frame6;
  /** collision capsules in KUKA's $FLANGE frame: what [tool] torch_capsules takes */
  capsules_kuka: TorchCapsule[];
  /** the same in Soo's internal flange frame (X out of the flange), the frame the torch mesh is in */
  tcp_nominal: Frame6;
  capsules: TorchCapsule[];
  torch_axis: string;
  capsule_method?: string | null;
  mount?: string | null;
  official: false;
  custom: boolean;
  mesh_url: string | null;
  pack?: PackInfo;
}

export interface CellBoxValues {
  name: string;
  min: Vec3;
  max: Vec3;
}

export interface CellDiff {
  added: CellBoxValues[];
  removed: CellBoxValues[];
  changed: { name: string; from: { min: Vec3; max: Vec3 }; to: { min: Vec3; max: Vec3 } }[];
  unchanged: CellBoxValues[];
}

export interface PackImportResult {
  status: "installed" | "replaced" | "unchanged";
  kind: PackKind;
  id: string;
  pack: PackSummary;
  /** cell packs: what applying would change, and the current [cell] */
  diff?: CellDiff;
  current?: { status: Status; pack_id: string | null };
}

/** SessionView.robot_preview: a RobotView with one sample at HOME, plus the table outline ([limits]). */
export interface RobotPreview extends RobotView {
  work_volume: { min: Vec3; max: Vec3 } | null;
}

// ---- The view on the wire (docs/API.md "Binary view data")

export type WireRobotView<R extends RobotView = RobotView> = Omit<R, "samples"> & { samples: WireTable };

export interface WireProgramView extends Omit<ProgramView, "text" | "moves" | "events" | "krl" | "robot" | "view_id"> {
  view_id: string;
  text: WireText;
  moves: WireTable;
  events: WireTable;
  krl: { modules: (Omit<KrlModule, "src" | "dat"> & { src: WireText; dat: WireText })[]; trace: WireTable } | null;
  robot?: WireRobotView;
}

export interface WireSessionView {
  config: ConfigView;
  program: WireProgramView | null;
  plate?: (Omit<PlateView, "overhang"> & { overhang?: WireTable }) | null;
  robot_preview?: WireRobotView<RobotPreview> | null;
}
