# ARC3D local app API (v1 contract)

The desktop app is a web front end (React/three.js, `frontend/`) talking to a Python
FastAPI back end (`src/arc3d_krl/app/`) over HTTP on `127.0.0.1` only.

- All endpoints are under `/api`. JSON in, JSON out.
- Every request except `GET /api/health` must send header `X-Arc3d-Token: <token>`.
  The desktop shell opens the page as `http://127.0.0.1:<port>/?t=<token>`; the front end
  reads `t` from the URL once and keeps it in memory. Dev mode (`--dev`) uses token `dev`.
- Dev: back end on `127.0.0.1:8765` (`python -m arc3d_krl.app --dev`), Vite dev server on
  5173 proxying `/api` → 8765.
- Coordinates in `moves`, `bounds`, `scene` are **work-frame (G-code) mm**, Z up.
- The back end keeps one in-memory session: one config + at most one program. Every
  config change re-analyses the program and returns both.

## Types (TypeScript notation)

```ts
type Vec3 = [number, number, number];
type Status = "unknown" | "mock" | "verified";
type Severity = "error" | "warning" | "info";

interface Diagnostic {
  severity: Severity;
  code: string;            // e.g. "GC_RAPID_WHILE_DEPOSITING"
  message: string;         // human reason
  line: number | null;     // 1-based G-code line, null if not line-specific
  text: string | null;     // the source line text
  stage?: "config" | "gcode" | "plan";
}

interface ConfigSection {
  name: string;            // "tool", "base", "work_frame", ...
  title: string;           // display name, e.g. "Tool (TCP)"
  description: string;     // one-line help text
  status: Status;
  note: string;
  verified_by: string | null;
  verified_on: string | null;   // ISO date
  values: Record<string, unknown>;  // section-specific, see "Section values" below
  required_for_mock: boolean;
  required_for_production: boolean;
}

interface ConfigView {
  path: string | null;     // file it came from / was saved to
  dirty: boolean;          // edited since last open/save
  sha256: string;
  sections: ConfigSection[];        // fixed order
  gcode: { assume_mm_if_no_units: boolean; arc_chord_tolerance_mm: number; dwell_p_units: "unknown" | "s" | "ms" };
  krl: { max_motions_per_module: number };
  diagnostics: Diagnostic[];        // config validation problems (stage "config")
}

interface Move {
  id: number;              // index in moves[]
  line: number;            // G-code source line
  kind: "rapid" | "linear" | "arc";   // "arc" = one linearised piece of a G2/G3
  deposit: boolean;
  bead: number | null;
  layer: number | null;    // index into layers[], null for non-deposit moves
  start: Vec3 | null;      // null only for the very first move (robot pose unknown)
  end: Vec3;
  feed_mm_min: number | null;   // null for rapids
  vel_m_s: number | null;       // $VEL.CP that will be used; null if plan stage failed
}

interface ProcessEvent {
  line: number;
  kind: "deposit_on" | "deposit_off" | "dwell";
  bead: number | null;
  seconds?: number;        // dwell only
  after_move: number | null;   // id of the move just before this event, null if before any
}

interface Layer { index: number; z: number; beads: number[]; move_count: number; weld_length_mm: number }

interface KrlModule { name: string; src: string; dat: string; role: "main" | "part" }

interface TraceEntry {
  module: string;          // KRL module name
  krl_line: number;        // 1-based line in that module's .src
  gcode_line: number;      // 1-based G-code source line
  what: "LIN" | "trigger_on" | "trigger_off";
  deposit?: boolean;       // LIN only: true for welded moves
}

interface ProgramView {
  name: string;            // file name, e.g. "square.gcode"
  path: string | null;
  sha256: string;
  text: string;            // full G-code text (for the source viewer)
  line_count: number;
  ok: boolean;             // true = no errors in any stage, mock export possible
  stage_failed: null | "config" | "gcode" | "plan";
  diagnostics: Diagnostic[];
  moves: Move[];           // best effort: on G-code errors, the moves parsed before/around them
  events: ProcessEvent[];
  layers: Layer[];
  stats: { moves: number; beads: number; layers: number; weld_length_mm: number;
           travel_length_mm: number; est_time_s: number | null };
  bounds: { min: Vec3; max: Vec3 } | null;
  scene: {
    work_volume: { min: Vec3; max: Vec3 } | null;   // allowed volume ([limits]); table outline
    robot_base_in_work: Vec3 | null;                // robot base origin in work frame (from base + work_frame)
    torch_axis_in_work: Vec3 | null;                // unit vector the wire points along
  };
  krl: { modules: KrlModule[]; trace: TraceEntry[] } | null;
  checks: Record<string, string>;   // e.g. {"reachability": "NOT CHECKED", "gcode_parse": "passed"}; "NOT CHECKED" = no such check exists yet, "NOT RUN" = skipped because an earlier stage failed
  production_blockers: string[];
}

interface SessionView { config: ConfigView; program: ProgramView | null }
```

### Section values (what the config editor shows)

| section | values |
|---|---|
| markers | `deposit_on: string`, `deposit_off: string` (e.g. "M100") |
| tool | `torch_axis: "+X"…"-Z"`, `frame: {x,y,z,a,b,c}` |
| load | `mass_kg: number`, `cog: {x,y,z}`, `inertia: {x,y,z}` |
| base | `frame: {x,y,z,a,b,c}` |
| work_frame | `frame: {x,y,z,a,b,c}` |
| orientation | `a, b, c: number` |
| home | `axes: {a1..a6}` |
| speeds | `weld_min_m_s, weld_max_m_s, travel_m_s, travel_max_m_s: number` |
| limits | `work_volume_min: Vec3`, `work_volume_max: Vec3` |
| weld | `interface: "mock" \| "unknown"` |

A section with status `unknown` may have empty `values`.

Rules the back end enforces on `PUT /api/config/sections/{name}`:
- `note`, `verified_by` and program file names may not contain line breaks or control
  characters (they end up in KRL comments); 422 otherwise.
- Changing the `values` of a section that is already `verified` while keeping it `verified`
  is rejected (422) unless the body also has `"reverify": true` with `verified_by` and
  `verified_on`. The UI should only send that from the verification dialog. Setting the section
  back to `mock` first is always allowed.

## Endpoints

| method | path | body | 200 response |
|---|---|---|---|
| GET | /api/health | – | `{app:"arc3d-krl", version, desktop: boolean}` |
| GET | /api/session | – | `SessionView` |
| POST | /api/config/open | `{path}` | `SessionView` |
| PUT | /api/config/sections/{name} | `{status, values, note, verified_by, verified_on}` | `SessionView` |
| PUT | /api/config/settings | `{gcode?: {...}, krl?: {...}}` | `SessionView` |
| POST | /api/config/save | `{path?}` (default: current path) | `SessionView` |
| GET | /api/config/toml | – | `{text}` |
| POST | /api/program/open | `{path}` | `SessionView` |
| POST | /api/program/text | `{name, text}` | `SessionView` |
| POST | /api/export | `{mode:"mock"\|"production", out_dir, name?}` | `{status:"written", out_dir, files: string[], report}` |
| POST | /api/dialog | `{kind:"open_gcode"\|"open_config"\|"save_config"\|"choose_folder"}` | `{path: string \| null}` (null = cancelled) |
| POST | /api/reveal | `{path}` | `{}` (opens Explorer) |

Errors: `{detail: string, diagnostics?: Diagnostic[]}` with
- 401 bad/missing token
- 404 file not found
- 409 production blocked: `{status:"blocked", reasons: string[]}`
- 422 invalid input / config that won't validate (session unchanged) / export with errors:
  `{status:"errors", diagnostics}`
- 501 dialogs or reveal when not running as the desktop app (browser dev mode)

A program with G-code errors is **not** an HTTP error: `POST /api/program/*` returns 200
with `ok:false` and the diagnostics, so the UI can show them against the source.

## Robot simulation (v1.1 addition)

`ProgramView` gains a `robot` field (always present). It comes from a kinematic model of the
KR 6 R1840-2 arc HW in config section `[robot]` (status unknown | mock | verified, like every
other section). The default mock values are **nominal from the cell CAD**, not verified.

```ts
interface RobotSample {
  move: number;            // Move.id this sample lies on
  s: number;               // 0..1 position along that move
  joints: number[];        // A1..A6 in degrees, KUKA conventions
  points: Vec3[];          // work frame mm: [base, A2 axis centre, A3 axis centre, wrist centre, flange centre, TCP]
  flange_x: Vec3;          // unit vector out of the flange face (work frame)
  flange_z: Vec3;          // unit vector, flange Z (work frame)
  ok: boolean;             // false if this sample has an issue
}

interface RobotIssue {
  kind: "unreachable" | "joint_limit" | "singularity" | "config_change" | "joint_speed" | "collision";
  severity: Severity;
  move: number | null;
  line: number | null;     // G-code line (first, when grouped)
  last_move?: number;      // grouped issues: consecutive moves with the same kind
  last_line?: number;
  message: string;
  joints?: number[];
  bead?: number;           // as-built collisions: the bead that was hit
  layer?: number;          // ...and its layer index
}

interface RobotView {
  status: "checked" | "not_checked";
  reason: string | null;            // why not checked (e.g. "[robot] is unknown", "G-code errors")
  model: null | {
    name: string;                   // "KR 6 R1840-2 arc HW"
    status: Status;                 // [robot] section status
    source: string;                 // where the numbers came from
    dims_mm: { d1: number; a1: number; a2: number; a3: number; d4: number; d6: number };
    joint_limits_deg: [number, number][];       // 6 pairs
    max_speed_deg_s: number[] | null;           // null = joint speed check not run
  };
  base_in_work: { x: number; y: number; z: number; a: number; b: number; c: number } | null;  // ROBROOT in work frame
  home_joints: number[] | null;
  samples: RobotSample[];           // ordered along the path; decimated to <= 20000
  issues: RobotIssue[];
  summary: { min_abs_a5_deg: number | null; joint_ranges_used_deg: [number, number][] | null;
             branch: string | null;            // e.g. "front / elbow up / wrist +"
             as_built: "checked" | "not_checked" };  // collision check against beads already deposited
  cell: { name: string; min: Vec3; max: Vec3 }[];   // simplified cell boxes, converted to the work frame (config [cell] is in ROBROOT)
}
```

Robot issues are also listed in `diagnostics` with `stage: "robot"`. Errors (unreachable,
joint limit, wrist singularity, configuration change mid-LIN, collision) set `ok: false` and
`stage_failed: "robot"`, so even mock export is refused. `checks.reachability` etc. say
`passed (nominal model, NOT VERIFIED)` when the model status is mock.
Check keys added by the robot check: `reachability`, `joint_limits`, `singularities`,
`collisions`, `joint_speed` (`NOT CHECKED` until `[robot] max_speed_deg_s` is set).
`as_built_collisions` covers the torch, forearm and wrist, and travel TCP clearance, against beads
already deposited (`NOT CHECKED` while `[process]` is unknown). The export report JSON has
`robot.known_gaps` (things the check does not model: guarding walls, fixtures/clamps/substrate,
ROBROOT assumed = WORLD, joint speed without max speeds).
