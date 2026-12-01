# ARC3D local app API (v1 contract)

The desktop app is a web front end (React/three.js, `frontend/`) talking to a Python
FastAPI back end (`src/arc3d_krl/app/`) over HTTP on `127.0.0.1` only.

- All endpoints are under `/api`. JSON in, JSON out; the large parts of a session view are named in
  the JSON and fetched as bytes (see "Binary view data").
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
  stage?: "config" | "slice" | "gcode" | "plan" | "robot";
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
  krl: { max_motions_per_module: number; bead_motion: "lin" | "spline"; part_halt: boolean;
         home_at_start: boolean; home_at_end: boolean };   // move from / to [home], see RobotSample.home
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
  tool_axis: Vec3 | null;       // TX TY TZ at the end of the move (work frame, wire tip up the torch); null = [orientation]
  turn_deg: number | null;      // turn about it the KRL uses (TR, or the pose optimiser's choice)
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
  view_id: string;         // hash of this program view: equal ids, same view (see "Binary view data")
  text: string;            // full G-code text (for the source viewer); on the wire a Text
  line_count: number;
  ok: boolean;             // true = no errors in any stage, mock export possible
  stage_failed: null | "config" | "slice" | "gcode" | "plan" | "robot";
  analysis: "done" | "pending";  // pending: read and planned, robot planning not run yet (see Progress)
  diagnostics: Diagnostic[];
  moves: Move[];           // best effort: on G-code errors, the moves parsed before/around them; on the wire a Table
  events: ProcessEvent[];  // on the wire a Table
  layers: Layer[];
  stats: { moves: number; beads: number; layers: number; weld_length_mm: number;
           travel_length_mm: number; est_time_s: number | null };
  bounds: { min: Vec3; max: Vec3 } | null;
  scene: {
    work_volume: { min: Vec3; max: Vec3 } | null;   // allowed volume ([limits]); table outline
    robot_base_in_work: Vec3 | null;                // robot base origin in work frame (from base + work_frame)
    torch_axis_in_work: Vec3 | null;                // unit vector the wire points along
  };
  krl: { modules: KrlModule[]; trace: TraceEntry[] } | null;   // on the wire: src and dat a Text, trace a Table
  checks: Record<string, string>;   // e.g. {"reachability": "NOT CHECKED", "gcode_parse": "passed"}; "NOT CHECKED" = no such check exists yet, "NOT RUN" = skipped because an earlier stage failed
  production_blockers: string[];
}

interface SessionView { config: ConfigView; program: ProgramView | null;
                        plate: PlateView | null;            // the parts being sliced, see "Parts from CAD"
                        robot_preview: RobotPreview | null } // the robot at rest, for the view with no program (see frontend/src/api/types.ts)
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
| speeds | `weld_min_m_s, weld_max_m_s, travel_m_s, travel_max_m_s: number`; optional `regrip_axis_percent` (1-100, % of the axis speeds for the KRL's joint moves; the config editor has no field for it yet) |
| limits | `work_volume_min: Vec3`, `work_volume_max: Vec3` |
| weld | `interface: "mock" \| "unknown"` |
| deposition | `max_tilt_deg` (0-90), `lead_lag_deg` (-45..45, + = push), `overhang_limit_deg: {flat, horizontal, vertical_up, overhead}` (0-90) |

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
| GET | /api/buffers/{hash} | – | the bytes a view names by that SHA-256 (`application/octet-stream`); 404 once no recent view names it. See "Binary view data" |
| GET | /api/prefs | – | `{prefs: {[key]: string}}`: the front end's per-user preferences (theme, panel height, ...), kept in the user's settings file |
| PUT | /api/prefs | `{prefs: {[key]: string \| null}}` (merged; null forgets a key) | `{prefs}`; 422 for a bad key or value |
| GET | /api/examples | – | `{examples: {name, title}[]}`: the start screen's built-in G-code examples |
| GET | /api/examples/{name} | – | `{name, text}`; 404 for a name not in that list |
| GET | /api/progress | – | `{active:false}` when idle, else `{active:true, phase, label, done, total, fraction, round, rounds, elapsed_s}`; answers while a job runs (see below) |
| POST | /api/config/open | `{path}` | `SessionView` |
| PUT | /api/config/sections/{name} | `{status, values, note, verified_by, verified_on}` | `SessionView` |
| PUT | /api/config/settings | `{gcode?: {...}, krl?: {...}}` | `SessionView` |
| POST | /api/config/save | `{path?}` (default: current path) | `SessionView` |
| GET | /api/config/toml | – | `{text}` |
| POST | /api/program/open | `{path}` | `SessionView` |
| POST | /api/program/text | `{name, text}` | `SessionView` |
| POST | /api/program/analyse | – | `SessionView` with the program fully analysed; see "Progress" |
| POST | /api/model/import | JSON `{path, mode?, analyse?}` **or** the raw STEP/STL bytes with `?name=&mode=&analyse=` | `SessionView`; see "Parts from CAD" |
| PUT | /api/plate/settings | `Partial<SliceSettings>` | `SessionView` (re-sliced) |
| PUT | /api/plate/parts/{id} | `{up?, rotate_deg?, x_mm?, y_mm?}` | `SessionView` (re-sliced) |
| POST | /api/plate/parts/{id}/suggest-orientation | – | `OrientationSuggestion` (nothing applied) |
| DELETE | /api/plate/parts/{id} | – | `SessionView`; the last part removed clears the program |
| POST | /api/export | `{mode:"mock"\|"production", out_dir, name?}` | `{status:"written", out_dir, files: string[], report}` |
| POST | /api/dialog | `{kind:"open_gcode"\|"open_config"\|"save_config"\|"choose_folder"\|"open_pack"}` | `{path: string \| null}` (null = cancelled) |
| POST | /api/reveal | `{path}` | `{}` (opens Explorer) |
| GET | /api/robots | – | `RobotList` (see "Robot library") |
| GET | /api/robots/{id} | – | `RobotEntry`; 404 for an unknown id |
| GET | /robot-assets/{id}/{file} | – | mesh file (`visual.glb`); **no token**, see "Robot library" |
| GET | /api/torches | – | `{torches: TorchEntry[]}` (see "Packs") |
| GET | /api/packs | – | `PackList` |
| POST | /api/packs/import | JSON `{path, replace?}` **or** the raw `.soopack` bytes | `PackImportResult`; 409 / 422, see "Packs" |
| DELETE | /api/packs/{kind}/{id} | – | `{}`; 404 not imported, 409 in use |
| POST | /api/cell/apply-pack | `{id}` | `SessionView` |
| GET | /torch-assets/{id}/{file}, /cell-assets/{id}/{file} | – | mesh file; **no token**, same rules as /robot-assets |

Errors: `{detail: string, diagnostics?: Diagnostic[]}` with
- 401 bad/missing token
- 404 file not found
- 409 production blocked: `{status:"blocked", reasons: string[]}`
- 413 an uploaded part model over 200 MB
- 422 invalid input / config that won't validate (session unchanged) / export with errors:
  `{status:"errors", diagnostics}`
- 500 a native dialog that failed to open
- 501 dialogs or reveal when not running as the desktop app (browser dev mode)

A program with G-code errors is **not** an HTTP error: `POST /api/program/*` returns 200
with `ok:false` and the diagnostics, so the UI can show them against the source.

### Progress (v1.5 addition)

Requests that change or rebuild the session (every non-GET, and GET /api/session) are one *job*.
The work reports where it is and `GET /api/progress` reads it from another thread, so the UI can
poll it (every 400 ms) while its own request is still running. `phase` is one of `read` (the
model file; no count), `slice` (layers), `plan` (reading the program back, planning, KRL
preview), `poses` (preparing, then the posture search: `label` says which step)
and `check` (the robot check's steps). `fraction` is `done / total` within the phase, or null
when the phase has no count; `elapsed_s` is since the job started. `round` and `rounds` are always
null since the chain planner of 2026-11-10: it searches once, with no repair rounds (the fields
remain for older clients). The UI shows the Soo Locks
loader while a part is read and sliced, then this in the top bar's progress pill.

Jobs can overlap (below). Each request reports to its own job and `GET /api/progress` shows the
one started last.

**Robot planning after the orientation hint (2026-10-25).** The robot planning (pose search and
robot check) is most of the time on a big part: the vase, 77,000 moves, takes minutes. A part
saved lying down should not be planned that way before the user is asked about its orientation.
So the app imports with `analyse: "later"`:

1. `POST /api/model/import` with `analyse=later` answers once the part is read and sliced. The
   program is read and planned (path, layers, stats, slicer and G-code diagnostics), but its
   `analysis` is `"pending"`: `robot.status` is `"not_checked"` with the reason "the robot
   planning has not run yet", the robot checks say NOT CHECKED, `krl` is null, `ok` is false and
   `production_blockers` starts with that reason. `analyse` is `"now"` (the default, the whole
   analysis as before) or `"later"`; anything else is a 422.
2. The app asks `POST /api/plate/parts/{id}/suggest-orientation` and shows the hint.
3. The app sends `POST /api/program/analyse`, which runs the rest and answers the session with
   `analysis: "done"` (the result is cached: `GET /api/session` returns it too).

Any request that replaces the program or the config (Apply on the hint, another slice setting,
a config edit, another file) while an analysis runs stops that analysis at its next progress
report (every chain of the posture search, every chunk of the collision tests, every step of the
robot check) and is not held up by it.
The stopped request answers 200 with the session as it is then: the new program, `analysis:
"pending"`; the request that made the change answers with the new program analysed. Analyses
never run two at a time; a request that needs the same analysis another one is running waits
for it and gets the cached result. G-code (`/api/program/*`) and every other request analyse at
once, as before.

## Binary view data (v1.6 addition)

A session view is mostly five things: the moves, the robot samples, the KRL text, the KRL trace
and the G-code text (over 99 % of its bytes on the corpus parts measured: 45.6 of 45.7 MB on the
vase, 79,727 moves). They no longer travel as JSON inside every response. The response carries a
small descriptor for each, and the bytes are fetched from `GET /api/buffers/{hash}` by whoever
does not hold them yet. The hash is the SHA-256 of the bytes, so a view that did not change names
the same buffers and costs a client nothing.

**On the wire**, these fields of the types above are tables or texts:

| field | wire form |
|---|---|
| `ProgramView.moves`, `ProgramView.events`, `ProgramView.krl.trace` | `Table` |
| `ProgramView.robot.samples`, `SessionView.robot_preview.samples` | `Table` |
| `PlateView.overhang` | `Table` with columns `lines`, `alpha_deg`, `limit_deg` |
| `ProgramView.text`, `KrlModule.src`, `KrlModule.dat` | `Text` |

`ProgramView` also gains `view_id: string`, the SHA-256 of the program view as sent: two
responses with the same `view_id` carry the same program view.

```ts
interface BufferRef {
  dtype: "f64" | "i32" | "u8" | "u16" | "utf8";
  shape: number[];          // [rows, ...] for a column (C order); [bytes] for utf8
  bytes: number;            // byte length
  hash?: string;            // SHA-256 hex of the bytes: GET /api/buffers/{hash}
  b64?: string;             // or the bytes themselves, base64 (buffers of at most 4096 bytes)
  flag?: true;              // u8: 0 false, 1 true, 255 null
  values?: string[];        // u8 / u16: code k is values[k - 1], 0 is null (an enumeration: "kind", "regrip", "module", ...)
}
type Column = (BufferRef | { null: true }        // every row null
                         | { json: unknown[] })  // what no typed column holds exactly: the values as they are
              & { optional?: true };             // the key is missing (not null) in the records where the column is null
interface Table { rows: number; columns: Record<string, Column> }   // one column per key of the records
type Text = string | BufferRef;                  // a text of more than 4096 characters is a utf8 buffer
```

- **A table is the list of records the types above describe, column by column.** Row `i` of
  column `end` of `moves` is `Move.end` of move `i`. The back end reads each column's form from
  its values, so a key added to the records later is simply one more column.
- **Bytes** are raw little-endian typed-array data, rows in order, nothing else in the body.
- **dtypes, and why.** Nothing the UI shows or a test compares may change on the way, so each
  column takes the first form that holds every value *exactly*:
  - `f64` (float64): every number that is not whole, and every list of numbers (`start`, `end`,
    `tool_axis`, `joints`, `points` as `[rows, 6, 3]`, `flange_x`, ...). The JSON text named a
    double; the buffer holds the same double. float32 would be half the size and is not used:
    it holds about 7 digits, and a coordinate like 1234.5678 mm (the view rounds to 0.0001 mm)
    would come back as 1234.5677. Null is NaN (a null row is all NaN); a real NaN or infinity
    never occurs in a view (the JSON writer already refused them).
  - `i32` (int32): whole numbers (`line`, `bead`, `layer`, `move`, `krl_line`, ...). Null is
    -2147483648. A value outside int32 leaves the column as `json`.
  - `u8` with `flag`: booleans (`deposit`, `ok`).
  - `u8` with `values`: text with at most 255 distinct values (`kind`, `what`, `regrip`, `home`,
    `module`), as codes into the sorted list of those values; `u16` with `values` for up to
    65535 (no view has that many today: the planner stops at 99 part modules).
  - `json`: anything else (mixed types, rows of different lengths), unchanged.
- **Reading it back** gives the old JSON view again, value for value: `app/buffers.py`
  `unpack_view` does it for tests and scripts (`tests/test_buffers.py` checks the round trip
  on three programs), `frontend/src/api/view.ts` for the app.

`GET /api/buffers/{hash}` needs the token like every `/api` route and answers
`application/octet-stream` with `Cache-Control: no-store`: the app keeps the buffers of its
current view in memory, and every launch is a new port (a new origin), so a browser disk cache
would be written (G-code and KRL text included) and never read. The back
end keeps the buffers of the last two views it sent and drops the rest (its memory stays bounded
by two views); an unknown or dropped hash is a 404. A client that gets a 404 was overtaken by
two newer views and should ask `GET /api/session` again; the app does.

**Measured** on the corpus vase (79,727 moves, 19,725 robot samples, 18 KRL modules), 2026-11-30,
back end and client on one computer with other jobs running:

| | before (whole view as JSON) | after |
|---|---|---|
| response body | 45.66 MB | 53 kB |
| what it is made of | moves 17.5 MB, KRL text 11.2 MB, trace 8.6 MB, samples 6.0 MB, G-code text 2.3 MB, the rest 0.12 MB | 53 kB of JSON naming 47 buffers, 28.55 MB in all |
| back end, per response | 0.58 s to write the JSON, every response | 1.0 s to pack, once per analysed program (the analysis itself took 110 s); 0.1 ms after that |
| first load in Chromium (fetch + parse) | 0.80-0.84 s (JSON.parse 0.09-0.12 s of it) | 8 ms for the JSON, the 47 buffers 0.15 s after it |
| first load, the app's client code in Node | 1.06-1.20 s (JSON.parse 0.32-0.36 s) | 0.19-0.20 s |
| a response with the program unchanged (Save config) | the same 45.66 MB and 0.8-1.2 s again | 53 kB in 9-17 ms, no buffer fetched, the same program object |

The bunny (14,451 moves): 12.0 MB before; 51 kB of JSON and 29 buffers (8.1 MB) after, packed in 0.3 s.
A response right after an analysis pays the packing once, so it is no faster than before; every
later response for that view is. What the UI shows is unchanged: `unpack_view` of the packed
vase and bunny views equals the views the session made.

**The inline limit (4096 bytes)** is chosen from the corpus and the shipped examples: with it the
JSON of every view measured stays at 20-55 kB, a seven-move program needs one fetch and a file
with errors none. At 16 kB the JSON repeated with every response grows to 80-170 kB for
the mid-sized programs; at 0 a seven-move program needs 36 fetches.

**The front end** (`frontend/src/api/`): `tables.ts` holds the columns as typed arrays over the
fetched bytes (`MoveTable`, `SampleTable`, `TraceTable`, `OverhangTable`: no copy, no object per
row; `get(i)` builds one record where a single move or sample is shown). `view.ts` keeps the
buffers of the current view by hash, fetches only hashes it does not hold, and returns the very
same program object while `view_id` is unchanged, so nothing is decoded or drawn again.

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
  regrip?: "lift" | "ptp" | "lower";   // samples of a regrip (the arm changing posture between beads)
  home?: "start" | "end";  // with regrip: the way from HOME before the first move (move 0, s 0) / to HOME after the last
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
}                          // (consequence_of is no longer produced: the chain planner of 2026-11-10 replaced it)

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
    catalog_id: string | null;                  // [robot] catalog_id: the robot library entry the values came from
    mesh_base_url: string | null;               // "/robot-assets/<id>/" when that entry has meshes AND the dims are
                                                // still the library's (edited dims: null, the meshes would not fit)
  };
  base_in_work: { x: number; y: number; z: number; a: number; b: number; c: number } | null;  // ROBROOT in work frame
  home_joints: number[] | null;
  samples: RobotSample[];           // ordered along the path; decimated to <= 20000; on the wire a Table
  issues: RobotIssue[];
  summary: { min_abs_a5_deg: number | null; joint_ranges_used_deg: [number, number][] | null;
             branch: string | null;            // e.g. "front / elbow up / wrist +"
             as_built: "checked" | "not_checked" };  // collision check against beads already deposited
  cell: { name: string; min: Vec3; max: Vec3 }[];   // simplified cell boxes, converted to the work frame (config [cell] is in ROBROOT)
  cell_mesh_url: string | null;     // display mesh of the cell pack [cell] pack_id names (ROBROOT mm, place it with
                                    // base_in_work); "/cell-assets/<id>/<file>?v=<rev>"; display only, not checked
  optimiser?: {                     // the posture planning's result
    status: "optimised" | "fixed" | "not_run";   // fixed: every turn about the wire was given (TR), only the arm's posture was chosen
    reason?: string; free_moves: number; turn_step_deg; candidates: number; branch;
    rounds: 1;                      // always 1 (no repair rounds)
    chains: number; regrips: number; searches: number;
    moved_from_configured_turn; min_abs_a5_deg; configured_turn_min_abs_a5_deg; configured_turn_infeasible_moves;
    tightest_joint: string; tightest_margin_deg; max_turn_step_deg; tradeoffs: string[];
    no_pose: { move: number; line: number; reason: string }[];   // ROBOT_POSE_INFEASIBLE errors: no turn passes,
                                    // or no pair of postures joins the move to the one before; the first 100
    no_pose_moves: number;          // how many there are in all
    check_disagrees_moves: number;  // moves the search held fine and the check fails (ROBOT_PLAN_MISMATCH); 0 is expected
    consequence_errors: 0 }         // always 0, no longer produced
}
```

Robot issues are also listed in `diagnostics` with `stage: "robot"`. Errors (unreachable,
joint limit, wrist singularity, configuration change mid-LIN, collision) set `ok: false` and
`stage_failed: "robot"`, so even mock export is refused. `checks.reachability` etc. say
`passed (nominal model, NOT VERIFIED)` when the model status is mock.
Check keys added by the robot check: `reachability` (also joint limits and configuration
changes; there is no `joint_limits` key), `singularities`, `collisions`, `as_built_collisions`,
`joint_speed` (`NOT CHECKED` until `[robot] max_speed_deg_s` is set). `weld_io` is always
`MOCK (no I/O switched)` today.
`as_built_collisions` covers the torch, forearm and wrist, and travel TCP clearance, against beads
already deposited (`NOT CHECKED` while `[process]` is unknown). The export report JSON has
`robot.known_gaps` (things the check does not model: guarding walls, fixtures/clamps/substrate,
ROBROOT assumed = WORLD, joint speed without max speeds).

## Robot library

A catalog of robot models the user can pick in the Robot model section, so dims, joint
limits and joint speeds don't have to be typed in. Generated by `tools/import_kuka_robots.py`
from a pinned commit of KUKA's official ROS descriptions
(<https://github.com/kuka-ros/kuka_robot_descriptions>, Apache-2.0; licence in
`src/arc3d_krl/robots/LICENSE`) into `src/arc3d_krl/robots/catalog.json` and
`robots/meshes/<id>/visual.glb`, plus the cell's own robot (from `config/mock_cell.toml`,
dims from the cell CAD matching KUKA datasheet 0000-355-822 V3.1, limits and speeds from that
datasheet; it is not in KUKA's ROS descriptions, so it has no meshes).

```ts
interface RobotSummary {
  id: string;              // "kr8_r1440_2_arc_hw"
  name: string;            // "KR 8 R1440-2 arc HW"
  family: string;          // "KR CYBERTECH", ... ("ARC3D cell" for the cell's own robot)
  official: boolean;       // false = not from KUKA's ROS descriptions (the cell's own robot, imported packs)
  custom: boolean;         // true = imported from a pack (user data dir), see "Packs"
  arc: boolean;            // arc-welding variant
  reach_mm: number | null; // rated reach from the model name
  source: string;          // where the numbers come from (written to [robot] source)
  has_meshes: boolean;
}

interface RobotList { source: { repo, commit, license, url }; robots: RobotSummary[] }

interface RobotEntry extends RobotSummary {
  dims_mm: { d1, a1, a2, a3, d4, d6 };          // derived from the URDF by forward kinematics
  joint_limits_deg: [number, number][];         // KUKA axis values, degrees
  max_speed_deg_s: number[] | null;             // URDF joint velocities, deg/s
  home_joints: number[] | null;
  link_radius_mm: Record<string, number>;       // collision capsule radii {base, upper_arm, forearm, wrist}:
                                                // p95 of KUKA's collision-mesh vertices about Soo's capsule
                                                // segments at HOME (catalog link_radius_method); no torch radius
  meshes: { file: string; triangles: number; bytes: number } | null;
  source_url: string | null;                    // the macro.xacro at the pinned commit
  validation: { poses: number; max_position_error_mm: number; max_rotation_error_deg: number; passed: boolean } | null;
  notes?: string[];                             // import notes (e.g. why an entry has no meshes)
  urdf: {                                       // chain the viewer poses the meshes with; null without
    root: string;                               // root link ("base_link")
    root_in_base: { xyz_mm: Vec3; rpy: Vec3 };  // root link in frame "base" (= ROBROOT)
    joints: { name, parent, child, xyz_mm: Vec3, rpy: Vec3, axis: Vec3 | null }[];  // root -> flange
    joint_map: { sign: number; offset_deg: number }[];   // URDF value (rad) = sign * KUKA value + offset
  } | null;
  mesh_base_url: string | null;                 // "/robot-assets/<id>/" or null
}
```

- **Conversion check.** For every official entry the importer checks that Soo's kinematics
  (`robot.forward` with its `JOINT_SIGN` conventions) reproduces the URDF flange pose
  (frame `flange` in frame `base`) at HOME (0,-90,90,0,0,0), at zeros, at the limit corners
  and at 200 random poses, to < 0.1 mm / 0.01°. That also proves URDF joint value = KUKA axis
  value for those models (`joint_map` is the identity). Models that don't fit Soo's offset arm +
  spherical wrist, or fail the check, are not in `robots`; they are listed in the catalog's
  `excluded` with the reason.
- **Choosing a robot** is a normal `PUT /api/config/sections/robot` with status `"mock"` and the
  entry's values (including `link_radius_mm`) plus `catalog_id`. `[robot] catalog_id` is optional; an id that isn't in the
  library is a 422. Library values are KUKA's nominal values, not the controller's software
  limits, so the section stays Mock until someone checks them on the controller.
- **Meshes** (`/robot-assets/<id>/visual.glb`): glTF 2.0 binary with `KHR_mesh_quantization`,
  one node per link (`base_link`, `link_1` … `link_6`) in its URDF link frame, mm; materials
  `shell` (paint) and `dark`. No normals (the viewer computes creased normals). Served without
  the token because they are public data; only plain file names inside a known model's folder
  are served (anything else, including `..`, encoded separators and hidden files, is a 404).
  The viewer draws them only when the URDF chain puts the flange within 1 mm of the samples'
  flange, else it falls back to the capsule robot.

## Torch (v1.2 addition)

`[tool]` may name a library torch (`torch_model`, from `src/arc3d_krl/robots/torches.json`) and
carry `torch_capsules` (list of {name, a: Vec3, b: Vec3, radius} in the flange frame, mm) used by the
robot check instead of the flange→TCP centre line. `ProgramView.robot.model.torch_mesh_url` is the
torch mesh (flange frame) or null; meshes are served without a token under `/torch-assets/<id>/`,
with the same path rules as `/robot-assets`.

## Parts from CAD (v1.4 addition)

A STEP / STP / STL part can be opened instead of G-code. The back end slices it
(`arc3d_krl/slicer.py`) into planar layers and the **program becomes the G-code it wrote**
(`name` = `<part stem>.gcode`, `path` = null); everything else (checks, KRL, export) is the same.

- `POST /api/model/import`: `mode` `"replace"` (default) starts a new plate with the part;
  `"add"` puts it beside the parts already there. `analyse` `"later"` answers once the part is
  sliced, with the robot planning pending (see "Progress"); the default `"now"` analyses it all. JSON `{path}` is the desktop path (from the
  `open_gcode` dialog, which also lists part files); otherwise the body is the file's bytes
  (`application/octet-stream`, at most 200 MB). 422 with a reason for a file that can't be read
  or sliced; the session is unchanged. STEP files are read by cascadio/OpenCASCADE in a child
  process with a 180 s limit. `POST /api/program/open` with a model path opens it as `replace`.
- Loading G-code (`/api/program/*`) clears the plate.
- `SessionView.plate` is null unless the program was sliced:

```ts
type UpAxis = "+Z" | "-Z" | "+Y" | "-Y" | "+X" | "-X";
interface SliceSettings { layer_height_mm; bead_width_mm;
  step_over_pct;                         // % of the bead width (20-100)
  step_over_mm;                          // derived from step_over_pct, read only (PUT refuses it)
  perimeters: number /* int */;
  infill: boolean; infill_angle_deg; weld_feed_mm_min; max_overhang_deg; seam_step_deg;
  tilt_torch: boolean }                  // tilt into overhangs when the config's [deposition] is usable
// One bead: while [process] is usable, bead_width_mm / layer_height_mm ARE its bead_width_mm /
// bead_height_mm. PUT /api/plate/settings with either writes [process] (same status and note;
// 422 when it is verified); PUT /api/config/sections/process re-slices the plate; a new plate
// takes the config's bead, never a remembered one. source "slicer": [process] is unknown, the
// slicer keeps its own bead and the as-built check is NOT CHECKED. in_sync false: the config's
// bead could not be sliced (config diagnostic SLICE_NOT_REDONE says why).
interface PlateBead { source: "config" | "slicer"; config_status: "unknown" | "mock" | "verified";
  in_sync: boolean }
interface PlatePart { id: string; name: string; sha256: string; up: UpAxis; rotate_deg: number;
  x_mm: number; y_mm: number;            // footprint centre in the G-code frame; bottom at Z 0
  size_mm: Vec3; triangles: number; bodies: number; notes: string[] }   // notes: unit / mesh repairs
interface PlateView { settings: SliceSettings; bead: PlateBead; parts: PlatePart[]; up_axes: UpAxis[];
  stats: { layers; height_mm; printed_height_mm; beads; weld_length_mm;
    torch: "tilt" | "vertical"; tilted_beads; max_tilt_deg; flagged_beads };
  // per welded G-code line: overhang (growth direction from vertical) at its end point, null = nothing
  // below; and the [deposition] limit of its weld position (null while [deposition] is unknown)
  overhang: { lines: number[]; alpha_deg: (number | null)[]; limit_deg: (number | null)[] } }
// POST /api/plate/parts/{id}/suggest-orientation: every up axis x turns 0/45/90/135 (and the current
// turn), best first: unsupported area summed over all layers (what SLICE_OVERHANG flags), worst layer,
// height. Turns only decide `fits` ([limits] work volume; null without [limits]). A big mesh scores
// its six up axes in six worker processes (slicer.SUGGEST_PARALLEL_ABOVE); same answer.
interface OrientationCandidate { up: UpAxis; rotate_deg; rank; unsupported_mm2; worst_layer_mm2;
  overhang_layers; first_overhang_layer: number | null; height_mm; layers; footprint_mm: [x, y];
  fits: boolean | null; first_layer_mm2: number; starts: boolean; current: boolean; error?: string }   // error: e.g. too many layers that way up
interface OrientationSuggestion { part_id: string; candidates: OrientationCandidate[];
  volume_checked: boolean; max_overhang_deg: number }
```

- What the slicer found is in `program.diagnostics` with `stage: "slice"` (listed first), codes
  `SLICE_OVERHANG`, `SLICE_NOT_DEPOSITED`, `SLICE_THIN_WALL`, `SLICE_ONE_BEAD_WALL`, `SLICE_OPEN_SECTION`, `SLICE_EMPTY_LAYER`, `SLICE_MODEL`,
  `SLICE_HEIGHT`; `line` is the layer's comment line in the generated G-code. With the torch
  tilting: `SLICE_BEAD_OVERHANG` / `SLICE_NO_SUPPORT` once per bead (`line` = its M100), `SLICE_TILT`
  (info); with `[deposition]` unknown, `SLICE_TILT_OFF` (info) instead. Slicer findings are
  warnings or info: a plate that can't be sliced at all is a 422, not a program.
- `PUT /api/plate/settings` remembers the settings in `settings.json` for the next plate.
- Export of a sliced program also writes `<name>_source.gcode` (byte-identical, so its sha256 is the
  KRL header's) and adds `report.slicer = {parts, settings, stats, diagnostics}`.

## Packs (v1.3 addition)

Users add robots, torches and cell layouts as **packs** (`.soopack`: a zip of `manifest.json` +
GLB meshes; format and checks in `docs/PACKS.md`). Imported packs are stored in the user's data
dir (`%APPDATA%\arc3d-krl\library\<kind>\<id>\`, next to `settings.json`; injectable for tests
through `Session(library_dir=...)`), never in the app. A session without a library answers the
pack endpoints with 501.

```ts
interface PackSummary {
  kind: "robot" | "torch" | "cell"; id: string; name: string; source: string;
  created: string; created_by: { tool: string; version: string };
  installed_on: string; file_name: string | null; sha256: string;   // of the .soopack
  has_mesh: boolean; custom: true; official: false;
}
interface PackList { library: string | null; packs: Record<"robot" | "torch" | "cell", PackSummary[]>;
                     problems: { kind; folder: string; reasons: string[] }[] }   // stored packs that no longer validate (not used)
interface TorchEntry {                // torches.json entry shape; GET /api/torches lists built-in, then imported
  id; name; status; source; tcp_nominal: {x,y,z,a,b,c};   // flange frame; NOMINAL, never a measured TCP
  torch_axis: "+X" | ...; capsules: {name, a: Vec3, b: Vec3, radius}[]; capsule_method?; mount?;
  official: false; custom: boolean; mesh_url: string | null; pack?: PackInfo;
}
interface CellDiff {                  // matched by box name; ROBROOT mm
  added: CellBox[]; removed: CellBox[]; unchanged: CellBox[];
  changed: { name: string; from: { min: Vec3; max: Vec3 }; to: { min: Vec3; max: Vec3 } }[];
}
interface PackImportResult {
  status: "installed" | "replaced" | "unchanged";   // unchanged: the identical file was already imported
  kind; id; pack: PackSummary;
  diff?: CellDiff;                                   // cell packs only: against the current [cell] boxes
  current?: { status: Status; pack_id: string | null };
}
```

- **Import.** One endpoint, two ways to send the pack. The desktop app sends JSON `{path, replace?}`
  with the path from `POST /api/dialog {kind:"open_pack"}` (filter "Soo pack (*.soopack)"); the
  browser (dev mode) sends the file itself as the request body with `Content-Type:
  application/octet-stream` and `?name=<file name>&replace=true`. No multipart, so no extra
  dependency. Over 50 MB is refused before it is read (413 for an upload).
- **Rejected:** 422 `{status: "invalid", detail, reasons: string[]}` listing every problem found.
  An id that is a built-in robot or torch is one of those reasons.
- **Same id, different contents:** 409 `{status: "exists", detail, kind, id, existing: PackSummary,
  incoming: {name, source, created}}`. Send again with `replace: true` (JSON) / `&replace=true`
  (upload) after the user confirms. The identical file again is a 200 with `status: "unchanged"`.
- **Custom robots and torches** appear in `GET /api/robots` (`custom: true`, `official: false`, the
  pack's `source`, family "Custom" unless the pack names one), `GET /api/robots/{id}` (plus
  `pack: PackInfo` and `validation`, the mesh-chain check) and `GET /api/torches`. Choosing one is the
  normal `PUT /api/config/sections/robot` / `tool` with status `"mock"`: `[robot] catalog_id` and
  `[tool] torch_model` accept imported ids. Their meshes are served by the existing asset routes
  with the same path rules (only `*.glb`, plain names inside that pack's folder); imported packs'
  meshes are sent with `Cache-Control: no-cache`, and torch / cell mesh URLs carry `?v=<sha>`,
  because a replaced pack keeps its id.
- **Cell packs are not applied on import.** The import result carries `diff`; `POST
  /api/cell/apply-pack {id}` then writes the boxes into `[cell]` with status `mock`, `pack_id = id`
  and a note naming the pack (the normal section validation applies). `[cell] pack_id` must name an
  imported cell pack; its display mesh appears as `RobotView.cell_mesh_url`.
- **Remove:** `DELETE /api/packs/{kind}/{id}`. 409 while the current config uses it (`[robot]
  catalog_id`, `[tool] torch_model`, `[cell] pack_id`); built-ins can't be removed (404).
- A config that names an imported pack opens only where that pack is imported (422 with "import its
  pack first" otherwise). The CLI uses the same user library.
