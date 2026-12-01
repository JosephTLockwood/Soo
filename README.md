# Soo (ARC3D)

Offline converter from Siemens NX G-code to KUKA KRL for the LSSU ARC3D wire-arc additive
(WAAM) cell: KUKA KR 6 R1840-2 arc HW on a KR C5, Fronius TPS 400i. See `BRIEF.md` for the
project and its hard constraints, and `docs/USER_GUIDE.md` for how to use the app.

**Every output is OFFLINE-GENERATED, UNVERIFIED KRL.** Today only *mock / preview* output
exists. Production export is always blocked; the app and the report say why.

## Run the app

Built app: double-click `dist\Soo.exe` (no Python or Node needed; Windows 10/11
with the built-in WebView2 runtime).

From source (Windows, Python 3.11+, Node 20+):

```powershell
python -m venv .venv
.venv\Scripts\activate
pip install -e ".[dev,app]"
cd frontend; npm ci; npm run build; cd ..
python -m arc3d_krl.app              # desktop window
python -m arc3d_krl.app --browser    # same, in your default browser
```

Optional, with Rust installed (https://rustup.rs): `pip install .\rust\arc3d_kernel` builds the
Rust kernel, which makes posture planning several times faster with the same results. Without
it Soo runs its numpy code (`ARC3D_NO_KERNEL=1` forces that); see `docs/ARCHITECTURE.md`,
"The Rust kernel".

Front-end development: `python -m arc3d_krl.app --dev` (API on 127.0.0.1:8765, token `dev`)
plus `npm run dev` in `frontend/`. See `frontend/README.md`.

Build the single-file app: `powershell -ExecutionPolicy Bypass -File scripts\build_app.ps1`
(installs, builds the Rust kernel when `cargo` is there, builds the front end, runs the Python
tests, then PyInstaller → `dist\Soo.exe`).
The front-end tests are separate: `npm test` in `frontend/`. To drive the real UI against a
running app: `dist\Soo.exe --dev --port 8765`, then `node scripts\e2e_smoke.mjs`.

## Command line

```powershell
arc3d-krl convert examples\square.gcode --config config\mock_cell.toml --out out
python -m pytest                     # all tests (converter, API)
```

Output in `out\A3D_SQUARE\`: `.src` + `.dat` (more modules for large programs),
`_report.md` / `_report.json` (checks, diagnostics, production blockers, KRL→G-code trace)
and `_config_used.toml`. Exit codes: `0` ok, `1` conversion/config errors (nothing
written), `2` production blocked.

## AI assistants (MCP)

`arc3d-krl mcp` serves the converter to an AI assistant over the Model Context Protocol (stdio):
slice a part, convert, read the report, explain a diagnostic, read and edit config values. Install
with `pip install -e ".[app,mcp]"`, register with `claude mcp add soo -- arc3d-krl mcp` (Claude
Desktop: see [docs/MCP.md](docs/MCP.md)). The same rules hold as everywhere else: the output is
MOCK / unverified, no tool can mark a config section verified, and production export stays blocked.

## Layout

```
src/arc3d_krl/      converter: gcode → toolpath → plan → posture planning + robot check → krl → export, analysis;
                    slicer.py makes that G-code from a STEP / STL part
rust/arc3d_kernel/  optional Rust kernel for the posture planner's hot loops (PyO3 + maturin);
                    src/arc3d_krl/kernel.py uses it when it is installed
src/arc3d_krl/app/  FastAPI back end + desktop shell (pywebview)
src/arc3d_krl/robots/  robot library: catalog.json, meshes/, KUKA's Apache-2.0 LICENSE (generated)
frontend/           React + three.js UI (Soo)
config/             mock_cell.toml (example values), cell.template.toml (real cell, all unknown)
docs/               USER_GUIDE, ARCHITECTURE, API contract, MCP (the server for AI assistants), QUESTIONS for the team, cell CAD findings
branding/           app icon and concepts
examples/           sample G-code
tests/              pytest suite; golden/ holds the reviewed expected KRL
tools/              step_inventory.py (reads the cell STEP without loading it whole),
                    import_kuka_robots.py (builds the robot library),
                    make_pack.py + pack_recipes/ (robot / torch / cell packs from STEP)
packaging/, scripts/  PyInstaller spec and build script
```

## Robot library

In the sidebar's **Robot** group, **Change robot…** fills in the kinematics, joint
limits and joint speeds from a list: 43 KUKA 6-axis models (KR AGILUS, KR CYBERTECH incl. the
arc-welding KR 8 R1440-2 / R2100-2 arc HW, KR IONTEC, KR QUANTEC, KR FORTEC, LBR iisy) plus
the cell's own KR 6 R1840-2 arc HW (dims from the cell CAD matching KUKA's datasheet, limits
and speeds from the datasheet; not in KUKA's ROS set, so its meshes come from the cell CAD).
Where an entry has meshes, the 3D view draws the real robot instead of the capsule stand-in. A chosen
robot is still **Mock**: its limits are KUKA's nominal ranges, not the controller's software
limits (see `docs/MAKING_CONFIG_REAL.md`).

The models come from KUKA's official ROS robot descriptions,
[kuka-ros/kuka_robot_descriptions](https://github.com/kuka-ros/kuka_robot_descriptions)
(© KUKA, Apache License 2.0, copy in `src/arc3d_krl/robots/LICENSE`), at the commit pinned in
`tools/import_kuka_robots.py`. The importer derives Soo's dims from each URDF by forward
kinematics and checks that Soo's kinematics reproduces the URDF flange pose to < 0.1 mm /
0.01° at 200+ poses. Models that don't fit are listed in the catalog's `excluded`. The
visual meshes are simplified (about 24k triangles per robot, about 10 MB in all). To rebuild
(downloads about 700 MB once into `build/kuka_cache`):

```powershell
.venv\Scripts\python -I tools\import_kuka_robots.py
```

## Your own robot, torch and cell (packs)

Users add robots, torches and cell layouts without editing code: a `.soopack` (zip of
`manifest.json` + GLB meshes) is imported in the app (**Import robot pack…**, **Import torch
pack…**, **Import cell…**) and stored in `%APPDATA%\arc3d-krl\library`. Soo validates every pack
as untrusted input (sizes, zip paths, strict JSON, the same checks as the config sections, the
mesh chain against Soo's kinematics, GLB headers) and anything from a pack is **Mock**. Packs are
made from STEP by a dev tool that needs gmsh (never bundled into Soo.exe):

```powershell
.venv\Scripts\python -m pip install gmsh
.venv\Scripts\python -I tools\make_pack.py robot <robot.step> tools\pack_recipes\kr6_r1840_2_arc_hw.toml
.venv\Scripts\python -I tools\make_pack.py export      # Soo's own robot, torch and cell as example packs
```

Output goes to `build\packs\` (not committed). Format, recipes and the full list of checks:
`docs/PACKS.md`.

## Supported G-code (for now)

`G0 G1 G2 G3 G4 G17 G20 G21 G90 G94`, `M2 M30`, words `X Y Z I J F P N`, plus the
configured deposition markers (`M100`/`M101` while testing) and Soo's own tool-orientation
words on `G0`/`G1` lines: `TX TY TZ` (the tool axis, a unit vector in the work frame) and `TR`
(the turn about it). Soo's slicer writes them, so every sliced `_source.gcode` has them. Everything else is an error
with a line number and a reason, including `G18`/`G19`, `G91`, `A/B/C`, `E`, `S` and
spindle codes.

- **Arcs** `G2`/`G3`: XY plane only (`G17` must come first), centre given by `I`/`J`
  relative to the start point. `I`/`J` alone (no end point) is a full circle; a `Z` change
  makes a helix. Arcs are linearised into LIN pieces within `[gcode] arc_chord_tolerance_mm`
  (default 0.05 mm), each traced to the arc's line. `R` arcs (ambiguous), `K`, missing
  `I`/`J`, a start/end radius mismatch over max(0.01 mm, 1e-6·r) and arcs without a feed
  are errors. Welding along an arc is allowed; rapids are always `G0`.
- **Dwell** `G4 P…`: alone on its line. The P units depend on the NX post, so
  `[gcode] dwell_p_units` must be `"s"` or `"ms"` (default `"unknown"` makes every `G4` an
  error). A dwell while deposition is on is an error. It becomes `WAIT SEC` in the KRL.
- **Layers**: beads are grouped by the Z of their first deposit point (planar v1; a bead
  whose Z varies by more than 0.01 mm gets a warning).
- **Large programs**: above `[krl] max_motions_per_module` LIN motions the KRL is split into
  a main module (init, HALT, BCO, calls) and part modules `<NAME>_P01…`, cut only where
  deposition is off (layer boundaries preferred, never inside a bead). Each part stops at its own
  HALT and sets its own base and tool. Names are capped at
  20 characters so the part suffix fits in 24.

- **Strictness worth knowing:** markers must be non-standard integer M-codes (e.g. `M100`);
  `arc_chord_tolerance_mm` must be 0.001–5; an arc ending within 0.001 mm of (but not on)
  its start is ambiguous; after a `G20`/`G21` change, `F` must be restated before the next
  feed move; `M2`/`M30` must be alone on their line; lines end only at CR/LF, and any other
  control character in a line is an error; a number must be under 1e9 in size and written out
  (`1e3` is an error, not 1000); a program may have at most 500,000 motions (arc pieces
  included): reading stops with an error at the line that crosses that.

`examples/` has `square.gcode` (the brief), `two_layer_arcs.gcode` (two layers with
arcs), `errors.gcode` (deliberate mistakes, one per marked line), `tilted_square.gcode` (tool
axis words), the test parts `round_tube`, `square_tube`, `cone` and `cone_point`, and STL models
in `parts/`. The app's start screen offers the G-code ones except the two squares.

Changing the golden KRL: run `$env:UPDATE_GOLDEN=1; python -m pytest -k golden` (then
`Remove-Item Env:UPDATE_GOLDEN`), and read the
diff of `tests/golden/A3D_SQUARE.src` before committing.
