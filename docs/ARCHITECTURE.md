# ARC3D converter: architecture

## Decision: standalone converter + a minimal NX post change

**Recommended:** a standalone Windows tool (this repo) owns parsing, validation, the
work frame, KRL output and reports. The NX postprocessor is changed only to emit a clean,
documented G-code dialect: absolute mm, G0/G1 (later G2/G3), and explicit deposition
markers on operation/bead start and end. It does **not** write KRL itself.

Why not a full custom NX post that writes KRL:
- Post logic (Tcl event handlers in Post Builder / Post Configurator) is hard to unit-test,
  needs an NX licence on every dev machine, and ties the safety rules (fail loudly, mock vs
  production gate, traceability, reports) to one NX version.
- A post can't easily give the preview/report/config workflow v1 requires.
- But the post **is** the right place to emit weld markers, because it knows where the
  deposition operations start and end. A small, reviewable post edit is all we need from NX.

Existing tools checked (not adopted as the generator, but worth knowing):

| Tool | Fit | Notes |
|---|---|---|
| RoboDK | Closest off-the-shelf match: G-code/APT → robot path, KUKA post, simulation, reach and collision checks | Education licences exist. Forum posts mention line limits on some licence tiers (verify with RoboDK). Weld on/off still needs custom post work. **Good candidate for validating our KRL** if KUKA.Sim isn't available. |
| KUKA\|prc | Rhino/Grasshopper; G-code import needs Association for Robots in Architecture membership (~450 €/yr for education) | Adds a Rhino toolchain beside NX. Only worth it if the school already has it. |
| KUKA.CNC | Paid KR C5 option that runs G-code directly on the controller | Skips conversion, but still needs weld integration and doesn't fit the "check offline first" flow. Ask whether it's installed. |
| NX CAM robotics | Siemens sells robot programming inside NX CAM | If the university's NX licence includes it, ask: it could simulate the KR 6 and post KRL. |
| ORNL Slicer 2 | Open-source slicer with MIG/wire processes | An alternative to NX for slicing, not a converter. |

## Stack

- **Python 3.11+**. The G-code, KRL and config core is plain Python (TOML via `tomllib`; tomlkit
  writes config edits back with their comments). Geometry uses libraries: numpy, scipy, pyclipper,
  trimesh, Shapely, cascadio (STEP).
- **pytest** for tests. A golden-file test pins the exact KRL output.
- **CLI now**. **App:** local desktop app, web front end + Python back end (decided
  2026-10-21). React + TypeScript + Vite + three.js front end; FastAPI back end on
  127.0.0.1 only (random port, per-launch token); a pywebview window (WebView2 on
  Windows); everything in one PyInstaller `.exe`. The converter library stays UI-free.

## Pipeline and data model

The slicer (2026-10-23) is a G-code *producer* in front of the pipeline, not a second path
through it: it writes the same dialect as the test parts, so a sliced part is checked exactly
like NX output, every KRL motion still traces to a G-code line, and the weld markers stay
explicit. Libraries do the generic geometry: trimesh reads STL and repairs meshes (welding,
winding, pieces), cascadio (OpenCASCADE) tessellates STEP, pyclipper (Clipper) offsets and
clips polygons, Shapely answers distance queries, scipy does batched rotations. STEP needs
cascadio, which is bundled in `Soo.exe`; STL works without it. (gmsh is only used by the
dev tools that build packs.)

```
(optional) part model: STEP / STL
  └─ slicer.py     mesh (STEP via cascadio/OpenCASCADE in a child process) → planar sections →
                   beads (perimeters, zig-zag infill, centre-line beads for thin walls, one
                   short bead for a feature narrower than the bead) →
                   G-code with M100/M101 per bead, plus diagnostics per layer
G-code text
  └─ gcode.py      lexer: text → blocks of words (strict; bad syntax is an error)
  └─ toolpath.py   modal interpreter → Toolpath IR (moves incl. linearised arc pieces,
                   explicit DepositEvents / DwellEvents, layers; every item carries its
                   source line). Work-frame coordinates, mm. partial=True for the preview.
  └─ plan.py       place in BASE (work_frame ∘ orientation), check speeds and work volume,
                   decide the module split, rough time estimate
  └─ robot.py      KR 6 R1840-2 arc HW kinematics (FK + analytic IK, 8 branches) and the
                   robot check of the planned path: reach, joint limits, wrist singularity,
                   configuration change, joint speed, capsule-vs-box collisions ([robot], [cell])
  └─ krl.py        emit .src/.dat per module (mock only today), with a trace map
                   (module, KRL line) → G-code line
  └─ export.py     mode gate (mock / production), report.json + report.md + config copy
  └─ analysis.py   app entry point: never raises; runs every stage it can and returns the
                   ProgramView JSON (docs/API.md) with stage-tagged diagnostics
```

- The **Toolpath IR** is the single source of truth for the preview, the report and every
  output format. Each move may carry a tool orientation (`Move.tool`, below); non-planar
  paths need no IR change.
- **Config** (`config/*.toml`) holds every machine value with a status of
  `unknown | mock | verified`. `verified` needs `verified_by` and `verified_on`.
- **Production** is blocked while any required section isn't verified (including `[robot]`
  and `[cell]`, which the reach/collision check runs on) **and** while features listed in
  `export.NOT_IMPLEMENTED_BLOCKERS` (weld interface output, approach planning, real NX
  sample) don't exist.

## Tool orientation in G-code (2026-10-23)

Soo's G-code dialect has four optional words for the torch orientation on **G0/G1** lines
(`orientation.py`):

| Word | Meaning |
|---|---|
| `TX TY TZ` | **Tool axis**: a unit vector in the **work frame** (the G-code's own frame), pointing from the wire tip **up the torch**, away from the work: the APT / CL-data sense. A vertical torch above the part is `TX0 TY0 TZ1`. All three on one line; length within 0.001 of 1 (then normalised). |
| `TR` | **Turn** about the tool axis, degrees, right-handed about it, measured from `ref(axis)` = work +X with its component along the axis removed (work +Y for an axis along ±X). Optional: an axis without `TR` leaves the turn **free** (chosen by the planner, later the pose optimiser). `TR` alone turns the current axis. |

- The words are **modal**: a move carries the last orientation set, and `Move.tool.source`
  is the line that set it, so traceability goes to that line. Moves before the first `TX TY TZ`
  (and every file without them, i.e. all NX output today) use the constant `[orientation]`
  exactly as before; the golden KRL is unchanged.
- Mapping to the TOOL frame: the `[tool] torch_axis` (the wire, out of the torch) points along
  −axis and a fixed perpendicular tool axis (tool +Z for torch_axis ±X, else +X) points along
  `ref(axis)` turned by TR. With KUKA's usual torch_axis +X, `TX0 TY0 TZ1 TR0` is A0 B90 C0 in
  the work frame, the mock `[orientation]`. A free turn takes the TR that keeps the
  `[orientation]`'s perpendicular axis closest (only while `[robot]` is unknown; with a robot model
  the pose optimiser chooses it, below). `TX0 TY0 TZ1 TR0` writes the same KRL as no orientation
  at all (tested).
- Why not reuse existing letters: NX `A/B/C` are machine rotary axes and do not map onto KUKA
  A/B/C (still refused); `I/J/K` are arc centres here (K refused); `U/V/W` are secondary linear
  axes on many controllers. A two-letter `T?` word was a lexing error before, so no file that
  parsed before changes meaning, and a lone `T` (tool change) is still refused.
- Errors: partial vector (`GC_ORIENT_PARTIAL`), not a unit vector (`GC_ORIENT_NOT_UNIT`), TR
  outside ±360 or without an axis, orientation words on G2/G3 (`GC_ORIENT_MOTION`: an arc keeps
  the orientation it starts with). Turning on the spot while depositing is a warning
  (`GC_REORIENT_IN_PLACE`); a tilt over 45° from vertical is a plan warning with its line.
- Along a move the orientation changes from the previous move's to this move's; the robot check
  interpolates it (shortest rotation, in proportion to the path), as a LIN does with
  `$ORI_TYPE = #VAR`.

## Torch tilt in the slicer (2026-10-23)

With a usable `[deposition]` (max torch tilt, lead/lag, steepest overhang per weld position; example
values in the mock config, unknown in the template) and *Tilt the torch* on, the slicer
(`slicer._orient_layer`) gives every bead point a tool axis. Layers stay planar.

- **Support is what is deposited**: the footprint of the layer below's beads, closed by half a bead
  width (gaps between neighbouring beads are bridged), plus the beads welded earlier in this layer.
- **Only where the model overhangs**: a point can overhang only if its bead reaches into the part of
  this layer's section that lies beyond the section one layer down. Elsewhere a bead that differs
  from the one below (thin-wall beads, alternating infill) is a bead-plan matter that
  SLICE_NOT_DEPOSITED reports. So a prismatic part (the LSSU anchor) gets no tilt and the same G-code.
- **Overhang alpha** (growth direction from vertical) = atan(cantilever / layer height), the cantilever
  being how far the bead centre lies outward of the support's edge (under 10 % of the bead width is
  noise, 0). A bead with no overlap below that touches an earlier bead of its layer grows sideways:
  90 deg. One that touches nothing: SLICE_NO_SUPPORT.
- **Tilt** (2026-10-24): the torch stays vertical up to the `[deposition]` flat limit (it welds that
  overhang as it is); past it, it tilts by min(alpha, max tilt), at least into the horizontal posture
  (31 deg). A wall bead leans **across its path** towards the open side (`_side_directions`: the
  path's tangent smoothed over ±w turns only as much as the part does; the nearest point of the
  jagged support edge jumped from point to point). **Infill stays vertical** (welded onto the layer
  below; its overhang is still measured and flagged). Smoothed over ±one bead width along the bead,
  never below what a point needs; then lead/lag about the travel. Points are written where the axis
  turned 5 deg (keeps the interpolated axis within 0.2 deg on a 15-45 deg wall; the robot check
  samples every 5 deg too).
- **Loop direction** (2026-10-25): every other *tilted* closed loop runs the other way (counted across
  layers). A torch leaning outward round a loop turns once about the vertical per lap; laps all one
  way wind A6 up a turn per loop. Loops the torch welds vertical keep their direction, so a
  straight-walled part's G-code does not change when tilt is switched on. Before, every closed loop
  alternated, and two tilted loops in a row could run the same way when a vertical loop sat between
  them (the lying 45 deg cone: 3 robot errors -> 0, the torus 1 -> 0).
- **Features narrower than the bead** (2026-10-25): an island no loop, strip or infill fits in (a pin,
  a strut) gets one short bead through its centre along its long axis, area / bead width long (its
  volume: a 6 mm pillar with a 6 mm bead, 4.7 mm), torch vertical, SLICE_DOT (info). Not a dwell
  with the arc on: that timing is not designed. Slivers under 0.25 w² are left out as before.
- **Tiny loops** (2026-10-25, measured, no rule added): a leaning torch on a loop a few mm round
  precesses a full turn in that loop. On the test corpus (15 generated shapes, 6 open test models,
  the reference parts) no robot error fell on a tilted loop shorter than 57 mm (3 bead-width
  circles), down to 7.6 mm loops with 360 deg of precession; only the lying vase had some, among its
  other errors (below). What the controller's orientation speed `$VEL.ORI1/2` does to the travel
  speed there is unknown (docs/QUESTIONS.md).
- **Weld position** from the final tilt: flat < 30 deg, horizontal ≤ 100, overhead beyond; vertical-up
  when the travel climbs over 45 deg (never with planar layers). Classification boundaries, not machine
  values. Every bead whose alpha exceeds its position's limit is a SLICE_BEAD_OVERHANG warning at its
  M100 line, saying it needs support, another build direction or a positioner.
- **Roofs and bridges**: an island that reaches more than a bead width over open space (model-wise) is
  filled with concentric rings from its edge inward instead of zig-zag infill; each ring is welded onto
  the side of the previous one, with more tilt the further it hangs out.
- **G-code**: `TX TY TZ` on the travel move to a tilted bead and wherever its axis turns; `TR` is left
  free for the robot side. Without tilted beads there are no orientation words at all.
- `[deposition]` is in PRODUCTION_SECTIONS: production stays blocked until the weld procedure's angles
  are verified.
- Mesh pieces: a closed shell inside an odd number of other shells is a cavity and keeps facing the void
  (before, every shell was turned outward, which filled a hollow part's cavity).
- **Bodies that touch** (2026-10-25): an STL of several solids sharing faces or edges has mesh edges
  with several cut segments. `section()` keeps them all; every body's cut is closed, so any chaining
  gives the same winding number and the non-zero union is the union of the bodies. Before, those
  chains broke and the whole section was dropped.

## Robot check (v1.1)

- Pose chain: ROBROOT (**assumed = WORLD**) → `$BASE` → planned point pose (in BASE) →
  flange = pose ∘ inv(`$TOOL`). Kinematics: standard KUKA offset arm + spherical wrist with
  `[robot] dims` d1, a1, a2, a3, d4, d6; geometry and conventions in `robot.py`'s docstring.
- Robot library (`src/arc3d_krl/robots/`, built by `tools/import_kuka_robots.py` from KUKA's
  Apache-2.0 ROS descriptions): the importer derives these dims from each URDF and checks
  that `robot.forward` reproduces the URDF flange pose to < 0.1 mm / 0.01° at 200+ poses.
  All 43 KUKA KR/LBR iisy models that fit match with URDF joint value = KUKA axis value, so
  KUKA's own descriptions agree with `JOINT_SIGN` (A1/A4/A6 negative about their axes).
  That supports item 12 below but doesn't replace jogging A1 + on the cell.
- Every LIN is sampled at ≤ 5 mm; the first move (from the unknown start pose) only at its
  end. One configuration branch is used for the **whole** program, chosen at the first point
  as the one nearest `[robot] home_joints` (or 0,-90,90,0,45,0): a KUKA LIN cannot change
  configuration, and ARC3D writes only LINs. A point only another branch can reach is a
  `config_change` error. A4/A6 (and A1/A2) are unwrapped along the path within their limits.
- Errors: unreachable, joint limit, |A5| < `wrist_singularity_deg`, joint flip > 90° between
  samples (shoulder singularity), configuration change, collision. Warnings: |A5| <
  `wrist_warning_deg`, joint speed above `max_speed_deg_s` (only when given; estimated from
  sample spacing and `$VEL.CP`, ignoring acceleration and the orientation speed `$VEL.ORI1/2`, and
  the warning says so). A move that turns the torch more degrees than it travels mm is not
  estimated: the controller times it by `$VEL.ORI1/2`, which Soo does not know (no value is assumed),
  so `$VEL.CP` would only invent a speed. One info, `ROBOT_SPEED_ORIENTATION`, lists those moves.
- Collisions: capsules base (A1 column), upper arm, forearm, wrist and torch (flange → TCP,
  the last 40 mm excluded) against `[cell]` boxes, with `collision_margin_mm`. The base is
  never checked against a box that holds ROBROOT (the pedestal). Link radii come from
  `[robot] link_radius_mm`; links without one are checked as centre lines plus the margin.
  `[robot] forearm_capsules` (optional, forearm frame: origin A3 centre, X to the wrist, Z to the
  A4 axis) replace the single forearm capsule; the mock cell uses two that hold the CAD's forearm
  solids (tube about A4, 148 mm; A3 housing about A3, 213 mm) instead of one 275 mm capsule.
- **As-built check** (`[process]` bead_width_mm, bead_height_mm, clearance_mm): at each
  sample, every bead segment deposited earlier in the program is an obstacle, a rounded slab
  bead_width wide and bead_height tall with its top on the programmed path (work Z = build
  direction). (A plain capsule of radius width/2 can't have its top on the path *and* the
  given height, so the slab is the capsule generalised; width = height gives a capsule.)
  The forearm, wrist and torch (minus its last 15 mm) must keep clearance_mm from it, and so
  must the TCP of travel moves, except 10 mm next to a bead start/end; welding moves are not
  checked (contact is expected). Only link points low enough to reach the top of the
  material are generated, and they're looked up in a uniform 3D grid (built only when some
  point needs it; long beads are split into cell-sized pieces), so the cost stays small
  (100k moves, 50 layers: about 5 s for the whole analysis). The check runs in chunks and stops
  with an error (`ROBOT_AS_BUILT_INCOMPLETE`) after collisions on 10 moves or 10 s.
- The whole robot check refuses paths needing more than 2,000,000 samples (10 km of path):
  `ROBOT_PATH_TOO_LONG`, an error. Points are spaced 2 mm
  (TCP 1 mm), and half that spacing is added to the clearance so no contact is missed.
  `[process]` unknown: "as-built collision: NOT CHECKED".
- Known gaps, listed in every report: guarding walls not modelled; fixtures, clamps and
  the substrate are not modelled (the part only through the as-built check).
- Errors block export (`stage_failed: "robot"`) only when `[robot]` is mock or verified.
  With `[robot]` unknown the check reports NOT CHECKED and blocks nothing. KRL output is
  unchanged by the check (no joint values, no S/T).

## KRL choices (v1)

- All path motion is `LIN` with full `{X,Y,Z,A,B,C}` in BASE. No Cartesian `PTP`, so no
  S/T bits are needed or invented. The only PTP is `PTP $AXIS_ACT` for the BCO run.
- **Orientation per point (2026-10-23).** Each LIN's A/B/C is its own pose (KUKA Z-Y'-X'' in BASE,
  from the G-code's tool axis and the chosen turn). When any move has a tool axis, INIT sets
  **`$ORI_TYPE=#VAR`** explicitly (in the main module of a split program; system variables persist
  into the part modules). Why `#VAR`: the tool turns continuously from the start orientation to the
  target along the LIN, in proportion to the path. That is the orientation path the robot check
  and the pose optimiser sample (shortest rotation). `#CONSTANT` would hold the start orientation
  and jump at the end; `#JOINT` interpolates the wrist axes linearly, so the tool's orientation
  between the points is not what was checked (it avoids the wrist singularity, but the optimiser
  already keeps |A5| away from it). Programs without tool axes don't write the line and are
  unchanged (the golden square). `tests/golden/A3D_TILTED_SQUARE.src` pins a varying program, and
  the KRL checker refuses a LIN that turns the tool without `$ORI_TYPE=#VAR` set before motion.
- Each such LIN's comment says where its tool axis came from (`axis L<n>`, it is modal) and the
  turn used (`turn <deg>`, `chosen` when the pose optimiser picked it); the trace has `tool_line`.
- `$VEL.CP` is set in m/s from F (mm/min ÷ 60000). Rapids use `[speeds] travel_m_s`.
  Out-of-range speeds are errors, never clamped.
- Weld on/off uses path `TRIGGER WHEN DISTANCE=0/1`, so the advance run can't fire it early.
  In mock mode the trigger only sets a BOOL in the `.dat`. **No I/O is switched.**
- No approximation (`C_DIS`) yet, so bead start/end are exact stops and the triggers fire
  exactly there.
- Mock programs start with `HALT`, never set `$LOAD`, and say MOCK on every machine value.
- Arcs: G2/G3 are **linearised** in the IR within `[gcode] arc_chord_tolerance_mm`
  (predictable speed and orientation); each piece is a LIN traced to the arc's line.
  Native `CIRC` is a later option.
- G4 dwell becomes `WAIT SEC`, only with deposition off (it stops the advance run, which is
  harmless at an exact stop).
- Large programs: over `[krl] max_motions_per_module` the program becomes a main module
  (INIT, HALT, BCO, then calls) plus part modules `<NAME>_P01…`, each with its own `.dat`
  and mock flag. Cuts are only where deposition is off: layer boundaries first, then bead
  boundaries, preferring a cut before a travel move. A bead longer than the limit is an error.

## Robot-specific points to double-check (KRL expert / KUKA docs / controller)

1. `TRIGGER WHEN DISTANCE=… DO <dat BOOL>=TRUE` compiles on our KSS version with a module
   `.dat` variable (some trigger restrictions apply to variables).
2. `PTP $AXIS_ACT` as the BCO move, and `BAS(#INITMOV,0)` from the standard template, both
   exist and behave as expected on our KSS.
3. **Tool axis convention:** the mock assumes tool **+X** along the wire (KUKA's usual
   convention), so `B=90` points the torch straight down. This depends entirely on how the
   TCP is measured. `B=±90` is also where A and C trade off, so the controller may show
   different but equivalent A/C values.
4. **Exact stop at every vertex** will over-deposit at corners on a real bead. Production
   needs approximation inside beads, and then the trigger timing must be re-checked.
5. **Arc ignition:** a real start usually waits for "arc established" before moving, which
   a path trigger can't do. With ArcTech this is `ARC_ON`/`ARC_OFF`; without ArcTech it is
   likely a stationary start with `WAIT FOR $IN[...]` plus timeout handling. Decide once
   the interface is known.
6. Production should reference `TOOL_DATA[n]` / `BASE_DATA[n]` / `LOAD_DATA[n]` on the
   controller rather than inline frames, so the calibration lives in one place.
7. Wrist singularity (A5 ≈ 0) with a vertical 45° torch is possible. It is now checked
   against the `[robot]` model, but only as well as that model and the TCP are known.
8. The first LIN starts from wherever the robot is. Production needs a verified approach
   from HOME.
9. **Split programs:** calling a part module by name (`A3D_X_P01( )`) from the main module,
   each part's `.dat` declaring its own non-PUBLIC `ARC3D_MOCK_ARC`, `$BASE`/`$TOOL`/
   `$IPO_MODE` set in the main persisting into the parts, and the advance run continuing
   across the calls. When two beads touch with no travel between them, a part can start
   with `TRIGGER WHEN DISTANCE=0` as its first motion statement (start point = end of the
   previous module's last LIN): check that this is accepted.
10. `WAIT SEC <s>` for G4 (standard KRL, written with 3 decimals).
11. **Touching beads:** when bead N ends exactly where bead N+1 starts (no travel between),
    bead N's `TRIGGER WHEN DISTANCE=1 … =FALSE` and bead N+1's `TRIGGER WHEN DISTANCE=0 …
    =TRUE` fire at the same exact-stop point. Confirm on the controller that they fire in
    program order (OFF, then ON); a real arc interface may need a deliberate gap there.
12. **A1/A4/A6 sign conventions vs the smartPAD readout.** `robot.JOINT_SIGN` assumes A1
    positive = clockwise seen from above (negative about +Z), and A4/A6 inverted the same
    way. Jog each axis + and compare. Their limits are symmetric (±170, ±185, ±350), so a
    sign error cannot hide a limit violation, but it would mirror the reported joint values.
13. **Flange frame at HOME:** the model has flange +X out of the face and the flange frame
    equal to ROBROOT's axes at (0,-90,90,0,0,0), i.e. `$POS_ACT` A0 B0 C0 with
    `$TOOL` = NULLFRAME. Check the readout. Also check the sign of a3 (A4 axis above/below A3).
14. **ROBROOT = WORLD** is assumed (`$ROBROOT` may be offset on the controller).
15. **Branch naming** (front/back, elbow up/down, wrist ±) is descriptive only; it is not
    mapped to KUKA Status bits, and no S/T is written.
16. **`$ORI_TYPE=#VAR` with exact-stop LINs** on KSS 8.7: confirm the orientation interpolates as the
    shortest rotation from start to target (the check assumes it), whatever A/B/C representation is
    written (A/B/C equal mod 360, and A/C trade off at B = ±90). Orientation speed is limited by
    `$VEL.ORI1/ORI2` (set by `BAS(#INITMOV)`): a torch turning on the spot, or a short move with a big
    turn, takes longer than `$VEL.CP` suggests, so the cycle-time estimate is low there.
17. **Smoothed LIN with changing orientation** (`C_DIS` / `C_VEL` approximation) is not written yet. The
    approximated corner path and orientation are not what the check sampled; check what KSS 8.7
    does with `$ORI_TYPE #VAR` in approximation, and the trigger timing, before turning it on.

## Pose optimisation: the turn about the wire (2026-10-23, `poses.py`)

A move whose G-code gives a tool axis without `TR` leaves the rotation of the torch about the wire
free. With a usable `[robot]`, `optimise_and_check` (called by the analysis and the export instead
of the bare robot check) chooses it per move by dynamic programming over the whole path:

- **States**: 24 turns (15 deg) per free move, each in every A1/A2/A4/A6 representation (±360)
  inside the joint limits; moves with `TR` or the constant `[orientation]` have one state. One
  configuration branch for the whole path (the one that can do the most moves, then nearest HOME),
  handed to the check together with the first pose (`Plan.branch`, `Plan.reference_joints`), so
  both count A4/A6 turns from the same place.
- **Hard limits, with the check's own code** (`robot.cell_hits`, `robot.AsBuilt`): reachable,
  inside the limits, |A5| ≥ `wrist_singularity_deg`, no `[cell]` or as-built collision, no step the
  check would call a flip, at most 35 deg of torch turn between two welding moves of a bead.
- **The as-built test is lazy** (the expensive one): it runs on the poses the chosen path uses (and on
  every move's configured turn, for the report); where one collides, every candidate of that move and
  two moves either side is tested and the search runs again, until every chosen pose has been tested.
  That is the path the search finds with everything tested up front (tested: same samples, issues and
  report on the hollow cube). Edge answers are kept between rounds. Benchy: about 80 s -> 40 s.
- **Edges are checked half way** when the torch turns more than 10 deg: the robot follows the
  interpolated orientation, and near the wrist singularity A4/A6 may go the long way round; an edge
  whose midpoint does not lead to the state's A4/A6 representation is not taken.
- **Edges are graded** (2026-10-25): 0 fine; 1 the torch turns more than 35 deg inside a bead (the arm
  can do it); 2 the arm would not follow it as planned (a long way round, unreachable or singular half
  way, or a joint jump). Where no pair of a move is fine, the search goes through a grade-1 pair before
  a grade-2 one. Before, a 325 deg A6 "jump" and a 35.5 deg weld turn cost the same, and the Stanford
  bunny's L105 went through the jump: the arm went the short way, a whole A6 turn from the plan, and
  36 moves later A6 passed its limit (the bunny's last error).
- **The chosen edges are then followed at every sample the robot check uses** (each 5 deg of turn), as
  the as-built test is lazy: a pair that fails is grade 2 from then on and the search runs again. Near
  the singularity A4/A6 swing within a fraction of a move, where a half-way test can miss it. Testing
  every pair at every point instead made Benchy's search 2.6x slower; the lazy form finds the same
  path (a pair only ever leaves). It found nothing on the corpus that the grades did not already fix
  and costs the upright vase 304 -> 441 s (more repair rounds); kept because the search should model
  a move the way the check does (docs/RESEARCH_POSE_PLANNING.md: Zhang et al. test edges likewise).
- **Cost**: |A5| under 30 deg, joints within 10 deg of a limit, joint motion and estimated joint
  speed over `max_speed_deg_s`, and a little for leaving the configured turn.
- **Then the full check** (every 5 mm). Poses it fails are banned and the search runs again (up to 16
  rounds, measured on the test corpus of the slicer tilt section: 8 -> 16 rounds took the corpus from 11 to 5 errors; a
  "stop when the errors repeat" rule was rejected, the sphere repeats one error for 4 rounds and
  then reaches 0); the best round is kept. A move where no turn passes is `ROBOT_POSE_INFEASIBLE` at its
  line (an error: export blocked); its least-bad pose is still drawn and checked, so the check's
  own errors show what goes wrong. Nothing is dropped, and the tool axis is never bent. So is a move
  whose poses pass but that no pair of poses joins to the move before (the torch would turn more
  than 35 deg inside a bead, a joint would jump, or A4/A6 would go the long way round): the search
  goes through the least bad pair. A joint jump or a long way round there is ROBOT_POSE_INFEASIBLE
  where the check fails on that move too (elsewhere the check, which follows the arm, passed it); a
  torch turn over 35 deg inside a bead is a ROBOT_WELD_TURN warning with the angle (the arm can do it;
  the bead may suffer). The tilted square example turns 140 deg at one corner.
- **Errors that follow from such a move** (2026-10-23): after it the least bad pose can leave the
  check counting A4/A6 whole turns away from the planned poses (the check follows the arm
  continuously; the plan picked a representation inside the limits), and every later move then
  reports "A6 outside its limits". The check is not re-anchored (the arm really would get there).
  Instead each such joint-limit error whose planned pose is inside the limits, and whose turn
  offset starts at one of those moves, keeps its error but says "follows from L<n> ... counts A6 N
  turn(s) away" (`consequence_of` on the issue). A run that starts at the move itself says only
  that line fails on its own. Errors with other causes are left exactly as they are.
- **Report** (`RobotView.optimiser`, `report.robot.optimiser`, report.md): moves changed from the
  configured turn, min |A5| against the configured turn's, the tightest joint, the largest turn
  between neighbours, joint speed accepted, and every move without a pose.
- **Long programs** (over 3000 free moves): a coarse pass over key moves (every 25 mm of bead or 10
  deg of axis turn), every turn, then the full search within one turn step of its answer. A move the
  check fails on opens that window to every turn over its key interval; a stretch that fails again
  opens twice as far (1, 2, 4 ... intervals). The upright vase's layer 2 needed it: the turn has to
  leave the coarse answer several moves before the table blocks it (2 errors -> 0).
- **Repair passes reuse the last pass** (2026-10-25): the dynamic programme redoes a stretch only
  from a changed move until its totals equal the old ones plus a constant for every state, then keeps
  the old pass up to the next change. Totals are kept relative to each move's cheapest state (the
  vase's least-bad paths carry 1e9-1e10 totals where rounding decided near-ties differently).
  Identical paths (tested); vase analysis 386 s -> 302 s.
- **One arm configuration per program** (`Plan.branch`): KRL cannot change it inside a LIN. A part
  that needs the other wrist configuration for some beads (the lying 45 deg cone holds A4 near -150
  deg in its branch) can only get it from a PTP at a travel move: not done (docs/QUESTIONS.md).
- **Known hard case: the vase lying on its side** (2026-10-25): 39 errors (14 forearm vs table at Z
  8-48 mm and 45 deg lean, about 15 from A6 winding, 9 nozzle-rim clearances; still 39 after the edge
  grades). PTP at every travel move (an experiment, KRL unchanged) removes the winding errors but its
  sweep hits the table and fresh metal with the 5 mm travel lift: 39 -> 44, cone_out_45 0 -> 10. The
  literature's methods and the plan for this: docs/RESEARCH_POSE_PLANNING.md. Earlier note: Its first layers lean 45 deg
  at table level over long stretches (the forearm meets the table: 23 collisions), and 95 moves cannot be
  joined to the one before without A6 jumping a turn (winding over its many leaning loops). The full
  search does no better than the two-level one there (a 5,700-move stretch: 19 vs 14 errors), so it is
  the part's orientation, not the search; Suggest orientation stands it up (0 errors).
- Not done: a cone around the requested axis (allowed deviation of the tool axis). That changes
  what is deposited, so it needs a weld-procedure value first (`docs/ROADMAP.md`).

Robot check change that came with it: the torch's **nozzle ends flat**. The torch capsule end near
the TCP (or where the TCP exclusion cuts it) stops one radius short and is checked as a ring of 16
chords at the capsule radius (the rim). A rounded capsule end bulged 13 mm towards the work, which
put the vertical torch right at the as-built clearance and every tilted torch inside it.

## Controller target (from the KUKA quotation, 2026-10-21)

The quotation lists **KSS 8.7 UL** with **KUKA.ArcTech Basic 3.8** (to be confirmed on the smartPAD).
Soo's KRL uses KSS 8.x constructs (BAS(#INITMOV), TRIGGER WHEN DISTANCE, PTP $AXIS_ACT), which fits.
When production weld output is built, it should generate ArcTech's own commands (ArcOn / ArcSwi /
ArcOff with weld data sets) rather than raw I/O, since ArcTech already handles ignition, crater fill
and arc-established waiting. The exact KRL that ArcTech's inline forms expand to must be taken from
a program taught on the controller (or the ArcTech manual), not guessed.

## Flange convention (2026-10-22)

`[tool] frame` and `torch_capsules` are in KUKA's **$FLANGE** convention: Z out of the flange
(the A6 axis); at mechanical zero X points straight down and Y left. These are the numbers the
smartPAD shows for TOOL_DATA, and what Soo writes into `$TOOL`. Soo's internal flange frame
(validated against KUKA's URDFs) has X out of the flange; `robot.flange_to_internal()` converts.
`flange_convention = "x_out"` exists only for synthetic test setups.
Source: KUKA forum descriptions of $FLANGE at mechanical zero; **confirm on the controller** by
jogging in TOOL with NULLFRAME (Z should move straight out of the flange).
