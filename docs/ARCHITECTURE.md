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
  └─ planner.py    posture planning per chain of moves (the turn about the wire, the arm's
                   configuration, regrips between beads), then that robot check on the result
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
  below; its overhang is still measured and flagged). The tilt ramps in over the two bead widths
  before an overhang and is full where it starts (each point takes the most tilted axis within ±w,
  then the average over ±w; never below what a point needs). Until 2026-11-10 the axes alone were
  averaged: a ramp to half the tilt, then a step to the full one at the edge of the overhang (20 deg
  and more between two points 2 mm apart: the vase 712 such moves -> 1, the 60 deg cone 61 -> 0, the
  armadillo 131 -> 7). Where the open side of a wall changes along a bead (a thin wall whose contour
  crosses the one below: it leans out one way, then the other) the tilt is also held to the signed
  amount across the path, ramped the same way, so the torch passes through vertical at the change
  instead of flipping by up to 90 deg between two points (the vase lying on its side: moves over
  35 deg 243 -> 27, over 20 deg 810 -> 506; the rest are corners of the path). Then lead/lag about
  the travel. Points are written where the axis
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
  with the arc on: that timing is not designed. Slivers under 0.25 w² are left out as before,
  except where one is a part's whole section in a layer above its first beads (a neck, a tip:
  2026-11-10): left out, what is above would be welded onto nothing.
- **Walls between one and two beads** (2026-11-10): a bead in a field fills its step-over s per mm,
  an edge bead w/2 on its outer side, so a wall t thick holds t - (w - s) of bead width and n beads
  fill w + (n - 1) s. A perimeter on each face laid 2 s whatever the wall: 79 % too much at 6.5 mm
  (6 mm bead, 4.2 mm step-over), with no finding. An island nowhere thicker than w + s/2 (where one
  bead's shortfall equals two beads' excess) is now one bead on its centre line, SLICE_ONE_BEAD_WALL
  (info), and what it leaves at the faces is SLICE_NOT_DEPOSITED. The worst error is a third either
  way. Centre-line beads run on the centre line (rings: the middle of the core; strips: half way
  between the core's sides, straight on to its ends); a strip's thickness counts its two ends
  ((P - sqrt(P² - 16 A)) / 4, not 2A/P).
- **Seams** (2026-11-10): a loop starts where the ray from the island's centre, 37 deg further round
  each layer, crosses it (where the ray misses, the same share of the way round the loop). Before:
  the loop's nearest point to a seam outside the part, a vertex for most directions (half of all
  loops on a box started at a corner, each corner 5-7 times in 40 layers).
- **Lead/lag direction** (2026-11-10): the travel direction at a point is half way between the move
  that arrives and the one that leaves (the tangent on a curve), since the controller turns the
  torch evenly along each move to the axis written at its end.
- **Layers without beads** (2026-11-10): SLICE_EMPTY_LAYER (warning) where a layer has none under
  layers that have some.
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
- **Meshes with holes** (2026-11-10): where the mesh is open the cut is an open outline. Each open end
  is joined straight to the nearest open start (its own closes the loop; the pieces of one outline cut
  by several holes join back in order), with SLICE_OPEN_SECTION (warning) giving the widest gap.
  Before, an open outline was left out, usually with the whole layer (the Stanford bunny: 20 of 75).
- **Suggest orientation** ranks a candidate whose first layer is under 0.25 w² (no bead fits: a part
  standing on a tip) below every candidate that can start (2026-11-10).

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
  end. The check itself follows one configuration branch along a run of LINs, starting from
  the one nearest `[robot] home_joints` (or 0,-90,90,0,45,0): a KUKA LIN cannot change
  configuration, and a point only another branch can reach is a `config_change` error. Since
  2026-11-10 the posture planning (below) chooses the branch per chain of moves and joins chains
  with PTP regrips, so a program is no longer held to one branch. A4/A6 (and A1/A2) are unwrapped along the path within their limits.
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
  with an error (`ROBOT_AS_BUILT_INCOMPLETE`) after collisions on 10 moves (no time limit).
- The whole robot check refuses paths needing more than 2,000,000 samples (10 km of path):
  `ROBOT_PATH_TOO_LONG`, an error. Points are spaced 2 mm
  (TCP 1 mm), and half that spacing is added to the clearance so no contact is missed.
  `[process]` unknown: "as-built collision: NOT CHECKED".
- Known gaps, listed in every report: guarding walls not modelled; fixtures, clamps and
  the substrate are not modelled (the part only through the as-built check).
- Errors block export (`stage_failed: "robot"`) only when `[robot]` is mock or verified.
  With `[robot]` unknown the check reports NOT CHECKED and blocks nothing. The postures the
  planning chose go into the KRL as joint targets (the first point, and every regrip) when
  `[speeds] regrip_axis_percent` is set; no S/T is written.

## KRL choices (v1)

- All path motion is `LIN` with full `{X,Y,Z,A,B,C}` in BASE. No Cartesian `PTP`, so no
  S/T bits are needed or invented. The PTPs are `PTP $AXIS_ACT` for the BCO run and joint moves
  with explicit axis values (below, and regrips).
- **The first point's posture (2026-11-10).** After the BCO line the program does
  `BAS(#VEL_PTP,n)` / `PTP {A1 ..,A6 ..}` to the joints the robot check found at the first point
  (`Plan.start_joints`), then the first `LIN` to the same point. A LIN from an unknown pose keeps
  whatever configuration and wrist turns the arm has; the check followed the path from one
  posture, and this makes the robot start in it. The way from the current pose to that posture is
  still not planned or checked (export blocker). Without `[speeds] regrip_axis_percent`, or without
  a robot check, the joint move is left out and a comment says so.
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
- **Spline beads (2026-11-10, opt-in).** With `[krl] bead_motion = "spline"` each bead is one CP spline
  block: `SPLINE WITH $VEL.CP=..`, its welding moves as `SLIN` segments (a speed change as
  `WITH $VEL.CP=` on the segment), the arc flag switched by `TRIGGER WHEN PATH=0 ONSTART` before the
  first segment and `TRIGGER WHEN PATH=0` before the last, `ENDSPLINE`. The segments are the same
  straight pieces the robot check followed, so the check still holds; the block is planned as one
  motion instead of stopping at every point. `SPL` segments (a curve through the points) are not
  written: the path between points would no longer be the one checked. A bead with two points at one
  place (the torch turning on the spot) keeps its LINs. Default is `"lin"`: the syntax and the
  trigger timing are from memory of the KSS 8.x manuals and must be confirmed in the simulator
  (docs/QUESTIONS.md section 7).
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
  Every part starts with its own `HALT`, `$BASE`, `$TOOL`, `$IPO_MODE` (and `$ORI_TYPE`): selected
  alone on the smartPAD it stops first and never runs with whatever tool and base were last
  active. Run from the main module this means one Start press per part (mock output only; the
  production form of this guard is open, QUESTIONS.md section 7).

## Robot-specific points to double-check (KRL expert / KUKA docs / controller)

1. `TRIGGER WHEN DISTANCE=… DO <dat BOOL>=TRUE` compiles on our KSS version with a module
   `.dat` variable (some trigger restrictions apply to variables).
2. `PTP $AXIS_ACT` as the BCO move, and `BAS(#INITMOV,0)` from the standard template, both
   exist and behave as expected on our KSS. The joint move to the first point's posture comes
   right after it: confirm it runs at the `BAS(#VEL_PTP,n)` speed (QUESTIONS.md section 7).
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

## Posture planning: the turn about the wire, the configuration, regrips (2026-11-10, `planner.py`)

A move whose G-code gives a tool axis without `TR` leaves the rotation of the torch about the wire
free. With a usable `[robot]`, `planner.plan_and_check` (called by the analysis and the export) chooses
it, together with the arm configuration and the turns of A4/A6. It replaced `poses.py` (one
configuration per program, up to 16 plan / check / ban "repair rounds").

- **Chains.** The path is cut into chains: a bead (or beads that touch) with the travel moves that
  lead to it and away from it. Chains meet inside the travel between two beads, at the end of its
  highest move. Inside a chain every move is a LIN, so the configuration is fixed and the joints are
  followed continuously. Each chain is searched on its own, in every configuration that covers the
  most of its moves; the one the chain before ended in is tried first and kept when nothing is wrong.
- **Regrips** (`plan.Regrip`). Where a chain starts in another posture than the one before ended in
  (another configuration, or A4/A6 a whole turn away), the travel move at the junction carries a
  regrip: lift straight up the work Z, a joint move (PTP) to the new posture, lower. The lowest lift of
  0 / 25 / 50 / 100 / 200 / 400 mm (inside `[limits]`) whose whole motion passes is used; the joint
  move is sampled so that no point of the arm moves more than 10 mm between samples (joint step x
  lever), each sample against the joint limits, the `[cell]` and the part as built. None passes:
  `ROBOT_REGRIP_INFEASIBLE`. This is what unwinds a wrist that has wound up over leaning loops, and
  what gives a bead the other wrist configuration when it needs it.
- **Home moves** (`plan.HomeMove`, `robot.home_moves`; `[krl] home_at_start` / `home_at_end`, off by
  default). After the check: from `[home]` to the first point and from the last point to `[home]`,
  as a regrip's lift and joint move (same sampling, same tests; nothing built before the program,
  all of it after), but never without a lift: the lowest of 25 .. 400 mm that passes. Written in
  the main module only. A way that does not pass, or has no `[home]` axes or no
  `[speeds] regrip_axis_percent`, is the warning `ROBOT_HOME` and is not written.
- **States**: 24 turns (15 deg, the grid starts at the configured turn) per free move, each in every
  A1/A2/A4/A6 representation (+-360) inside the joint limits; a move with `TR` or the constant
  `[orientation]` has one turn.
- **One motion model** (`robot.RobotScene`): a move between two postures is followed at the points the
  robot check samples (`robot.lin_sample_count`: every 5 mm and every 5 deg of torch turn, or less
  where the torch needs it: at most 2 (r + margin) / L for each torch capsule, `robot.ori_sample_deg`), with the
  orientation turned the shortest way and the joints followed from the start posture: reachable, off
  the wrist singularity, no joint step over 90 deg, inside the limits, no `[cell]` or as-built collision,
  and arriving at the planned posture, not a whole turn away. The search first takes two postures as
  joinable when their joints are within 180 deg, then follows the pairs it chose; where one fails, every
  pair of that move is followed and the chain is searched again (at most 40 times). As-built tests are
  lazy the same way. So the returned path has been followed move by move, and the robot check after it
  is a second opinion, not a repair step. A move the check fails although the search followed it is
  reported as `ROBOT_PLAN_MISMATCH` (a fault in Soo; `optimiser.check_disagrees_moves` must be 0).
- **An order, not weights**: a posture or pair that fails a hard limit, then a torch turn over 35 deg
  between two welding moves of a bead, then a regrip, then the cost (|A5| under 30 deg, joints within
  10 deg of a limit, joint motion, leaving the configured turn; the first posture of the program also
  its distance from the reference posture). Compared lexicographically, so a colliding posture can
  never be traded against a weld turn.
- **No move turns the flange more than 175 deg**: at 180 deg both ways round are equally short and
  which one the controller takes is not defined.
- **Nothing is dropped or bent.** A move for which nothing passes is `ROBOT_POSE_INFEASIBLE` at its
  line; its least bad posture is still planned, so the check shows what goes wrong. A torch turn over
  35 deg inside a bead with no alternative is a `ROBOT_WELD_TURN` warning.
- **Programs with every pose given** (all NX output today) are first checked as before: one
  configuration from the reference posture, LINs only. Only when that fails on a joint limit or a
  configuration change is the posture planned (configuration per chain, regrips), and kept if the
  check then fails less.
- **KRL**: a regrip is written after its travel LIN as `LIN` (lift), `BAS(#VEL_PTP,n)`,
  `PTP {A1 ..,A6 ..}`, `LIN` (lower), with n = `[speeds] regrip_axis_percent` (without it a program
  that needs a regrip is an error, `ROBOT_REGRIP_SPEED`). Joint targets need no S/T, but they come
  from the `[robot]` model: its axis signs and zero positions (items 12-13 above) now decide where the
  arm goes, not only what the report says. Check them in the simulator before any regrip runs.
- **Measured** (mock cell, the G-code of the 2026-10-25 baseline, three runs side by side): all 23
  corpus and reference parts 0 robot errors in one pass; the upright vase 98 s (302-441 s before).
  The current baseline (2026-11-10, `tools/corpus/baseline/`, re-sliced with the tilt ramp) is 25
  runs with 0 robot errors; the upright vase takes 155 s there.
- **Not done yet**: a regrip that also changes the tool's orientation (today the posture changes at
  one pose, and the turn to the next bead's orientation is a LIN); the cone around the requested axis;
  searching chains in parallel processes.
- The robot check's as-built test no longer stops after 10 s: the same program gives the same result
  on any computer. It still stops once collisions are found on 10 moves.

Robot check change that came with it: the torch's **nozzle ends flat**. The torch capsule end near
the TCP (or where the TCP exclusion cuts it) stops one radius short and is checked as a ring of 16
chords at the capsule radius (the rim). A rounded capsule end bulged 13 mm towards the work, which
put the vertical torch right at the as-built clearance and every tilted torch inside it.

## The Rust kernel (2026-11-30, `rust/arc3d_kernel`, `kernel.py`)

Posture planning spends its time in a few numeric loops, and those run in Rust when the extension
module `arc3d_kernel` is installed. Python keeps all the orchestration and stays the reference
implementation: nothing else of Soo is in Rust, and Soo runs without the kernel.

- **Why these loops** (cProfile of the numpy code, `tools/corpus/time_gcode.py --profile`,
  2026-11-30). The vase lying on its side, 490 s: 393 s (80 %) in `RobotScene.collide`, the test of
  a posture against the `[cell]` and the part as built, of which 312 s in the bead distance queries
  (`BeadGrid.nearest_hits`); 16 s in the lines of `_solve` itself, mostly its dynamic programme. The
  Benchy, 20 s: `collide` 9.6 s (the torch's capsules 3.3 s, the cell boxes 3.2 s, the beads 2.8 s),
  `_solve`'s own lines 1.9 s. None of that time is in scipy or shapely: it is numpy arithmetic,
  which Rust does without the temporary arrays and without a Python call per step.
- **What is in Rust.** (1) `RobotScene.collide` and `built_hits`, posture by posture: forward
  kinematics, the links and the torch as capsules (the nozzle's rim included), the box test
  (`segment_box_within`), the points along each link and their nearest bead (`band_points`,
  `BeadGrid.nearest_hits`, the coarse first look). The bead grids are still built by `BeadGrid`
  in Python, once per reach, and handed over. (2) The dynamic programme of `_Planner._solve`
  (`kernel.chain_dp`); the torch turn between candidates, which needs an arc cosine, is still
  computed by numpy and passed in.
- **The check never uses it.** The robot check after planning (`check_path`, the regrips it follows
  again) and the moves to HOME (`home_moves`) build their scenes with `use_kernel=False`: whatever
  the kernel decided in the search is tested again by the numpy reference (6 to 20 ms per program,
  `tools/corpus/measure_kernel_review.py`). A test asks for the kernel from inside both and fails
  if either does.
- **Optional, and never a stale build.** `kernel.py` imports `arc3d_kernel`; without it
  (`pip install -e .` needs no Rust), with another `API_VERSION`, built from other source than the
  checkout's `rust/arc3d_kernel` holds, or with `ARC3D_NO_KERNEL=1` in the environment,
  `kernel.ACTIVE` is false and `robot.py` / `planner.py` run as they always did; `kernel.REASON`
  says why. For the source, `build.rs` compiles a SHA-256 of the kernel's source files into the
  module (`SOURCE_HASH`, line ends normalised) and `kernel.source_hash` hashes the checkout the same
  way. `Soo.exe` has no source tree, so `packaging/arc3d.spec` makes that comparison when it builds
  the app and refuses a stale or wrong-version kernel. The kernel takes every constant from
  `robot.py` and `planner.py` (sample spacing, tip exclusions, the order of what is worse), so there
  is one place to change them.
- **Failure.** Non-finite input (NaN, infinity) is refused with `ValueError`, never read as "no
  collision". A panic in Rust arrives as pyo3's `PanicException`, a `BaseException` that the
  analysis's `except Exception` would let through; `kernel.py` turns it into `KernelError` (an
  ordinary error, reported as INTERNAL). The posture test goes in batches of 2048 postures with a
  cancel check between them, so a cancelled planning stops within one batch (9 ms at the 99th
  percentile on the vase lying on its side, 1.2 s for the batch that first builds a bead grid).
- **Which one planned** a program is in its robot view (`implementation`) and in the report:
  `- Posture search: rust kernel (numpy reference for the robot check); arc3d_kernel API 2, source
  <hash>`, or `numpy (Rust kernel not used: <why>)`, or `not run` for a program with every pose
  given.
- **The same results.** Three statements, each held by `tests/test_kernel.py`:
  1. Given the same numbers, the box test, the bead queries and the dynamic programme return the
     same bits as numpy: they use only + - * / and square roots, written in numpy's order (a sum of
     three terms is ((x + y) + z)), and Rust does not fuse a multiply and an add or reorder a sum.
     The tests feed the kernel the reference's own capsules and compare with `==`, and give the
     dynamic programme 850 random chains besides the planner's own: one column, one state, many
     equal costs (so the tie-breaking decides), followed-pair tables on any column, every state
     or pair refused.
  2. The forward kinematics and the capsule ends differ from numpy's by rounding: 7e-13 mm at most
     over 1.06 million capsule ends up to 1.5 m from ROBROOT (three steps of a double there); the
     test's bound is 1e-9 mm. They cannot be the same bits, and numpy's are not the same on every
     computer either: numpy multiplies matrices in OpenBLAS, which picks its routine by the CPU it
     runs on (measured here: numpy's 3x3 products differ from the plain left-to-right sum in a
     quarter to a third of their entries, by rounding). The kernel has one order, no fused
     multiply-add, no `target-cpu`, and its own sine and cosine (the `libm` crate, not the C
     library's), so its result does not depend on the computer.
  3. Such a difference could change a decision only where a link is within 1e-12 mm of its
     clearance. On whole programs nothing changes: every example and three layers of the vase in
     the tests, and all 25 corpus runs (`tools/corpus/compare_kernel.py`), give the same
     ProgramView and the same KRL preview to the byte (the time in the KRL header aside); in the
     tests every chain's solution also has the same cost and joints to the bit.
- **Measured** (2026-11-30, this development computer, the sliced G-code of the 2026-11-10 baseline,
  one program at a time, numpy and kernel back to back, analysis time of `analysis.analyze`):

  | part | moves | chains | numpy s | kernel s | faster |
  |---|---:|---:|---:|---:|---:|
  | armadillo | 12150 | 387 | 13.4 | 5.2 | 2.6x |
  | benchy | 6280 | 335 | 13.1 | 3.9 | 3.3x |
  | cone_in_45 | 2838 | 118 | 3.2 | 1.4 | 2.3x |
  | cone_out_30 | 3993 | 40 | 3.7 | 1.4 | 2.6x |
  | cone_out_45 | 3208 | 163 | 4.6 | 2.0 | 2.3x |
  | cone_out_60 | 4215 | 188 | 5.7 | 2.2 | 2.6x |
  | leaning_tube_30 | 3371 | 50 | 2.9 | 1.4 | 2.1x |
  | mushroom | 3420 | 110 | 3.0 | 1.1 | 2.7x |
  | rocker-arm | 5575 | 229 | 9.8 | 2.9 | 3.4x |
  | sphere_100 | 5729 | 145 | 6.7 | 2.9 | 2.3x |
  | spot | 8262 | 356 | 10.9 | 4.2 | 2.6x |
  | stanford-bunny | 14451 | 456 | 18.3 | 7.3 | 2.5x |
  | teapot | 3935 | 149 | 5.0 | 2.2 | 2.3x |
  | torus_flat | 5750 | 219 | 7.6 | 2.9 | 2.7x |
  | vase | 79727 | 617 | 115.0 | 43.3 | 2.7x |
  | vase_lying | 55688 | 3078 | 413.1 | 69.5 | 5.9x |
  | the 16 planned programs | | | 636.0 | 153.8 | 4.1x |
  | the 9 with every pose given | | | 6.2 | 5.8 | 1.1x |

  Programs with every pose given (no chains) only run the robot check, which is not in Rust, and
  take the same time. The computer was doing other work at the time (other sessions, about three
  of its 16 logical cores busy), and the same program took up to 1.5 times longer in one run than
  in another, so each pair above was run back to back and the ratio is what to read. Over three
  runs of the corpus the vase lying on its side was 5.9 to 8.7 times faster, the upright vase 2.7
  to 3.5, the other planned programs 2.1 to 3.6.

  Rerun on 2026-12-01 after the review fixes (the check's regrips and HOME in numpy, the
  batches, the source hash; `tools/corpus/kernel_2026-12-01/`): all 25 again the same ProgramView
  and KRL to the byte, 0 robot errors, 0 moves where the check disagrees with the search. The vase
  lying on its side 465 s -> 52 s (9.0x), the upright vase 94 s -> 34 s, all 25 684 s -> 138 s
  (5.0x); the other planned programs 2.2 to 3.5 times faster.
- **Build.** `pip install ./rust/arc3d_kernel` (maturin builds an `abi3` wheel for Python 3.11
  and later; needs Rust), or `maturin develop --release` in `rust/arc3d_kernel` while working on
  it. `scripts/build_app.ps1` builds it when `cargo` is on the PATH and then requires it in
  `Soo.exe` (`SOO_REQUIRE_KERNEL=1`, checked by `packaging/arc3d.spec`, which also checks its API
  version and source hash); without `cargo` it warns and builds the app without. CI runs the tests
  without the kernel, builds it, runs them again.
### What is left, measured with the kernel on (2026-11-30)

So that the next port follows from a measurement. Tools, all in `tools/corpus/`:
`time_gcode.py --profile` (cProfile of `analysis.analyze`), `profile_shares.py` (the table below),
`profile_tree.py` (the same as a call tree), `time_part.py` (a part from STEP / STL, stage by
stage), `profile_slice.py` (the slicer). The profiler slows Python calls, so pieces made of many
small calls look somewhat larger than they are: read the shares as a ranking.

**The analysis of a sliced program, by piece of work** (share of `analysis.analyze`; every piece is
disjoint, time is counted where it is called from):

  | piece | vase_lying | vase | stanford-bunny | benchy | cone_out_45 |
  |---|---:|---:|---:|---:|---:|
  | seconds under the profiler | 93.9 | 64.0 | 14.3 | 7.7 | 4.6 |
  | **posture search** (`planner._solve`) | | | | | |
  | posture test in Rust (`Scene.collide`) | 22.7 % | 6.4 % | 4.8 % | 9.2 % | 4.7 % |
  | bead grids for it, built in Python (`BeadGrid`) | 4.6 % | 2.8 % | 1.3 % | 0.5 % | 0.5 % |
  | following moves: IK + unwrapping (`robot.follow`) | 6.9 % | 2.9 % | 3.9 % | 9.0 % | 5.7 % |
  | LIN sample points (`lin_points`, `lin_sample_count`) | 3.5 % | 1.7 % | 1.7 % | 5.0 % | 2.7 % |
  | IK of the candidates (`robot.inverse`) | 2.5 % | 2.6 % | 3.3 % | 2.8 % | 2.9 % |
  | torch turn between candidates (`turn_between`) | 2.4 % | 4.0 % | 3.7 % | 2.8 % | 2.8 % |
  | dynamic programme in Rust (`chain_dp`) | 2.3 % | 3.8 % | 3.6 % | 2.9 % | 2.6 % |
  | Python side of the kernel calls (`kernel.py`) | 1.2 % | 0.8 % | 1.1 % | 1.3 % | 1.3 % |
  | the rest of `_solve` (states, costs, bookkeeping) | 8.0 % | 7.1 % | 8.9 % | 9.3 % | 8.8 % |
  | **around the search** | | | | | |
  | candidates: torch frames for 24 turns (`_candidates`) | 9.0 % | 15.7 % | 15.9 % | 10.5 % | 10.7 % |
  | which configurations cover a chain (`_coverage`) | 4.2 % | 4.0 % | 5.3 % | 4.8 % | 4.9 % |
  | chains, regrips, report (`run`, `_report`) | 2.2 % | 3.7 % | 3.2 % | 2.4 % | 2.5 % |
  | **robot check after planning** (`check_path`) | | | | | |
  | as-built test (numpy) | 8.4 % | 11.7 % | 7.7 % | 6.9 % | 7.5 % |
  | cell test (numpy) | 2.3 % | 3.0 % | 2.2 % | 1.9 % | 2.3 % |
  | IK and FK along the path | 3.8 % | 1.8 % | 3.4 % | 4.4 % | 4.1 % |
  | sampling the path | 2.4 % | 2.6 % | 2.3 % | 1.9 % | 4.0 % |
  | its view (samples, issues) | 0.8 % | 2.3 % | 7.7 % | 11.4 % | 13.0 % |
  | joint limits, speeds, the rest | 0.2 % | 0.4 % | 0.3 % | 0.3 % | 0.4 % |
  | **outside the planner** | | | | | |
  | reading the G-code into a toolpath | 4.5 % | 10.0 % | 8.8 % | 5.0 % | 7.0 % |
  | planning the moves (`plan.plan`) | 5.3 % | 5.9 % | 5.0 % | 3.1 % | 6.4 % |
  | writing the KRL preview | 1.2 % | 3.2 % | 2.9 % | 2.2 % | 2.2 % |
  | building the ProgramView | 1.6 % | 3.7 % | 3.0 % | 2.4 % | 2.9 % |

- The two Rust pieces are now 7 to 25 % of the analysis; the Python side of calling them (array
  conversion, the collision texts) is about 1 %: the calls are not what costs.
- No single piece holds a quarter of an ordinary part any more. The time is in a dozen pieces of
  2 to 16 % each, all numpy or plain Python.

**A part opened from STEP / STL, end to end** (kernel on, one part at a time, wall-clock seconds):

  | part | moves | read | orientation | slice | G-code to toolpath | plan | posture planning + check | KRL | view | total s |
  |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
  | cone_out_45 | 3208 | 0.0 s (0 %) | 1.3 s (14 %) | 2.5 s (29 %) | 0.2 s (3 %) | 0.2 s (2 %) | 4.4 s (50 %) | 0.1 s (1 %) | 0.1 s (1 %) | 8.7 |
  | benchy | 6280 | 5.7 s (35 %) | 1.2 s (8 %) | 2.4 s (15 %) | 0.2 s (1 %) | 0.1 s (1 %) | 6.5 s (40 %) | 0.1 s (1 %) | 0.1 s (1 %) | 16.5 |
  | stanford-bunny | 14451 | 0.5 s (3 %) | 2.4 s (13 %) | 4.2 s (24 %) | 0.5 s (3 %) | 0.3 s (2 %) | 9.6 s (53 %) | 0.2 s (1 %) | 0.3 s (2 %) | 18.0 |
  | vase (+Y up) | 79727 | 10.9 s (11 %) | 7.8 s (8 %) | 21.2 s (22 %) | 3.0 s (3 %) | 1.6 s (2 %) | 48.3 s (51 %) | 1.2 s (1 %) | 1.6 s (2 %) | 95.6 |
  | vase (+Z up) | 55688 | 11.2 s (8 %) | 7.8 s (6 %) | 30.1 s (22 %) | 2.8 s (2 %) | 2.2 s (2 %) | 79.2 s (58 %) | 0.9 s (1 %) | 1.4 s (1 %) | 135.6 |

- Posture planning with its check is 40 to 58 % of opening a part; reading, orientation and slicing
  together 36 to 58 %; G-code to toolpath, plan, KRL and view together 4 to 8 %.
- Reading a STEP file is OpenCASCADE (cascadio, C++) in a child process; Suggest orientation on a
  large part runs in child processes (84 % of its time on the vase is waiting for them).
- Slicing (`slicer.run`, own time by where the code lives, the vase lying / the bunny): Soo's own
  functions 61 / 65 %, numpy 22 / 17 %, shapely (GEOS) 13 / 13 %. Of Soo's own, `_offset` and
  `_bool` are calls into Clipper (C++; pyclipper is not seen by the profiler, so its time shows as
  theirs): 15 / 23 % of slicing. What is Soo's own arithmetic is spread: `_simplify_keep` 12 %,
  `_nearest_on` 7 % (the vase lying), `_resample` 5 %, `_most_tilted` 3 %, `_orient_layer` 3 %.

**What a further port could give at most** (the piece's share today: with the piece costing
nothing the analysis gets that much shorter; ranges over the five parts above):

| piece | share of the analysis | at most | what it takes |
|---|---:|---:|---|
| The robot check's as-built and cell tests through the kernel | 9 to 15 % | 1.10 to 1.17x | The Rust code exists (`built_hit`, `cell_hit`). The check stops early after collisions on 10 moves and also tests the wire tip on travel moves: two more entries, bit-for-bit as now. Smallest work for its share. |
| Candidates: torch frames for 24 turns of every move (`_candidates`) | 9 to 16 % | 1.10 to 1.19x | Mostly a Python loop over the moves with one `default_turn` per move. Vectorising it in numpy may be enough; try that before Rust. |
| Following moves, LIN sample points, inverse kinematics (`follow`, `lin_points`, `inverse` in the search and in `_coverage`) | 11 to 22 % | 1.13 to 1.28x | Portable, but it needs atan2 and acos: the same within rounding, not to the bit, and joint values go into the output (the plan's joints, PTP targets of regrips). The output would have to be shown unchanged at its written precision on the corpus. |
| The rest of `_solve` and the torch turns (`turn_between`) | 10 to 13 % | 1.12 to 1.14x | State tables, costs, bookkeeping of the search. With the row above this is the whole chain search as one Rust call: the largest piece of work, and it moves orchestration out of Python. |
| Threads in the kernel's posture test | 23 % on the vase lying, 5 to 9 % elsewhere | 1.29x / 1.05 to 1.10x | Postures are independent, so the result does not change. Helps the heavy part most; needs the bead grids built before the loop. |
| Bead grids built in Python for the kernel (`BeadGrid`) | 0.5 to 5 % | 1.05x | Small; only with the row above. |
| The check's view (a dict per sample, rounded) | 1 to 13 %, most on small parts | 1.01 to 1.15x | Rust would not shorten it: the cost is making Python objects. Columns instead of dicts would (the binary view data work is where that belongs). |
| G-code to toolpath, plan, KRL, ProgramView | 13 to 23 % together, none over 10 % | 1.01 to 1.11x each | Text and dataclass work: a port means writing the converter's core again in Rust, for a few per cent each. Not worth it. |
| Slicer | 15 to 29 % of opening a part | about 1.15x of opening a part | 28 to 36 % of it is already in C++ (Clipper, GEOS) and about a fifth in numpy; Soo's own arithmetic, some 45 % of slicing, is spread over many functions of 3 to 12 %. Not worth it now. |

The first six rows together are 54 % (the cone) to 75 % (the vase lying) of the analysis. So even
a complete port of the planner and the check's tests leaves the analysis at a quarter to nearly
half of what it is now, and a part opened from STEP at half or more: by then reading and slicing
are the larger half. In order of gain per work: the check's tests through the kernel, `_candidates` in
numpy, threads for the heavy parts; then decide on the search itself.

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
