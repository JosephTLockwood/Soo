# Soo roadmap: what's left

Status as of 2026-11-10. ✅ done · 🔄 in progress · ⬜ to do · ⛔ blocked on the team or cell.

## 0. Rework of 2026-11-10 (branch `rework/beads-transitions`)

An independent review of every subsystem, then:

- ✅ **Posture planning per chain, with regrips** (`planner.py` replaces `poses.py`): each bead with its
  travel is planned in the arm configuration that suits it; between beads the arm may change posture
  with a checked joint move. One motion model for the search and the check; no repair rounds. All 25
  corpus runs 0 robot errors, the vase lying on its side included (39 before). ARCHITECTURE.md,
  "Posture planning".
- ✅ **Spline beads, opt-in** (`[krl] bead_motion = "spline"`): one spline block of SLIN segments per bead.
  Off by default until the syntax and trigger timing are confirmed (QUESTIONS.md section 7).
- ✅ Slicer: a cut through mesh vertices no longer drops the layer; a leaning thin wall tilts the torch
  the right way all round.
- ✅ Robot check: the wire tip next to a bead start may not be inside an earlier bead; no wall-clock
  budget (the same result on any computer); every regrip followed again from the plan's numbers.
- ✅ KRL: an advance-run stop before the mock arc flag resets; reserved module names refused; `$TOOL`
  always in KUKA's flange convention.
- ✅ App: the session view is written as JSON once (3.8 s -> 0.6 s per response at 100,000 moves); export
  reuses the plan the preview showed; the front end's mock back end is gone (about 2,000 lines).
- ⬜ **From the review, still open** (ranked):
  1. ✅ Every part module of a split program stops at its own HALT and sets its own base and tool
     (before: selected alone on the smartPAD, one started moving with whatever was last active).
  2. ✅ The program's first motion is a joint move to the posture the check found at the first point
     (before: a LIN from wherever the arm was, in whatever configuration it had). The way there from
     the current pose is still unplanned: the approach from HOME (section 4) needs HOME and a retract
     height from the team.
  3. (Not open: a regrip's joint targets come from `[robot]`, and production export already needs
     `[robot]` and `[speeds]` verified. Mock output carries them labelled, behind its HALT.)
  4. ✅ A move that turns the torch is sampled finely enough for the torch in use: the step follows
     from each torch capsule's radius, the clearance and its distance from the TCP (at most
     2 (r + margin) / L, never coarser than 5 deg). The mock torch needs no finer step (18 deg
     would do); a long thin torch gets one. The arm's links are covered by their radii (148 mm
     and more against a wrist travel of under 30 mm per sample).
  5. Slicer. ✅ A wall up to a bead and half a step-over thick is one centre-line bead (two perimeter
     beads laid up to 79 % too much, with no finding); the error is now at most a third either way,
     and what one bead leaves bare is reported. ✅ Lead/lag follows the travel direction at each
     point (it was the next move's: across the travel at the end of every side; hidden while it
     is 0). ✅ Loops start on a straight side, every layer at a different place (half started at
     a corner). ⬜ Infill beads still start at one of four points on a constant section (two raster
     directions, two ends): spreading them means another raster rule, a process choice. ⬜ No
     interpass dwell (a process value). ✅ A mesh with holes: the open outlines of a section are
     closed straight across (before: left out, and whole layers with them: the Stanford bunny
     lost 20 of 75 layers, with the layers above welded in the air). ✅ A neck or tip smaller than
     any bead still gets its short bead; a layer without beads under more of the part is a
     warning (SLICE_EMPTY_LAYER). ✅ Suggest orientation ranks a part standing on a tip (a first
     layer no bead fits) below every orientation that can start.
  6. Planner speed. ✅ 24 % less analysis time on ten corpus parts and the vase lying on its side in
     670 s instead of 1490 s (both measured with other jobs on the machine), all with identical
     output: an early-exit cell test, the as-built test per group of segments and behind a coarse
     first look (the beads as a few thousand spheres), the survey of all eight arm configurations
     only where it is needed. Chains cannot simply be searched in parallel: each starts from the
     posture the one before ended in. ✅ The two loops that held the time are in Rust, as an
     optional kernel with the numpy code kept as the reference (`rust/arc3d_kernel`,
     ARCHITECTURE.md, "The Rust kernel"): a posture against the cell and the part as built (80 %
     of the lying vase's time) and the search's dynamic programme. Measured 2026-11-30, one
     program at a time, numpy and kernel back to back on a computer with other work running:
     the vase lying on its side 413 s -> 70 s (5.9x; 8.7x in an earlier run), the upright vase
     115 s -> 43 s, the 16 planned corpus programs 2.1 to 5.9 times faster (636 s -> 154 s in
     all), all 25 with the same ProgramView and KRL to the byte. Soo runs without it (no Rust
     needed to install or test). ✅ Its review (2026-12-01): non-finite input refused, a Rust panic
     an ordinary error, the robot check and the moves to HOME always in numpy, a stale build never
     used (source hash, checked again when Soo.exe is built), the report names the implementation;
     tests for each, 850 random chains for the dynamic programme. Corpus rerun: all 25 the same,
     0 robot errors, 684 s -> 138 s in all (the vase lying 9.0x). ⬜ What is left is a dozen pieces of 2 to 16 % each, measured
     with the kernel on (ARCHITECTURE.md, "What is left"): in order of gain per work, the robot
     check's as-built and cell tests through the kernel (9 to 15 % of the analysis),
     `_candidates` in numpy (9 to 16 %), threads in the posture test (23 % on the lying vase);
     then the search itself (following moves and inverse kinematics, 11 to 22 %, the same only
     within rounding). Not worth porting: G-code reading, plan, KRL and view (a few per cent
     each) and the slicer (much of it already in C++ libraries). With all of the planner in
     Rust a part opened from STEP would still take half as long as now or more.
  7. ✅ The torch turns into an overhang without a step (the slicer ramped to half the tilt and then
     stepped to the full one: most ROBOT_WELD_TURN warnings came from that, not from the planner).
     ✅ Where the open side of a wall changes along a bead the torch passes through vertical (it
     flipped by up to 90 deg between two points). ⬜ The vase lying on its side keeps about 500
     moves with 20 deg and more of axis change (27 over 35 deg), at corners of the path.
     ⬜ A regrip that also changes the
     torch's orientation, so a large turn on a travel hop is a joint move at height instead of a
     swinging LIN.
  8. App. ✅ UI preferences (theme, panel height, open groups, export folder) are kept in the user's
     settings file: Soo.exe has a new port, so a new browser origin with empty storage, every
     launch. ✅ The playback bar wraps at 1280x800 instead of running under the title block.
     ✅ Saving the config no longer stops and restarts a running planning (the same text is the
     same config). ✅ The view's large parts (moves, robot samples, KRL and G-code text, trace:
     45.6 of 45.7 MB on the vase) travel as binary buffers named by content hash and are
     fetched only when they changed (API.md, "Binary view data"): a response is 53 kB of
     JSON there, and one with an unchanged program (a save, a pack change) takes 9-17 ms in
     all, where it took 0.8-1.2 s before (0.6 s to write, the rest to send and parse). `Soo.exe`
     has not been rebuilt with this yet.
- ✅ `Soo.exe` rebuilt from the final code; the end-to-end smoke test and the screenshot script
  (14 screens) pass against the real back end.

## 1. Software I can finish now

- ✅ Converter: G-code → toolpath → KRL, arcs, dwell, layers, program splitting, mock labels, traceability, report
- ✅ Independent safety review; all 10 findings fixed
- ✅ Desktop app (FastAPI + React/three.js), light (Blueprint) / dark (Graphite) themes, Soo branding
- ✅ User guide, API contract, questions list
- ✅ Robot simulation: reach, joint limits, wrist singularity, configuration flips, cell and as-built collisions, animated robot (nominal model from CAD, NOT VERIFIED)
- ✅ Robot UI on the real back end; end-to-end test (`scripts/e2e_smoke.mjs`) passes
- ✅ `Soo.exe` builds and opens as a desktop window
- ⬜ **You**: try the file dialogs and "Show in Explorer" in the desktop window (not testable headless)
- ✅ Pushed to the private GitHub repo `JosephTLockwood/Soo`
- ✅ GitHub Actions: all tests + `Soo.exe` build + smoke test on every push (download the exe from the run's artifacts)
- ✅ **Parts from CAD:** drag a STEP / STL onto the window (or Open…); Soo slices it into planar
  layers (perimeters, zig-zag infill, thin walls as one bead) and the G-code goes through the normal
  pipeline. Add to plate / Replace when parts are loaded. STEP import is bundled in Soo.exe (cascadio).
- ✅ Custom robots, torches and cell as packs (docs/PACKS.md)
- ✅ One bead size: the config's Bead size drives the slicer (layer height = bead height) and the as-built check; step-over is a % of the width
- ⬜ Slicer: show the part model itself (translucent) in the 3D view, and drag parts to place them
- ⬜ Bead preview: draw welds as tubes of the configured bead size, not lines
- ⬜ Smoother beads: optional path approximation inside a bead, so the robot doesn't stop at every corner
  (needs a KUKA check of trigger timing and of `$ORI_TYPE #VAR` in approximation, ARCHITECTURE.md items 16-17)
- ⬜ Simulator hand-off: package the export so it drops straight into iiQWorks.Sim (needs the import format from 5.)
- ✅ STEP slicing repeats exactly: OpenCASCADE meshes with one thread (the same STEP gives the same G-code
  sha256; tested)
- ✅ Libraries instead of custom code (2026-10-24): trimesh + cascadio replace gmsh and the hand-written
  STL reader / mesh repair; Shapely does the tilt's distance queries; scipy the batched rotations;
  tomlkit writes config edits into the file's own text, so its comments survive. The 7 MB vase STEP:
  57 s -> 20 s from drop to G-code
- ⬜ Decide on py-opw-kinematics (MIT, Rust) for the inverse kinematics

## 2. Support-free printing with a tilted torch (2026-10-23)

- ✅ **Suggest orientation** (Parts & slicing): every up axis × turns, scored by unsupported area
- ✅ **Orientation in the IR and the G-code dialect**: `TX TY TZ` tool axis (work frame), optional `TR` turn;
  NX `A/B/C` still refused; files without them unchanged
- ✅ **Overhang-aware tilt in the slicer** within `[deposition]` (max tilt, lead/lag, overhang limit per weld
  position; mock example values), roofs and bridges closed with inward rings, every bead beyond its limit flagged
  at its line; test parts in `examples/parts/` (ramps 30/45/60°, hollow 60 mm cube)
- ✅ **Pose optimisation**: the turn about the wire chosen per move by dynamic programming (|A5|, joint limits,
  flips, joint speed, cell and as-built collisions, with the robot check's own code), trade-offs reported,
  moves with no passing pose are errors at their lines
- ✅ **KRL** with A/B/C per point and an explicit `$ORI_TYPE=#VAR`; golden file and KRL checker cover it
- ✅ **Viewer**: torch-axis ticks, overhang heat map, joint readout along the path
- What the test parts show with the **mock** limits (max tilt 45°, horizontal limit 50°, nozzle 13 mm radius
  ending 17 mm above the wire tip), as of 2026-10-24:

  | Part | Slicer | Robot check |
  |---|---|---|
  | Ramp 30° / 45° | tilted, within limits | passes |
  | Ramp 60° | every bead flagged: beyond the horizontal limit even at 45° tilt | passes (the arm can do it; gravity is the problem) |
  | Hollow tube; hollow cones 30° out / 30° in | cones tilted 31° all round | passes |
  | Hollow cone 40° out | tilted 41° all round | at the table centre the forearm tube meets the table on 2 moves (the side nearest the robot, torch leaning back towards it); 200 mm towards -Y it passes |
  | Hollow cube 60 mm | walls vertical; roof rings flagged (70–90°) | passes (roof beads still flagged by the slicer) |
  | Benchy | 91 beads tilted, 30 flagged (hull flare, bow, cabin roof) | passes: 0 errors, about 47 s |
  | LSSU anchor | unchanged (no overhang) | unchanged, passes |

  What changed on 2026-10-24: (1) closed loops alternate direction when the torch tilts (laps all one way
  wound A6 up a turn per loop: every round part with a tilted torch failed within a few layers); (2) the
  forearm is two capsules that hold the CAD's forearm solids, not one 275 mm capsule about twice the tube;
  (3) mock `clearance_mm` 2 -> 1 (a nozzle passing a few mm from the last bead is normal welding);
  (4) the pose search gets 8 repair rounds instead of 3 (the Benchy needs about 5).
  What changed on 2026-10-25 (each measured on a test corpus: 15 generated shapes aimed at known failure
  mechanisms, 6 open test models (Stanford bunny, armadillo, teapot, Spot, fandisk, rocker arm), the anchor,
  Benchy and the vase upright and lying; mock cell, Suggest orientation's choice):
  (1) the upright vase's last 2 errors (forearm vs table at layer 2) came from the two-level search's window,
  not from a missing pose: a failed stretch now searches every turn (2 -> 0; no tilt limit or starter layers
  needed); (2) repair passes reuse the last pass where nothing changed, same path (vase 386 s -> 302 s);
  (3) 16 repair rounds (corpus 11 -> 5 errors); (4) bodies that touch in one STL are sliced as their union
  (a bridge was not sliced at all); (5) a feature narrower than the bead gets one short bead (6 mm pillars
  were dropped); (6) only tilted loops alternate direction (lying cone 3 -> 0, torus 1 -> 0).
  Result: the anchor, Benchy, the upright vase and 20 of the 21 corpus parts plan with 0 robot errors; the
  Stanford bunny has 1. The vase lying on its side does not (39 errors: 45° lean at table level over long
  stretches, and A6 winding across many leaning loops); Suggest orientation stands it up.
- ✅ **Orientation hint before the robot planning** (2026-10-25): a dropped part is imported with
  `analyse=later` (path drawn, robot planning pending), the hint is asked, then
  `POST /api/program/analyse` plans the robot. Any edit (Apply, a setting, the config) stops a running
  planning as it starts, at its next progress report or collision-test chunk (longest gap on the lying
  vase: 7.6 s, was 29 s), and is not held up by it. Suggest orientation also got faster: Douglas-Peucker
  over all intervals of a level at once (same G-code on all 25 parts) and the six up axes in worker
  processes above 80M face-layers (vase 22.7 s -> 4.7 s). Soo.exe, vase dropped Y-up: hint 26 s after the
  drop (was 1,108 s); Apply -> done 327 s.
- ✅ **Stanford bunny 1 -> 0 errors** (2026-10-25): edges graded (a joint jump is worse than a too-large weld
  turn) and the chosen edges followed at every robot-check sample (ARCHITECTURE.md, pose optimisation).
  The whole corpus, the anchor, Benchy and the upright vase plan with 0 errors; only the lying vase fails (39).
- ✅ **Research: how others plan the turn about the tool axis** (2026-10-25, docs/RESEARCH_POSE_PLANNING.md):
  Soo's graph search is the standard method (Descartes, Zhang et al. RA-L 2021, Malhan et al. T-ASE 2023);
  north star Zhang 2021 (BSD code): orientation cone only at failing waypoints, swept-volume edges.
- ✅ **Arm configuration change at travel moves** (done 2026-11-10 as regrips, section 0: a lift, a PTP
  and a lower between beads; the lying vase now plans with 0 errors. The rest of this item is the note as
  it stood before; measured 2026-10-25: PTP unwinding at every
  travel move removes the lying vase's A6 errors but needs a higher travel lift: 39 -> 44 errors as is): one configuration (S/T) per program today, as a
  LIN cannot change it. A PTP at a travel move could switch the wrist where a part needs it (the lying 45°
  cone held A4 near its limit). Changes the KRL output.
- ⬜ **Pose search: turning far on a short hop.** Between layers the search may turn the bent torch ~165°
  about the wire during a 20 mm travel hop, which swings the forearm; a midpoint cell test alone made other
  parts worse. Needs a rule that keeps hops near the part from turning far, or tests along the whole hop.

- ⬜ **Cone around the requested axis** (the optional part of the pose search): let the arm use a few degrees
  less tilt where the full tilt collides. Needs an allowed axis deviation from the weld procedure first, and the
  slicer's overhang check must then use the tilt actually welded.
- ✅ **Report noise after a move with no workable pose** (2026-10-23): such a move is reported even when only the
  step into it fails (no pair of turns joins it to the move before), and the joint-limit errors that only follow
  from it say "follows from L…" (still errors; the check is not re-anchored). A torch turn over 35° inside a bead
  with no alternative is a ROBOT_WELD_TURN warning, not an error
- ✅ **Joint-speed warnings** say they are a `$VEL.CP` estimate that ignores `$VEL.ORI1/2`; moves that mostly turn the
  torch are not estimated (one info lists them). No `$VEL.ORI` value is assumed
- ✅ Pose search about twice as fast (Benchy about 80 s -> 40 s on this machine): the as-built test runs lazily on
  the poses the search picks, with the same result; edge tests are kept between rounds
- ⬜ **Step 7, to decide together (not started):** non-planar or multi-direction slicing, e.g. the hull first,
  then a different build direction for the cabin. It changes what "a layer" is for the IR, the module split and
  the as-built model, and it depends on the positioner question below.
- ⛔ **Positioner?** A 2-axis tilt/rotate positioner keeps the melt pool flat by moving the part: the better
  answer for the 60° ramp and the roofs. It changes the design (external axes in the KRL, coordinated motion
  on the controller), so decide before building more torch-only tricks.
- ⛔ From the weld procedure: allowed torch tilt, lead/lag, steepest overhang per weld position, axis tolerance
- ⛔ Controller: what smoothed LIN with changing orientation needs on KSS 8.7 (options, `$ORI_TYPE` behaviour)
- ⛔ Real nozzle diameter and contact-tip-to-work distance (the nozzle rim decides most remaining failures)
- ⛔ Controller: `$VEL.ORI1/ORI2` as `BAS(#INITMOV)` sets them on our KSS (orientation speed; the cycle time and
  joint-speed estimates ignore it until it is known)

## 3. Needs a decision or data from the team (see QUESTIONS.md)

- ⛔ **A real NX sample file** and the agreed deposition marker convention. The parser is final only after this.
- ⛔ NX post's `G4 P` units (seconds or ms)
- ⛔ Controller OS: **KSS 8.x or iiQKA.OS2**, plus installed options (ArcTech? fieldbus?)
- ⛔ **KUKA ↔ Fronius interface**: ArcTech or plain I/O, signal map, job mode and job numbers. Unlocks the production weld on/off output.
- ⛔ Measured **TCP**, calibrated **BASE**, **tool load**, **HOME** position
- ⛔ Robot kinematics and joint limits confirmed (iiQWorks.Sim or the KUKA datasheet) vs the CAD-measured values
- ⛔ Weld parameters: wire, speeds, bead width and height (now the one bead the slicer and the as-built check
  both use: config Bead size), interpass time
- ⛔ Safety owner and sign-off procedure for first powered runs

## 4. Software that follows those answers

- ⬜ Production weld output (ArcTech inline forms or I/O with "arc established" wait and timeout)
- ⬜ Planned approach from HOME to the first point and back
- ⬜ Use controller TOOL/BASE/LOAD numbers instead of inline frames
- ⬜ Replace the mock config with the verified real-cell config, then lift the production block item by item

## 5. Validation on the real cell (team-led)

1. Simulator: load Soo's KRL into iiQWorks.Sim (ideally its Virtual Robot Controller) and run it, including a
   tilted program (the 45° ramp) to confirm the `$ORI_TYPE #VAR` orientation path
2. Robot in T1 (reduced speed), **arc disabled**: dry run of a small part
3. Arc on: a single bead on scrap plate; then a tilted bead at the procedure's angles
4. A small multi-layer test part; compare with the model
5. Sign-off, then production use
