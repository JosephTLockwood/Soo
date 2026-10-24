# Soo roadmap: what's left

Status as of 2026-10-23. ✅ done · 🔄 in progress · ⬜ to do · ⛔ blocked on the team or cell.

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
  pipeline. Add to plate / Replace when parts are loaded. STEP import is bundled in Soo.exe (gmsh).
- ✅ Custom robots, torches and cell as packs (docs/PACKS.md)
- ✅ One bead size: the config's Bead size drives the slicer (layer height = bead height) and the as-built check; step-over is a % of the width
- ⬜ Slicer: show the part model itself (translucent) in the 3D view, and drag parts to place them
- ⬜ Bead preview: draw welds as tubes of the configured bead size, not lines
- ⬜ Smoother beads: optional path approximation inside a bead, so the robot doesn't stop at every corner
  (needs a KUKA check of trigger timing and of `$ORI_TYPE #VAR` in approximation, ARCHITECTURE.md items 16-17)
- ⬜ Simulator hand-off: package the export so it drops straight into iiQWorks.Sim (needs the import format from 5.)
- ✅ STEP slicing repeats exactly: gmsh meshes with one thread (the same STEP gives the same G-code sha256;
  tested; the LSSU anchor takes 6.7 s instead of 2.7 s)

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
  ending 17 mm above the wire tip):

  | Part | Slicer | Robot check |
  |---|---|---|
  | Ramp 30° / 45° | tilted, within limits | passes |
  | Ramp 60° | every bead flagged: beyond the horizontal limit even at 45° tilt | passes (the arm can do it; gravity is the problem) |
  | Hollow cube 60 mm | walls vertical; roof rings flagged (70–90°) | fails on the roof: a 45° nozzle's rim meets the ring just welded, and the forearm nears the table; at L449 no pair of turns joins two moves, and the 149-move A6 run after it says it follows from there |
  | Benchy | 91 beads tilted, 30 flagged (hull flare, bow, cabin roof) | 81 moves with no passing pose: 80 the nozzle rim on the cabin roof rings, 1 (L6423) where no pair of turns joins; the 612-move A6 run later says it follows from L6423 |
  | LSSU anchor | unchanged (no overhang) | unchanged, passes |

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
