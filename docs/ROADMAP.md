# Soo roadmap: what's left

Status as of 2026-10-21. ✅ done · 🔄 in progress · ⬜ to do · ⛔ blocked on the team or cell.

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
  pipeline. Add to plate / Replace when parts are loaded. Overhangs and features thinner than a
  bead are reported per layer. STEP import is bundled in Soo.exe (gmsh); exe about +35 MB.
- ⬜ Slicer: show the part model itself (translucent) in the 3D view, and drag parts to place them
- ⬜ Bead preview: draw welds as tubes of the configured bead size, not lines
- ⬜ Smoother beads: optional path approximation inside a bead, so the robot doesn't stop at every corner (needs a KUKA check of trigger timing, see ARCHITECTURE.md)
- ⬜ **Custom robots, torches and cell (after the real-robot/torch release):** import "pack" files made by a
  converter from STEP (3D model, joint layout, limits, tool point, collision shapes), labelled custom / not verified
  and validated like the KUKA library; "Import cell…" to refresh table/pedestal/reamer/guarding with a diff to accept.
  Packs stay the route for robots/torches/cells; STEP import for *parts* is now inside Soo (slicer).
- ⬜ Suggest the torch orientation (A, about the vertical) from where the part sits relative to the robot, so the wrist stays bent and untwisted (e.g. A ≈ 180° − robot azimuth to the part)
- ⬜ Simulator hand-off: package the export so it drops straight into iiQWorks.Sim (needs the import format from 4.)

## 2. Needs a decision or data from the team (see QUESTIONS.md)

- ⛔ **A real NX sample file** and the agreed deposition marker convention. The parser is final only after this.
- ⛔ NX post's `G4 P` units (seconds or ms)
- ⛔ Controller OS: **KSS 8.x or iiQKA.OS2**, plus installed options (ArcTech? fieldbus?)
- ⛔ **KUKA ↔ Fronius interface**: ArcTech or plain I/O, signal map, job mode and job numbers. Unlocks the production weld on/off output.
- ⛔ Measured **TCP**, calibrated **BASE**, **tool load**, **HOME** position
- ⛔ Robot kinematics and joint limits confirmed (iiQWorks.Sim or the KUKA datasheet) vs the CAD-measured values
- ⛔ Weld parameters: wire, speeds, bead width and height, interpass time
- ⛔ Safety owner and sign-off procedure for first powered runs

## 3. Software that follows those answers

- ⬜ Production weld output (ArcTech inline forms or I/O with "arc established" wait and timeout)
- ⬜ Planned approach from HOME to the first point and back
- ⬜ Use controller TOOL/BASE/LOAD numbers instead of inline frames
- ⬜ Replace the mock config with the verified real-cell config, then lift the production block item by item
- ⬜ Later (per brief): variable torch orientation, non-planar layers

## 4. Validation on the real cell (team-led)

1. Simulator: load Soo's KRL into iiQWorks.Sim (ideally its Virtual Robot Controller) and run it
2. Robot in T1 (reduced speed), **arc disabled**: dry run of a small part
3. Arc on: a single bead on scrap plate
4. A small multi-layer test part; compare with the model
5. Sign-off, then production use
