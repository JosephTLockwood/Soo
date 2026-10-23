# Hand-off prompt: multi-axis deposition (support-free parts)

Paste everything below the line into a new Claude Code session at the repo root.

---

You're continuing work on **Soo** (this repo): an offline Windows app that turns NX G-code,
or a STEP/STL part it slices itself, into KUKA KRL for the LSSU ARC3D wire-arc additive (WAAM)
cell. The robot is a 6-axis KUKA KR 6 R1840-2 arc HW with a Fronius 45° torch, on a fixed
weld table. There is no positioner. Read `BRIEF.md` first; its hard constraints still apply.
Then read `docs/ARCHITECTURE.md`, `docs/USER_GUIDE.md` ("Start from a part") and
`src/arc3d_krl/slicer.py`.

## Goal

Print parts **without support material** by using the robot's orientation freedom: tilt the
torch into overhangs, weld sideways where a wall or roof needs it, and choose each pose so
the arm stays healthy. Test cases:

- **Hollow closed cube**, e.g. 60 mm, 4 mm walls, closed top: the walls build up vertically,
  then the roof closes inward by tilting the torch, each bead cantilevered a little further
  in than the last. The roof could also be built in a different direction.
- **Overhang ramps** at 30°, 45° and 60°, single-bead walls.
- `C:\Users\joeoj\Downloads\benchy.step`. Today it slices with up to 652 mm² of unsupported
  area per layer: hull flare in layers 2–16, and roof, bow and window bridges in layers 40–48.
- `C:\Users\joeoj\Downloads\LSSU_Anchor.step` must keep working as it does now.

## Where things stand

- `slicer.py` makes planar layers with a constant vertical torch. Its G-code has no orientation
  words. It already measures overhang per layer (`SLICE_OVERHANG`).
- `toolpath.py` refuses A/B/C words on purpose: NX A/B/C do not map directly to KUKA A/B/C.
- `plan.py` applies one constant `[orientation]` to every point (`torch_tilt_deg`).
- `robot.py` `check_path` already works **per move** (reach, joint limits, wrist singularity
  `|A5|`, configuration flips, joint speed, cell and as-built collisions). It only ever gets one
  rotation today. With the vertical torch, the Benchy passes with A5 at least 14.7°.
- `krl.py` writes LIN moves with one orientation. Each motion traces to a G-code line.

## Build it in this order

Stop after each step: all tests green, and a short note of what changed.

1. **Auto-orient.** A "Suggest orientation" action in Parts & slicing: try each up axis and
   a set of turns, and score each by unsupported area (and height / layer count as a
   tie-break). Cheap, and useful straight away.
2. **Orientation in the IR.** Add an optional per-move tool orientation to the Toolpath IR
   and the G-code dialect Soo writes. Choose and document an unambiguous encoding: a tool
   axis vector, plus rotation about it, in the **work frame**. Never reuse NX A/B/C silently.
   NX files without it behave exactly as today. Its source line drives traceability.
3. **Overhang-aware torch tilt in the slicer.** For each bead point, tilt the torch toward the
   outward overhang normal, limited by a configurable max tilt (config value, mock status).
   Interpolate smoothly along a bead, and use lead/lag angle settings. Layers can stay planar
   for now. For roofs and closed tops, build inward rings with increasing tilt.
4. **Robot pose optimisation.** For a given tool axis, the rotation about the wire (and,
   optionally, a small cone around the requested axis) is free. Choose it per point with a
   path search, such as dynamic programming over sampled rotations, that:
   - keeps |A5| away from 0;
   - stays inside joint limits with margin;
   - avoids configuration flips and keeps joint motion smooth (joint-speed limits);
   - avoids collisions of the torch and arm with the cell and with the part as built.

   Reuse `robot.py` IK and checks. Report what was traded off. Never pick a pose the check
   would fail.
5. **KRL per-point orientation.** LIN with A/B/C per point (KUKA convention, in BASE), with an
   explicit `$ORI_TYPE` choice explained in ARCHITECTURE.md. Golden tests still pin the
   output; the KRL semantics checker still passes.
6. **Viewer.** Draw a short torch-axis tick along weld moves, plus an overhang heat map on the
   layer view. Show the joint readout over time for the optimised path.
7. **Optional (decide with me first):** non-planar or multi-direction slicing, e.g. hull first,
   then a different build direction for the cabin.

## Rules (from BRIEF.md; do not relax them)

- No invented machine values. Max torch tilt, lead/lag and the overhang limits per weld
  position are config values with a status. Unknown stays unknown; mock is labelled mock.
- Weld on/off comes only from the markers. The arc is never on during travel.
- Fail loudly. A point the optimiser can't make reachable and collision-free is an error
  pointing at its line, never quietly dropped or bent.
- WAAM physics: tilting the torch does not make gravity go away. Flag every bead that
  deposits beyond the configured overhang limit for its weld position (flat, horizontal,
  vertical-up, overhead), and say plainly when a feature needs a positioner.
- Work in steps with tests: unit tests for the optimiser on synthetic paths, the hollow cube
  and ramps as test parts (`tools/make_test_parts.py` style), and an API test end to end.

## Questions to put to me (and the team) as you hit them

- Is a 2-axis tilt/rotate positioner possible for the cell? It changes the best design
  (keep the melt pool flat by moving the part, not the torch).
- Allowed torch tilt and lead/lag from the weld procedure, and the max overhang per position.
- Whether the controller has the options for smoothed LIN with orientation (KSS version).

Commit after each step on `main` (repo: `JosephTLockwood/Soo`, private). End with an updated
`docs/ROADMAP.md`.
