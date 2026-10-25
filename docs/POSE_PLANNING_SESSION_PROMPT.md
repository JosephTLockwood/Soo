# Hand-off prompt: robot planning for tilted parts (vase, repair loop, wrist)

Paste everything below the line into a new Claude Code session at the repo root.

---

You're continuing work on **Soo** (this repo): an offline Windows app that turns NX G-code, or a
STEP/STL part it slices itself, into KUKA KRL for the LSSU ARC3D wire-arc additive (WAAM) cell
(KUKA KR 6 R1840-2 arc HW, Fronius 45° torch, fixed weld table, no positioner). Read `BRIEF.md`
first: its hard constraints still apply. Then `docs/ARCHITECTURE.md` (torch tilt, pose optimisation,
KRL choices), `docs/ROADMAP.md` and `docs/API.md` ("Progress").

## Step 0: the working tree is not committed

The last two sessions' work is uncommitted on `main` (`git status`). All of it is tested: 681 pytest
tests and 114 vitest tests were green, and `dist\Soo.exe` was built from it. **Ask the user before you
commit.** Then commit in reviewable chunks, push to `JosephTLockwood/Soo` (private) and check the
GitHub Actions run. Suggested chunks:

1. The previous session's forearm capsules, alternating loop direction and config changes.
2. Libraries: trimesh and cascadio replace gmsh (STEP/STL read and mesh repair). Shapely does the
   tilt's distance queries. tomlkit keeps config comments. STEP fixtures are in `tests/data`. A crashed
   STEP reader is reported at once.
3. Progress: `progress.py`, `GET /api/progress`, the top-bar progress pill, and the Soo Locks hand-off.
   Model import no longer blocks the server's event loop.
4. Pose search speed:
   - vectorised candidates, states and branch choice;
   - passes that resume from the first changed move (`_dp` memo);
   - two-level search (key moves, then a ±1-step window) for programs over 3000 free moves.
5. Slicer tilt:
   - simplify tilted beads too;
   - lean across the bead's path (`_side_directions`);
   - infill stays vertical;
   - tilt only past the `[deposition]` flat limit;
   - `ORIENT_KEEP_DEG` 5.
6. Orientation hint on import (toast with Apply). Mock work volume Z raised 400 → 600 mm, measured from
   the cell CAD (see the note in `config/mock_cell.toml`).

## How to work (the user insists on this)

- **Every tuning constant needs evidence**, either a measurement against a reference or a derivation.
  Write the reason next to the constant. Don't propose numbers by feel.
- Measure before and after on the user's three parts in `C:\Users\joeoj\Downloads`:
  `LSSU_Anchor.step`, `benchy.step` and `vase.step`.
  - Slice each in Suggest orientation's choice. The vase is **Y-up in the file: stand it up**, `+Y`
    up, any turn.
  - Use the mock config.
  - Report read, slice and analysis time, errors per repair round, and final errors.
- Analysis scripts: a regex for `X`/`Y`/`Z` must not match the X in `TX0.25`
  (use `(?<![A-Z])([XYZ])`).
- Scripts that load a STEP need `if __name__ == "__main__":`, because the reader is a spawned process
  on Windows. Don't run them from stdin.
- `.toml` and `.gcode` files must keep LF line endings (`.gitattributes`). They are hashed into KRL
  headers. Regenerate golden KRL with `UPDATE_GOLDEN=1` and diff it before committing.
- Long runs belong in the background. Never `taskkill` all `python.exe`: stop only your own processes.

## Baselines (mock config, Z max 600, current code)

| Part (orientation) | Moves | Read | Slice | Robot planning and check | Final robot errors |
|---|---|---|---|---|---|
| LSSU anchor (+Z) | 4,954 | 2.3 s | 0.8 s | 0.5 s | 0 |
| Benchy (+Z) | 5,599 | 2.4 s | 0.9 s | about 11 s | 0 |
| Vase (+Y, turn 45) | 76,922 | 5.8 s | 11.4 s | about 5.5–6 min | 2 |

The vase's errors per round were `[18, 28, 8, 6, 3, 3, 2, 2]`. Both final errors are collisions: the
forearm comes within the 10 mm margin of the weld table, at G-code lines ~836–837 (layer 2, 4 mm above
the table).

## Work through these, in this order

Stop after each one: tests green, a short note of what changed with before/after numbers, and a commit
(after step 0).

1. **The vase's layer-2 lean beside the table.** The vase's foot overhangs at layer 2 (Z 4 mm), so the
   torch leans the full 45° (`TZ0.7071`) right at table level. The forearm then passes within the 10 mm
   margin of the table. Moving the part does not help. Tested at (0,0), (0,150), (0,300), (150,150) and
   (150,300); the last gave 206 errors because the wrist ran out of range. **Ask the user** which
   remedy to use:
   - a base plate or flat starter layers (common in WAAM);
   - a tilt limit near the table, with overhangs there flagged instead;
   - something else.
   Then implement it and re-measure.
2. **A smarter repair loop.** Each round costs a full search pass plus a robot check of every move.
   The vase spends most of its ~6 min on rounds that cannot fix its last errors.
   - **Rejected with data:** "stop after 2 rounds without improvement". Benchy's errors went
     `[11, 12, 3, 5, 3, 3, 3, 2]`, so that rule would have stopped at 3 errors, not 2.
   - Candidates to evaluate against the full 8 rounds on Benchy and the vase:
     - stop when the remaining errors' moves have no untried feasible state left;
     - stop when the error set (same moves, same kinds) repeats;
     - a re-check limited to the stretch around the changed moves.
   - The final result must have no more errors than today's, on every part.
3. **Wrist winding on loops.** A torch leaning outward around a loop turns the wrist by a full turn per
   lap. A6 is limited to ±350°.
   - **Rejected with data:**
     - narrowing the turn search to ±90° or ±60° around the configured turn: vase 2 → 16 or 37 errors;
     - holding vertical moves at the configured turn: vase 2 → 27 errors, though Benchy got 2× faster.
   - **Evidence from research:**
     - pre-wind A6 before a loop so it unwinds during it (RoboDK docs);
     - alternate the loop direction (already in `slicer._order(alternate=...)`);
     - a world-fixed torch neck (UTK thesis), which only helped where nothing leans.
   - Measure where winding still causes errors (lying vase, tilted cones in `tests/test_tilt.py`), then
     propose a fix with numbers.
4. **Tiny islands.** Closed loops smaller than about three bead widths (e.g. 6 mm loops near the
   vase's rim when it lies down) make the leaning torch spin 360° in a few mm. Decide with the user how
   such features should be welded: as a dot or short bead, vertical, or flagged. Then implement and
   test it.
5. **Optional benchmark:** `pip install tesseract-robotics-nanobind`. It runs on Windows without ROS
   and offers Descartes with `sampleToolZAxis` for the free turn about the wire. Compare it with Soo's
   search on Benchy, the vase slice and the whole vase, for time and joint-limit or collision outcome.
   Report only; don't adopt it without the user. For scale: Zhang et al. (arXiv 2103.00273, code
   `zhangty019/MultiAxis_3DP_MotionPlanning`) plan 41k–434k waypoints in 28–325 s in C++.
6. **Wrap up:**
   - Run the full pytest, `npx tsc --noEmit` and `npx vitest run`.
   - Build `Soo.exe` with `scripts/build_app.ps1`.
   - Check the three parts in the exe.
   - Update `docs/ARCHITECTURE.md`. The slicer tilt section and the libraries are partly out of date
     after the last session.
   - Update `docs/USER_GUIDE.md`: progress pill, orientation hint, the vase example.
   - Update `docs/ROADMAP.md` and `docs/QUESTIONS.md` last.

## Not now (decide with the user first)

- The real cell's work volume height. 600 mm is CAD-nominal: the whole table is reachable with a
  vertical torch up to 600 mm, not at 700. It stays `mock` until someone verifies it.
- Changing `SIMPLIFY_MM` or the bead size: these are process values.
- pydantic for the config. It was evaluated and isn't a fit, because the diagnostic codes and
  messages would change and the code would grow.
