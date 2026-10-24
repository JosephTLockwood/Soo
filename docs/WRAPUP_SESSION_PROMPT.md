# Hand-off prompt: fix the open issues and wrap up

Paste everything below the line into a new Claude Code session at the repo root.

---

You're continuing work on **Soo** (this repo): an offline Windows app that turns NX G-code, or a
STEP/STL part it slices itself, into KUKA KRL for the LSSU ARC3D wire-arc additive (WAAM) cell
(KUKA KR 6 R1840-2 arc HW, Fronius 45° torch, fixed weld table, no positioner). Read `BRIEF.md`
first: its hard constraints still apply. Then `docs/ARCHITECTURE.md` (especially "Torch tilt in the
slicer", "Pose optimisation" and "KRL choices"), `docs/ROADMAP.md` and `docs/USER_GUIDE.md`.

The last session added support-free printing: auto-orient, per-move tool orientation (`TX TY TZ TR`),
overhang-aware torch tilt in the slicer (`[deposition]`), a pose optimiser for the turn about the
wire (`poses.py`), per-point KRL orientation with `$ORI_TYPE=#VAR`, and viewer support (torch-axis
ticks, overhang heat map, Joints tab). All tests were green at `f45501a`.

## Work through these, in this order

Stop after each one: all tests green, a short note of what changed, a commit on `main`, then push
(repo `JosephTLockwood/Soo`, private).

1. **Bead size doesn't drive the toolpath the way people expect** (reported by the user; confirmed on
   `f45501a`):
   - Changing *Bead width* in Parts & slicing re-slices, but *Step-over* stays where it was (width 10
     with step-over 4.2 mm = 58 % overlap), so the path hardly changes. Decide with the user: step-over
     as a percentage of the width, or follow the width unless the user edited it.
   - Changing the config's *Bead size* section (`[process]` bead_width_mm / bead_height_mm) does nothing
     to a sliced part: it isn't re-sliced, and a newly dropped part still uses the old width, because
     the remembered `slice_settings` in settings.json override the config (`Session._slice_defaults`).
   - The robot check's as-built model uses `[process]`, the slicer its own settings, so the check can
     model a different bead than the one planned. Make one source of truth (or make the slicer's bead
     the as-built bead for sliced programs and say so), and show in the UI which one is in force.
   - Add API tests for all three, and check that the layer height follows the bead height the same way.
2. **STEP slicing is not repeatable.** gmsh meshes with 4 threads (`_step_worker`), so the same STEP can
   give slightly different G-code (seen on `C:\Users\joeoj\Downloads\LSSU_Anchor.step`: two runs of
   `main` differed). Make it deterministic (one thread, or a canonical vertex/face order) and test that
   two loads give the same sha256. Keep the 180 s limit in mind.
3. **Noise after a move with no workable pose.** Where no turn about the wire passes (the Benchy's cabin
   roof, the cube's roof), the least-bad pose makes the check count A6 a turn off, and then hundreds of
   later moves report "A6 outside its limits". The first error is real; the run after it is a
   consequence. Make the report say so (or re-anchor A6 after such a move) without hiding any real
   failure. Never quietly drop or bend a pose.
4. **Joint-speed warnings on turns in place** use `$VEL.CP` to estimate time, which is wrong when the
   torch turns on the spot (the controller limits orientation speed with `$VEL.ORI1/2`, which Soo does
   not know). Make the warning say it is an estimate that ignores orientation speed, or skip moves that
   are mostly rotation. Don't invent a `$VEL.ORI` value.
5. **Pose search speed** (about 50 s for the Benchy, mostly the as-built test of every candidate pose).
   The user has said speed is not urgent: only do this if 1-4 are done. The idea in the roadmap is to
   test as-built collisions lazily, only for the poses the search picks, and repeat.
6. **Wrap up:** run the whole QA pass the repo already has (`docs/QA_SESSION_PROMPT.md` style): full
   pytest, `npx tsc --noEmit`, `npx vitest run`, the KRL checker on every example and test part, the
   GitHub Actions run (tests + `Soo.exe` build + smoke test), and the screenshots
   (`frontend/scripts/shot-multiaxis.mjs` against `python -m arc3d_krl.app --dev`). Check the user
   guide against the app as it is, and update `docs/ROADMAP.md` and `docs/QUESTIONS.md` last.

## Not now (decide with the user first)

- Step 7 of the last session: non-planar or multi-direction slicing. Wait for the positioner answer.
- A cone around the requested tool axis: needs an allowed axis deviation from the weld procedure.
- Production weld output (ArcTech): needs a pendant-taught program from the cell.

The team's open questions are in the user's shared doc "ARC3D: questions for the team" and in
`docs/QUESTIONS.md`. Answers that arrive go into the config with a status (`verified` needs
`verified_by` and `verified_on`), never into code.

## How this repo is worked on (learned the hard way)

- **Check `git status` and `ListAgents` first.** Another Claude session may be editing the same tree.
  If one is, work in a git worktree on a branch, rebase onto `main` when it commits, then fast-forward
  `main` and push.
- Python: `C:\Users\joeoj\arc3d-krl\.venv\Scripts\python.exe -m pytest -q` (the system Python has no
  fastapi). From a worktree, add `-p no:cacheprovider`; pytest's `pythonpath = ["src"]` picks the
  worktree's code. Front end: `cd frontend; npx tsc --noEmit; npx vitest run`.
- Golden KRL files: `UPDATE_GOLDEN=1` regenerates them; read the diff before committing.
- On this machine, long bash heredocs with quotes or backslashes sometimes fail to parse. Write patch
  scripts or files with the Write tool instead, and run them.
- Running the app for a look: start the back end with `APPDATA` pointed at a scratch folder so the
  user's real settings are not touched, then `npx vite build` and the screenshot script.
- The rules in BRIEF.md: no invented machine values (unknown stays unknown, mock is labelled mock),
  weld on/off only from markers, fail loudly with the source line, every KRL motion traces to a G-code
  line, and tilting the torch never makes gravity go away.
