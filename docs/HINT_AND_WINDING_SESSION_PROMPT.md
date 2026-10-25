# Hand-off prompt: orientation hint first, lying vase, bunny

Paste everything below the line into a new Claude Code session at the repo root.

---

You're continuing work on **Soo** (this repo). Soo is an offline Windows app that turns NX G-code, or
a STEP/STL part it slices itself, into KUKA KRL for the LSSU ARC3D wire-arc additive (WAAM) cell:
KUKA KR 6 R1840-2 arc HW, Fronius 45° torch, fixed weld table, no positioner.

Read these first:
- `BRIEF.md`: its hard constraints still apply.
- `docs/ARCHITECTURE.md`: torch tilt, pose search, tiny loops, touching bodies.
- `docs/ROADMAP.md`: the 2026-10-25 entries.
- `docs/QUESTIONS.md`: the open questions on configuration change, tilt near the table and
  `$VEL.ORI`.
- `docs/API.md`: the "Progress" section.

The working tree should be clean at or after `92fa46e`. CI is green; 686 pytest and 114 vitest tests
pass. **Ask the user before you commit.** Push to `JosephTLockwood/Soo` (private) and check the
GitHub Actions run.

## How to work (the user insists on this)

- **Every tuning constant needs evidence**, either a measurement or a derivation. Write the reason
  next to the constant. Don't propose numbers by feel.
- **General, not fitted.**
  - Fix mechanisms, not values that happen to make one part pass.
  - Check every change on the whole corpus in `tools/corpus` (see its README) plus the user's three
    parts in `C:\Users\joeoj\Downloads`: `LSSU_Anchor.step`, `benchy.step` and `vase.step`.
  - The vase is Y-up in the file: stand it up, `+Y` up, turn 45.
  - Use the mock config.
  - Run once before you change anything to get your own baseline, then after each change. Compare
    with `tools/corpus/baseline/`.
- **No part may get worse.** A change that fixes one part and adds an error on another is not done.
- Scripts that load a STEP need `if __name__ == "__main__":`, because the reader is a spawned process
  on Windows. Don't run them from stdin.
- Python heredocs with Windows paths fail with a `unicodeescape` error. Use the Edit tool or forward
  slashes.
- Use `.venv/Scripts/python` with an absolute path in background commands.
- A regex for `X`/`Y`/`Z` must not match the X in `TX0.25`: use `(?<![A-Z])([XYZ])`.
- `.toml` and `.gcode` keep LF line endings. Regenerate golden KRL with `UPDATE_GOLDEN=1` and diff it.
- Long runs go in the background. **Never `taskkill` all `python.exe`: stop only your own
  processes.** Another worktree, `C:/Users/joeoj/soo-multiaxis`, isn't ours; leave it alone.

## Baselines (mock config, commit 92fa46e)

| Part (orientation) | Moves | Analysis (robot planning and check) | Final robot errors |
|---|---|---|---|
| LSSU anchor (+Z) | 4,954 | ~1 s | 0 |
| Benchy (+Z) | 5,603 | ~11 s | 0 |
| Vase standing (+Y, turn 45) | 77,026 | ~300 s | 0 |
| Vase lying (+Z, as in the file) | | ~1,100 s | **39** |
| Stanford bunny (corpus, Suggest picks +X) | 6,981 | 88 s | **1** |
| The other 20 corpus parts | | | 0 |

In `Soo.exe`, timing from dropping the file to the end of analysis:

| Part | Time |
|---|---|
| Anchor | 3.5 s |
| Benchy | 13.8 s |
| Vase | **1,107.5 s** (it is planned lying, before the hint appears) |
| Vase after Apply (+Y, turn 45) | 319.2 s |

## Work through these, in this order

Stop after each one with tests green, a short note of what changed with before/after numbers, and a
commit (ask first).

### 1. Show the orientation hint before robot planning

**Today.** In `frontend/src/store/app.ts`, `loadModelFile`:
1. calls `importModelBytes`, which reads, slices **and analyses**, robot planning included, in one
   request;
2. only then calls `offerOrientation`, which calls `POST /api/plate/parts/{id}/suggest-orientation`.

So a part saved lying down is fully robot-planned in the wrong orientation before the user is asked.
For the vase that is about 18 minutes.

**Goal.** The hint appears within seconds of the slice: read plus slice, about 20 s for the vase. If
the user applies it, no time goes into planning the old orientation.

**Options to weigh, then pick one with the user if it changes the API:**
- import returns after slicing, and the analysis runs as its own step that the client starts and can
  replace;
- the import computes the suggestion and holds the analysis until the user answers or a timeout
  passes;
- the analysis gets cancelled when a re-slice supersedes it. Check how `progress.py` and the analysis
  run, and whether a cancel point exists in the pose-search repair loop.

**Constraints:**
- G-code files (no slicing) behave as today.
- Keep the progress pill and the busy state honest.
- Update `docs/API.md` and the vitest/pytest tests.
- Measure in the built exe (`scripts/build_app.ps1`): time from drop to hint, and from Apply to done.

### 2. The vase lying on its side (39 errors)

**What we know:**
- Suggest orientation ranks `+Y` first, so this case arises only if the user declines the hint, or
  for a part that can't stand up.
- The errors are forearm-to-table collisions while the torch leans the full 45° near the table over
  long stretches, plus A6 running past ±350° from winding around many leaning loops.
- A full search with no shortcuts does no better (19 vs 14 errors on one stretch), so the search
  isn't missing a solution within one arm configuration.

**The real question.** Which general mechanism would make this plannable? Candidates, none tested
yet:
- **Unwinding A6 between beads.**
  - Check what the KRL output uses for travel moves (LIN or PTP).
  - Check whether the pose search lets A6's ±360° representation change at a travel move.
  - A PTP at travel could reset the wrist, and could also allow a **configuration change** between
    beads. That is an open question in `docs/QUESTIONS.md`: ask the user before you add PTP moves to
    the output.
- **A tilt limit near the table**, with the overhang flagged instead. It's also in QUESTIONS. Only
  with evidence: which errors it removes, and what it costs other parts in flagged overhangs.
- **If neither is acceptable:** a clear diagnostic that names the cause (wrist winding, or lean at
  table level) and suggests the orientation that plans. Don't leave 39 generic errors.

### 3. The Stanford bunny (1 error)

Its single error is not stable, which suggests the part is near the edge of what one configuration
can do, not that one move is wrong:
- the kind and place change from run to run: a forearm-to-table collision at G-code line ~4410 or
  ~4434, and in the latest run A6 past its limit on 36 consecutive moves (L166–L201);
- errors per repair round went
  `[21, 18, 5, 3, 3, 3, 3, 3, 2, 2, 2, 1, 1, 1, 3, 3]`, so it reached 1 and then rose again.

Rerun it with `run_corpus.py --only stanford-bunny`.

**Things to check before you change anything:**
- **Is it the same mechanism as item 2?** The A6 run at L166 looks like winding. Re-measure the bunny
  after item 2.
- **Orientation.** Suggest orientation lays it `+X` up, scored only on overhang area and fit.
  - Does `+Z` or the second candidate plan with 0 errors?
  - If orientations often differ in reachability, should Suggest orientation take reach into account?
    That only makes sense if it stays fast, for example a cheap reach check per candidate rather than
    a full plan.
- **The repair loop.** Errors rise after reaching 1. Look at whether later rounds build on the best
  round so far or the last one, and whether banning drives the search into a worse area. Any change
  must keep the 20 zero-error corpus parts at 0, and must not add time on the vase.

### 4. Wrap up

- Run the full pytest, `npx tsc --noEmit` and `npx vitest run`.
- Rebuild `Soo.exe` and check the three parts in it, with the drop-to-hint times.
- Rerun the corpus and update `tools/corpus/baseline/`.
- Update `docs/ARCHITECTURE.md`, `docs/USER_GUIDE.md` (the vase example and its 18-minute note),
  `docs/ROADMAP.md` and `docs/QUESTIONS.md`.

## Not now (decide with the user first)

- The real cell's work volume height: 600 mm is CAD-nominal and stays `mock`.
- `SIMPLIFY_MM` and the bead size: these are process values.
- pydantic for the config: evaluated, not a fit.
- tesseract or Descartes as a planner: the benchmark was skipped, and adopting one needs the user.
