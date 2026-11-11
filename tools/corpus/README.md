# Test-part corpus

21 parts for checking that a slicer or pose-search change is general, not fitted to one part:
15 generated shapes aimed at known failure mechanisms (`make_parts.py`) and 6 open test models
(`fetch.py`, then `convert.py`). Parts, downloads and run output are not committed.

    python make_parts.py
    python fetch.py
    python run_corpus.py out_NAME --jobs 4            # all parts plus anchor, Benchy, vase, vase lying
    python run_corpus.py out_NAME --only stanford-bunny

`run_corpus.py` slices each part in Suggest orientation's first choice with the mock config, runs
the analysis, and writes `out_NAME/<part>.json` (final error kinds and samples, warnings, empty
layers, and the planner's counts: chains, regrips, searches, moves without a posture, and moves
where the check disagrees with the search, which must be 0) and the G-code. `baseline/` holds the
results of 2026-11-10 after the slicer fixes (one-bead walls, seams, open meshes, necks, the tilt
ramp) and the planner speed work: all 25 runs 0 robot errors, 0 disagreements and 0 layers
without beads, the vase lying on its side included (39 errors before the chain planner).
ROBOT_WELD_TURN warnings: 32 in all, 29 of them on the lying vase (200 and more there before the
tilt ramp). Analysis times come from a four-job run with a build alongside: time a part alone
before comparing speed (the vase lying: 588 s, 1492 s before the speed work; the upright vase 155 s).

`loops.py` lists tilted closed loops and whether errors fall on them.
