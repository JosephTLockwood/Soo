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
results of the chain planner (2026-11-10): all 25 runs 0 robot errors and 0 disagreements, the
vase lying on its side included (39 errors before; 200 weld-turn warnings now). Analysis times
there come from a run with 4 jobs at once: time a part alone before comparing speed (the vase
lying: 1,510 s in that run, the upright vase 179 s).

`loops.py` lists tilted closed loops and whether errors fall on them.
