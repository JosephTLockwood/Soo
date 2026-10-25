# Test-part corpus

21 parts for checking that a slicer or pose-search change is general, not fitted to one part:
15 generated shapes aimed at known failure mechanisms (`make_parts.py`) and 6 open test models
(`fetch.py`, then `convert.py`). Parts, downloads and run output are not committed.

    python make_parts.py
    python fetch.py
    python run_corpus.py out_NAME --jobs 4            # all parts plus anchor, Benchy, vase, vase lying
    python run_corpus.py out_NAME --only stanford-bunny

`run_corpus.py` slices each part in Suggest orientation's first choice with the mock config, runs
the analysis, and writes `out_NAME/<part>.json` (errors per repair round, final error kinds and
samples) and the G-code. `baseline/` holds the results after the edge grades (2026-10-25): all 0 errors except the
vase lying (39). Analysis times there come from a run with 6 jobs at once alongside other work;
time a part alone before comparing speed (the upright vase alone: 441 s).

`round_sets.py` prints the error set per repair round for G-code files; `loops.py` lists tilted
closed loops and whether errors fall on them.
