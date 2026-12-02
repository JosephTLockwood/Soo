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

`time_gcode.py OUT GCODE_DIR` analyses G-code that `run_corpus.py` already sliced (no slicing), one
program per process: analysis seconds, the planner's counts and sha256 fingerprints of the whole
ProgramView and of the KRL preview; `--profile` adds a cProfile per part, `--no-kernel` runs the
numpy reference. `compare_kernel.py OUT GCODE_DIR` runs each program without and with the Rust
kernel, back to back and alone, and fails when an output differs (2026-11-30 and, after the
kernel review, 2026-12-01 in `kernel_2026-12-01/`: all 25 the same; times in ARCHITECTURE.md,
"The Rust kernel"). `profile_shares.py` and `profile_tree.py` turn the
`--profile` files into a table of shares by piece of work and a call tree; `time_part.py` times a
part from STEP / STL stage by stage (read, orientation, slice, analysis); `profile_slice.py`
profiles the slicer. Their results of 2026-11-30 are in ARCHITECTURE.md, "What is left".
