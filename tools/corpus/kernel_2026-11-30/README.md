Measurements of 2026-11-30 behind docs/ARCHITECTURE.md, "The Rust kernel" and "What is left".

- timing_numpy_vs_kernel.md: compare_kernel.py, all 25 sliced corpus programs, numpy then kernel, one at a time.
- shares_kernel.md, shares_numpy.md: profile_shares.py on time_gcode.py --profile runs with and without the kernel.
- tree_kernel.txt: profile_tree.py on the same kernel profiles.
- parts_end_to_end.json: time_part.py, five parts from STEP / STL, kernel on.

The computer had other work running; absolute seconds moved by up to 1.5x between runs. Read ratios and shares.
