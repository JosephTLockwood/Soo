# arc3d_kernel

The hot loops of Soo's posture planner in Rust, as a Python extension module (PyO3, built with
maturin). Optional: `src/arc3d_krl/kernel.py` uses it when it is installed, and Soo runs its numpy
code when it is not. Why these loops, what "the same results" means and the measured times are in
`docs/ARCHITECTURE.md`, "The Rust kernel".

    pip install ./rust/arc3d_kernel          # from the repo root; needs Rust (https://rustup.rs)
    maturin develop --release                # in this folder, while working on the kernel
    python -m pytest tests/test_kernel.py    # the kernel against the numpy reference

| file | what | reference in `src/arc3d_krl/` |
|---|---|---|
| `src/geom.rs` | vectors, a segment outside a sphere, a segment within a distance of a box | `robot.clip_outside_sphere`, `robot.segment_box_within` |
| `src/grid.rs` | points along a link below the top of the part, the nearest bead in the grid | `robot.band_points`, `robot.BeadGrid.distance` / `nearest_hits` |
| `src/scene.rs` | one posture: forward kinematics, links and torch as capsules, cell and as-built test | `robot.forward`, `torch_segments`, `robot_segments`, `cell_hits`, `AsBuilt.link_segments` / `link_hits` |
| `src/dp.rs` | the dynamic programme over a chain | the loop in `planner._Planner._solve` |
| `src/lib.rs` | the Python interface: `Scene`, `chain_dp`, `segment_box_within`, `API_VERSION`, `SOURCE_HASH` | `kernel.py` |
| `build.rs` | compiles a SHA-256 of this folder's source into the module (`SOURCE_HASH`) | `kernel.source_hash` |

Rules for changing it:

- The Python function is the reference. Change it first, then the Rust, and keep the order of
  operations the same (a sum of three terms is `(x + y) + z`): the tests compare the box test, the
  bead queries and the dynamic programme with `==`.
- No values of Soo's here: sample spacings, exclusions, clearances and the order of costs come
  from `robot.py` and `planner.py` through `kernel.py` (the number of rim chords is fixed at 16
  and checked against `robot.NOZZLE_RIM_CHORDS`). What is written out in both places are the
  literals the Python has too: the guards against division by zero (1e-9, 1e-12, 1e-18) and the
  search's "joints within 180 deg" rule.
- No `target-cpu`, no fast-math, no `mul_add`, sine and cosine from the `libm` crate: the result
  must not depend on the computer.
- A change to a function's arguments or meaning raises `API_VERSION` in `src/lib.rs` and in
  `kernel.py` together; an installed kernel of another version is not used. Neither is one built
  from other source than this folder holds (`SOURCE_HASH` against `kernel.source_hash`): after
  editing the Rust, rebuild before running Soo or the tests, or the numpy code runs instead.
  `packaging/arc3d.spec` refuses to build `Soo.exe` with a stale kernel.
- After a change: `tests/test_kernel.py`, then `tools/corpus/compare_kernel.py` on the corpus.
