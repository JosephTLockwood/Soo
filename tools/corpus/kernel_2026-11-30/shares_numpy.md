| piece | vase_lying | stanford-bunny | benchy | cone_out_45 |
|---|---:|---:|---:|---:|
| seconds under the profiler | 489.8 | 22.7 | 20.0 | 7.0 |
| **posture search** (`planner._solve`) | | | | |
| posture test in Rust (`Scene.collide`) | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| posture test in numpy (no kernel) | 80.2 % | 32.2 % | 47.8 % | 36.7 % |
| bead grids for it, built in Python (`BeadGrid`) | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| following moves: IK + unwrapping (`robot.follow`) | 1.1 % | 1.8 % | 3.0 % | 2.3 % |
| LIN sample points (`lin_points`, `lin_sample_count`) | 0.5 % | 0.7 % | 1.6 % | 1.0 % |
| IK of the candidates (`robot.inverse`) | 0.4 % | 1.5 % | 1.0 % | 1.2 % |
| torch turn between candidates (`turn_between`) | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| dynamic programme in Rust (`chain_dp`) | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| Python side of the kernel calls (`kernel.py`) | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| the rest of `_solve` (states, costs, bookkeeping) | 9.7 % | 32.4 % | 23.9 % | 26.2 % |
| **around the search** | | | | |
| candidates: torch frames for 24 turns (`_candidates`) | 1.4 % | 7.2 % | 5.7 % | 5.1 % |
| which configurations cover a chain (`_coverage`) | 0.7 % | 2.5 % | 1.8 % | 2.2 % |
| chains, regrips, report (`run`, `_report`) | 0.4 % | 1.6 % | 1.1 % | 1.2 % |
| **robot check after planning** (`check_path`) | | | | |
| as-built test (numpy) | 1.8 % | 4.2 % | 2.4 % | 4.1 % |
| cell test (numpy) | 0.6 % | 1.3 % | 0.9 % | 1.2 % |
| IK and FK along the path | 0.6 % | 1.6 % | 1.4 % | 2.1 % |
| sampling the path | 0.5 % | 0.9 % | 0.5 % | 1.8 % |
| its view (samples, issues) | 0.2 % | 3.2 % | 3.0 % | 5.4 % |
| joint limits, speeds, the rest | 0.0 % | 0.2 % | 0.1 % | 0.2 % |
| **outside the planner** | | | | |
| reading the G-code into a toolpath | 0.8 % | 3.8 % | 2.7 % | 3.8 % |
| planning the moves (`plan.plan`) | 0.7 % | 2.1 % | 1.7 % | 3.4 % |
| writing the KRL preview | 0.3 % | 1.4 % | 0.8 % | 0.9 % |
| building the ProgramView | 0.2 % | 1.4 % | 0.7 % | 1.2 % |
| sum | 100.0 % | 100.0 % | 100.0 % | 100.0 % |
