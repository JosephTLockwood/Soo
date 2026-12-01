| piece | vase_lying | vase | stanford-bunny | benchy | cone_out_45 |
|---|---:|---:|---:|---:|---:|
| seconds under the profiler | 93.9 | 64.0 | 14.3 | 7.7 | 4.6 |
| **posture search** (`planner._solve`) | | | | | |
| posture test in Rust (`Scene.collide`) | 22.7 % | 6.4 % | 4.8 % | 9.2 % | 4.7 % |
| posture test in numpy (no kernel) | 0.0 % | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| bead grids for it, built in Python (`BeadGrid`) | 4.6 % | 2.8 % | 1.3 % | 0.5 % | 0.5 % |
| following moves: IK + unwrapping (`robot.follow`) | 6.9 % | 2.9 % | 3.9 % | 9.0 % | 5.7 % |
| LIN sample points (`lin_points`, `lin_sample_count`) | 3.5 % | 1.7 % | 1.7 % | 5.0 % | 2.7 % |
| IK of the candidates (`robot.inverse`) | 2.5 % | 2.6 % | 3.3 % | 2.8 % | 2.9 % |
| torch turn between candidates (`turn_between`) | 2.4 % | 4.0 % | 3.7 % | 2.8 % | 2.8 % |
| dynamic programme in Rust (`chain_dp`) | 2.3 % | 3.8 % | 3.6 % | 2.9 % | 2.6 % |
| Python side of the kernel calls (`kernel.py`) | 1.2 % | 0.8 % | 1.1 % | 1.3 % | 1.3 % |
| the rest of `_solve` (states, costs, bookkeeping) | 8.0 % | 7.1 % | 8.9 % | 9.3 % | 8.8 % |
| **around the search** | | | | | |
| candidates: torch frames for 24 turns (`_candidates`) | 9.0 % | 15.7 % | 15.9 % | 10.5 % | 10.7 % |
| which configurations cover a chain (`_coverage`) | 4.2 % | 4.0 % | 5.3 % | 4.8 % | 4.9 % |
| chains, regrips, report (`run`, `_report`) | 2.2 % | 3.7 % | 3.2 % | 2.4 % | 2.5 % |
| **robot check after planning** (`check_path`) | | | | | |
| as-built test (numpy) | 8.4 % | 11.7 % | 7.7 % | 6.9 % | 7.5 % |
| cell test (numpy) | 2.3 % | 3.0 % | 2.2 % | 1.9 % | 2.3 % |
| IK and FK along the path | 3.8 % | 1.8 % | 3.4 % | 4.4 % | 4.1 % |
| sampling the path | 2.4 % | 2.6 % | 2.3 % | 1.9 % | 4.0 % |
| its view (samples, issues) | 0.8 % | 2.3 % | 7.7 % | 11.4 % | 13.0 % |
| joint limits, speeds, the rest | 0.2 % | 0.4 % | 0.3 % | 0.3 % | 0.4 % |
| **outside the planner** | | | | | |
| reading the G-code into a toolpath | 4.5 % | 10.0 % | 8.8 % | 5.0 % | 7.0 % |
| planning the moves (`plan.plan`) | 5.3 % | 5.9 % | 5.0 % | 3.1 % | 6.4 % |
| writing the KRL preview | 1.2 % | 3.2 % | 2.9 % | 2.2 % | 2.2 % |
| building the ProgramView | 1.6 % | 3.7 % | 3.0 % | 2.4 % | 2.9 % |
| sum | 100.0 % | 100.0 % | 100.0 % | 100.0 % | 100.0 % |
