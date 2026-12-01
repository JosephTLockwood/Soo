"""The shares of an analysis by piece of work, one column per part, from time_gcode.py --profile files.

    python profile_shares.py OUT_DIR/a.prof OUT_DIR/b.prof ...

Every piece is disjoint from the others and they add up to 100 %: a function's time is taken
where it is called from (inverse kinematics called while following a move counts under
"following moves", not twice). "Rust" rows are time inside the kernel; the Python side of a
kernel call (converting arrays, building the texts) is its own row. Shares, not seconds: the
profiler slows Python calls, so pieces made of many small calls look somewhat larger than they are.
"""
import pstats
import sys
from pathlib import Path


def load(path):
    st = pstats.Stats(path).stats

    def find(module, name):
        for f in st:
            if f[2] == name and (f[0] == "~" or Path(f[0]).stem == module):
                return f
        return None

    def cum(module, name):
        f = find(module, name)
        return st[f][3] if f else 0.0

    def own(module, name):
        f = find(module, name)
        return st[f][2] if f else 0.0

    def edge(caller, callee):
        """Cumulative time of callee when called from caller."""
        a, b = find(*caller), find(*callee)
        if a is None or b is None:
            return 0.0
        return st[b][4].get(a, (0, 0, 0, 0.0))[3]

    builtin = lambda part: next((f for f in st if f[0] == "~" and part in f[2]), None)  # noqa: E731
    scene, dp = builtin("'collide' of"), builtin("chain_dp")
    total = cum("analysis", "analyze")
    rust_collide = st[scene][2] if scene else 0.0
    rust_dp = st[dp][2] if dp else 0.0
    grids = cum("kernel", "grids")  # bead grids built in Python when the kernel first needs them
    kernel_py = (cum("kernel", "collide") - (st[scene][3] if scene else 0.0)) + (cum("kernel", "chain_dp") - (st[dp][3] if dp else 0.0))
    solve = cum("planner", "_solve")
    follow = edge(("planner", "follow_pairs"), ("robot", "follow"))
    lin = edge(("planner", "follow_pairs"), ("robot", "lin_points")) + edge(("planner", "follow_pairs"), ("robot", "lin_sample_count"))
    solve_ik = edge(("planner", "_solve"), ("robot", "inverse"))
    turn = cum("planner", "turn_between")
    # the reference's own collide (no kernel): inside _solve, all of it
    ref_collide = 0.0 if scene else cum("robot", "collide") + edge(("planner", "test_built"), ("robot", "built_hits"))
    solve_rest = solve - (rust_collide + grids + kernel_py + rust_dp + follow + lin + solve_ik + turn + ref_collide)
    check = cum("robot", "check_path")
    run = find("robot", "run")
    c_built = edge(("robot", "run"), ("robot", "_check_as_built"))
    c_cell = edge(("robot", "run"), ("robot", "_check_collisions"))
    c_ik = edge(("robot", "run"), ("robot", "_solve")) + edge(("robot", "run"), ("robot", "forward"))
    c_samples = edge(("robot", "run"), ("robot", "_samples"))
    c_view = edge(("robot", "run"), ("robot", "_view"))
    c_rest = check - (c_built + c_cell + c_ik + c_samples + c_view) if run else 0.0
    cand = cum("planner", "_candidates")
    cover = cum("planner", "_coverage")
    planner_all = cum("planner", "plan_and_check")
    planner_rest = planner_all - (solve + check + cand + cover)
    toolpath, plan, krl = cum("analysis", "_toolpath"), cum("plan", "plan"), cum("krl", "emit_mock")
    rows = [
        ("**posture search** (`planner._solve`)", None),
        ("posture test in Rust (`Scene.collide`)", rust_collide),
        ("posture test in numpy (no kernel)", ref_collide),
        ("bead grids for it, built in Python (`BeadGrid`)", grids),
        ("following moves: IK + unwrapping (`robot.follow`)", follow),
        ("LIN sample points (`lin_points`, `lin_sample_count`)", lin),
        ("IK of the candidates (`robot.inverse`)", solve_ik),
        ("torch turn between candidates (`turn_between`)", turn),
        ("dynamic programme in Rust (`chain_dp`)", rust_dp),
        ("Python side of the kernel calls (`kernel.py`)", kernel_py),
        ("the rest of `_solve` (states, costs, bookkeeping)", solve_rest),
        ("**around the search**", None),
        ("candidates: torch frames for 24 turns (`_candidates`)", cand),
        ("which configurations cover a chain (`_coverage`)", cover),
        ("chains, regrips, report (`run`, `_report`)", planner_rest),
        ("**robot check after planning** (`check_path`)", None),
        ("as-built test (numpy)", c_built),
        ("cell test (numpy)", c_cell),
        ("IK and FK along the path", c_ik),
        ("sampling the path", c_samples),
        ("its view (samples, issues)", c_view),
        ("joint limits, speeds, the rest", c_rest),
        ("**outside the planner**", None),
        ("reading the G-code into a toolpath", toolpath),
        ("planning the moves (`plan.plan`)", plan),
        ("writing the KRL preview", krl),
        ("building the ProgramView", total - planner_all - toolpath - plan - krl),
    ]
    return total, rows


def main():
    cols = [(Path(p).stem, *load(p)) for p in sys.argv[1:]]
    print("| piece | " + " | ".join(c[0] for c in cols) + " |")
    print("|---|" + "---:|" * len(cols))
    print("| seconds under the profiler | " + " | ".join(f"{c[1]:.1f}" for c in cols) + " |")
    for i, (name, v) in enumerate(cols[0][2]):
        if v is None:
            print(f"| {name} |" + " |" * len(cols))
        else:
            print(f"| {name} | " + " | ".join(f"{100 * c[2][i][1] / c[1]:.1f} %" for c in cols) + " |")
    print("| sum | " + " | ".join(f"{100 * sum(v for _, v in c[2] if v is not None) / c[1]:.1f} %" for c in cols) + " |")


if __name__ == "__main__":
    main()
