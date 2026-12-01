"""Two measurements behind review fixes of the Rust kernel (docs/ARCHITECTURE.md, "The Rust kernel"):

1. Cancel latency: the longest single call of the kernel's posture test (a batch of
   kernel.COLLIDE_BATCH postures) and of its dynamic programme, while a program is analysed.
       python measure_kernel_review.py batches GCODE
2. What it costs that the robot check's regrips and the moves to HOME run the numpy reference
   instead of the kernel: those two pieces timed both ways on the same plan.
       python measure_kernel_review.py backstop [--repeat 3]
   on programs that have regrips (eight beads that wind the wrist up, tests/test_planner.py) and
   moves to HOME ([home] axes given, home_at_start / home_at_end, tests/test_home.py).
"""
import argparse
import os
import sys
import time
from pathlib import Path

ROOT = Path(os.environ.get("SOO_ROOT", Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))


def batches(gcode: str) -> None:
    import numpy as np
    from arc3d_krl import kernel
    from arc3d_krl.analysis import analyze
    from arc3d_krl.config import load_config

    assert kernel.ACTIVE, kernel.REASON
    times = {"collide": [], "chain_dp": []}
    sizes = []
    real = kernel._call

    def timed(fn, *args):
        t0 = time.perf_counter()
        try:
            return real(fn, *args)
        finally:
            name = "chain_dp" if fn is kernel._k.chain_dp else "collide"
            times[name].append(time.perf_counter() - t0)
            if name == "collide":
                sizes.append(len(args[0]))

    kernel._call = timed
    t0 = time.perf_counter()
    analyze(Path(gcode).read_text(), load_config(ROOT / "config" / "mock_cell.toml"), name=Path(gcode).name)
    total = time.perf_counter() - t0
    for name, ts in times.items():
        ts = np.array(ts)
        print(f"{Path(gcode).stem}: {name}: {len(ts)} calls, {ts.sum():.1f} s of {total:.1f} s, longest {1000 * ts.max():.0f} ms, "
              f"99th percentile {1000 * np.percentile(ts, 99):.0f} ms")
    s = np.array(sizes)
    full = np.array(times["collide"])[s == kernel.COLLIDE_BATCH]
    print(f"  posture batches: largest {s.max()} postures; full batches of {kernel.COLLIDE_BATCH}: {len(full)}"
          + (f", longest {1000 * full.max():.0f} ms" if len(full) else ""))


def backstop(repeat: int) -> None:
    import numpy as np
    from arc3d_krl import kernel, robot as rb
    from arc3d_krl.plan import plan
    from arc3d_krl.planner import plan_and_check
    from arc3d_krl.toolpath import build_toolpath_for
    from test_home import _config
    from test_planner import wound

    assert kernel.ACTIVE, kernel.REASON
    cases = {
        "wound wrist, 8 beads (regrips)": (wound(8), _config("home_at_start = false\nhome_at_end = false")),
        "wound wrist, 8 beads, HOME at start and end": (wound(8), _config()),
        "cone.gcode, HOME at start and end": ((ROOT / "examples" / "cone.gcode").read_text(), _config()),
        "square_tube.gcode, HOME at start and end": ((ROOT / "examples" / "square_tube.gcode").read_text(), _config()),
    }
    real_init = rb.RobotScene.__init__
    for name, (text, cfg) in cases.items():
        tp = build_toolpath_for(text, cfg)
        pl, check = plan_and_check(tp, plan(tp, cfg), cfg)
        grips = sum(p.regrip is not None for p in pl.moves)
        out = {}
        for mode in ("numpy (as now)", "kernel (before the fix)"):
            def init(self, cfg_, moves, use_kernel=True, _mode=mode):
                real_init(self, cfg_, moves, use_kernel=use_kernel or _mode.startswith("kernel"))
            rb.RobotScene.__init__ = init
            best_check = best_home = np.inf
            for _ in range(repeat):
                t0 = time.perf_counter()
                c2 = rb.check_path(tp, pl, cfg)
                t1 = time.perf_counter()
                if cfg.home_at_start or cfg.home_at_end:
                    rb.home_moves(cfg, pl, c2)
                t2 = time.perf_counter()
                best_check, best_home = min(best_check, t1 - t0), min(best_home, t2 - t1)
            rb.RobotScene.__init__ = real_init
            out[mode] = (best_check, best_home, c2)
        (cn, hn, cnum), (ck, hk, cker) = out["numpy (as now)"], out["kernel (before the fix)"]
        same = cnum.view["issues"] == cker.view["issues"]
        print(f"{name}: {len(pl.moves)} moves, {grips} regrips, HOME {'yes' if cfg.home_at_start else 'no'}; "
              f"robot check {cn:.3f} s numpy / {ck:.3f} s kernel; moves to HOME {hn:.3f} s / {hk:.3f} s; "
              f"extra {1000 * (cn + hn - ck - hk):.0f} ms; same issues: {same}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["batches", "backstop"])
    ap.add_argument("gcode", nargs="?")
    ap.add_argument("--repeat", type=int, default=3)
    a = ap.parse_args()
    batches(a.gcode) if a.what == "batches" else backstop(a.repeat)


if __name__ == "__main__":
    main()
