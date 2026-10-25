"""Per repair round: the error set (kind, first move, last move) and the time, for G-code files.
    python round_sets.py OUT.json file.gcode [file.gcode ...]"""
import json, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]

def one(path):
    sys.path.insert(0, str(ROOT / "src"))
    from arc3d_krl import poses, robot as rb
    from arc3d_krl.analysis import _toolpath
    from arc3d_krl.config import load_config
    from arc3d_krl.plan import plan
    import os
    poses.REPAIR_ROUNDS = int(os.environ.get("ROUNDS", poses.REPAIR_ROUNDS))
    cfg = load_config(ROOT / "config" / "mock_cell.toml")
    tp = _toolpath(Path(path).read_text(), cfg); pl = plan(tp, cfg)
    rounds = []; real = rb.check_path; t = [time.perf_counter()]
    def chk(*a):
        c = real(*a)
        now = time.perf_counter()
        rounds.append({"t": round(now - t[0], 1), "errors": sorted([i["kind"], i["move"], i.get("last_move", i["move"])]
                                                                  for i in c.view["issues"] if i["severity"] == "error")})
        t[0] = now
        return c
    poses.rb.check_path = chk
    t0 = time.perf_counter()
    poses._Optimiser(tp, pl, cfg).run()
    return Path(path).stem, {"total_s": round(time.perf_counter() - t0, 1), "rounds": rounds}

if __name__ == "__main__":
    with ProcessPoolExecutor(6) as ex:
        res = dict(ex.map(one, sys.argv[2:]))
    Path(sys.argv[1]).write_text(json.dumps(res))
    for k, v in res.items():
        print(k, v["total_s"], [len(r["errors"]) for r in v["rounds"]])
