"""Time (and optionally profile) the analysis of G-code files already sliced by run_corpus.py, and
fingerprint the result, so two implementations can be compared on speed and on output.

    python time_gcode.py OUT_DIR GCODE_DIR [--only name,name] [--profile] [--no-kernel] [--jobs 1]

For each GCODE_DIR/<part>.gcode writes OUT_DIR/<part>.json: analysis seconds, whether the Rust
kernel was used, the planner's counts, and sha256 fingerprints of the whole ProgramView and of the
KRL preview. With --profile also OUT_DIR/<part>.prof (cProfile) and <part>.profile.txt (the top
functions by own time and by cumulative time). --no-kernel sets ARC3D_NO_KERNEL=1 (pure numpy).
Time one part at a time (--jobs 1) with nothing else running before comparing speed.
"""
import argparse
import cProfile
import hashlib
import io
import json
import os
import pstats
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(os.environ.get("SOO_ROOT", Path(__file__).resolve().parents[2]))


_STAMP = re.compile(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\+00:00")


def _sha(obj) -> str:
    """Fingerprint of a view: everything but the time of day the KRL header was written and which
    implementation (numpy or the Rust kernel) planned it."""
    if isinstance(obj, dict) and isinstance(obj.get("robot"), dict):
        obj = {**obj, "robot": {k: v for k, v in obj["robot"].items() if k != "implementation"}}
    return hashlib.sha256(_STAMP.sub("<generated_at>", json.dumps(obj, sort_keys=True, default=str)).encode()).hexdigest()


def one(gcode: str, out: str, profile: bool) -> dict:
    sys.path.insert(0, str(ROOT / "src"))
    from arc3d_krl.analysis import analyze
    from arc3d_krl.config import load_config

    try:
        from arc3d_krl import kernel
        used = kernel.ACTIVE
    except ImportError:
        used = False
    name = Path(gcode).stem
    cfg = load_config(ROOT / "config" / "mock_cell.toml")
    text = Path(gcode).read_text()
    prof = cProfile.Profile() if profile else None
    t0 = time.perf_counter()
    if prof:
        prof.enable()
    view = analyze(text, cfg, name=name + ".gcode")
    if prof:
        prof.disable()
    secs = time.perf_counter() - t0
    robot = view.get("robot") or {}
    opt = robot.get("optimiser") or {}
    krl = view.get("krl")
    rec = {
        "part": name,
        "kernel": bool(used),
        "analysis_s": round(secs, 2),
        "moves": len(view.get("moves") or []),
        "planner": {k: opt.get(k) for k in ("chains", "regrips", "searches", "no_pose_moves", "check_disagrees_moves")},
        "errors": sum(1 for i in robot.get("issues", []) if i["severity"] == "error"),
        "view_sha256": _sha(view),
        "krl_sha256": _sha(krl),
    }
    Path(out, f"{name}.json").write_text(json.dumps(rec, indent=1))
    if prof:
        prof.dump_stats(str(Path(out, f"{name}.prof")))
        buf = io.StringIO()
        buf.write(f"{name}: {secs:.1f} s under cProfile, {rec['moves']} moves, planner {rec['planner']}\n\n")
        for key in ("tottime", "cumulative"):
            st = pstats.Stats(prof, stream=buf)
            st.strip_dirs().sort_stats(key).print_stats(45)
        Path(out, f"{name}.profile.txt").write_text(buf.getvalue())
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("gcode_dir")
    ap.add_argument("--only", default="")
    ap.add_argument("--profile", action="store_true")
    ap.add_argument("--no-kernel", action="store_true")
    ap.add_argument("--jobs", type=int, default=1)
    a = ap.parse_args()
    if a.no_kernel:
        os.environ["ARC3D_NO_KERNEL"] = "1"
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    files = sorted(Path(a.gcode_dir).glob("*.gcode"))
    if a.only:
        keep = a.only.split(",")
        files = [f for f in files if f.stem in keep]
    with ProcessPoolExecutor(a.jobs) as ex:
        for r in ex.map(one, [str(f) for f in files], [str(out)] * len(files), [a.profile] * len(files)):
            print(f"{r['part']:24s} kernel {r['kernel']!s:5} analysis {r['analysis_s']:7.2f}s moves {r['moves']:6d} "
                  f"planner {r['planner']} errors {r['errors']} view {r['view_sha256'][:12]} krl {r['krl_sha256'][:12]}", flush=True)


if __name__ == "__main__":
    main()
