"""Slice and analyse every part in ./parts (plus the three reference parts) with the mock config,
each in Suggest orientation's first choice; a few parts at a time in separate processes.

    python run_corpus.py OUT_DIR [--jobs 4] [--only name,name]

Writes OUT_DIR/<part>.json and prints one table row per part.
"""
import argparse
import json
import sys
import time
import traceback
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import os
ROOT = Path(os.environ.get("SOO_ROOT", Path(__file__).resolve().parents[2]))
HERE = Path(__file__).parent
REFERENCE = {"anchor": Path(r"C:\Users\joeoj\Downloads\LSSU_Anchor.step"),
             "benchy": Path(r"C:\Users\joeoj\Downloads\benchy.step"),
             "vase": Path(r"C:\Users\joeoj\Downloads\vase.step"),
             "vase_lying": Path(r"C:\Users\joeoj\Downloads\vase.step")}


def one(name: str, path: str, out: str) -> dict:
    sys.path.insert(0, str(ROOT / "src"))
    from arc3d_krl import slicer
    from arc3d_krl.analysis import analyze
    from arc3d_krl.config import load_config

    rec = {"part": name}
    try:
        cfg = load_config(ROOT / "config" / "mock_cell.toml")
        proc, dep, lim = cfg.process(), cfg.deposition(), cfg.limits()
        p = Path(path)
        t0 = time.perf_counter()
        mesh = slicer.load_model(p.name, p.read_bytes())
        rec["read_s"] = round(time.perf_counter() - t0, 1)
        plate = slicer.Plate(slicer.SliceSettings.for_bead(proc.bead_width_mm, proc.bead_height_mm))
        part = plate.add_mesh(p.name, "x", mesh)
        cands = [c for c in slicer.suggest_orientation(part, plate.settings, (lim.min_xyz, lim.max_xyz)) if "error" not in c]
        if name == "vase":
            cands = [c for c in cands if c["up"] == "+Y"]
        if name == "vase_lying":
            cands = [c for c in cands if c["up"] == "+Z"]
        best = cands[0]
        part.update({"up": best["up"], "rotate_deg": best["rotate_deg"]})
        rec.update(up=best["up"], turn=best["rotate_deg"], fits=best.get("fits"))
        t0 = time.perf_counter()
        res = slicer.run(plate, dep)
        rec["slice_s"] = round(time.perf_counter() - t0, 1)
        rec["slice_flags"] = dict(Counter(d.code for d in res.diagnostics if d.severity.value != "info"))
        rec["max_tilt_deg"] = res.stats.get("max_tilt_deg")
        t0 = time.perf_counter()
        view = analyze(res.text, cfg, name=name + ".gcode")
        rec["analysis_s"] = round(time.perf_counter() - t0, 1)
        robot = view.get("robot") or {}
        errs = [i for i in robot.get("issues", []) if i["severity"] == "error"]
        rec["moves"] = len(view.get("moves") or [])
        opt = robot.get("optimiser") or {}
        # the planner: chains, regrips between beads, searches run, moves without a posture, and
        # moves where the check disagrees with the search (must be 0: a fault in Soo)
        rec["planner"] = {k: opt.get(k) for k in ("chains", "regrips", "searches", "no_pose_moves", "check_disagrees_moves")}
        rec["warnings"] = dict(Counter(d["code"] for d in view.get("diagnostics", []) if d.get("severity") == "warning"))
        # layer headers in the G-code: "; layer 3 of 40, Z 6 mm, 0 bead(s)"
        rec["empty_layers"] = sum(1 for l in res.text.splitlines() if l.startswith("; layer ") and l.endswith(", 0 bead(s)"))
        rec["errors"] = len(errs)
        rec["error_kinds"] = dict(Counter(i["kind"] for i in errs))
        rec["error_samples"] = [f"L{i['line']} {i['message'][:140]}" for i in errs[:12]]
        rec["blocking"] = [d["code"] for d in view.get("diagnostics", []) if d.get("severity") == "error"][:20]
        (Path(out) / f"{name}.gcode").write_text(res.text, newline="\n")
    except Exception as exc:  # report and go on
        rec["crash"] = f"{type(exc).__name__}: {exc}"
        rec["trace"] = traceback.format_exc()[-2000:]
    (Path(out) / f"{name}.json").write_text(json.dumps(rec, indent=1, default=str))
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--only", default="")
    ap.add_argument("--no-reference", action="store_true")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    todo = {} if a.no_reference else {k: str(v) for k, v in REFERENCE.items()}
    todo.update({p.stem: str(p) for p in sorted((HERE / "parts").glob("*.stl"))})
    if a.only:
        keep = set(a.only.split(","))
        todo = {k: v for k, v in todo.items() if k in keep}
    with ProcessPoolExecutor(a.jobs) as ex:
        futs = {ex.submit(one, k, v, str(out)): k for k, v in todo.items()}
        for f in futs:
            r = f.result()
            if "crash" in r:
                print(f"{r['part']:24s} CRASH {r['crash'][:150]}", flush=True)
                continue
            print(f"{r['part']:24s} {r['up']} t{r['turn']:<4g} moves {r['moves']:6d} slice {r['slice_s']:5.1f}s "
                  f"analysis {r['analysis_s']:6.1f}s tilt {r['max_tilt_deg']:4.1f} planner {r['planner']} empty layers {r['empty_layers']} errors {r['errors']} "
                  f"{r['error_kinds']} flags {r['slice_flags']}", flush=True)


if __name__ == "__main__":
    main()
