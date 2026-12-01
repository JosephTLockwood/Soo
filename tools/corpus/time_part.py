"""End to end for a part opened from STEP / STL: where the seconds go, stage by stage.

    python time_part.py OUT.json PART[:UP] [PART[:UP] ...] [--no-kernel]

What the app does with a part, with the mock config: read the model, Suggest orientation (its
first choice is used, or the one with up = UP, e.g. vase.step:+Z), slice to G-code, then
analysis.analyze: read the G-code back into a toolpath, plan the moves, posture planning + robot
check, write the KRL preview, build the ProgramView. One part at a time; prints a row per part.
Not in it: the app's own work on the view (app/session.py, sending it to the front end).
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(os.environ.get("SOO_ROOT", Path(__file__).resolve().parents[2]))
STAGES = ("read", "orient", "slice", "toolpath", "plan", "posture+check", "krl", "view")


_SPENT: dict = {}
_PATCHED: list = []


def _timed(name, fn):
    def wrapper(*args, **kw):
        t0 = time.perf_counter()
        try:
            return fn(*args, **kw)
        finally:
            _SPENT[name] = _SPENT.get(name, 0.0) + time.perf_counter() - t0
    return wrapper


def one(spec: str) -> dict:
    from arc3d_krl import analysis, kernel, slicer
    from arc3d_krl.config import load_config

    path, _, up = spec.rpartition(":") if spec[-3:-2] == ":" else (spec, "", "")
    p = Path(path)
    cfg = load_config(ROOT / "config" / "mock_cell.toml")
    proc, dep, lim = cfg.process(), cfg.deposition(), cfg.limits()
    t = {}
    spent = _SPENT
    spent.clear()
    if not _PATCHED:  # the stages of analysis.analyze, by the functions it calls for them
        for name, attr in (("toolpath", "_toolpath"), ("plan", "plan"), ("posture+check", "optimise_and_check"), ("krl", "emit_mock")):
            setattr(analysis, attr, _timed(name, getattr(analysis, attr)))
        _PATCHED.append(True)

    t0 = time.perf_counter()
    mesh = slicer.load_model(p.name, p.read_bytes())
    t["read"] = time.perf_counter() - t0
    plate = slicer.Plate(slicer.SliceSettings.for_bead(proc.bead_width_mm, proc.bead_height_mm))
    part = plate.add_mesh(p.name, "x", mesh)
    t0 = time.perf_counter()
    cands = [c for c in slicer.suggest_orientation(part, plate.settings, (lim.min_xyz, lim.max_xyz)) if "error" not in c]
    t["orient"] = time.perf_counter() - t0
    if up:
        cands = [c for c in cands if c["up"] == up]
    part.update({"up": cands[0]["up"], "rotate_deg": cands[0]["rotate_deg"]})
    t0 = time.perf_counter()
    res = slicer.run(plate, dep)
    t["slice"] = time.perf_counter() - t0
    t0 = time.perf_counter()
    view = analysis.analyze(res.text, cfg, name=p.stem + ".gcode")
    whole = time.perf_counter() - t0
    t.update(spent)
    t["view"] = whole - sum(spent.values())
    opt = (view.get("robot") or {}).get("optimiser") or {}
    return {"part": p.stem + (f" ({up} up)" if up else ""), "kernel": bool(kernel.ACTIVE), "up": cands[0]["up"],
            "moves": len(view.get("moves") or []), "chains": opt.get("chains") or 0,
            "seconds": {k: round(t.get(k, 0.0), 2) for k in STAGES}, "total_s": round(sum(t.get(k, 0.0) for k in STAGES), 2)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("parts", nargs="+")
    ap.add_argument("--no-kernel", action="store_true")
    a = ap.parse_args()
    if a.no_kernel:
        os.environ["ARC3D_NO_KERNEL"] = "1"
    sys.path.insert(0, str(ROOT / "src"))
    print(f"| {'part':24s} | {'moves':>6s} | {'chains':>6s} | " + " | ".join(f"{s:>13s}" for s in STAGES) + " |  total s |", flush=True)
    rows = []
    for spec in a.parts:
        r = one(spec)
        rows.append(r)
        tot = r["total_s"]
        print(f"| {r['part']:24s} | {r['moves']:6d} | {r['chains']:6d} | "
              + " | ".join(f"{r['seconds'][s]:6.1f} {100 * r['seconds'][s] / tot:4.0f} %" for s in STAGES) + f" | {tot:8.1f} |", flush=True)
        Path(a.out).write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
