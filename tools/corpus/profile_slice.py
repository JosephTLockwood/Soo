"""Where slicing a part spends its time: Suggest orientation and slicer.run under cProfile.

    python profile_slice.py PART[:UP] [--top 14]

Prints, for each of the two, the seconds and the functions with the most own time, marked by
where they live: "soo" (arc3d_krl's Python), "numpy", or the compiled library that does the work
(shapely / GEOS, trimesh, pyclipper, scipy, networkx is Python). Time in a compiled library is
not something a Rust port of Soo's code would shorten.
"""
import argparse
import cProfile
import os
import pstats
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(os.environ.get("SOO_ROOT", Path(__file__).resolve().parents[2]))


def where(func) -> str:
    file, _, name = func
    f = file.replace("\\", "/")
    if "/arc3d_krl/" in f:
        return "soo"
    for lib in ("shapely", "trimesh", "scipy", "networkx", "numpy", "pyclipper", "cascadio"):
        if f"/{lib}/" in f or lib in name:
            return lib
    if file == "~":
        return "numpy" if "numpy" in name or "ufunc" in name or "ndarray" in name else "python builtins"
    return "python stdlib"


def report(title: str, prof: cProfile.Profile, top: int) -> None:
    st = pstats.Stats(prof).stats
    total = max(v[3] for v in st.values())
    by = defaultdict(float)
    for f, v in st.items():
        by[where(f)] += v[2]
    print(f"\n{title}: {total:.1f} s under the profiler. Own time by where the code lives:")
    print("  " + ", ".join(f"{k} {100 * v / total:.0f} %" for k, v in sorted(by.items(), key=lambda kv: -kv[1]) if v / total >= 0.005))
    for f, v in sorted(st.items(), key=lambda kv: -kv[1][2])[:top]:
        name = f"{Path(f[0]).stem}.{f[2]}" if f[0] != "~" else f[2]
        print(f"  {100 * v[2] / total:5.1f} %  {v[2]:7.2f} s  {v[1]:8d} calls  [{where(f)}] {name[:80]}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("part")
    ap.add_argument("--top", type=int, default=14)
    a = ap.parse_args()
    sys.path.insert(0, str(ROOT / "src"))
    from arc3d_krl import slicer
    from arc3d_krl.config import load_config

    path, _, up = a.part.rpartition(":") if a.part[-3:-2] == ":" else (a.part, "", "")
    p = Path(path)
    cfg = load_config(ROOT / "config" / "mock_cell.toml")
    proc, dep, lim = cfg.process(), cfg.deposition(), cfg.limits()
    mesh = slicer.load_model(p.name, p.read_bytes())
    plate = slicer.Plate(slicer.SliceSettings.for_bead(proc.bead_width_mm, proc.bead_height_mm))
    part = plate.add_mesh(p.name, "x", mesh)
    prof = cProfile.Profile()
    prof.enable()
    cands = [c for c in slicer.suggest_orientation(part, plate.settings, (lim.min_xyz, lim.max_xyz)) if "error" not in c]
    prof.disable()
    report(f"{p.stem}: Suggest orientation", prof, a.top)
    if up:
        cands = [c for c in cands if c["up"] == up]
    part.update({"up": cands[0]["up"], "rotate_deg": cands[0]["rotate_deg"]})
    prof = cProfile.Profile()
    prof.enable()
    slicer.run(plate, dep)
    prof.disable()
    report(f"{p.stem} ({cands[0]['up']} up): slicer.run", prof, a.top)


if __name__ == "__main__":
    main()
