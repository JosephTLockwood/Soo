"""Where the time of an analysis goes, as a tree, from the cProfile files time_gcode.py --profile writes.

    python profile_tree.py OUT_DIR/part.prof [more.prof ...] [--min 1.0] [--depth 10] [--md]

Each line is one function as called from the one above it: seconds and share of the whole
analysis (cumulative: itself and everything it calls from there), and its own seconds. Only
arc3d_krl's functions and the Rust kernel's are opened further; numpy and the standard library
are leaves and are summed into "own + library" of their caller. Functions under --min percent
are left out. The profiler adds its own cost to every Python call (most where many small calls
are made), so read shares, not seconds.
"""
import argparse
import pstats
from collections import defaultdict
from pathlib import Path


def is_ours(func) -> bool:
    file, _, name = func
    f = file.replace("\\", "/")
    return "/arc3d_krl/" in f or "arc3d_kernel" in name or "builtins.Scene" in name


def label(func) -> str:
    file, line, name = func
    if file == "~":
        return name.replace("{", "").replace("}", "").replace("built-in method ", "").replace("method ", "")
    return f"{Path(file).stem}.{name}"


def tree(path: str, min_pct: float, depth: int, md: bool) -> list[str]:
    st = pstats.Stats(path).stats  # func -> (cc, nc, tt, ct, callers{caller: (cc, nc, tt, ct)})
    children = defaultdict(list)
    for func, (_, _, _, _, callers) in st.items():
        for caller, (_, nc, tt, ct) in callers.items():
            children[caller].append((func, nc, tt, ct))
    root = next(f for f in st if f[2] == "analyze" and f[0].replace("\\", "/").endswith("arc3d_krl/analysis.py"))
    total = st[root][3]
    out = []
    head = f"{Path(path).stem}: {total:.1f} s under the profiler"
    out.append(f"\n**{head}**\n" if md else head)
    if md:
        out += ["| function, as called from the one above | calls | s | share | own s |", "|---|---:|---:|---:|---:|"]

    def walk(func, calls, ct, level, seen):
        own = st[func][2] if level == 0 else None
        kids = sorted(children.get(func, []), key=lambda c: -c[3])
        # time in this function from this caller that is not in arc3d_krl / kernel callees
        ours = [k for k in kids if is_ours(k[0]) and k[0] not in seen]
        if level == 0:
            scale = 1.0
        else:  # a function called from several places: its callees' time in proportion to this caller's share
            scale = ct / st[func][3] if st[func][3] > 0 else 0.0
        own = max(ct - sum(k[3] for k in ours) * scale, 0.0)
        name = ("&nbsp;&nbsp;" if md else "  ") * level + label(func)
        if md:
            out.append(f"| {name} | {calls} | {ct:.2f} | {100 * ct / total:.1f} % | {own:.2f} |")
        else:
            out.append(f"{name:62s} {calls:8d} {ct:8.2f} s {100 * ct / total:5.1f} %   own + library {own:7.2f} s")
        if level >= depth:
            return
        for k, nc, _, kct in ours:
            part = kct * scale
            if 100 * part / total >= min_pct:
                walk(k, max(1, round(nc * scale)), part, level + 1, seen | {func})

    walk(root, 1, total, 0, frozenset())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("prof", nargs="+")
    ap.add_argument("--min", type=float, default=1.0)
    ap.add_argument("--depth", type=int, default=10)
    ap.add_argument("--md", action="store_true")
    a = ap.parse_args()
    for p in a.prof:
        print("\n".join(tree(p, a.min, a.depth, a.md)))


if __name__ == "__main__":
    main()
