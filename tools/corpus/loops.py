"""Tilted closed loops per part, by length, and whether robot errors fall on them.

    python loops.py OUT_DIR [bead_mm]

A bead is the G1 moves between M100 and M101; closed when it ends where it started; tilted when
any of its points has TX/TY != 0. Precession: total turn of the tool axis direction about the
vertical along the bead (deg).
"""
import json
import math
import re
import sys
from pathlib import Path

XY = re.compile(r"(?<![A-Z])([XY])(-?[\d.]+)")
T = re.compile(r"(?<![A-Z])T([XYZ])(-?[\d.]+)")


def beads(text):
    out, cur, pos, ax = [], None, {"X": 0.0, "Y": 0.0}, (0.0, 0.0, 1.0)
    for n, line in enumerate(text.split("\n"), 1):
        if line.startswith("M100"):
            cur = {"start": n, "pts": [(pos["X"], pos["Y"])], "axes": [ax]}
            continue
        if line.startswith("M101"):
            if cur:
                cur["end"] = n
                out.append(cur)
            cur = None
            continue
        if line.startswith(("G0", "G1")):
            for k, v in XY.findall(line):
                pos[k] = float(v)
            t = dict((k, float(v)) for k, v in T.findall(line))
            if t:
                ax = (t.get("X", 0.0), t.get("Y", 0.0), t.get("Z", 1.0))
            if cur is not None and line.startswith("G1"):
                cur["pts"].append((pos["X"], pos["Y"]))
                cur["axes"].append(ax)
    return out


def main():
    out = Path(sys.argv[1])
    w = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
    for js in sorted(out.glob("*.json")):
        rec = json.loads(js.read_text())
        g = out / (js.stem + ".gcode")
        if "crash" in rec or not g.exists():
            continue
        err_lines = [int(e.split()[0][1:]) for e in rec.get("error_samples", [])]
        rows = []
        for b in beads(g.read_text()):
            p = b["pts"]
            closed = len(p) > 2 and math.dist(p[0], p[-1]) < 0.05
            tilted = any(abs(a[0]) + abs(a[1]) > 1e-3 for a in b["axes"])
            if not (closed and tilted):
                continue
            length = sum(math.dist(a, c) for a, c in zip(p, p[1:]))
            dirs = [math.atan2(a[1], a[0]) for a in b["axes"] if abs(a[0]) + abs(a[1]) > 1e-3]
            prec = sum(abs((d2 - d1 + math.pi) % (2 * math.pi) - math.pi) for d1, d2 in zip(dirs, dirs[1:]))
            hit = [l for l in err_lines if b["start"] <= l <= b["end"]]
            rows.append((length, math.degrees(prec), hit, b["start"]))
        small = [r for r in rows if r[0] < 3 * w * math.pi]  # loop round a hole narrower than 3 bead widths
        print(f"{js.stem:24s} tilted loops {len(rows):4d}; shorter than 3w*pi ({3 * w * math.pi:.0f} mm): {len(small):3d}; "
              f"errors on them: {sum(len(r[2]) for r in small)}; errors on any tilted loop: {sum(len(r[2]) for r in rows)}; "
              f"robot errors total {rec.get('errors')}")
        for r in sorted(small)[:4]:
            print(f"     L{r[3]}: loop {r[0]:5.1f} mm, axis precesses {r[1]:5.0f} deg, errors {r[2]}")


if __name__ == "__main__":
    main()
