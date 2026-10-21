"""Generate a simplified Lake Superior silhouette as an SVG path (for the icon).

Shoreline points are approximate (lon, lat), traced by hand at icon resolution, projected
equirectangular with cos(47.5 deg) and smoothed with Catmull-Rom splines.
"""

import math
import sys

SHORE = [
    (-92.10, 46.78), (-91.67, 47.02), (-91.0, 47.35), (-90.33, 47.75), (-89.68, 47.96),
    (-89.30, 48.30), (-89.0, 48.45), (-88.45, 48.62), (-88.25, 48.95), (-87.50, 48.84),
    (-86.95, 48.76), (-86.40, 48.72), (-85.90, 48.35), (-85.40, 47.98), (-84.90, 47.92),
    (-84.65, 47.45), (-84.60, 47.00), (-84.50, 46.62), (-84.55, 46.47), (-84.75, 46.50),
    (-84.96, 46.77), (-85.50, 46.70), (-86.00, 46.67), (-86.65, 46.45), (-87.40, 46.53),
    (-87.75, 46.83), (-88.10, 46.88), (-88.40, 46.80), (-88.45, 47.00), (-88.10, 47.25),
    (-87.85, 47.45), (-88.40, 47.38), (-88.75, 47.15), (-89.30, 46.88), (-89.95, 46.75),
    (-90.45, 46.65), (-90.80, 46.62), (-90.80, 46.92), (-91.15, 46.85), (-91.60, 46.72),
    (-92.05, 46.68),
]
ISLE_ROYALE = [(-89.20, 47.86), (-88.95, 47.97), (-88.45, 48.17), (-88.40, 48.12), (-88.90, 47.92), (-89.15, 47.84)]

K = 0.676  # cos(47.5 deg)


def project(pts, scale, ox, oy, lon0=-92.2, lat0=49.05):
    return [(ox + (lon - lon0) * K * scale, oy + (lat0 - lat) * scale) for lon, lat in pts]


def smooth_path(p, closed=True, t=0.5):
    n = len(p)
    d = f"M{p[0][0]:.1f} {p[0][1]:.1f}"
    for i in range(n if closed else n - 1):
        p0, p1, p2, p3 = p[(i - 1) % n], p[i], p[(i + 1) % n], p[(i + 2) % n]
        c1 = (p1[0] + (p2[0] - p0[0]) * t / 3, p1[1] + (p2[1] - p0[1]) * t / 3)
        c2 = (p2[0] - (p3[0] - p1[0]) * t / 3, p2[1] - (p3[1] - p1[1]) * t / 3)
        d += f" C{c1[0]:.1f} {c1[1]:.1f} {c2[0]:.1f} {c2[1]:.1f} {p2[0]:.1f} {p2[1]:.1f}"
    return d + (" Z" if closed else "")


if __name__ == "__main__":
    scale, ox, oy = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
    shore = project(SHORE, scale, ox, oy)
    print(smooth_path(shore))
    print(smooth_path(project(ISLE_ROYALE, scale, ox, oy)))
    sault = project([(-84.48, 46.50)], scale, ox, oy)[0]
    print(f"{sault[0]:.1f} {sault[1]:.1f}")
    xs = [x for x, _ in shore]; ys = [y for _, y in shore]
    print(f"bbox {min(xs):.1f} {min(ys):.1f} {max(xs):.1f} {max(ys):.1f}")
