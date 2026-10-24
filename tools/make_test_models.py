"""Generate test PART MODELS (binary STL) for support-free printing with a tilted torch.

    hollow_cube_60.stl   60 mm cube, 4 mm walls all round, closed top: the walls build straight
                         up, then the roof has to close over 52 mm of open space
    ramp_30.stl          single-bead walls (5 mm thick, 60 mm long, 40 mm tall) leaning
    ramp_45.stl          30, 45 and 60 deg from vertical: each layer overhangs the one below
    ramp_60.stl          by layer height x tan(angle)

Each part is centred on G-code 0,0 (the table centre in the mock config), bottom at Z 0, in mm.
Drop them on Soo (or Open...) to slice them. Like tools/make_test_parts.py these are made-up
test parts, not qualified weld parameters.

    python tools/make_test_models.py [out_dir]       (default: examples/parts/)
"""

from __future__ import annotations

import math
import struct
import sys
from pathlib import Path

CUBE_MM = 60.0
CUBE_WALL_MM = 4.0
RAMP_ANGLES_DEG = (30, 45, 60)
RAMP_THICK_MM = 5.0
RAMP_LENGTH_MM = 60.0
RAMP_HEIGHT_MM = 40.0


def hexahedron(bottom, top):
    """12 outward triangles of a solid with bottom quad (4 points, counter-clockwise seen from
    above) and the matching top quad."""
    c = list(bottom) + list(top)
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return [t for a, b, cc, d in quads for t in ((c[a], c[b], c[cc]), (c[a], c[cc], c[d]))]


def box(x0, y0, z0, x1, y1, z1):
    return hexahedron([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)],
                      [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)])


def hollow_cube() -> list:
    """The outer box, facing out, and the closed cavity inside it, facing in (towards the void):
    two closed shells, the way a CAD export of a hollow solid looks."""
    h, s, t = CUBE_MM / 2, CUBE_MM, CUBE_WALL_MM
    cavity = box(-h + t, -h + t, t, h - t, h - t, s - t)
    return box(-h, -h, 0, h, h, s) + [(a, c, b) for a, b, c in cavity]


def ramp(angle_deg: float) -> list:
    """A wall RAMP_THICK_MM thick leaning towards +X: the top is shifted by height x tan(angle).
    Centred on 0,0 at mid-height."""
    shift = RAMP_HEIGHT_MM * math.tan(math.radians(angle_deg))
    x0, t, y = -shift / 2 - RAMP_THICK_MM / 2, RAMP_THICK_MM, RAMP_LENGTH_MM / 2
    bottom = [(x0, -y, 0.0), (x0 + t, -y, 0.0), (x0 + t, y, 0.0), (x0, y, 0.0)]
    top = [(x + shift, yy, RAMP_HEIGHT_MM) for x, yy, _ in bottom]
    return hexahedron(bottom, top)


def stl(tris) -> bytes:
    out = bytearray(b"Soo test part (tools/make_test_models.py)".ljust(80)) + struct.pack("<I", len(tris))
    for t in tris:
        out += struct.pack("<3f", 0.0, 0.0, 0.0) + b"".join(struct.pack("<3f", *v) for v in t) + b"\0\0"
    return bytes(out)


def models() -> dict[str, bytes]:
    out = {"hollow_cube_60.stl": stl(hollow_cube())}
    for a in RAMP_ANGLES_DEG:
        out[f"ramp_{a}.stl"] = stl(ramp(a))
    return out


def main() -> None:
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "examples" / "parts"
    out.mkdir(parents=True, exist_ok=True)
    for name, data in models().items():
        (out / name).write_bytes(data)
        print(f"wrote {out / name} ({(len(data) - 84) // 50} triangles)")


if __name__ == "__main__":
    main()
