"""Generate test G-code for thin-walled WAAM parts: round tube, square tube, cone frustum.

Single-bead walls, planar layers, 2 in (50.8 mm) tall, centred on G-code 0,0 (the table centre
in the mock config). The dialect is what Soo reads today: G21 G90 G17, G0/G1/G2/G3, and the
deposition markers M100 (start) / M101 (stop) on their own lines.

    python tools/make_test_parts.py [out_dir]       (default: examples/)

These are made-up test parts, not NX output and not qualified weld parameters.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

HEIGHT_MM = 50.8  # 2 in
LAYERS = 25
LAYER_MM = HEIGHT_MM / LAYERS  # 2.032 mm, close to the mock bead height
WELD_F = 480.0  # mm/min weld travel speed (inside the mock 120..1200 mm/min band)
DESCENT_F = 1200.0  # mm/min for the short G1 descent onto the start point
LIFT_MM = 5.0  # clearance above the last layer for travel moves
SEAM_STEP_DEG = 37.0  # rotate the start point every layer so seams don't stack


def n(v: float) -> str:
    s = f"{v:.3f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


class Program:
    def __init__(self, title: str, notes: list[str]):
        self.lines = [f"; {title}", *[f"; {x}" for x in notes], "G21", "G90", "G17"]
        self.z_top = 0.0
        self.started = False

    def travel_to(self, x: float, y: float, z_layer: float) -> None:
        """Lift above everything printed so far, move over, descend to the layer height."""
        safe = max(self.z_top, z_layer) + LIFT_MM
        if self.started:
            self.lines += [f"G0 Z{n(safe)}", f"G0 X{n(x)} Y{n(y)}"]
        else:
            # The robot's start pose is unknown: the first move must give X, Y and Z.
            self.lines.append(f"G0 X{n(x)} Y{n(y)} Z{n(safe)}")
            self.started = True
        self.lines.append(f"G1 Z{n(z_layer)} F{n(DESCENT_F)}")

    def bead(self, moves: list[str], z_layer: float, layer: int) -> None:
        self.lines += [f"; layer {layer + 1} of {LAYERS}, Z {n(z_layer)} mm", "M100", *moves, "M101"]
        self.z_top = max(self.z_top, z_layer)

    def finish(self) -> str:
        self.lines += [f"G0 Z{n(self.z_top + 25.0)}", "M30"]
        return "\n".join(self.lines) + "\n"


def circle_layer(p: Program, r: float, z: float, layer: int) -> None:
    a = math.radians(layer * SEAM_STEP_DEG)
    x, y = r * math.cos(a), r * math.sin(a)
    p.travel_to(x, y, z)
    # Full circle: end point = start point, centre given by I/J relative to the start.
    first = f"G3 X{n(x)} Y{n(y)} I{n(-x)} J{n(-y)} F{n(WELD_F)}"
    p.bead([first], z, layer)


def round_tube() -> str:
    r = 50.0
    p = Program(
        "ARC3D test part: round tube, 100 mm diameter (centre line), 2 in tall, single-bead wall",
        [f"{LAYERS} layers x {LAYER_MM:.3f} mm, seam rotates {SEAM_STEP_DEG:g} deg per layer, weld F{WELD_F:g} mm/min"],
    )
    for i in range(LAYERS):
        circle_layer(p, r, (i + 1) * LAYER_MM, i)
    return p.finish()


def cone() -> str:
    r0, r1 = 60.0, 30.0
    lean = math.degrees(math.atan((r0 - r1) / HEIGHT_MM))
    p = Program(
        f"ARC3D test part: hollow cone frustum, radius {r0:g} -> {r1:g} mm, 2 in tall, single-bead wall",
        [
            f"{LAYERS} layers x {LAYER_MM:.3f} mm; wall leans inward {lean:.1f} deg from vertical",
            f"(a true point can't be printed); seam rotates {SEAM_STEP_DEG:g} deg per layer, weld F{WELD_F:g} mm/min",
        ],
    )
    for i in range(LAYERS):
        t = i / (LAYERS - 1)
        circle_layer(p, r0 + (r1 - r0) * t, (i + 1) * LAYER_MM, i)
    return p.finish()


def cone_point() -> str:
    """Hollow cone closing to a point. The base is sized so the wall leans ~31 deg (about the
    limit with a vertical torch); the last layers are circles too small to shrink further
    (a bead is ~6 mm wide), so the tip is a small nub about one bead across."""
    r0, r_min = 30.0, 1.0
    lean = math.degrees(math.atan(r0 / HEIGHT_MM))
    p = Program(
        f"ARC3D test part: hollow cone to a point, base radius {r0:g} mm, 2 in tall, single-bead wall",
        [
            f"{LAYERS} layers x {LAYER_MM:.3f} mm; wall leans inward {lean:.1f} deg from vertical; the tip closes as",
            f"circles of at least {r_min:g} mm radius (a bead can't be narrower than itself); weld F{WELD_F:g} mm/min.",
            "The last layers are tiny and heat up fast: on the real cell they need cooling time between layers.",
        ],
    )
    for i in range(LAYERS):
        z = (i + 1) * LAYER_MM
        circle_layer(p, max(r0 * (1 - z / HEIGHT_MM), r_min), z, i)
    return p.finish()


def square_tube() -> str:
    half, rc = 50.0, 10.0  # 100 x 100 mm centre line, 10 mm corner radius
    s = half - rc
    # Counter-clockwise loop as (kind, x, y, i, j) segments starting at the middle of the +X side.
    # Each corner is a G3 quarter arc; I/J are relative to the arc's start point.
    loop = [
        ("G1", half, s, 0, 0), ("G3", s, half, -rc, 0),
        ("G1", -s, half, 0, 0), ("G3", -half, s, 0, -rc),
        ("G1", -half, -s, 0, 0), ("G3", -s, -half, rc, 0),
        ("G1", s, -half, 0, 0), ("G3", half, -s, 0, rc),
        ("G1", half, 0.0, 0, 0),
    ]
    sides = [(half, 0.0), (0.0, half), (-half, 0.0), (0.0, -half)]  # mid-side start points, CCW
    p = Program(
        "ARC3D test part: square tube, 100 x 100 mm (centre line), 10 mm corner radius, 2 in tall",
        [f"{LAYERS} layers x {LAYER_MM:.3f} mm, start moves to the next side each layer, weld F{WELD_F:g} mm/min"],
    )
    for i in range(LAYERS):
        z = (i + 1) * LAYER_MM
        k = i % 4  # rotate the whole loop by k quarter turns: start on a different side
        rot = lambda x, y: [(x, y), (-y, x), (-x, -y), (y, -x)][k]  # noqa: E731
        sx, sy = rot(*sides[0])
        p.travel_to(sx, sy, z)
        moves = []
        for idx, (kind, x, y, ii, jj) in enumerate(loop):
            x, y = rot(x, y)
            f = f" F{n(WELD_F)}" if idx == 0 else ""
            if kind == "G1":
                moves.append(f"G1 X{n(x)} Y{n(y)}{f}")
            else:
                ii, jj = rot(ii, jj)
                moves.append(f"G3 X{n(x)} Y{n(y)} I{n(ii)} J{n(jj)}{f}")
        p.bead(moves, z, i)
    return p.finish()


def main() -> None:
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "examples"
    out.mkdir(parents=True, exist_ok=True)
    for name, text in (("round_tube.gcode", round_tube()), ("square_tube.gcode", square_tube()), ("cone.gcode", cone()),
                       ("cone_point.gcode", cone_point())):
        (out / name).write_bytes(text.encode("ascii"))
        print(f"wrote {out / name} ({text.count(chr(10))} lines)")


if __name__ == "__main__":
    main()
