"""KUKA frame math (pure Python, no numpy needed at this size).

KUKA A/B/C are Z-Y'-X'' intrinsic Euler angles in degrees:
    R = Rz(A) * Ry(B) * Rx(C)
A FRAME {X,Y,Z,A,B,C} maps coordinates in the child frame to the parent frame.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import cached_property

Vec3 = tuple[float, float, float]
Mat3 = tuple[Vec3, Vec3, Vec3]


def _rz(deg: float) -> Mat3:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _ry(deg: float) -> Mat3:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rx(deg: float) -> Mat3:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def matmul(m: Mat3, n: Mat3) -> Mat3:
    return tuple(  # type: ignore[return-value]
        tuple(sum(m[i][k] * n[k][j] for k in range(3)) for j in range(3)) for i in range(3)
    )


def matvec(m: Mat3, v: Vec3) -> Vec3:
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))  # type: ignore[return-value]


def abc_to_matrix(a: float, b: float, c: float) -> Mat3:
    return matmul(matmul(_rz(a), _ry(b)), _rx(c))


def matrix_to_abc(m: Mat3) -> tuple[float, float, float]:
    """Inverse of abc_to_matrix. At gimbal lock (B = +/-90) C is set to 0."""
    sb = -m[2][0]
    sb = max(-1.0, min(1.0, sb))
    b = math.degrees(math.asin(sb))
    if abs(abs(sb) - 1.0) < 1e-9:
        c = 0.0
        a = math.degrees(math.atan2(-m[0][1], m[1][1]))
    else:
        a = math.degrees(math.atan2(m[1][0], m[0][0]))
        c = math.degrees(math.atan2(m[2][1], m[2][2]))
    return a, b, c


@dataclass(frozen=True)
class Frame:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0

    @cached_property  # frozen dataclass: computed once per frame, never changes
    def rotation(self) -> Mat3:
        return abc_to_matrix(self.a, self.b, self.c)

    def apply(self, p: Vec3) -> Vec3:
        """Transform a point from this frame's child coordinates into its parent."""
        r = matvec(self.rotation, p)
        return (r[0] + self.x, r[1] + self.y, r[2] + self.z)

    def compose(self, child: "Frame") -> "Frame":
        """self : child  (KRL ':' operator)."""
        pos = self.apply((child.x, child.y, child.z))
        a, b, c = matrix_to_abc(matmul(self.rotation, child.rotation))
        return Frame(*pos, a, b, c)

    def inverse(self) -> "Frame":
        """The frame mapping parent coordinates back into this frame (KRL INV_POS)."""
        r = self.rotation
        rt: Mat3 = tuple(tuple(r[j][i] for j in range(3)) for i in range(3))  # type: ignore[assignment]
        pos = matvec(rt, (-self.x, -self.y, -self.z))
        a, b, c = matrix_to_abc(rt)
        return Frame(*pos, a, b, c)


AXIS_VECTORS: dict[str, Vec3] = {
    "+X": (1.0, 0.0, 0.0),
    "-X": (-1.0, 0.0, 0.0),
    "+Y": (0.0, 1.0, 0.0),
    "-Y": (0.0, -1.0, 0.0),
    "+Z": (0.0, 0.0, 1.0),
    "-Z": (0.0, 0.0, -1.0),
}
