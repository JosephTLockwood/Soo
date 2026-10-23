"""Per-move torch orientation in Soo's G-code dialect (pure Python, like frames.py).

Encoding (docs/ARCHITECTURE.md, "Tool orientation in G-code"):

    TX TY TZ   tool axis: a unit vector in the WORK frame (the G-code's own frame) pointing
               from the wire tip up the torch, away from the work (the APT / CL-data sense:
               a vertical torch above the part is TX0 TY0 TZ1). All three on the same line.
    TR         turn about that axis, degrees, right-handed about the tool axis, measured from
               the reference direction ref(axis) below. Optional: without TR the turn is FREE
               and is chosen later (the configured [orientation]'s turn, or the pose optimiser).

ref(axis) is work +X with its component along the axis removed (normalised); for an axis
within 1e-6 of +-X it is work +Y. These words never mean NX A/B/C (rotary axes, which do not
map onto KUKA A/B/C and stay refused) and never I/J/K (arc centres here).

The TOOL frame then follows from [tool] torch_axis: the torch axis (the wire direction, out of
the torch towards the work) points along -axis, and a fixed perpendicular tool axis PERP points
along the turned reference. For KUKA's usual torch_axis = +X that perpendicular axis is tool +Z,
so the vertical torch with TR0 is A0 B90 C0 in the work frame, the mock [orientation].
"""

from __future__ import annotations

import math

from .frames import AXIS_VECTORS, Mat3, Vec3

UNIT_TOLERANCE = 1e-3  # |(TX, TY, TZ)| must be within this of 1 (then it is normalised)
_PARALLEL = 1e-6

# The tool axis kept perpendicular to the wire and turned by TR, for each torch_axis.
PERP_FOR_TORCH_AXIS: dict[str, str] = {"+X": "+Z", "-X": "+Z", "+Y": "+X", "-Y": "+X", "+Z": "+X", "-Z": "+X"}


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _scale(a: Vec3, k: float) -> Vec3:
    return (a[0] * k, a[1] * k, a[2] * k)


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm(a: Vec3) -> float:
    return math.sqrt(_dot(a, a))


def unit(a: Vec3) -> Vec3:
    n = _norm(a)
    return _scale(a, 1.0 / n)


def reference(axis: Vec3) -> Vec3:
    """ref(axis): the TR = 0 direction, perpendicular to the (unit) axis."""
    for base in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)):
        r = _sub(base, _scale(axis, _dot(base, axis)))
        if _norm(r) > _PARALLEL:
            return unit(r)
    raise AssertionError("unreachable: an axis cannot be parallel to both X and Y")


def turned(axis: Vec3, turn_deg: float) -> Vec3:
    """ref(axis) turned by turn_deg, right-handed about the axis."""
    r = reference(axis)
    t = math.radians(turn_deg)
    return unit(_sub(_scale(r, math.cos(t)), _scale(_cross(r, axis), math.sin(t))))


def turn_of(axis: Vec3, direction: Vec3) -> float | None:
    """The TR (deg, in (-180, 180]) whose turned reference is `direction` projected
    perpendicular to the axis; None when `direction` is (nearly) along the axis."""
    p = _sub(direction, _scale(axis, _dot(direction, axis)))
    if _norm(p) < 1e-9:
        return None
    p = unit(p)
    r = reference(axis)
    t = math.degrees(math.atan2(_dot(_cross(r, p), axis), _dot(r, p)))
    return 180.0 if t <= -180.0 else t


def tilt_deg(axis: Vec3) -> float:
    """Angle between the tool axis and work +Z (0 = vertical torch above the work)."""
    return math.degrees(math.acos(max(-1.0, min(1.0, axis[2]))))


def tool_rotation(axis: Vec3, turn_deg: float, torch_axis: str) -> Mat3:
    """Rotation of the TOOL frame in the work frame (columns = tool X, Y, Z in work coordinates)
    for a unit tool axis and turn: tool `torch_axis` -> -axis, tool PERP -> turned(axis, turn)."""
    w_tool = AXIS_VECTORS[torch_axis]
    p_tool = AXIS_VECTORS[PERP_FOR_TORCH_AXIS[torch_axis]]
    w_work = _scale(axis, -1.0)
    p_work = turned(axis, turn_deg)
    # Third pair: tool (w x p) -> work (w x p); a rotation maps cross products to cross products.
    q_tool, q_work = _cross(w_tool, p_tool), _cross(w_work, p_work)
    # R = sum over the orthonormal pairs of work_vec (outer) tool_vec.
    pairs = ((w_tool, w_work), (p_tool, p_work), (q_tool, q_work))
    return tuple(tuple(sum(wk[i] * tl[j] for tl, wk in pairs) for j in range(3)) for i in range(3))  # type: ignore[return-value]


def default_turn(axis: Vec3, default_rotation: Mat3, torch_axis: str) -> float:
    """The turn of a FREE axis: the one that keeps the configured [orientation]'s PERP tool
    axis (default_rotation: tool frame in the work frame) as close as possible. When that
    direction is along the requested axis (no turn is closer than another), 0."""
    p_tool = AXIS_VECTORS[PERP_FOR_TORCH_AXIS[torch_axis]]
    p_cfg = tuple(sum(default_rotation[i][k] * p_tool[k] for k in range(3)) for i in range(3))
    t = turn_of(axis, p_cfg)  # type: ignore[arg-type]
    return 0.0 if t is None else t
