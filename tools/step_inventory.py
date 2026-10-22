#!/usr/bin/env python3
"""Stream a STEP (ISO 10303-21, AP203/AP214/AP242) file and inventory it.

Standard library only. The file is treated as untrusted data: it is parsed,
never evaluated. Run with an isolated interpreter, e.g.

    python -I tools/step_inventory.py path/to/Cell_ASM.step [--json out.json]

What it reports
---------------
* length unit(s) declared by the representation contexts
* the product / assembly tree (PRODUCT, PRODUCT_DEFINITION,
  NEXT_ASSEMBLY_USAGE_OCCURRENCE), instance names and counts
* each occurrence's placement, resolved through
  CONTEXT_DEPENDENT_SHAPE_REPRESENTATION -> REPRESENTATION_RELATIONSHIP_WITH_
  TRANSFORMATION -> ITEM_DEFINED_TRANSFORMATION -> AXIS2_PLACEMENT_3D and
  composed down the tree into world (top-assembly) transforms
* an approximate world-space axis-aligned bounding box per occurrence

Bounding-box method (approximate, documented in the output too)
---------------------------------------------------------------
For each part's own shape representation (plus representations linked to it
by plain SHAPE_REPRESENTATION_RELATIONSHIPs) the entity graph reachable from
each representation item (body) is walked; PCURVE / parameter-space geometry
is not entered. Collected are every VERTEX_POINT and, for EDGE_CURVEs whose
curve is a CIRCLE, the exact extents of full circles or 24 samples along a
trimmed arc. Surfaces with no edges (whole spheres), B-spline and ellipse
bulges between vertices are NOT accounted for, so boxes can be slightly small
for curved parts. Parts with no vertices (pure assemblies, coordinate-system
parts) have no own box. Local boxes are mapped to world by transforming their
8 corners (exact for axis-aligned rotations, conservative otherwise).

Coordinates are converted to mm using the length unit of the representation
contexts (pass --native-units to keep file units).
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import time
from array import array
from collections import Counter, defaultdict
from dataclasses import dataclass, field

# --------------------------------------------------------------------------
# Low-level record streaming
# --------------------------------------------------------------------------


def iter_records(stream):
    """Yield complete Part-21 records (text up to, not including, ';').

    Handles records spanning lines, ';' inside quoted strings ('' escapes)
    and /* comments */. Newlines carry no meaning in Part 21 and are dropped.
    """
    buf: list[str] = []
    in_str = False
    in_comment = False
    for line in stream:
        line = line.rstrip("\r\n")
        if not in_str and not in_comment and "'" not in line and "/*" not in line:
            start = 0
            while True:
                j = line.find(";", start)
                if j < 0:
                    buf.append(line[start:])
                    break
                buf.append(line[start:j])
                yield "".join(buf).strip()
                buf = []
                start = j + 1
            continue
        # slow path: character scan
        i, n, seg_start = 0, len(line), 0
        while i < n:
            c = line[i]
            if in_comment:
                if c == "*" and i + 1 < n and line[i + 1] == "/":
                    in_comment = False
                    i += 2
                    seg_start = i
                    continue
            elif in_str:
                if c == "'":
                    if i + 1 < n and line[i + 1] == "'":
                        i += 2
                        continue
                    in_str = False
            elif c == "'":
                in_str = True
            elif c == "/" and i + 1 < n and line[i + 1] == "*":
                buf.append(line[seg_start:i])
                in_comment = True
                i += 2
                continue
            elif c == ";":
                buf.append(line[seg_start:i])
                yield "".join(buf).strip()
                buf = []
                seg_start = i + 1
            i += 1
        if not in_comment:
            buf.append(line[seg_start:])
    tail = "".join(buf).strip()
    if tail:
        yield tail


# --------------------------------------------------------------------------
# Parameter parsing (only used for the comparatively few "kept" records)
# --------------------------------------------------------------------------

_TOKEN_RE = re.compile(
    r"""\s*(?:
      (?P<str>'(?:[^']|'')*')
    | (?P<ref>\#\d+)
    | (?P<enum>\.[A-Za-z0-9_]+\.)
    | (?P<num>[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)
    | (?P<kw>[A-Za-z_][A-Za-z0-9_]*)
    | (?P<bin>"[0-9A-Fa-f]*")
    | (?P<sym>[(),$*])
    )""",
    re.X,
)


class Ref(int):
    """An entity instance reference (#123)."""

    def __repr__(self):
        return f"#{int(self)}"


class Enum(str):
    pass


def _tokenize(text):
    pos, n = 0, len(text)
    while pos < n:
        m = _TOKEN_RE.match(text, pos)
        if not m or m.end() == pos:
            if text[pos:].strip() == "":
                return
            raise ValueError(f"cannot tokenize near: {text[pos:pos + 40]!r}")
        pos = m.end()
        kind = m.lastgroup
        yield kind, m.group(kind)


def decode_step_string(raw: str) -> str:
    """Decode a quoted Part-21 string literal (handles '' and \\X2\\ / \\X\\)."""
    s = raw[1:-1].replace("''", "'")

    def x2(m):
        hexs = m.group(1)
        try:
            return bytes.fromhex(hexs).decode("utf-16-be")
        except ValueError:
            return m.group(0)

    s = re.sub(r"\\X2\\([0-9A-Fa-f]*)\\X0\\", x2, s)
    s = re.sub(r"\\X\\([0-9A-Fa-f]{2})", lambda m: chr(int(m.group(1), 16)), s)
    return s.replace("\\\\", "\\")


def parse_params(text: str):
    """Parse 'NAME(args)NAME2(args)' or a bare '(args)' into nested lists.

    Returns a list of (TYPE, [args]) partial entities.
    """
    toks = list(_tokenize(text))
    pos = 0

    def value():
        nonlocal pos
        kind, tok = toks[pos]
        pos += 1
        if kind == "str":
            return decode_step_string(tok)
        if kind == "ref":
            return Ref(int(tok[1:]))
        if kind == "enum":
            return Enum(tok[1:-1])
        if kind == "num":
            return float(tok) if any(ch in tok for ch in ".eE") else int(tok)
        if kind == "bin":
            return tok
        if kind == "sym":
            if tok == "$":
                return None
            if tok == "*":
                return "*"
            if tok == "(":
                return arglist()
        if kind == "kw":  # typed parameter, e.g. LENGTH_MEASURE(1.)
            if pos < len(toks) and toks[pos] == ("sym", "("):
                pos += 1
                return (tok, arglist())
            return tok
        raise ValueError(f"unexpected token {tok!r}")

    def arglist():
        nonlocal pos
        out = []
        if toks[pos] == ("sym", ")"):
            pos += 1
            return out
        while True:
            out.append(value())
            kind, tok = toks[pos]
            pos += 1
            if tok == ")":
                return out
            if tok != ",":
                raise ValueError(f"expected ',' or ')', got {tok!r}")

    partials = []
    if toks and toks[0] == ("sym", "("):  # complex entity
        pos = 1
        while toks[pos] != ("sym", ")"):
            kind, name = toks[pos]
            if kind != "kw":
                raise ValueError(f"bad complex entity near {name!r}")
            pos += 2  # name, '('
            partials.append((name.upper(), arglist()))
    else:
        kind, name = toks[0]
        pos = 2
        partials.append((name.upper(), arglist()))
    return partials


# --------------------------------------------------------------------------
# Streaming model
# --------------------------------------------------------------------------

_REF_RE = re.compile(r"#(\d+)")
_STR_RE = re.compile(r"'(?:[^']|'')*'")
_AX_RE = re.compile(
    r"AXIS2_PLACEMENT_3D\s*\(\s*('(?:[^']|'')*')\s*,\s*(#\d+|\$)\s*,\s*(#\d+|\$)\s*,\s*(#\d+|\$)\s*\)"
)

# Simple entity types whose full text is kept for structured parsing.
KEEP_TYPES = {
    "PRODUCT",
    "PRODUCT_DEFINITION_FORMATION",
    "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE",
    "PRODUCT_DEFINITION",
    "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS",
    "PRODUCT_DEFINITION_SHAPE",
    "SHAPE_DEFINITION_REPRESENTATION",
    "NEXT_ASSEMBLY_USAGE_OCCURRENCE",
    "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
    "ITEM_DEFINED_TRANSFORMATION",
    "SHAPE_REPRESENTATION_RELATIONSHIP",
    "REPRESENTATION_RELATIONSHIP",
    "REPRESENTATION_MAP",
    "MAPPED_ITEM",
    "LENGTH_MEASURE_WITH_UNIT",
    "PRODUCT_RELATED_PRODUCT_CATEGORY",
    "PRODUCT_CATEGORY",
    # solid/body items: kept only for their names
    "MANIFOLD_SOLID_BREP",
    "BREP_WITH_VOIDS",
    "SHELL_BASED_SURFACE_MODEL",
    "FACETED_BREP",
    "GEOMETRIC_SET",
    "GEOMETRIC_CURVE_SET",
}
# Complex entities are kept if any partial name contains one of these.
KEEP_COMPLEX_HINTS = ("UNIT", "REPRESENTATION_RELATIONSHIP", "REPRESENTATION_CONTEXT", "SHAPE_REPRESENTATION")


_SHAPE_TAIL_RE = re.compile(r"#\d+\s*,([^#'()]*)\)\s*$")
AXIS_SHAPES = ("CIRCLE", "CYLINDRICAL_SURFACE", "CONICAL_SURFACE", "SPHERICAL_SURFACE", "TOROIDAL_SURFACE")


def _is_kept_simple(t: str) -> bool:
    return t in KEEP_TYPES or (t.endswith("REPRESENTATION") and "PRESENTATION_REPRESENTATION" not in t
                               and t != "DEFINITIONAL_REPRESENTATION")


class StepModel:
    """Compact in-memory index of a streamed STEP file."""

    def __init__(self):
        self.type_names: list[str] = []
        self.type_index: dict[str, int] = {}
        self.etype = array("H")          # type code per entity id (0 = absent)
        self.ref_start = array("q")      # offset into self.refs
        self.ref_len = array("i")
        self.refs = array("i")
        self.coords = array("d")         # x,y,z per id for CARTESIAN_POINT/DIRECTION
        self.has_xyz = bytearray()       # 0 none, 2/3 = dimension
        self.ax_loc = array("i")         # AXIS2_PLACEMENT_3D attribute refs (-1 = $)
        self.ax_axis = array("i")
        self.ax_ref = array("i")
        self.ax_names: dict[int, str] = {}
        # numeric parameters after the placement of axis-based geometry, e.g.
        # CIRCLE/CYLINDRICAL_SURFACE (r,), CONICAL_SURFACE (r, semi_angle), TOROIDAL_SURFACE (R, r)
        self.shape_params: dict[int, tuple] = {}
        self.flag = bytearray()          # EDGE_CURVE same_sense (1 = .T.)
        self.kept: dict[int, str] = {}   # raw text of structural records
        self.header: list[str] = []
        self.type_counts: Counter = Counter()
        self.n_records = 0
        self.max_id = 0
        self.parse_errors: list[str] = []
        self._intern("<none>")

    def _intern(self, name: str) -> int:
        code = self.type_index.get(name)
        if code is None:
            code = len(self.type_names)
            self.type_names.append(name)
            self.type_index[name] = code
        return code

    def _ensure(self, eid: int):
        if eid < len(self.etype):
            return
        grow = max(eid + 1 - len(self.etype), len(self.etype) // 2, 1 << 16)
        self.etype.extend(array("H", bytes(2 * grow)))
        self.ref_start.extend(array("q", bytes(8 * grow)))
        self.ref_len.extend(array("i", bytes(4 * grow)))
        self.coords.extend(array("d", bytes(24 * grow)))
        self.has_xyz.extend(bytes(grow))
        self.flag.extend(bytes(grow))
        neg = array("i", [-1]) * grow
        self.ax_loc.extend(neg)
        self.ax_axis.extend(neg)
        self.ax_ref.extend(neg)

    def type_of(self, eid: int) -> str:
        return self.type_names[self.etype[eid]] if 0 <= eid < len(self.etype) else "<none>"

    def refs_of(self, eid: int):
        s = self.ref_start[eid]
        return self.refs[s:s + self.ref_len[eid]]

    def xyz(self, eid: int):
        if eid < 0 or eid >= len(self.has_xyz) or not self.has_xyz[eid]:
            return None
        k = 3 * eid
        return (self.coords[k], self.coords[k + 1], self.coords[k + 2])

    def params(self, eid: int):
        text = self.kept.get(eid)
        if text is None:
            return None
        return parse_params(text)

    # ---------------------------------------------------------------- load
    def load(self, path: str, progress=None):
        in_data = False
        with open(path, "r", encoding="latin-1", newline="") as fh:
            for rec in iter_records(fh):
                if not rec:
                    continue
                if not in_data:
                    if rec == "DATA":
                        in_data = True
                    else:
                        self.header.append(rec)
                    continue
                if rec == "ENDSEC":
                    in_data = False
                    continue
                if rec[0] != "#":
                    continue
                try:
                    self._add(rec)
                except Exception as exc:  # keep going; report later
                    if len(self.parse_errors) < 50:
                        self.parse_errors.append(f"{rec[:80]!r}: {exc}")
                self.n_records += 1
                if progress and self.n_records % 500000 == 0:
                    progress(self.n_records)

    def _add(self, rec: str):
        eq = rec.index("=")
        eid = int(rec[1:eq])
        body = rec[eq + 1:].strip()
        if eid > self.max_id:
            self.max_id = eid
        self._ensure(eid)

        if body[0] == "(":
            names = re.findall(r"([A-Za-z_][A-Za-z0-9_]*)\s*\(", _STR_RE.sub("''", body))
            # top-level partial names only: drop typed-parameter keywords
            tname = "+".join(n.upper() for n in names if n.upper() not in
                             ("LENGTH_MEASURE", "PLANE_ANGLE_MEASURE", "POSITIVE_LENGTH_MEASURE",
                              "PARAMETER_VALUE", "RATIO_MEASURE"))
            tname = "(" + tname + ")"
            if any(h in tname for h in KEEP_COMPLEX_HINTS):
                self.kept[eid] = body
        else:
            p = body.find("(")
            tname = body[:p].strip().upper()
            if _is_kept_simple(tname):
                self.kept[eid] = body

        code = self._intern(tname)
        self.etype[eid] = code
        self.type_counts[tname] += 1

        stripped = _STR_RE.sub("''", body) if "'" in body else body
        rlist = [int(x) for x in _REF_RE.findall(stripped)]
        self.ref_start[eid] = len(self.refs)
        self.ref_len[eid] = len(rlist)
        if rlist:
            self.refs.extend(rlist)

        if tname == "CARTESIAN_POINT" or tname == "DIRECTION":
            i = body.rfind("(")
            j = body.find(")", i)
            vals = [float(v) for v in body[i + 1:j].split(",")]
            k = 3 * eid
            self.coords[k] = vals[0]
            self.coords[k + 1] = vals[1] if len(vals) > 1 else 0.0
            self.coords[k + 2] = vals[2] if len(vals) > 2 else 0.0
            self.has_xyz[eid] = len(vals)
        elif tname == "AXIS2_PLACEMENT_3D":
            m = _AX_RE.match(body)
            if m:
                name = decode_step_string(m.group(1))
                if name:
                    self.ax_names[eid] = name
                for arr, g in ((self.ax_loc, 2), (self.ax_axis, 3), (self.ax_ref, 4)):
                    v = m.group(g)
                    arr[eid] = int(v[1:]) if v != "$" else -1
            else:
                self.kept[eid] = body  # unusual form; parse later
        elif tname in AXIS_SHAPES:
            # e.g. CIRCLE('',#12,5.) -> numbers following the placement reference
            mt = _SHAPE_TAIL_RE.search(body)
            if mt:
                self.shape_params[eid] = tuple(float(v) for v in mt.group(1).split(","))
        elif tname == "EDGE_CURVE":
            self.flag[eid] = 1 if body.rstrip()[:-1].rstrip().endswith(".T.") else 0


# --------------------------------------------------------------------------
# Geometry helpers (4x4 row-major matrices as nested tuples)
# --------------------------------------------------------------------------

IDENTITY = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _norm(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n) if n > 1e-15 else None


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def matmul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)) for i in range(4))


def rigid_inverse(m):
    r = [[m[j][i] for j in range(3)] for i in range(3)]  # transpose
    t = (m[0][3], m[1][3], m[2][3])
    ti = [-(r[i][0] * t[0] + r[i][1] * t[1] + r[i][2] * t[2]) for i in range(3)]
    return (tuple(r[0]) + (ti[0],), tuple(r[1]) + (ti[1],), tuple(r[2]) + (ti[2],), (0.0, 0.0, 0.0, 1.0))


def apply(m, p):
    return tuple(m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3))


def frame_from_axes(loc, z, x):
    """Matrix whose columns are the x, y, z axes and translation is loc."""
    z = _norm(z) if z else (0.0, 0.0, 1.0)
    if z is None:
        z = (0.0, 0.0, 1.0)
    x = x or (1.0, 0.0, 0.0)
    xp = (x[0] - _dot(x, z) * z[0], x[1] - _dot(x, z) * z[1], x[2] - _dot(x, z) * z[2])
    xp = _norm(xp)
    if xp is None:  # ref_direction parallel to axis: pick any perpendicular
        alt = (1.0, 0.0, 0.0) if abs(z[0]) < 0.9 else (0.0, 1.0, 0.0)
        xp = _norm(_cross(_cross(z, alt), z))
    y = _cross(z, xp)
    return (
        (xp[0], y[0], z[0], loc[0]),
        (xp[1], y[1], z[1], loc[1]),
        (xp[2], y[2], z[2], loc[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def kuka_abc(m):
    """KUKA A,B,C (deg): R = Rz(A)*Ry(B)*Rx(C)."""
    b = math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0]))
    if abs(math.cos(b)) < 1e-9:
        a, c = 0.0, math.atan2(-m[1][2], m[1][1])
    else:
        a = math.atan2(m[1][0], m[0][0])
        c = math.atan2(m[2][1], m[2][2])
    return tuple(round(math.degrees(v), 4) + 0.0 for v in (a, b, c))


def det3(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def box_union(a, b):
    if a is None:
        return b
    if b is None:
        return a
    return (tuple(min(a[0][i], b[0][i]) for i in range(3)), tuple(max(a[1][i], b[1][i]) for i in range(3)))


def box_transform(m, box):
    if box is None:
        return None
    lo, hi = box
    pts = [apply(m, (x, y, z)) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    return (tuple(min(p[i] for p in pts) for i in range(3)), tuple(max(p[i] for p in pts) for i in range(3)))


# --------------------------------------------------------------------------
# Analysis
# --------------------------------------------------------------------------


@dataclass
class Occurrence:
    path: tuple            # NAUO ids from the root
    pd: int                # product_definition id
    name: str              # instance (NAUO) name
    product: str           # product name
    local: tuple           # child->parent transform
    world: tuple           # child->world transform
    geom_box_local: tuple | None
    geom_box_world: tuple | None = None
    subtree_box_world: tuple | None = None
    children: list = field(default_factory=list)
    transform_source: str = ""


class Analyzer:
    def __init__(self, m: StepModel, to_mm: bool = True):
        self.m = m
        self.to_mm = to_mm
        self.scale = 1.0          # file length unit -> output unit
        self.out_unit = "file units"
        self.warnings: list[str] = []
        self._parsed: dict[int, list] = {}
        self.by_type: dict[str, list[int]] = defaultdict(list)
        for eid in m.kept:
            self.by_type[m.type_of(eid)].append(eid)

    def p(self, eid):
        """Parsed partials of a kept record (cached)."""
        r = self._parsed.get(eid)
        if r is None:
            r = self.m.params(eid) or []
            self._parsed[eid] = r
        return r

    def args(self, eid, partial=None):
        parts = self.p(eid)
        if partial is None:
            return parts[0][1] if parts else None
        for name, a in parts:
            if name == partial:
                return a
        return None

    # ------------------------------------------------------------ units
    _SI_MM = {"MILLI": 1.0, "CENTI": 10.0, "DECI": 100.0, None: 1000.0, "KILO": 1e6, "MICRO": 1e-3}

    def _unit_mm(self, eid, depth=0):
        """(description dict) for a LENGTH_UNIT entity, including mm_per_unit."""
        parts = dict(self.p(eid))
        d = {"id": eid, "entity": self.m.type_of(eid)}
        if "SI_UNIT" in parts:
            prefix, name = parts["SI_UNIT"]
            d["si"] = f"{(prefix or '').lower()}{name.lower()}"
            d["mm_per_unit"] = self._SI_MM.get(prefix) if name == "METRE" else None
        if "CONVERSION_BASED_UNIT" in parts and depth < 4:
            cname, meas = parts["CONVERSION_BASED_UNIT"]
            d["conversion_name"] = cname
            ma = self.args(meas) if isinstance(meas, Ref) else None
            if ma:
                factor = ma[0][1][0] if isinstance(ma[0], tuple) else ma[0]
                base = self._unit_mm(int(ma[1]), depth + 1)
                d["conversion"] = f"1 {cname} = {factor} x #{int(ma[1])} ({base.get('si') or base.get('conversion_name')})"
                if base.get("mm_per_unit"):
                    d["mm_per_unit"] = float(factor) * base["mm_per_unit"]
        return d

    def units(self):
        out = []
        for eid in self.m.kept:
            t = self.m.type_of(eid)
            if t.startswith("(") and "LENGTH_UNIT" in t:
                out.append(self._unit_mm(eid))
        ctx_units = Counter()
        for eid in self.m.kept:
            t = self.m.type_of(eid)
            if t.startswith("(") and "GLOBAL_UNIT_ASSIGNED_CONTEXT" in t:
                ua = self.args(eid, "GLOBAL_UNIT_ASSIGNED_CONTEXT")
                for u in ua[0]:
                    if "LENGTH_UNIT" in self.m.type_of(u):
                        ctx_units[int(u)] += 1
        for d in out:
            d["contexts_using"] = ctx_units.get(d["id"], 0)
        return out

    # ------------------------------------------------------------ products
    def build_products(self):
        m = self.m
        self.product = {}
        for eid in self.by_type["PRODUCT"]:
            a = self.args(eid)
            self.product[eid] = {"id": a[0], "name": a[1], "description": a[2]}
        self.pdf_product = {}
        for t in ("PRODUCT_DEFINITION_FORMATION", "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"):
            for eid in self.by_type[t]:
                self.pdf_product[eid] = int(self.args(eid)[2])
        self.pd_product = {}
        for t in ("PRODUCT_DEFINITION", "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS"):
            for eid in self.by_type[t]:
                a = self.args(eid)
                self.pd_product[eid] = self.pdf_product.get(int(a[2]))
        # PDS -> definition
        self.pds_def = {eid: int(self.args(eid)[2]) for eid in self.by_type["PRODUCT_DEFINITION_SHAPE"]}
        # SDR: PD -> shape representation
        self.pd_sr = {}
        for eid in self.by_type["SHAPE_DEFINITION_REPRESENTATION"]:
            a = self.args(eid)
            d = self.pds_def.get(int(a[0]))
            if d in self.pd_product:
                if d in self.pd_sr and self.pd_sr[d] != int(a[1]):
                    self.warnings.append(f"PD #{d} has more than one SHAPE_DEFINITION_REPRESENTATION")
                self.pd_sr.setdefault(d, int(a[1]))
        self.sr_pd = {sr: pd for pd, sr in self.pd_sr.items()}
        # NAUO
        self.nauo = {}
        self.children = defaultdict(list)
        related = set()
        for eid in self.by_type["NEXT_ASSEMBLY_USAGE_OCCURRENCE"]:
            a = self.args(eid)
            rec = {"id": a[0], "name": a[1], "description": a[2], "parent": int(a[3]), "child": int(a[4]),
                   "designator": a[5] if len(a) > 5 else None}
            self.nauo[eid] = rec
            self.children[rec["parent"]].append(eid)
            related.add(rec["child"])
        # Every definition that is nobody's child is a root: the top assembly, or the part
        # itself in a single-part file. Childless roots next to an assembly are unused parts.
        self.roots = [pd for pd in self.pd_product if pd not in related]
        has_assembly = any(self.children.get(pd) for pd in self.roots)
        self.orphans = [pd for pd in self.roots if has_assembly and not self.children.get(pd)]

    def pd_label(self, pd):
        """Product name, plus the product id when it differs from the name."""
        pr = self.product.get(self.pd_product.get(pd))
        if not pr:
            return f"<PD #{pd}>"
        return pr["name"] if pr["id"] in (pr["name"], None, "") else f"{pr['name']} [id {pr['id']}]"

    def pd_name(self, pd):
        pr = self.product.get(self.pd_product.get(pd))
        return pr["name"] if pr else f"<PD #{pd}>"

    # ------------------------------------------------------------ placements
    def rep_items(self, rep):
        a = self.args(rep)
        if not a:
            return []
        items = a[1] if len(a) > 1 and isinstance(a[1], list) else []
        return [int(x) for x in items if isinstance(x, Ref)]

    def placement_matrix(self, ax, scale=None):
        """AXIS2_PLACEMENT_3D as a matrix; translation multiplied by `scale`
        (default: file length unit -> output unit)."""
        m = self.m
        if m.type_of(ax) != "AXIS2_PLACEMENT_3D":
            self.warnings.append(f"transform item #{ax} is {m.type_of(ax)}, treated as identity")
            return IDENTITY
        s = self.scale if scale is None else scale
        loc = m.xyz(m.ax_loc[ax]) or (0.0, 0.0, 0.0)
        loc = (loc[0] * s, loc[1] * s, loc[2] * s)
        z = m.xyz(m.ax_axis[ax]) if m.ax_axis[ax] >= 0 else None
        x = m.xyz(m.ax_ref[ax]) if m.ax_ref[ax] >= 0 else None
        return frame_from_axes(loc, z, x)

    def build_transforms(self):
        """NAUO id -> (child->parent matrix, source note)."""
        m = self.m
        rel_rrwt = {}
        for eid in m.kept:
            t = m.type_of(eid)
            if t.startswith("(") and "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" in t:
                rr = self.args(eid, "REPRESENTATION_RELATIONSHIP")
                tr = self.args(eid, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
                rel_rrwt[eid] = (int(rr[2]), int(rr[3]), int(tr[0]))
        self.n_rrwt = len(rel_rrwt)
        self.nauo_tf = {}
        item_cache = {}

        def items(rep):
            if rep not in item_cache:
                item_cache[rep] = set(self.rep_items(rep))
            return item_cache[rep]

        swapped = 0
        for eid in self.by_type["CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"]:
            rel, pds = (int(x) for x in self.args(eid)[:2])
            nid = self.pds_def.get(pds)
            if nid not in self.nauo:
                self.warnings.append(f"CDSR #{eid} not linked to a NAUO")
                continue
            if rel not in rel_rrwt:
                self.warnings.append(f"CDSR #{eid}: relationship #{rel} has no transformation")
                continue
            rep1, rep2, idt = rel_rrwt[rel]
            if m.type_of(idt) != "ITEM_DEFINED_TRANSFORMATION":
                self.warnings.append(f"RRWT #{rel}: operator #{idt} is {m.type_of(idt)} (unsupported)")
                continue
            ia = self.args(idt)
            it1, it2 = int(ia[2]), int(ia[3])
            child_sr = self.pd_sr.get(self.nauo[nid]["child"])
            parent_sr = self.pd_sr.get(self.nauo[nid]["parent"])
            # Determine which representation is the child's: by SDR, else by item ownership.
            if child_sr == rep1 or parent_sr == rep2:
                child_rep_is_1 = True
            elif child_sr == rep2 or parent_sr == rep1:
                child_rep_is_1 = False
                swapped += 1
            else:
                child_rep_is_1 = True
                self.warnings.append(f"NAUO #{nid}: RRWT #{rel} reps do not match child/parent SDR")
            child_rep = rep1 if child_rep_is_1 else rep2
            # Item that lives in the child rep is the 'from' frame.
            if it1 in items(child_rep) or it2 not in items(child_rep):
                from_it, to_it = it1, it2
            else:
                from_it, to_it = it2, it1
            mat = matmul(self.placement_matrix(to_it), rigid_inverse(self.placement_matrix(from_it)))
            self.nauo_tf[nid] = (mat, f"CDSR#{eid}>RRWT#{rel}>IDT#{idt}(from #{from_it} to #{to_it})")
        self.n_swapped = swapped

    # ------------------------------------------------------------ geometry
    def build_rep_graph(self):
        """Plain (non-transform) SRRs, used to find a part's geometry reps."""
        self.rep_links = defaultdict(set)
        for t in ("SHAPE_REPRESENTATION_RELATIONSHIP", "REPRESENTATION_RELATIONSHIP"):
            for eid in self.by_type[t]:
                a = self.args(eid)
                r1, r2 = int(a[2]), int(a[3])
                self.rep_links[r1].add(r2)
                self.rep_links[r2].add(r1)
        self.n_mapped_items = len(self.by_type["MAPPED_ITEM"])

    def _circular_edge_points(self, edge, c_ci, c_ax, c_sc, samples=24):
        """Points bounding a circular EDGE_CURVE: exact extremes for a full circle,
        endpoints plus `samples` points along the trimmed arc otherwise."""
        m = self.m
        r = m.refs_of(edge)
        if len(r) < 3:
            return None
        v1, v2, curve = r[0], r[1], r[2]
        if m.etype[curve] in c_sc:  # SURFACE_CURVE / SEAM_CURVE: first ref is the 3D curve
            curve = m.refs_of(curve)[0]
        if m.etype[curve] != c_ci:
            return None
        ax = m.refs_of(curve)[0]
        if m.etype[ax] != c_ax:
            return None
        c = m.xyz(m.ax_loc[ax])
        if c is None:
            return None
        f = self.placement_matrix(ax, scale=1.0)
        xa = (f[0][0], f[1][0], f[2][0])
        ya = (f[0][1], f[1][1], f[2][1])
        za = (f[0][2], f[1][2], f[2][2])
        rad = m.shape_params.get(curve, (0.0,))[0]
        if v1 == v2:  # closed: full circle, exact AABB
            ext = [rad * math.sqrt(max(0.0, 1.0 - za[i] * za[i])) for i in range(3)]
            return [tuple(c[i] - ext[i] for i in range(3)), tuple(c[i] + ext[i] for i in range(3))]
        p1 = m.xyz(m.refs_of(v1)[0])
        p2 = m.xyz(m.refs_of(v2)[0])
        if p1 is None or p2 is None:
            return None

        def ang(p):
            d = (p[0] - c[0], p[1] - c[1], p[2] - c[2])
            return math.atan2(_dot(d, ya), _dot(d, xa))

        a0, a1 = (ang(p1), ang(p2)) if m.flag[edge] else (ang(p2), ang(p1))
        sweep = (a1 - a0) % (2.0 * math.pi)
        pts = []
        for k in range(samples + 1):
            a = a0 + sweep * k / samples
            ca, sa = rad * math.cos(a), rad * math.sin(a)
            pts.append(tuple(c[i] + ca * xa[i] + sa * ya[i] for i in range(3)))
        return pts

    _NO_EXPAND = {"PCURVE", "DEFINITIONAL_REPRESENTATION", "REPRESENTATION_MAP",
                  "GEOMETRIC_REPRESENTATION_CONTEXT"}

    def _item_box(self, item, codes):
        """AABB (file units) of one representation item: VERTEX_POINTs plus
        circular-edge extents reachable from it. Returns (lo, hi, n_vert, n_circ)."""
        m = self.m
        c_vp, c_ec, c_ci, c_ax, c_sc, no_expand = codes
        etype, rs, rl, refs = m.etype, m.ref_start, m.ref_len, m.refs
        lo = [math.inf] * 3
        hi = [-math.inf] * 3
        n_vert = n_circ = 0
        seen = {item}
        stack = [item]

        def grow(p):
            for i in range(3):
                if p[i] < lo[i]:
                    lo[i] = p[i]
                if p[i] > hi[i]:
                    hi[i] = p[i]

        while stack:
            e = stack.pop()
            t = etype[e]
            if t == c_vp:
                p = m.xyz(refs[rs[e]])
                if p:
                    n_vert += 1
                    grow(p)
                continue
            if t == c_ec:
                pts = self._circular_edge_points(e, c_ci, c_ax, c_sc)
                if pts:
                    n_circ += 1
                    for p in pts:
                        grow(p)
            elif t in no_expand:
                continue
            s = rs[e]
            for k in range(s, s + rl[e]):
                x = refs[k]
                if x not in seen:
                    seen.add(x)
                    stack.append(x)
        return lo, hi, n_vert, n_circ

    def part_geometry(self, pd):
        """Local AABB (output units) of a PD's own geometry, excluding sub-assembly
        children, plus per-body boxes. Returns (box | None, info)."""
        m = self.m
        sr = self.pd_sr.get(pd)
        if sr is None:
            return None, {"method": "none", "bodies": []}
        own_srs = set(self.sr_pd)
        reps, stack = {sr}, [sr]
        while stack:
            r = stack.pop()
            for o in self.rep_links.get(r, ()):
                if o not in reps and o not in own_srs:
                    reps.add(o)
                    stack.append(o)
        tc = m.type_index
        codes = (tc.get("VERTEX_POINT", -1), tc.get("EDGE_CURVE", -1), tc.get("CIRCLE", -1),
                 tc.get("AXIS2_PLACEMENT_3D", -1),
                 {tc[n] for n in ("SURFACE_CURVE", "SEAM_CURVE") if n in tc},
                 {tc[n] for n in self._NO_EXPAND if n in tc})
        s = self.scale
        box, bodies, n_vert, n_circ = None, [], 0, 0
        rep_types = Counter(m.type_of(r) for r in reps)
        for r in sorted(reps):
            for it in self.rep_items(r):
                if it in self.m.ax_names or m.type_of(it) == "AXIS2_PLACEMENT_3D":
                    continue
                lo, hi, nv, nc = self._item_box(it, codes)
                if not (nv or nc):
                    continue
                b = (tuple(v * s for v in lo), tuple(v * s for v in hi))
                a = self.args(it)
                bodies.append({"item": it, "type": m.type_of(it),
                               "name": a[0] if a and isinstance(a[0], str) else "", "bbox": b})
                box = box_union(box, b)
                n_vert += nv
                n_circ += nc
        info = {"vertices": n_vert, "circular_edges": n_circ, "rep_types": dict(rep_types),
                "method": "vertex+circular-edge" if box else "none", "bodies": bodies}
        return box, info

    def axis_groups(self, pd, min_radius=0.0):
        """Per body of `pd`: circles and analytic surfaces grouped by common axis line.

        Returns {body_label: [group, ...]} in the part's own frame (output units).
        A group = features whose axis direction (sign-agnostic) and line coincide
        within ~0.1 deg / 0.5 mm. Useful for finding joint/bearing axes.
        """
        m = self.m
        tc = m.type_index
        wanted = {tc[n]: n for n in AXIS_SHAPES if n in tc}
        c_ax = tc.get("AXIS2_PLACEMENT_3D", -1)
        no_expand = {tc[n] for n in self._NO_EXPAND if n in tc}
        result = {}
        for body in self.geom_info.get(pd, {}).get("bodies", []):
            groups = {}
            seen, stack = {body["item"]}, [body["item"]]
            while stack:
                e = stack.pop()
                t = m.etype[e]
                if t in wanted:
                    ax = m.refs_of(e)[0]
                    prm = m.shape_params.get(e)
                    if m.etype[ax] == c_ax and prm:
                        f = self.placement_matrix(ax)
                        loc = (f[0][3], f[1][3], f[2][3])
                        d = (f[0][2], f[1][2], f[2][2])
                        k = next(i for i in range(3) if abs(d[i]) > 1e-6)
                        if d[k] < 0:
                            d = (-d[0], -d[1], -d[2])
                        s = _dot(loc, d)
                        foot = tuple(loc[i] - s * d[i] for i in range(3))
                        key = (tuple(round(v, 3) for v in d), tuple(round(v * 2) / 2 for v in foot))
                        g = groups.setdefault(key, {"dir": d, "point": foot, "types": Counter(),
                                                    "r": [], "axial": []})
                        g["types"][wanted[t]] += 1
                        g["r"].append(prm[0] * self.scale)
                        g["axial"].append(s)
                if t in no_expand:
                    continue
                for x in m.refs_of(e):
                    if x not in seen:
                        seen.add(x)
                        stack.append(x)
            out = []
            for g in groups.values():
                if max(g["r"]) < min_radius:
                    continue
                out.append({"dir": g["dir"], "point": g["point"], "n": len(g["r"]), "types": dict(g["types"]),
                            "r_min": min(g["r"]), "r_max": max(g["r"]),
                            "axial_min": min(g["axial"]), "axial_max": max(g["axial"])})
            out.sort(key=lambda g: -g["r_max"])
            result[f"{body['name'] or '#' + str(body['item'])} (#{body['item']})"] = out
        return result

    # ------------------------------------------------------------ tree
    def build_tree(self):
        self.geom_cache = {}
        self.geom_info = {}
        self.occurrences: list[Occurrence] = []
        self.root_occ = []

        def geom(pd):
            if pd not in self.geom_cache:
                self.geom_cache[pd], self.geom_info[pd] = self.part_geometry(pd)
            return self.geom_cache[pd]

        def walk(pd, path, local, world, name, src, depth):
            if depth > 64:
                self.warnings.append(f"assembly depth > 64 at PD #{pd}; cycle?")
                return None
            gl = geom(pd)
            occ = Occurrence(path=path, pd=pd, name=name, product=self.pd_name(pd), local=local, world=world,
                             geom_box_local=gl, geom_box_world=box_transform(world, gl), transform_source=src)
            self.occurrences.append(occ)
            sub = occ.geom_box_world
            for nid in self.children.get(pd, ()):
                tf, tsrc = self.nauo_tf.get(nid, (None, "MISSING"))
                if tf is None:
                    self.warnings.append(f"NAUO #{nid} ({self.nauo[nid]['name']}) has no placement; identity used")
                    tf = IDENTITY
                rec = self.nauo[nid]
                ch = walk(rec["child"], path + (nid,), tf, matmul(world, tf), rec["name"] or rec["id"], tsrc,
                          depth + 1)
                if ch:
                    occ.children.append(ch)
                    sub = box_union(sub, ch.subtree_box_world)
            occ.subtree_box_world = sub
            return occ

        for r in self.roots:
            self.root_occ.append(walk(r, (), IDENTITY, IDENTITY, "<root>", "root", 0))

    def resolve_scale(self):
        """Pick the length unit used by the representation contexts."""
        self.unit_list = self.units()
        used = [u for u in self.unit_list if u["contexts_using"]]
        if not used:
            self.warnings.append("no length unit assigned to any context; coordinates left in file units")
            return
        if len(used) > 1:
            self.warnings.append("contexts use different length units; output uses the most common one "
                                 "(per-representation scaling not implemented)")
        u = max(used, key=lambda d: d["contexts_using"])
        self.file_unit = u.get("si") or u.get("conversion_name")
        factor = u.get("mm_per_unit")
        if self.to_mm and factor:
            self.scale = float(factor)
            self.out_unit = "mm"
        else:
            self.out_unit = f"file units ({self.file_unit})"

    def run(self):
        self.resolve_scale()
        self.build_products()
        self.build_transforms()
        self.build_rep_graph()
        self.build_tree()
        for o in self.occurrences:
            d = det3(o.world)
            if abs(d - 1.0) > 1e-6:
                self.warnings.append(f"occurrence {o.name} world rotation det={d:.6f} (mirrored/scaled?)")


# --------------------------------------------------------------------------
# Output
# --------------------------------------------------------------------------


def _f(v, nd=2):
    return "None" if v is None else f"{v:.{nd}f}"


def _vec(v, nd=4):
    return "(" + ", ".join(f"{x:.{nd}f}" + "" for x in v) + ")"


def _box(b):
    if b is None:
        return "no geometry"
    lo, hi = b
    size = tuple(hi[i] - lo[i] for i in range(3))
    return f"min {_vec(lo, 1)} max {_vec(hi, 1)} size {_vec(size, 1)}"


def occ_to_dict(o: Occurrence, an: Analyzer):
    w = o.world
    return {
        "instance": o.name,
        "product": o.product,
        "product_id": an.product.get(an.pd_product.get(o.pd), {}).get("id"),
        "pd": o.pd,
        "path": [f"#{x}" for x in o.path],
        "instance_path": [an.nauo[x]["name"] for x in o.path],
        "world_origin": [w[0][3], w[1][3], w[2][3]],
        "world_x": [w[0][0], w[1][0], w[2][0]],
        "world_y": [w[0][1], w[1][1], w[2][1]],
        "world_z": [w[0][2], w[1][2], w[2][2]],
        "world_kuka_abc_deg": list(kuka_abc(w)),
        "local_origin": [o.local[0][3], o.local[1][3], o.local[2][3]],
        "geom_bbox_local": o.geom_box_local,
        "geom_bbox_world": o.geom_box_world,
        "subtree_bbox_world": o.subtree_box_world,
        "geom_info": an.geom_info.get(o.pd),
        "transform_source": o.transform_source,
        "n_children": len(o.children),
    }


def print_tree(o: Occurrence, an: Analyzer, out, indent=0, max_depth=99, collapse=3):
    w = o.world
    pad = "  " * indent
    print(f"{pad}- {o.name!s}  [{an.pd_label(o.pd)}]", file=out)
    print(f"{pad}    origin {_vec((w[0][3], w[1][3], w[2][3]), 2)}  x{_vec((w[0][0], w[1][0], w[2][0]), 3)} "
          f"z{_vec((w[0][2], w[1][2], w[2][2]), 3)}  ABC{kuka_abc(w)}", file=out)
    print(f"{pad}    bbox {_box(o.subtree_box_world)}", file=out)
    if indent >= max_depth:
        if o.children:
            print(f"{pad}    ({len(o.children)} children not shown)", file=out)
        return
    groups = defaultdict(list)
    for c in o.children:
        groups[c.pd].append(c)
    for pd, cs in groups.items():
        if len(cs) > collapse and all(not c.children for c in cs):
            ub = None
            for c in cs:
                ub = box_union(ub, c.subtree_box_world)
            print(f"{pad}  - {len(cs)} x [{cs[0].product}] (leaf instances collapsed: "
                  f"{', '.join(str(c.name) for c in cs[:4])}{', ...' if len(cs) > 4 else ''})", file=out)
            print(f"{pad}      union bbox {_box(ub)}", file=out)
        else:
            for c in cs:
                print_tree(c, an, out, indent + 1, max_depth, collapse)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("path", help="STEP file (.step/.stp)")
    ap.add_argument("--json", metavar="OUT", help="write full inventory as JSON to OUT")
    ap.add_argument("--native-units", action="store_true", help="keep file length units (default: convert to mm)")
    ap.add_argument("--max-depth", type=int, default=99, help="tree print depth (default: all)")
    ap.add_argument("--collapse", type=int, default=3,
                    help="collapse more than N identical leaf siblings into one line (default 3)")
    ap.add_argument("--axes", metavar="PRODUCT", action="append", default=[],
                    help="dump coaxial circle/cylinder groups per body of PRODUCT (name or id; repeatable)")
    ap.add_argument("--axes-top", type=int, default=12, help="groups listed per body for --axes (default 12)")
    ap.add_argument("--quiet", action="store_true", help="no progress on stderr")
    args = ap.parse_args(argv)

    t0 = time.perf_counter()
    model = StepModel()
    prog = None if args.quiet else (lambda n: print(f"  ... {n:,} records", file=sys.stderr))
    model.load(args.path, prog)
    t_parse = time.perf_counter() - t0
    an = Analyzer(model, to_mm=not args.native_units)
    an.run()
    t_total = time.perf_counter() - t0
    inst = Counter(o.pd for o in an.occurrences)

    out = sys.stdout
    print(f"# STEP inventory: {args.path}", file=out)
    print(f"records {model.n_records:,}  max id #{model.max_id:,}  parse {t_parse:.1f}s  total {t_total:.1f}s",
          file=out)
    for h in model.header:
        if h.startswith(("FILE_SCHEMA", "FILE_NAME")):
            print("  " + re.sub(r"\s+", " ", h)[:300], file=out)

    print("\n## Length units", file=out)
    for u in an.unit_list:
        desc = u.get("si") or u.get("conversion", "")
        print(f"  #{u['id']} {desc}  mm_per_unit={u.get('mm_per_unit')}  "
              f"global unit of {u['contexts_using']} representation context(s)", file=out)
    print(f"  => all coordinates below are in {an.out_unit}"
          + (f" (converted from {an.file_unit}, x{an.scale})" if an.scale != 1.0 else ""), file=out)

    print("\n## Counts", file=out)
    print(f"  PRODUCT {len(an.product)}  PRODUCT_DEFINITION {len(an.pd_product)}  NAUO {len(an.nauo)}  "
          f"CDSR {len(an.by_type['CONTEXT_DEPENDENT_SHAPE_REPRESENTATION'])}  RRWT {an.n_rrwt} "
          f"(child rep in rep_2: {an.n_swapped})  MAPPED_ITEM {an.n_mapped_items}  occurrences "
          f"{len(an.occurrences)}", file=out)
    print("  top entity types: " + ", ".join(f"{t}={n}" for t, n in model.type_counts.most_common(20)), file=out)

    print("\n## Products  (name [product id if different]: instances, local bbox of own geometry)", file=out)
    for pd in sorted(an.pd_product, key=lambda p: an.pd_name(p).lower()):
        gi = an.geom_info.get(pd, {})
        print(f"  {an.pd_label(pd)}: x{inst.get(pd, 0)}  PD #{pd}  children {len(an.children.get(pd, []))}  "
              f"bodies {len(gi.get('bodies', []))}  local {_box(an.geom_cache.get(pd))}", file=out)

    named = [(pd, it) for pd, sr in an.pd_sr.items() for it in an.rep_items(sr) if it in model.ax_names]
    if named:
        print("\n## Named AXIS2_PLACEMENT_3D items in shape representations", file=out)
        for pd, it in named:
            mat = an.placement_matrix(it)
            print(f"  {an.pd_name(pd)!r} #{it} {model.ax_names[it]!r} origin "
                  f"{_vec((mat[0][3], mat[1][3], mat[2][3]), 2)}", file=out)

    print("\n## Top-level components (world = top assembly frame)", file=out)
    for r in an.root_occ:
        for c in r.children:
            w = c.world
            print(f"  {c.name}  [{an.pd_label(c.pd)}]\n    origin {_vec((w[0][3], w[1][3], w[2][3]), 2)}  "
                  f"x{_vec((w[0][0], w[1][0], w[2][0]), 3)} y{_vec((w[0][1], w[1][1], w[2][1]), 3)} "
                  f"z{_vec((w[0][2], w[1][2], w[2][2]), 3)}\n    bbox {_box(c.subtree_box_world)}", file=out)

    print("\n## Assembly tree", file=out)
    for r in an.root_occ:
        print_tree(r, an, out, max_depth=args.max_depth, collapse=args.collapse)
    if an.orphans:
        print(f"\n## Unused product definitions: {[an.pd_name(p) for p in an.orphans]}", file=out)

    axes = {}
    for want in args.axes:
        hits = [pd for pd in an.pd_product
                if want in (an.pd_name(pd), an.product.get(an.pd_product[pd], {}).get("id"))]
        if not hits:
            print(f"\n## Axes: no product named {want!r}", file=out)
            continue
        for pd in hits:
            axes[an.pd_name(pd)] = groups = an.axis_groups(pd)
            print(f"\n## Axes of {an.pd_name(pd)!r} (part frame, {an.out_unit}; largest radius first)", file=out)
            for body, gl in groups.items():
                print(f"  {body}: {len(gl)} axis lines", file=out)
                for g in gl[:args.axes_top]:
                    print(f"    dir {_vec(g['dir'], 4)} through {_vec(g['point'], 2)}  r {g['r_min']:.2f}..{g['r_max']:.2f}"
                          f"  axial {g['axial_min']:.2f}..{g['axial_max']:.2f}  n={g['n']} {g['types']}", file=out)

    print("\n## Warnings", file=out)
    wc = Counter(an.warnings)
    for w, n in wc.most_common(40):
        print(f"  {w}" + (f"  (x{n})" if n > 1 else ""), file=out)
    for e in model.parse_errors:
        print(f"  parse error: {e}", file=out)
    if not wc and not model.parse_errors:
        print("  none", file=out)
    print("\nBBox method: VERTEX_POINTs + circular-edge extents (full circles exact, trimmed arcs sampled) "
          "reachable from each body; local boxes mapped to world via their 8 corners. Approximate: "
          "B-spline/ellipse bulges and edge-less surfaces are not bounded.", file=out)

    if args.json:
        data = {
            "file": args.path,
            "header": model.header,
            "records": model.n_records,
            "timing_s": {"parse": t_parse, "total": t_total},
            "output_length_unit": an.out_unit,
            "scale_from_file_units": an.scale,
            "units": an.unit_list,
            "type_counts": dict(model.type_counts.most_common()),
            "products": [{"pd": pd, "name": an.pd_name(pd),
                          "product_id": an.product.get(an.pd_product.get(pd), {}).get("id"),
                          "instances": inst.get(pd, 0), "children": len(an.children.get(pd, [])),
                          "geom_info": an.geom_info.get(pd), "local_bbox": an.geom_cache.get(pd)}
                         for pd in an.pd_product],
            "named_placements": [{"product": an.pd_name(pd), "item": it, "name": model.ax_names[it],
                                  "matrix": an.placement_matrix(it)} for pd, it in named],
            "occurrences": [occ_to_dict(o, an) for o in an.occurrences],
            "axes": axes,
            "warnings": an.warnings,
            "parse_errors": model.parse_errors,
        }
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(data, fh, indent=1, default=lambda o: list(o) if isinstance(o, tuple) else str(o))
    return 0


if __name__ == "__main__":
    sys.exit(main())
