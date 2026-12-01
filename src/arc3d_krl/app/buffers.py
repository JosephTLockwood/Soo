"""The large parts of the session view as content-addressed binary buffers (docs/API.md,
"Binary view data").

A session view is mostly five things: the robot samples, the moves, the KRL text, the KRL trace
and the G-code text (over 99 % of the bytes on the corpus parts measured). As JSON they were
written, sent and parsed again with every response, changed or not. Here each becomes raw bytes
named by their SHA-256: the JSON response carries a descriptor (hash, dtype, shape, byte length)
and the front end fetches `GET /api/buffers/{hash}` only for hashes it does not hold.

- A list of records (moves, events, robot samples, KRL trace, the slicer's overhang) becomes a
  *table*: one column per key. The packer reads each column's type from its values, so a key added
  to the records later travels without a change here.
- A long text (the G-code, a KRL module) becomes a UTF-8 buffer.

Numbers are not changed: floats travel as little-endian float64 (the same double the JSON text
named), whole numbers as int32, flags and enumerations as uint8.

Session.view() is untouched: the packing happens where the view is written to a response.
"""

from __future__ import annotations

import base64
import hashlib
import json
import math
import threading
from itertools import chain, repeat
from operator import contains, itemgetter
from typing import Any

import numpy as np

# A buffer up to this size travels inside the JSON (base64, or the text itself) instead of by
# hash. See docs/API.md for the measurement behind the value.
INLINE_BYTES = 4096
NULL_I32 = -(2**31)  # null in an int32 column
NULL_U8 = 255  # null in a flag column
MAX_ENUM = 65535  # distinct texts of an enumerated column (uint16 codes, 0 = null)
_I32_MAX = 2**31 - 1


class BufferStore:
    """The buffers of the views served last, by hash. Bounded: packing a view keeps its buffers
    and those of the view before (a client may still be fetching them), and drops the rest."""

    KEEP_VIEWS = 2

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._data: dict[str, bytes] = {}
        self._views: list[frozenset[str]] = []  # the hashes of the last views, oldest first
        self._packed: tuple[Any, dict[str, Any], dict[str, bytes]] | None = None  # (program view, packed, buffers)

    def get(self, digest: str) -> bytes | None:
        with self._lock:
            return self._data.get(digest)

    def hashes(self) -> set[str]:
        with self._lock:
            return set(self._data)

    def nbytes(self) -> int:
        with self._lock:
            return sum(len(b) for b in self._data.values())

    def pack_view(self, view: dict[str, Any]) -> dict[str, Any]:
        """The session view with its large parts replaced by descriptors; their buffers are kept
        for GET /api/buffers. `view` itself is not changed."""
        used: dict[str, bytes] = {}
        out = dict(view)
        if view.get("program") is not None:
            out["program"] = self._program(view["program"], used)
        plate = view.get("plate")
        if plate is not None and "overhang" in plate:
            out["plate"] = {**plate, "overhang": _columns_table(plate["overhang"], used)}
        preview = view.get("robot_preview")
        if preview is not None:
            out["robot_preview"] = {**preview, "samples": _table(preview["samples"], used)}
        with self._lock:
            hashes = frozenset(used)
            if not self._views or self._views[-1] != hashes:
                self._views = (self._views + [hashes])[-self.KEEP_VIEWS:]
            self._data.update(used)
            keep = frozenset().union(*self._views)
            for digest in [d for d in self._data if d not in keep]:
                del self._data[digest]
        return out

    def _program(self, program: dict[str, Any], used: dict[str, bytes]) -> dict[str, Any]:
        """The session caches the program's view and answers with the same object until the
        program or the config changes, so it is packed once and the result reused."""
        with self._lock:
            cached = self._packed
        if cached is not None and cached[0] is program:
            _, packed, buffers = cached
        else:
            buffers = {}
            packed = _pack_program(program, buffers)
            with self._lock:
                self._packed = (program, packed, buffers)
        used.update(buffers)
        return packed


def _pack_program(p: dict[str, Any], used: dict[str, bytes]) -> dict[str, Any]:
    out = dict(p)
    out["text"] = _text(p["text"], used)
    for key in ("moves", "events"):
        out[key] = _table(p[key], used)
    if p.get("krl") is not None:
        krl = p["krl"]
        out["krl"] = {**krl,
                      "modules": [{**m, "src": _text(m["src"], used), "dat": _text(m["dat"], used)} for m in krl["modules"]],
                      "trace": _table(krl["trace"], used)}
    if isinstance(p.get("robot"), dict):
        out["robot"] = {**p["robot"], "samples": _table(p["robot"]["samples"], used)}
    # Equal ids are the same program view: the front end keeps what it drew for it.
    text = json.dumps(out, allow_nan=False, separators=(",", ":"), sort_keys=True)
    out["view_id"] = hashlib.sha256(text.encode("utf-8")).hexdigest()
    return out


def _ref(data: bytes, dtype: str, shape: list[int], used: dict[str, bytes], **extra: Any) -> dict[str, Any]:
    ref: dict[str, Any] = {"dtype": dtype, "shape": shape, "bytes": len(data), **extra}
    if len(data) <= INLINE_BYTES:
        ref["b64"] = base64.b64encode(data).decode("ascii")
    else:
        digest = hashlib.sha256(data).hexdigest()
        used[digest] = data
        ref["hash"] = digest
    return ref


def _text(text: str, used: dict[str, bytes]) -> Any:
    """A long text as a UTF-8 buffer; a short one as it is."""
    if len(text) <= INLINE_BYTES:
        return text
    data = text.encode("utf-8")
    return _ref(data, "utf8", [len(data)], used)


def _table(records: list[dict[str, Any]], used: dict[str, bytes]) -> dict[str, Any]:
    """A list of records as {rows, columns: {key: column}}. A key some records do not have is
    null there and its column says "optional": true."""
    n = len(records)
    keys = list(records[0]) if records else []
    optional: set[str] = set()
    if any(r.keys() != records[0].keys() for r in records):  # most tables have one set of keys
        keys += sorted(set().union(*records).difference(keys))
        optional = {k for k in keys if sum(map(contains, records, repeat(k))) < n}
    columns = {}
    for k in keys:
        if k in optional:
            columns[k] = {**_column([r.get(k) for r in records], used), "optional": True}
        else:
            columns[k] = _column(list(map(itemgetter(k), records)), used)
    return {"rows": n, "columns": columns}


def _columns_table(columns: dict[str, list], used: dict[str, bytes]) -> dict[str, Any]:
    """A dict of equally long lists (PlateView.overhang; {} for nothing) as a table."""
    lengths = {len(v) for v in columns.values()}
    if len(lengths) > 1:
        raise ValueError(f"columns of different lengths: {sorted(lengths)}")
    return {"rows": lengths.pop() if lengths else 0, "columns": {k: _column(v, used) for k, v in columns.items()}}


def _column(values: list, used: dict[str, bytes]) -> dict[str, Any]:
    """One column, in the first form that holds every value exactly:

    - every value null: {"null": true}
    - flags (bool): uint8 0/1, null 255, "flag": true
    - whole numbers: int32, null NULL_I32
    - numbers: float64, null NaN
    - text with at most 65535 distinct values: codes into "values", 0 = null; uint8 up to 255
      values, uint16 beyond
    - lists of numbers, all of one shape: float64 [rows, ...], a null row all NaN
    - anything else: {"json": [...]}, the values as they are
    """
    n = len(values)
    kinds = set(map(type, values))
    nulls = type(None) in kinds
    kinds.discard(type(None))
    as_json = {"json": values}
    if not kinds:
        return {"null": True}
    if kinds == {bool}:
        arr = np.array([NULL_U8 if v is None else v for v in values] if nulls else values, dtype=np.uint8)
        return _ref(arr.tobytes(), "u8", [n], used, flag=True)
    if kinds == {int}:
        present = [v for v in values if v is not None] if nulls else values
        if not (NULL_I32 < min(present) and max(present) <= _I32_MAX):
            return as_json
        arr = np.array([NULL_I32 if v is None else v for v in values] if nulls else values, dtype="<i4")
        return _ref(arr.tobytes(), "i32", [n], used)
    if kinds <= {int, float}:
        arr = np.array([math.nan if v is None else v for v in values] if nulls else values, dtype="<f8")
        if not _only_null_nans(arr, values, nulls):
            return as_json
        return _ref(arr.tobytes(), "f64", [n], used)
    if kinds == {str}:
        names = sorted(set(values) - {None})
        if len(names) > MAX_ENUM:
            return as_json
        code: dict[Any, int] = {name: i + 1 for i, name in enumerate(names)}
        code[None] = 0
        wide = len(names) > 255  # codes 1..255 fit a byte
        arr = np.array([code[v] for v in values], dtype="<u2" if wide else np.uint8)
        return _ref(arr.tobytes(), "u16" if wide else "u8", [n], used, values=names)
    if kinds == {list}:
        present = [v for v in values if v is not None] if nulls else values
        flat = _flatten(present)
        if flat is None:
            return as_json
        leaves, shape = flat
        rows = np.array(leaves, dtype="<f8").reshape(len(present), *shape)
        if not np.isfinite(rows).all():
            return as_json
        arr = rows
        if nulls:
            arr = np.full((n, *shape), math.nan, dtype="<f8")
            arr[np.array([v is not None for v in values])] = rows
        return _ref(arr.tobytes(), "f64", list(arr.shape), used)
    return as_json


def _only_null_nans(arr: np.ndarray, values: list, nulls: bool) -> bool:
    """Every number finite: NaN stands for null and nothing else."""
    if not nulls:
        return bool(np.isfinite(arr).all())
    present = np.array([v is not None for v in values])
    return bool(np.isfinite(arr[present]).all())


def _flatten(items: list[list]) -> tuple[list, tuple[int, ...]] | None:
    """Nested lists of numbers, all of one shape, as (the numbers in row order, the shape of one
    item); None for anything else. A bool, null or text among the numbers is anything else:
    np.array would turn it into a number."""
    level, shape = items, []
    while True:
        kinds = set(map(type, level))
        if kinds != {list}:
            return (level, tuple(shape)) if kinds <= {int, float} and kinds else None
        sizes = set(map(len, level))
        if len(sizes) != 1 or 0 in sizes:
            return None
        shape.append(sizes.pop())
        level = list(chain.from_iterable(level))


# --- reading a packed view back (tests, scripts) ------------------------------------------------
_DTYPES = {"f64": "<f8", "i32": "<i4", "u8": "u1", "u16": "<u2"}


def ref_bytes(ref: dict[str, Any], fetch) -> bytes:
    """The bytes of a descriptor: inline, or fetch(hash)."""
    return base64.b64decode(ref["b64"]) if "b64" in ref else fetch(ref["hash"])


def unpack_text(value: Any, fetch) -> str:
    return value if isinstance(value, str) else ref_bytes(value, fetch).decode("utf-8")


def unpack_column(col: dict[str, Any], rows: int, fetch) -> list:
    if col.get("null"):
        return [None] * rows
    if "json" in col:
        return col["json"]
    arr = np.frombuffer(ref_bytes(col, fetch), dtype=_DTYPES[col["dtype"]]).reshape(col["shape"])
    if col.get("flag"):
        return [None if v == NULL_U8 else bool(v) for v in arr.tolist()]
    if "values" in col:
        return [None if v == 0 else col["values"][v - 1] for v in arr.tolist()]
    if col["dtype"] == "i32":
        return [None if v == NULL_I32 else v for v in arr.tolist()]
    if arr.ndim == 1:
        return [None if math.isnan(v) else v for v in arr.tolist()]
    null = np.isnan(arr).reshape(len(arr), -1).all(axis=1)
    return [None if gone else row for row, gone in zip(arr.tolist(), null.tolist())]


def unpack_table(table: dict[str, Any], fetch) -> list[dict[str, Any]]:
    """The records of a table; an "optional" column's key is left out of the records where it is null."""
    rows = table["rows"]
    cols = {k: unpack_column(c, rows, fetch) for k, c in table["columns"].items()}
    optional = {k for k, c in table["columns"].items() if c.get("optional")}
    return [{k: v[i] for k, v in cols.items() if not (k in optional and v[i] is None)} for i in range(rows)]


def unpack_view(view: dict[str, Any], fetch) -> dict[str, Any]:
    """A packed session view (pack_view, or the JSON of an API response) as Session.view() made
    it. fetch(hash) -> bytes."""
    out = dict(view)
    p = view.get("program")
    if p is not None:
        p = dict(p)
        p.pop("view_id", None)
        p["text"] = unpack_text(p["text"], fetch)
        p["moves"] = unpack_table(p["moves"], fetch)
        p["events"] = unpack_table(p["events"], fetch)
        if p.get("krl") is not None:
            p["krl"] = {**p["krl"],
                        "modules": [{**m, "src": unpack_text(m["src"], fetch), "dat": unpack_text(m["dat"], fetch)}
                                    for m in p["krl"]["modules"]],
                        "trace": unpack_table(p["krl"]["trace"], fetch)}
        if isinstance(p.get("robot"), dict):
            p["robot"] = {**p["robot"], "samples": unpack_table(p["robot"]["samples"], fetch)}
        out["program"] = p
    plate = view.get("plate")
    if plate is not None and "overhang" in plate:
        t = plate["overhang"]
        out["plate"] = {**plate, "overhang": {k: unpack_column(c, t["rows"], fetch) for k, c in t["columns"].items()}}
    preview = view.get("robot_preview")
    if preview is not None:
        out["robot_preview"] = {**preview, "samples": unpack_table(preview["samples"], fetch)}
    return out
