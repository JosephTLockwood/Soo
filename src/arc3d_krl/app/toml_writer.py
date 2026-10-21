"""Minimal TOML writer for the cell config.

Covers exactly what the config uses: top-level tables whose values are strings,
bools, numbers, dates, arrays of scalars and inline tables, nested arbitrarily. Anything
else is a TypeError rather than a silently mangled file. Comments in the
original file are not preserved; a header comment is written instead.
"""

from __future__ import annotations

import datetime as dt
import json
import math
import re
from typing import Any

_BARE_KEY = re.compile(r"^[A-Za-z0-9_-]+$")

HEADER = (
    "# ARC3D cell config, written by the ARC3D app.\n"
    "# status: unknown | mock | verified   (verified also needs verified_by + verified_on)\n"
    "# Only values measured or confirmed on the real cell may be marked verified.\n"
)


def _key(k: str) -> str:
    return k if _BARE_KEY.match(k) else json.dumps(k)


def _scalar(v: Any) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if not math.isfinite(v):
            raise TypeError(f"non-finite number {v!r} cannot be written to the config")
        return repr(v)
    if isinstance(v, str):
        # JSON string escapes are valid TOML basic-string escapes.
        return json.dumps(v, ensure_ascii=False)
    if isinstance(v, (dt.date, dt.datetime)):
        return v.isoformat()
    raise TypeError(f"unsupported config value {v!r} ({type(v).__name__})")


def _value(v: Any) -> str:
    """Inline TOML for a value; inline tables and arrays may nest (e.g. [cell] boxes)."""
    if isinstance(v, dict):
        return "{ " + ", ".join(f"{_key(k)} = {_value(x)}" for k, x in v.items()) + " }" if v else "{}"
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_value(x) for x in v) + "]"
    return _scalar(v)


def dumps(data: dict[str, Any]) -> str:
    out = [HEADER]
    for name, table in data.items():
        if not isinstance(table, dict):
            raise TypeError(f"top-level key '{name}' must be a table")
        out.append(f"\n[{_key(name)}]\n")
        for k, v in table.items():
            out.append(f"{_key(k)} = {_value(v)}\n")
    return "".join(out)
