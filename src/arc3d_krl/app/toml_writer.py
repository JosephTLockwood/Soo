"""TOML writing for the cell config (tomlkit).

Edits made in the app go into the config's own text (update): comments, key order and layout
of everything not changed stay as the user wrote them. dumps() writes a whole config from
data, with a header comment. Values are strings, bools, numbers, dates, arrays and inline
tables, nested arbitrarily (tables inside a section stay inline, as in the hand-written
configs). Anything else, or a non-finite number, is a TypeError rather than a mangled file.
"""

from __future__ import annotations

import datetime as dt
import math
from typing import Any

import tomlkit

HEADER = (
    "ARC3D cell config, written by the ARC3D app.",
    "status: unknown | mock | verified   (verified also needs verified_by + verified_on)",
    "Only values measured or confirmed on the real cell may be marked verified.",
)


def _item(v: Any) -> Any:
    if isinstance(v, (bool, int, str, dt.date, dt.datetime)):
        return v
    if isinstance(v, float):
        if not math.isfinite(v):
            raise TypeError(f"non-finite number {v!r} cannot be written to the config")
        return v
    if isinstance(v, dict):
        t = tomlkit.inline_table()
        for k, x in v.items():
            t[k] = _item(x)
        return t
    if isinstance(v, (list, tuple)):
        a = tomlkit.array()
        for x in v:
            a.append(_item(x))
        return a
    raise TypeError(f"unsupported config value {v!r} ({type(v).__name__})")


def _table(name: str, table: Any) -> tomlkit.items.Table:
    if not isinstance(table, dict):
        raise TypeError(f"top-level key '{name}' must be a table")
    t = tomlkit.table()
    for k, v in table.items():
        t[k] = _item(v)
    return t


def dumps(data: dict[str, Any]) -> str:
    doc = tomlkit.document()
    for line in HEADER:
        doc.add(tomlkit.comment(line))
    for name, table in data.items():
        doc.add(tomlkit.nl())
        doc[name] = _table(name, table)
    return tomlkit.dumps(doc)


def update(text: str, changes: dict[str, dict[str, Any]], merge: bool = False) -> str:
    """`text` with each section in `changes` set to its new values. merge=False: the section
    becomes exactly the given table (keys not in it are removed); merge=True: the given keys
    are set and the others kept. Unchanged values keep their formatting and comments."""
    doc = tomlkit.parse(text)
    for name, table in changes.items():
        if name not in doc:
            doc.add(tomlkit.nl())
            doc[name] = _table(name, table)
            continue
        current = doc[name]
        if not isinstance(current, tomlkit.items.Table) or not isinstance(table, dict):
            doc[name] = _table(name, table)
            continue
        old = current.unwrap()
        if not merge:
            for k in [k for k in old if k not in table]:
                del current[k]
        for k, v in table.items():
            if k in old and old[k] == v and type(old[k]) is type(v):
                continue
            current[k] = _item(v)
    return tomlkit.dumps(doc)
