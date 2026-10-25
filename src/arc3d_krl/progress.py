"""Progress of the long job the session is running (a part read and sliced, a program analysed),
for the app's progress display.

The session runs one job at a time; the work reports where it is (phase, label, done of total)
and GET /api/progress reads a snapshot from another thread while the job's own request is still
running. Reporting is cheap (a lock and a few assignments) and does nothing outside a job, so
the CLI and the tests pay nothing for it.

Phases, in the order a dropped part goes through them:
  read    reading the model file (no count: STEP meshing reports nothing until it is done)
  slice   slicing, layer by layer, then the torch tilt layer by layer
  plan    reading the program back, planning its moves, writing the KRL preview
  poses   choosing the torch's turn per move: preparing, then the search (once per repair pass)
  check   the robot check (its steps)
"""

from __future__ import annotations

import threading
import time
from contextlib import contextmanager
from typing import Any, Iterator

_lock = threading.Lock()
_job: dict[str, Any] | None = None
_depth = 0  # jobs running: overlapping ones (two requests at once) share one


@contextmanager
def job() -> Iterator[None]:
    """Everything inside reports to one job; jobs that overlap share it until the last ends."""
    global _job, _depth
    with _lock:
        _depth += 1
        if _job is None:
            _job = {"started": time.monotonic(), "phase": None, "label": "", "done": 0, "total": 0}
    try:
        yield
    finally:
        with _lock:
            _depth -= 1
            if not _depth:
                _job = None


def phase(name: str, label: str, total: int = 0) -> None:
    """Start a phase (or a new pass of one): `total` steps, 0 when there is no count."""
    with _lock:
        if _job is not None:
            _job.update(phase=name, label=label, done=0, total=max(0, int(total)))


def advance(done: int) -> None:
    with _lock:
        if _job is not None:
            _job["done"] = int(done)


def snapshot() -> dict[str, Any]:
    with _lock:
        if _job is None:
            return {"active": False}
        j = dict(_job)
    total = j["total"]
    return {"active": True, "phase": j["phase"], "label": j["label"], "done": j["done"], "total": total,
            "fraction": min(1.0, j["done"] / total) if total else None,
            "elapsed_s": round(time.monotonic() - j["started"], 1)}
