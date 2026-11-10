"""Progress of the long jobs the session runs (a part read and sliced, a program analysed), for
the app's progress display, and the point where a superseded job stops.

Every request that changes or rebuilds the session is one job. The work reports where it is
(phase, label, done of total) and GET /api/progress reads a snapshot from another thread while
the job's own request is still running. Reporting is cheap (a lock and a few assignments) and
does nothing outside a job, so the CLI and the tests pay nothing for it.

Jobs can overlap: the robot planning of a part is still running when the user applies the
orientation hint, which re-slices it. Each request reports to its own job (a context variable,
which follows the request into its worker thread), and the snapshot shows the job started last,
so the elapsed time is that job's. Calls nested in one request join its job.

Cancelling: work that can be superseded runs inside cancel_when(check). Every phase() and
advance() then asks check() and raises Cancelled once it is true, so the work stops at its next
report or checkpoint() (the robot planning reports every 256 moves of a search pass and at
every step of the robot check, and checks in every chunk of its collision tests). Cancelled is a BaseException: the analysis turns every Exception into a diagnostic,
and a cancel must not become one.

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
from contextvars import ContextVar
from typing import Any, Callable, Iterator

_lock = threading.Lock()
_jobs: list[dict[str, Any]] = []  # running jobs, oldest first
_current: ContextVar[dict[str, Any] | None] = ContextVar("progress_job", default=None)
_cancel: ContextVar[Callable[[], bool] | None] = ContextVar("progress_cancel", default=None)


class Cancelled(BaseException):
    """The work was superseded (cancel_when's check came true)."""


@contextmanager
def job() -> Iterator[None]:
    """Everything inside reports to one job (inside a job already: to that one)."""
    if _current.get() is not None:
        yield
        return
    j = {"started": time.monotonic(), "phase": None, "label": "", "done": 0, "total": 0, "round": None, "rounds": None}
    with _lock:
        _jobs.append(j)
    token = _current.set(j)
    try:
        yield
    finally:
        _current.reset(token)
        with _lock:
            _jobs.remove(j)


@contextmanager
def cancel_when(check: Callable[[], bool]) -> Iterator[None]:
    """Inside, phase() and advance() raise Cancelled once check() is true."""
    token = _cancel.set(check)
    try:
        yield
    finally:
        _cancel.reset(token)


def checkpoint() -> None:
    """A place the work may stop (cancel_when) without reporting anything: inside a long step
    that has no count of its own."""
    check = _cancel.get()
    if check is not None and check():
        raise Cancelled()


def phase(name: str, label: str, total: int = 0) -> None:
    """Start a phase (or a new pass of one): `total` steps, 0 when there is no count."""
    checkpoint()
    j = _current.get()
    if j is not None:
        with _lock:
            j.update(phase=name, label=label, done=0, total=max(0, int(total)))


def set_round(k: int, at_most: int) -> None:
    """The robot planning's repair round k of at most `at_most` (it stops at the first round the
    robot check passes, so most programs need fewer): phases restart in every round, the round
    count says how far the planning is overall."""
    checkpoint()
    j = _current.get()
    if j is not None:
        with _lock:
            j.update(round=int(k), rounds=int(at_most))


def advance(done: int) -> None:
    checkpoint()
    j = _current.get()
    if j is not None:
        with _lock:
            j["done"] = int(done)


def snapshot() -> dict[str, Any]:
    with _lock:
        if not _jobs:
            return {"active": False}
        j = dict(_jobs[-1])
    total = j["total"]
    return {"active": True, "phase": j["phase"], "label": j["label"], "done": j["done"], "total": total,
            "fraction": min(1.0, j["done"] / total) if total else None,
            "round": j["round"], "rounds": j["rounds"],
            "elapsed_s": round(time.monotonic() - j["started"], 1)}
