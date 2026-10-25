"""Progress of the long job (progress.py) and GET /api/progress."""

import threading

from fastapi.testclient import TestClient

from arc3d_krl import progress
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session

from test_slicer import BOX, H, TOKEN


def test_reports_nothing_outside_a_job():
    progress.phase("slice", "Slicing layers", 10)
    progress.advance(3)
    assert progress.snapshot() == {"active": False}


def test_phase_and_advance_inside_a_job():
    with progress.job():
        progress.phase("poses", "Choosing torch poses", 200)
        progress.advance(50)
        s = progress.snapshot()
        assert s["active"] and s["phase"] == "poses" and s["label"] == "Choosing torch poses"
        assert s["done"] == 50 and s["total"] == 200 and s["fraction"] == 0.25
        progress.phase("read", "Reading part.step")  # no count
        assert progress.snapshot()["fraction"] is None
    assert progress.snapshot() == {"active": False}


def test_overlapping_jobs_share_one_until_the_last_ends():
    with progress.job():
        with progress.job():
            progress.phase("check", "Robot check", 6)
        assert progress.snapshot()["phase"] == "check"
    assert not progress.snapshot()["active"]


def test_a_dropped_part_goes_through_the_phases(monkeypatch):
    seen = []
    real = progress.phase
    monkeypatch.setattr(progress, "phase", lambda name, label, total=0: (seen.append(name), real(name, label, total)))
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    r = client.post("/api/model/import?name=part.stl&mode=replace", content=BOX,
                    headers={**H, "content-type": "application/octet-stream"})
    assert r.status_code == 200, r.text
    order = [p for i, p in enumerate(seen) if i == 0 or seen[i - 1] != p]
    assert order[:2] == ["read", "slice"] and "check" in order
    assert client.get("/api/progress", headers=H).json() == {"active": False}


def test_progress_answers_while_a_job_runs():
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    started, release = threading.Event(), threading.Event()

    def work():
        with progress.job():
            progress.phase("poses", "Choosing torch poses", 4)
            progress.advance(1)
            started.set()
            release.wait(5)

    t = threading.Thread(target=work)
    t.start()
    try:
        started.wait(5)
        s = client.get("/api/progress", headers=H).json()
        assert s["active"] and s["phase"] == "poses" and s["fraction"] == 0.25
    finally:
        release.set()
        t.join()
