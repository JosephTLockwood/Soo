"""Progress of the long job (progress.py) and GET /api/progress."""

import threading
import time

from fastapi.testclient import TestClient

from arc3d_krl import progress
from arc3d_krl.app.server import create_app
from arc3d_krl.app.session import Session

from conftest import SQUARE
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


def test_a_job_per_request_and_the_last_started_is_shown():
    """Two requests at once (the robot planning, then a re-slice) each report to their own job;
    the snapshot shows the one started last, with its own elapsed time."""
    first_in, second_done, release = threading.Event(), threading.Event(), threading.Event()

    def first():
        with progress.job():
            progress.phase("poses", "Choosing torch poses", 10)
            first_in.set()
            release.wait(5)

    t = threading.Thread(target=first)
    t.start()
    try:
        first_in.wait(5)
        with progress.job():
            progress.phase("slice", "Slicing layers", 4)
            s = progress.snapshot()
            assert s["phase"] == "slice" and s["total"] == 4
            second_done.set()
        assert progress.snapshot()["phase"] == "poses"  # the first is still running
    finally:
        release.set()
        t.join()
    assert progress.snapshot() == {"active": False}


def test_cancel_when_stops_the_work_at_its_next_report():
    stop = False
    reached = []
    with progress.cancel_when(lambda: stop):
        progress.phase("poses", "Choosing torch poses", 3)
        reached.append(1)
        stop = True
        try:
            progress.advance(1)
            reached.append(2)
        except progress.Cancelled:
            pass
    assert reached == [1]
    assert not issubclass(progress.Cancelled, Exception)  # analyze() turns every Exception into a diagnostic
    progress.advance(2)  # outside: no check


def _drop(client, query=""):
    return client.post(f"/api/model/import?name=part.stl&mode=replace{query}", content=BOX,
                       headers={**H, "content-type": "application/octet-stream"})


def test_import_with_analyse_later_answers_before_the_robot_planning(monkeypatch):
    from arc3d_krl import analysis

    calls = []
    real = analysis.optimise_and_check
    monkeypatch.setattr(analysis, "optimise_and_check", lambda *a: (calls.append(1), real(*a))[1])
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    r = _drop(client, "&analyse=later")
    assert r.status_code == 200, r.text
    p = r.json()["program"]
    assert p["analysis"] == "pending" and not p["ok"] and p["krl"] is None and not calls
    assert p["moves"] and p["robot"]["status"] == "not_checked"
    assert p["robot"]["reason"] == analysis.PENDING_REASON and analysis.PENDING_REASON in p["production_blockers"]
    assert p["checks"]["reachability"].startswith("NOT CHECKED")
    assert any(d["stage"] == "slice" for d in p["diagnostics"]) == any(
        d["stage"] == "slice" for d in _drop(client).json()["program"]["diagnostics"])
    calls.clear()
    _drop(client, "&analyse=later")
    done = client.post("/api/program/analyse", headers=H).json()["program"]
    assert done["analysis"] == "done" and done["ok"] and done["krl"] and calls == [1]
    assert done["sha256"] == p["sha256"]
    # the full view is cached: asking again (or for the pending one) does not plan again
    assert client.post("/api/program/analyse", headers=H).json()["program"]["analysis"] == "done"
    assert client.get("/api/session", headers=H).json()["program"]["analysis"] == "done" and calls == [1]
    assert _drop(client, "&analyse=sometime").status_code == 422


def test_import_without_the_flag_and_gcode_analyse_at_once():
    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    assert _drop(client).json()["program"]["analysis"] == "done"
    s = client.post("/api/program/text", json={"name": "sq.gcode", "text": SQUARE.read_text(encoding="utf-8")}, headers=H).json()
    assert s["program"]["analysis"] == "done" and s["program"]["ok"]


def test_a_reslice_stops_the_running_robot_planning(monkeypatch):
    """Apply on the orientation hint while the old orientation is being planned: the re-slice is
    not held up, the planning stops at its next progress report, and its request answers with
    the pending view of the new program."""
    from arc3d_krl import analysis

    session = Session(settings_path=None)
    client = TestClient(create_app(session, TOKEN))
    pid = _drop(client, "&analyse=later").json()["plate"]["parts"][0]["id"]
    planning, real = threading.Event(), analysis.optimise_and_check
    blocked = []

    def slow(*a):
        if not blocked:  # the first planning only: report forever, as a long search does
            blocked.append(1)
            planning.set()
            for k in range(1000):
                progress.advance(k)
                time.sleep(0.01)
            raise AssertionError("not cancelled")
        return real(*a)

    monkeypatch.setattr(analysis, "optimise_and_check", slow)
    out = {}
    t = threading.Thread(target=lambda: out.update(r=client.post("/api/program/analyse", headers=H)))
    t.start()
    assert planning.wait(10)
    t0 = time.monotonic()
    s = client.put(f"/api/plate/parts/{pid}", json={"up": "-Z"}, headers=H).json()
    t.join(10)
    assert not t.is_alive() and time.monotonic() - t0 < 5
    assert s["program"]["analysis"] == "done" and s["plate"]["parts"][0]["up"] == "-Z"
    cancelled = out["r"].json()
    assert out["r"].status_code == 200
    assert cancelled["plate"]["parts"][0]["up"] == "-Z"  # the new program, not the old one
    assert cancelled["program"]["sha256"] == s["program"]["sha256"]
    assert client.get("/api/progress", headers=H).json() == {"active": False}


def test_saving_the_config_does_not_restart_the_robot_planning(monkeypatch, tmp_path):
    """Save while a program is being planned: the file is written, and the planning goes on to
    its end (before, the save parsed the same text into a new config object, which stopped the
    planning and started it again from the beginning: minutes lost on a long part)."""
    from arc3d_krl import analysis

    session = Session(settings_path=None)
    client = TestClient(create_app(session, TOKEN))
    _drop(client, "&analyse=later")
    planning, release, real = threading.Event(), threading.Event(), analysis.optimise_and_check
    calls = []

    def slow(*a):
        calls.append(1)
        planning.set()
        while not release.is_set():  # reports as a long search does: a cancel would stop it here
            progress.advance(0)
            time.sleep(0.01)
        return real(*a)

    monkeypatch.setattr(analysis, "optimise_and_check", slow)
    out = {}
    t = threading.Thread(target=lambda: out.update(r=client.post("/api/program/analyse", headers=H)))
    t.start()
    assert planning.wait(10)
    target = tmp_path / "cell.toml"
    saver = threading.Thread(target=lambda: out.update(s=client.post("/api/config/save", json={"path": str(target)}, headers=H)))
    saver.start()
    deadline = time.monotonic() + 10
    while not target.exists() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert target.exists()  # saved at once, while the planning runs
    time.sleep(0.3)
    assert len(calls) == 1 and t.is_alive()  # the planning was not stopped and started again
    release.set()
    t.join(20)
    saver.join(20)
    assert not t.is_alive() and not saver.is_alive() and len(calls) == 1
    assert out["r"].json()["program"]["analysis"] == "done"
    saved = out["s"].json()
    assert saved["program"]["analysis"] == "done" and saved["config"]["path"] == str(target) and not saved["config"]["dirty"]


def test_a_failed_edit_lets_the_robot_planning_run_again(monkeypatch):
    """An edit stops the planning as it starts; when it fails (nothing changed), the planning
    starts again and its request answers with the full analysis."""
    from arc3d_krl import analysis

    client = TestClient(create_app(Session(settings_path=None), TOKEN))
    pid = _drop(client, "&analyse=later").json()["plate"]["parts"][0]["id"]
    planning, real = threading.Event(), analysis.optimise_and_check
    blocked = []

    def slow(*a):
        if not blocked:
            blocked.append(1)
            planning.set()
            for k in range(1000):
                progress.advance(k)
                time.sleep(0.01)
            raise AssertionError("not cancelled")
        return real(*a)

    monkeypatch.setattr(analysis, "optimise_and_check", slow)
    out = {}
    t = threading.Thread(target=lambda: out.update(r=client.post("/api/program/analyse", headers=H)))
    t.start()
    assert planning.wait(10)
    from arc3d_krl.app.session import SessionError

    def failing_reslice(self, plate):  # a slice that fails after a while
        time.sleep(0.3)
        raise SessionError(422, "could not slice")

    monkeypatch.setattr(Session, "_reslice", failing_reslice)
    assert client.put(f"/api/plate/parts/{pid}", json={"up": "-Z"}, headers=H).status_code == 422
    t.join(20)
    assert not t.is_alive()
    done = out["r"].json()["program"]
    assert done["analysis"] == "done" and done["ok"]


def test_a_new_phase_keeps_the_round():
    with progress.job():
        progress.set_round(2, 16)
        progress.phase("check", "Robot check", 6)  # a new phase keeps the round
        s = progress.snapshot()
        assert (s["round"], s["rounds"], s["phase"]) == (2, 16, "check")
