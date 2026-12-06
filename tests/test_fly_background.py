# -*- coding: utf-8 -*-
"""fly_* tools: background=True starts a job and returns at once; blocking mode is unchanged."""
import threading
import time

import pytest

from astra import jobs
from astra.tools import fly as fly_tools


@pytest.fixture()
def clean_jobs():
    yield
    rid = jobs.running_job_id()
    if rid is not None:  # never leave a fake flight holding the single slot
        # poll returns running; wait out the fake flights (they all use short waits)
        for _ in range(200):
            if jobs.poll(rid)["state"] != "running":
                break
            time.sleep(0.02)


@pytest.fixture()
def patch_fly(monkeypatch):
    """Swap reflex fly() for the whole test. Undoing it in a finally right after jobs.start() is a
    race: the flight thread resolves the name when it runs, which can be after the patch was undone,
    and then the flight tries to reach a real game."""
    def install(fn):
        monkeypatch.setattr(fly_tools, "fly", fn)
        return fn
    return install


def _wait_done(job_id: dict, timeout: float = 2.0) -> dict:
    for _ in range(int(timeout / 0.02)):
        out = jobs.poll(job_id["job_id"])
        if out["state"] != "running":
            return out
        time.sleep(0.02)
    raise AssertionError("job never finished")


def test_fly_until_background_returns_a_job_and_delivers_the_report(clean_jobs, patch_fly):
    calls = []

    def fake_fly(**kwargs):
        calls.append(kwargs)
        gate = threading.Event()
        gate.wait(0.1)  # small real wait so 'running' is observable
        return {"stopped_by": {"kind": "law"}, "label": kwargs["label"]}

    patch_fly(fake_fly)
    job = fly_tools.fly_until(until=[{"metric": "altitude", "greater_than": 10000}],
                              max_real_s=5.0, background=True)
    assert job["state"] == "running" and job["label"] == "fly_until"
    done = _wait_done(job)
    assert done["state"] == "done"
    assert done["report"]["label"] == "fly_until"
    assert calls and calls[0]["label"] == "fly_until" and calls[0]["max_real_s"] == 5.0


def test_fly_until_blocking_is_unchanged(clean_jobs, patch_fly):
    seen = {}

    def fake_fly(**kwargs):
        seen.update(kwargs)
        return {"stopped_by": {"kind": "law"}}

    patch_fly(fake_fly)
    report = fly_tools.fly_until(until=[{"metric": "altitude", "greater_than": 1}], max_real_s=1.0)
    assert report == {"stopped_by": {"kind": "law"}}
    assert seen["label"] == "fly_until"
    assert jobs.running_job_id() is None  # nothing registered


def test_fly_descent_background_carries_the_enriched_report(clean_jobs, patch_fly):
    def fake_fly(**kwargs):
        return {"stopped_by": {"kind": "law"}}

    patch_fly(fake_fly)
    job = fly_tools.fly_descent(touchdown_mps=8.0, throttle_reserve=0.05, touchdown_drift_mps=3.0,
                                terminal_alt_m=150.0, background=True)
    done = _wait_done(job)
    assert done["state"] == "done"
    # the background report is enriched exactly like the blocking one: phase, touchdown, notes
    assert done["report"]["phase_at_end"]  # the real guidance wrote its phase
    assert "touchdown" in done["report"] and "stopped_by" in done["report"]
    assert "chute_assisted" not in done["report"]  # no assist happened in this dry run


def test_fly_descent_max_real_s_is_respected_and_reported(clean_jobs, patch_fly):
    """#2 (2026-12-04, mission 20261204-153046): fly_descent silently overrode the caller's
    max_real_s with max(600, 1.5 x max_game_s) (passed 580, ran 948 s), while fly_until honoured it.
    The parameter is now respected, and the report carries the value actually applied."""
    seen = {}

    def fake_fly(**kwargs):
        seen.update(kwargs)
        return {"stopped_by": {"kind": "law"}}

    patch_fly(fake_fly)
    report = fly_tools.fly_descent(touchdown_mps=8.0, throttle_reserve=0.05, touchdown_drift_mps=3.0,
                                   terminal_alt_m=150.0, max_real_s=580.0)
    assert seen["max_real_s"] == 580.0  # blocking mode: the caller's value reaches the reflex
    assert report["max_real_s_applied"] == 580.0
    seen.clear()
    job = fly_tools.fly_descent(touchdown_mps=8.0, throttle_reserve=0.05, touchdown_drift_mps=3.0,
                                terminal_alt_m=150.0, background=True)
    done = _wait_done(job)
    assert seen["max_real_s"] == max(600.0, 900.0 * 1.5)  # null keeps the internal default
    assert done["report"]["max_real_s_applied"] == max(600.0, 900.0 * 1.5)


def test_fly_poll_unknown_job_raises_astra_error():
    from astra.errors import AstraError

    with pytest.raises(AstraError, match="unknown job"):
        fly_tools.fly_poll("nope")


# ---------------------------------------------------------------------------------------------
# fly_abort: the stop file is how a flight that is already running gets told to stop

def test_fly_abort_tells_the_running_flight_to_stop(clean_jobs, tmp_path, monkeypatch, patch_fly):
    import types

    stop = tmp_path / "STOP"
    monkeypatch.setattr(fly_tools, "CONFIG", types.SimpleNamespace(stop_file=stop))
    gate, seen = threading.Event(), {}

    def fake_fly(**kwargs):
        gate.wait(2.0)
        seen["marker_inside"] = stop.exists()  # what engine.fly polls on every tick
        return {"stopped_by": {"kind": "cancel", "detail": f"{stop} appeared"}}

    patch_fly(fake_fly)
    job = fly_tools.fly_until(until=[{"metric": "altitude", "greater_than": 1}], background=True)
    out = fly_tools.fly_abort()  # no job_id: the one that is running
    assert out["aborted"] is True and out["job_id"] == job["job_id"]
    assert stop.exists() and job["job_id"] in stop.read_text(encoding="utf-8")
    gate.set()
    done = _wait_done(job)
    assert seen["marker_inside"] is True
    assert done["state"] == "done" and done["report"]["stopped_by"]["kind"] == "cancel"
    assert not stop.exists()  # the job cleared its own marker, so the next flight starts clean


def test_a_stale_stop_marker_does_not_kill_the_next_flight(clean_jobs, tmp_path, monkeypatch, patch_fly):
    import types

    stop = tmp_path / "STOP"
    stop.write_text("left over from an earlier abort\n", encoding="utf-8")
    monkeypatch.setattr(fly_tools, "CONFIG", types.SimpleNamespace(stop_file=stop))
    seen = {}

    def fake_fly(**kwargs):
        seen["marker_at_start"] = stop.exists()
        return {"stopped_by": {"kind": "law"}}

    patch_fly(fake_fly)
    job = fly_tools.fly_until(until=[{"metric": "altitude", "greater_than": 1}], background=True)
    _wait_done(job)
    assert seen["marker_at_start"] is False  # cleared before the reflex's first tick


def test_fly_abort_with_no_flight_running_raises():
    from astra.errors import AstraError

    with pytest.raises(AstraError, match="nothing to abort"):
        fly_tools.fly_abort()


def test_fly_abort_on_a_finished_job_says_so_instead_of_marking_it(clean_jobs, patch_fly):
    def fake_fly(**kwargs):
        return {"stopped_by": {"kind": "law"}}

    patch_fly(fake_fly)
    job = fly_tools.fly_until(until=[{"metric": "altitude", "greater_than": 1}], background=True)
    _wait_done(job)
    out = fly_tools.fly_abort(job["job_id"])
    assert out["aborted"] is False and out["state"] == "done"
    assert "already finished" in out["note"]
