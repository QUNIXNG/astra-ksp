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


def _wait_done(job_id: dict, timeout: float = 2.0) -> dict:
    for _ in range(int(timeout / 0.02)):
        out = jobs.poll(job_id["job_id"])
        if out["state"] != "running":
            return out
        time.sleep(0.02)
    raise AssertionError("job never finished")


def test_fly_until_background_returns_a_job_and_delivers_the_report(clean_jobs):
    calls = []

    def fake_fly(**kwargs):
        calls.append(kwargs)
        gate = threading.Event()
        gate.wait(0.1)  # small real wait so 'running' is observable
        return {"stopped_by": {"kind": "law"}, "label": kwargs["label"]}

    orig = fly_tools.fly
    fly_tools.fly = fake_fly
    try:
        job = fly_tools.fly_until(until=[{"metric": "altitude", "greater_than": 10000}],
                                  max_real_s=5.0, background=True)
    finally:
        fly_tools.fly = orig
    assert job["state"] == "running" and job["label"] == "fly_until"
    done = _wait_done(job)
    assert done["state"] == "done"
    assert done["report"]["label"] == "fly_until"
    assert calls and calls[0]["label"] == "fly_until" and calls[0]["max_real_s"] == 5.0


def test_fly_until_blocking_is_unchanged(clean_jobs):
    seen = {}

    def fake_fly(**kwargs):
        seen.update(kwargs)
        return {"stopped_by": {"kind": "law"}}

    orig = fly_tools.fly
    fly_tools.fly = fake_fly
    try:
        report = fly_tools.fly_until(until=[{"metric": "altitude", "greater_than": 1}], max_real_s=1.0)
    finally:
        fly_tools.fly = orig
    assert report == {"stopped_by": {"kind": "law"}}
    assert seen["label"] == "fly_until"
    assert jobs.running_job_id() is None  # nothing registered


def test_fly_descent_background_carries_the_enriched_report(clean_jobs):
    def fake_fly(**kwargs):
        return {"stopped_by": {"kind": "law"}}

    orig_fly = fly_tools.fly
    fly_tools.fly = fake_fly
    try:
        job = fly_tools.fly_descent(touchdown_mps=8.0, throttle_reserve=0.05, touchdown_drift_mps=3.0,
                                    terminal_alt_m=150.0, background=True)
    finally:
        fly_tools.fly = orig_fly
    done = _wait_done(job)
    assert done["state"] == "done"
    # the background report is enriched exactly like the blocking one: phase, touchdown, notes
    assert done["report"]["phase_at_end"]  # the real guidance wrote its phase
    assert "touchdown" in done["report"] and "stopped_by" in done["report"]
    assert "chute_assisted" not in done["report"]  # no assist happened in this dry run


def test_fly_descent_max_real_s_is_respected_and_reported(clean_jobs):
    """#2 (2026-12-04, mission 20261204-153046): fly_descent silently overrode the caller's
    max_real_s with max(600, 1.5 x max_game_s) (passed 580, ran 948 s), while fly_until honoured it.
    The parameter is now respected, and the report carries the value actually applied."""
    seen = {}

    def fake_fly(**kwargs):
        seen.update(kwargs)
        return {"stopped_by": {"kind": "law"}}

    orig_fly = fly_tools.fly
    fly_tools.fly = fake_fly
    try:
        report = fly_tools.fly_descent(touchdown_mps=8.0, throttle_reserve=0.05, touchdown_drift_mps=3.0,
                                       terminal_alt_m=150.0, max_real_s=580.0)
        assert seen["max_real_s"] == 580.0  # blocking mode: the caller's value reaches the reflex
        assert report["max_real_s_applied"] == 580.0
        seen.clear()
        job = fly_tools.fly_descent(touchdown_mps=8.0, throttle_reserve=0.05, touchdown_drift_mps=3.0,
                                    terminal_alt_m=150.0, background=True)
    finally:
        fly_tools.fly = orig_fly
    assert seen["max_real_s"] == max(600.0, 900.0 * 1.5)  # null keeps the internal default
    done = _wait_done(job)
    assert done["report"]["max_real_s_applied"] == max(600.0, 900.0 * 1.5)


def test_fly_poll_unknown_job_raises_astra_error():
    from astra.errors import AstraError

    with pytest.raises(AstraError, match="unknown job"):
        fly_tools.fly_poll("nope")
