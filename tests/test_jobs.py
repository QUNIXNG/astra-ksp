# -*- coding: utf-8 -*-
"""Background flight jobs: start/poll lifecycle, single-flight guard, error carrying."""
import threading
import time

import pytest

from astra import jobs


def test_start_returns_at_once_and_poll_delivers_the_report():
    gate = threading.Event()

    def flight():
        gate.wait(2.0)
        return {"stopped_by": "law", "value": 42}

    started = jobs.start("fly_test", flight)
    assert started["state"] == "running" and started["job_id"]

    running = jobs.poll(started["job_id"])
    assert running["state"] == "running" and "elapsed_s" in running

    gate.set()
    for _ in range(100):
        done = jobs.poll(started["job_id"])
        if done["state"] == "done":
            break
        time.sleep(0.02)
    assert done["state"] == "done"
    assert done["report"] == {"stopped_by": "law", "value": 42}
    assert done["elapsed_s"] >= 0.0


def test_error_inside_the_job_becomes_a_pollable_error_report():
    def boom():
        raise ValueError("the engines are gone")

    job = jobs.start("fly_boom", boom)
    for _ in range(100):
        out = jobs.poll(job["job_id"])
        if out["state"] != "running":
            break
        time.sleep(0.02)
    assert out["state"] == "error"
    assert "ValueError" in out["report"]["error"]
    # the slot is free again: a new flight may start
    assert jobs.running_job_id() is None


def test_second_start_is_refused_while_one_is_flying():
    gate = threading.Event()
    try:
        first = jobs.start("fly_long", lambda: gate.wait(2.0) or {"ok": True})
        with pytest.raises(RuntimeError, match="already running"):
            jobs.start("fly_second", lambda: {"ok": True})
    finally:
        gate.set()
    for _ in range(100):
        if jobs.poll(first["job_id"])["state"] == "done":
            break
        time.sleep(0.02)


def test_done_job_does_not_block_the_next_start():
    """A finished flight leaves the slot free even before fly_poll fetches its report."""
    first = jobs.start("fly_first", lambda: {"ok": True})
    for _ in range(100):
        if jobs.poll(first["job_id"])["state"] == "done":
            break
        time.sleep(0.02)
    assert jobs.running_job_id() is None
    # not polled yet, but the single-flight guard only looks at the running slot
    second = jobs.start("fly_second", lambda: {"ok": True})
    assert second["state"] == "running" and second["job_id"] != first["job_id"]
    for _ in range(100):
        if jobs.poll(second["job_id"])["state"] == "done":
            break
        time.sleep(0.02)


def test_next_start_clears_finished_jobs():
    """Stale reports from past flights are dropped on the next start, so the table stays small."""
    first = jobs.start("fly_first", lambda: {"n": 1})
    for _ in range(100):
        if jobs.poll(first["job_id"])["state"] == "done":
            break
        time.sleep(0.02)
    jobs.poll(first["job_id"])  # report was fetched but not cleaned up by poll
    assert first["job_id"] in jobs._JOBS  # still there before the next flight
    second = jobs.start("fly_second", lambda: {"n": 2})
    assert first["job_id"] not in jobs._JOBS  # the new start dropped the stale report
    assert list(jobs._JOBS.keys()) == [second["job_id"]]
    for _ in range(100):
        if jobs.poll(second["job_id"])["state"] == "done":
            break
        time.sleep(0.02)


def test_unknown_job_is_a_keyerror():
    with pytest.raises(KeyError):
        jobs.poll("no-such-job")
