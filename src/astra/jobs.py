"""Background flight jobs.

The MCP client cuts a tool call off at ~60 s, but a reflex flight legitimately runs for
minutes. Tools that fly therefore accept ``background=True``: they start the flight in a
daemon thread, register it here, and return a job id at once. ``fly_poll`` then reports
progress and hands over the report when the flight lands. One flight at a time: the bridge
and the reflex are not safe to run concurrently, so a second start is refused while one is
running. Jobs keep their report until the next start — fetch it via fly_poll in time; the job table
never grows past one finished report plus the current flight.

A running job owns the vessel's controls, and a background flight does not hold ``GAME_LOCK``, so the
lock alone cannot keep stray commands off the ship: ``registry.call`` asks :func:`running_job` and
refuses anything that is not read-only (see ``registry.flight_guard``). The slot is released when the
flight returns, and also when it dies hard — a wedged slot would block every control tool.
"""

from __future__ import annotations

import threading
import time
import uuid
from typing import Any, Callable

_LOCK = threading.Lock()
_JOBS: dict[str, dict[str, Any]] = {}
_CURRENT: str | None = None  # the running job, if any


def start(label: str, fn: Callable[[], Any]) -> dict[str, Any]:
    """Run fn() in a daemon thread under a fresh job id. Refuses when a flight is running."""
    global _CURRENT
    with _LOCK:
        global _CURRENT
        if _CURRENT is not None:
            raise RuntimeError(
                f"a flight job is already running ({_JOBS[_CURRENT]['label']}, job {_CURRENT}); "
                "poll it with fly_poll before starting another")
        # one flight at a time and one report per flight: drop stale reports from past flights
        _JOBS.clear()
        job_id = uuid.uuid4().hex[:12]
        _JOBS[job_id] = {"id": job_id, "label": label, "state": "running",
                         "started": time.monotonic(), "ended": None, "report": None}
        _CURRENT = job_id

    def work() -> None:
        nonlocal job_id
        state, report = "error", None
        try:
            try:
                report = fn()
                state = "done"
            except BaseException as exc:  # noqa: BLE001 — the error IS the result, fly_poll carries it
                # BaseException too: a flight thread that dies on SystemExit/KeyboardInterrupt must
                # still free the slot, or every control tool stays refused for the rest of the session.
                report = {"error": f"{type(exc).__name__}: {exc}"}
        finally:
            with _LOCK:
                job = _JOBS[job_id]
                job["state"] = state
                job["ended"] = time.monotonic()
                job["report"] = report if report is not None else {"error": "the flight thread died"}
                global _CURRENT
                _CURRENT = None

    threading.Thread(target=work, name=f"astra-job-{job_id}", daemon=True).start()
    return {"job_id": job_id, "label": label, "state": "running",
            "note": "flight started in the background; poll fly_poll(job_id) until state=done, "
                    "then the report field carries the full fly result"}


def poll(job_id: str) -> dict[str, Any]:
    """Status of one job: running (with elapsed seconds) or done/error (with the report)."""
    with _LOCK:
        job = _JOBS.get(job_id)
        if job is None:
            raise KeyError(job_id)
        out: dict[str, Any] = {"job_id": job_id, "label": job["label"], "state": job["state"]}
        if job["state"] == "running":
            out["elapsed_s"] = round(time.monotonic() - job["started"], 1)
            out["note"] = "still flying; call fly_poll again in a little while"
        else:
            out["elapsed_s"] = round(job["ended"] - job["started"], 1)
            out["report"] = job["report"]
        return out


def running_job_id() -> str | None:
    with _LOCK:
        return _CURRENT


def running_job() -> dict[str, Any] | None:
    """The running job as ``{id, label}``, or None when nothing is flying (a copy, not the record)."""
    with _LOCK:
        if _CURRENT is None:
            return None
        job = _JOBS.get(_CURRENT)
        return {"id": _CURRENT, "label": job["label"]} if job else {"id": _CURRENT, "label": "unknown"}
