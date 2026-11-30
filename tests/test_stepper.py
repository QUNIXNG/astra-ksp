"""`astra step`: one slice of flight, one reading, one decision."""

from __future__ import annotations

import pytest

from astra import stepper
from astra.stepper import MAX_STEP_S, format_line, step


class _FakeConn:
    """The parts of KSP that stepping touches: the pause flag and the flight-scene guard."""

    def __init__(self, paused: bool = True) -> None:
        self._paused = paused
        self.pause_calls: list[bool] = []
        self.flight_checked = 0

    def require_flight(self) -> None:
        self.flight_checked += 1

    @property
    def paused(self) -> bool:
        return self._paused

    def set_paused(self, value: bool, style: str | None = None) -> None:
        self.pause_calls.append(value)
        self._paused = value


class _FakeProbe:
    def __init__(self, metrics: dict) -> None:
        self._metrics = metrics

    def read(self) -> dict:
        return dict(self._metrics)


METRICS = {
    "ut": 2854301.25,
    "altitude": 12345.0,
    "surface_altitude": 11900.0,
    "speed": 250.7,
    "vertical_speed": -101.2,
    "apoapsis_altitude": 80000.0,
    "periapsis_altitude": 25000.0,
    "eccentricity": 0.412,
    "stage": 3,
    "mass": 8650.0,
    "throttle": 0.0,
    "situation": "flying",
}


@pytest.fixture()
def fake(monkeypatch):
    slept: list[float] = []
    monkeypatch.setattr(stepper.time, "sleep", slept.append)
    monkeypatch.setattr(stepper, "probe", lambda: _FakeProbe(METRICS))
    return slept


def test_a_slice_runs_for_the_requested_time_and_stops_the_sim_again(fake):
    conn = _FakeConn(paused=True)

    result = step(12, conn=conn)

    assert fake == [12]
    assert conn.flight_checked == 1
    assert conn.pause_calls == [False, True], "unpause for the slice, pause at the end"
    assert result["paused"] is True


def test_the_reading_comes_back_with_the_reply_so_the_next_slice_needs_no_second_call(fake):
    result = step(5, conn=_FakeConn())

    assert result["ut"] == 2854301.25
    assert result["state"]["altitude"] == 12345.0
    assert result["state"]["apoapsis_altitude"] == 80000.0
    assert result["state"]["situation"] == "flying"
    assert set(stepper.ROW_FIELDS) == set(result["state"])


def test_no_pause_leaves_the_sim_running_for_a_slice_already_known_to_be_safe(fake):
    conn = _FakeConn(paused=True)

    result = step(3, pause=False, conn=conn)

    assert conn.pause_calls == [False]
    assert result["paused"] is False


def test_a_sim_that_was_already_running_is_not_paused_on_the_way_in(fake):
    conn = _FakeConn(paused=False)

    step(3, conn=conn)

    assert conn.pause_calls == [True], "only the pause at the end"


@pytest.mark.parametrize("seconds", [0, -1, MAX_STEP_S + 1])
def test_a_slice_longer_than_anyone_is_watching_is_refused(fake, seconds):
    conn = _FakeConn()

    with pytest.raises(ValueError):
        step(seconds, conn=conn)

    assert conn.pause_calls == [], "nothing is touched when the argument is nonsense"
    assert fake == []


def test_the_line_is_readable_without_looking_anything_up(fake):
    line = format_line(step(12, conn=_FakeConn()), index=0)

    assert line.startswith("#1 t+")
    assert "alt   12.35 km" in line
    assert "apo   80.00" in line
    assert "peri   25.00" in line
    assert "8.65 t" in line
    assert line.endswith("flying  [paused]")


def test_a_metric_that_did_not_come_back_prints_n_a_instead_of_crashing(fake, monkeypatch):
    monkeypatch.setattr(stepper, "probe", lambda: _FakeProbe({"ut": 1.0, "situation": "landed"}))

    line = format_line(step(1, conn=_FakeConn()), index=4)

    assert line.startswith("#5 t+")
    assert "n/a" in line
    assert line.endswith("landed  [paused]")
