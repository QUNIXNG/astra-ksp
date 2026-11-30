"""`astra step`: one slice of game time, one reading, one decision."""

from __future__ import annotations

import pytest

from astra import stepper
from astra.errors import AstraError
from astra.stepper import MAX_STEP_S, format_line, step


class _Clock:
    """A UT that advances by the requested sleep, so a slice can finish without real time passing."""

    def __init__(self, ut: float = 2854300.0, warp: int = 1, frozen: bool = False) -> None:
        self.ut = ut
        self.rails_warp_factor = warp
        self.physics_warp_factor = 0
        self.frozen = frozen
        self.sleeps: list[float] = []

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        if not self.frozen:
            self.ut += seconds * max(1, self.rails_warp_factor)


class _FakeConn:
    """The parts of KSP that stepping touches: the clock, the warp factor and the pause flag."""

    def __init__(self, paused: bool = True, style: str = "silent", clock: _Clock | None = None) -> None:
        self.sc = clock or _Clock()
        self._paused = paused
        self.pause_style = style
        self.pause_calls: list[bool] = []
        self.flight_checked = 0
        self.running_used = 0

    def require_flight(self) -> None:
        self.flight_checked += 1

    @property
    def paused(self) -> bool:
        return self._paused

    def set_paused(self, value: bool, style: str | None = None) -> None:
        self.pause_calls.append(value)
        self._paused = value

    def running(self, settle_s: float = 0.0):
        import contextlib

        self.running_used += 1
        return contextlib.nullcontext()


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
def clock(monkeypatch):
    c = _Clock()
    monkeypatch.setattr(stepper.time, "sleep", c.sleep)
    monkeypatch.setattr(stepper, "probe", lambda: _FakeProbe(dict(METRICS, ut=c.ut)))
    return c


def test_a_slice_runs_for_the_requested_game_seconds_and_stops_the_sim_again(clock):
    conn = _FakeConn(paused=True, clock=clock)

    result = step(12, conn=conn)

    assert result["game_s"] == pytest.approx(12)
    assert conn.flight_checked == 1
    assert conn.pause_calls == [False, True], "unpause for the slice, pause at the end"
    assert result["paused"] is True


def test_the_slice_is_measured_in_game_seconds_so_warp_cannot_overshoot_it(clock):
    clock.rails_warp_factor = 4
    conn = _FakeConn(clock=clock)

    result = step(5, conn=conn)

    assert 5 <= result["game_s"] <= 5.25, "4x warp, five game seconds within one poll of it"
    assert result["warp"] == 4
    assert clock.sleeps and max(clock.sleeps) <= 0.05, "the sleep is aimed at what is left, not a flat poll"


def test_a_warp_too_coarse_to_slice_is_refused_rather_than_reported_as_a_long_slice(clock):
    clock.rails_warp_factor = 1000
    conn = _FakeConn(clock=clock)

    with pytest.raises(AstraError) as excinfo:
        step(5, conn=conn)

    assert "too coarse" in str(excinfo.value) and "1000x" in str(excinfo.value)
    assert conn.pause_calls == [], "the pause is never released for a slice that will not run"
    assert conn.paused is True
    assert clock.sleeps == [], "nothing is advanced"


def test_repeat_must_be_a_whole_number_of_slices(clock):
    from astra.cli import _positive_int

    assert _positive_int("3") == 3
    for bad in ("0", "-2"):
        with pytest.raises(Exception):
            _positive_int(bad)


def test_the_reading_comes_back_with_the_reply_so_the_next_slice_needs_no_second_call(clock):
    result = step(5, conn=_FakeConn(clock=clock))

    assert result["ut"] == pytest.approx(clock.ut)
    assert result["state"]["altitude"] == 12345.0
    assert result["state"]["situation"] == "flying"
    assert set(stepper.ROW_FIELDS) == set(result["state"])


def test_no_pause_leaves_the_sim_running_for_a_slice_already_known_to_be_safe(clock):
    conn = _FakeConn(paused=True, clock=clock)

    result = step(3, pause=False, conn=conn)

    assert conn.pause_calls == [False]
    assert result["paused"] is False


def test_a_sim_that_was_already_running_is_not_paused_on_the_way_in(clock):
    conn = _FakeConn(paused=False, clock=clock)

    step(3, conn=conn)

    assert conn.pause_calls == [True], "only the pause at the end — that is the decision boundary"
    assert conn.paused is True


def test_an_unreadable_warp_is_refused_instead_of_assumed_to_be_one_x(clock):
    """Guessing 1x turns the poll guard off exactly when the game is running fast."""
    conn = _FakeConn(clock=clock)

    class _Blind:
        @property
        def rails_warp_factor(self):
            raise RuntimeError("kRPC stream dropped")

        @property
        def physics_warp_factor(self):
            raise RuntimeError("kRPC stream dropped")

        ut = clock.ut

    conn.sc = _Blind()
    with pytest.raises(AstraError) as excinfo:
        step(5, conn=conn)

    assert "time-warp factor" in str(excinfo.value)
    assert conn.pause_calls == [], "the game was never unpaused, so nothing has to be put back"
    assert conn.paused is True


def test_one_readable_warp_attribute_is_enough(clock):
    conn = _FakeConn(clock=clock)

    class _HalfBlind:
        rails_warp_factor = 4
        ut = clock.ut

        @property
        def physics_warp_factor(self):
            raise RuntimeError("physics warp stream missing")

    conn.sc = _HalfBlind()

    assert stepper._warp(conn) == 4


def test_the_overshoot_of_a_coarse_poll_is_reported_not_hidden(clock):
    """A poll at warp advances more than asked; the line has to say so, not round it away."""
    clock.rails_warp_factor = 4
    conn = _FakeConn(clock=clock)

    result = step(5, conn=conn)

    assert result["overshoot_s"] >= 0.0
    assert result["game_s"] == pytest.approx(5 + result["overshoot_s"], abs=0.01)
    assert "over" in format_line(result) or result["overshoot_s"] <= 0.05


def test_a_warp_that_rises_mid_slice_stops_the_slice_instead_of_reporting_it_afterwards(clock, monkeypatch):
    """Reporting the overshoot afterwards cannot undo a burn that already ran long."""
    conn = _FakeConn(clock=clock)
    calls = {"n": 0}

    def sleep(seconds: float) -> None:
        calls["n"] += 1
        if calls["n"] == 2:
            clock.rails_warp_factor = 1000
        clock.sleep(seconds)

    monkeypatch.setattr(stepper.time, "sleep", sleep)
    with pytest.raises(AstraError) as excinfo:
        step(10, conn=conn)

    assert "1000x" in str(excinfo.value) or "overshot" in str(excinfo.value)
    assert conn.paused is True, "the slice is stopped, not left running"


def test_pause_style_none_is_refused_instead_of_silently_not_stepping(clock):
    conn = _FakeConn(style="none", clock=clock)

    with pytest.raises(AstraError) as excinfo:
        step(5, conn=conn)

    assert "ASTRA_PAUSE_STYLE" in str(excinfo.value)
    assert conn.pause_calls == [], "nothing is touched when the policy forbids pausing"
    assert clock.sleeps == []


def test_a_clock_that_stops_moving_fails_loudly_instead_of_reporting_a_quiet_slice(clock, monkeypatch):
    clock.frozen = True
    conn = _FakeConn(clock=clock)
    now = [0.0]
    monkeypatch.setattr(stepper.time, "monotonic", lambda: now[0])
    clock.sleep = lambda seconds: now.__setitem__(0, now[0] + 1.0)  # 1 s per poll, 10 polls clear the stall guard
    monkeypatch.setattr(stepper.time, "sleep", clock.sleep)

    with pytest.raises(AstraError) as excinfo:
        step(5, conn=conn)

    assert "stopped advancing" in str(excinfo.value)


@pytest.mark.parametrize("seconds", [0, -1, MAX_STEP_S + 1])
def test_a_slice_longer_than_anyone_is_watching_is_refused(clock, seconds):
    conn = _FakeConn(clock=clock)

    with pytest.raises(ValueError):
        step(seconds, conn=conn)

    assert conn.pause_calls == [], "nothing is touched when the argument is nonsense"
    assert clock.sleeps == []


def test_the_line_is_readable_without_looking_anything_up(clock):
    line = format_line(step(12, conn=_FakeConn(clock=clock)), index=0)

    assert line.startswith("#1 +")
    assert "s game/" in line and "s wall" in line
    assert "alt   12.35 km" in line
    assert "apo   80.00" in line
    assert "peri   25.00" in line
    assert "8.65 t" in line
    assert line.endswith("flying  [paused]")


def test_warp_is_named_on_the_line_so_a_fast_slice_is_not_mistaken_for_a_slow_one(clock):
    clock.rails_warp_factor = 4
    line = format_line(step(5, conn=_FakeConn(clock=clock)), index=2)

    assert line.startswith("#3 +")
    assert "warp 4x" in line


def test_a_metric_that_did_not_come_back_prints_n_a_instead_of_crashing(clock, monkeypatch):
    monkeypatch.setattr(stepper, "probe", lambda: _FakeProbe({"ut": 1.0, "situation": "landed"}))

    line = format_line(step(1, conn=_FakeConn(clock=clock)), index=4)

    assert line.startswith("#5 +")
    assert "n/a" in line
    assert line.endswith("landed  [paused]")
