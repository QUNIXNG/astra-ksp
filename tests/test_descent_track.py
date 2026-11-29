"""The ground-track sweep under the descent: even samples, the mandatory midpoints, and the bisection
of the stretches that actually climb or drop.

Even samples alone miss a ridge narrower than the gap between them, and the gap grows with the
stopping distance — 20 m at 30 m/s but ~740 m at 300 m/s. Height differences alone cannot be the
only trigger, because a ridge thin enough to hide between two samples produces no difference at all,
so the midpoints are always taken. These tests pin that, the bisection on top of it, its bound, and
the residual blind spot that remains.
"""

import math

import pytest

from astra.reflex.descent import (
    LOOKAHEAD_SAMPLES,
    REFINE_MAX_EXTRA,
    REFINE_STEP_M,
    ground_track_points,
    sample_ground_track,
)

R = 200_000.0  # Mun radius
POS = (R, 0.0, 0.0)  # 0 N, 0 E
EAST = (0.0, 0.0, 1.0)  # travelling east, along +lon


def ahead_for(speed: float, accel: float = 5.0) -> float:
    """The sweep length descent.py computes: out past the predicted stopping point."""
    return 200.0 + 1.3 * (speed * speed / (2.0 * accel))


def ridge_terrain(center_m: float, sigma_m: float, height_m: float):
    """A gaussian ridge sitting `center_m` along the track."""

    def terrain(lat: float, lon: float) -> float:
        d = math.radians(lon) * R
        return height_m * math.exp(-((d - center_m) ** 2) / (2.0 * sigma_m**2))

    return terrain


def peak(samples) -> float:
    return max(s[3] for s in samples)


def test_a_narrow_ridge_between_even_samples_is_found():
    ahead = ahead_for(300.0)  # 11,900 m; even samples sit 744 m apart
    spacing = ahead / LOOKAHEAD_SAMPLES
    center = spacing * 6.75  # between an even sample and the next midpoint: only the bisection has a chance
    terrain = ridge_terrain(center, spacing / 5.0, 120.0)

    even = [(0.0, *lat_lon, terrain(*lat_lon)) for lat_lon in ground_track_points(POS, EAST, ahead, LOOKAHEAD_SAMPLES, R)]
    refined = sample_ground_track(terrain, POS, EAST, ahead, LOOKAHEAD_SAMPLES, R)

    assert peak(even) < 0.6 * 120.0  # the even sweep only catches the flank
    assert peak(refined) > 0.95 * 120.0  # the refined sweep reaches the crest
    assert len(refined) > len(even)
    assert len(refined) - len(even) <= REFINE_MAX_EXTRA


def test_the_midpoint_is_enough_when_the_ridge_sits_between_two_samples():
    ahead = ahead_for(300.0)
    spacing = ahead / LOOKAHEAD_SAMPLES
    terrain = ridge_terrain(spacing * 6.5, spacing / 5.0, 120.0)  # dead centre of a coarse gap
    refined = sample_ground_track(terrain, POS, EAST, ahead, LOOKAHEAD_SAMPLES, R)
    assert peak(refined) > 0.95 * 120.0


def test_flat_ground_costs_only_the_mandatory_midpoints():
    terrain = lambda lat, lon: 1850.0  # noqa: E731 - a constant is the whole point
    samples = sample_ground_track(terrain, POS, EAST, ahead_for(300.0), LOOKAHEAD_SAMPLES, R)
    assert len(samples) == 2 * LOOKAHEAD_SAMPLES + 1  # no bisection on top
    assert peak(samples) == pytest.approx(1850.0)


def test_a_gentle_slope_below_the_threshold_takes_no_bisection():
    # 15 m of climb spread over the whole sweep: every half-gap moves well under REFINE_STEP_M
    ahead = ahead_for(60.0)
    samples = sample_ground_track(
        lambda lat, lon: 15.0 * min(1.0, math.radians(lon) * R / ahead), POS, EAST, ahead, LOOKAHEAD_SAMPLES, R,
    )
    assert len(samples) == 2 * LOOKAHEAD_SAMPLES + 1
    assert abs(samples[-1][3] - samples[0][3]) > REFINE_STEP_M / 4  # the slope is real, just not steep


def test_a_symmetric_ridge_between_two_samples_is_found_by_the_high_ground_rule():
    """Both ends of the half-gap sit at the same height, so the spread is zero; the sweep is refined
    because that shared height is far above the low ground the sweep has seen."""
    ahead = ahead_for(300.0)
    spacing = ahead / LOOKAHEAD_SAMPLES
    terrain = ridge_terrain(spacing * 6.75, spacing / 5.0, 120.0)
    samples = sample_ground_track(terrain, POS, EAST, ahead, LOOKAHEAD_SAMPLES, R)
    assert peak(samples) > 0.85 * 120.0


def test_the_extra_samples_are_capped():
    # a ramp: every half-gap differs by far more than the threshold, so every one wants bisecting
    def ramp(lat: float, lon: float) -> float:
        return math.radians(lon) * R * 10.0

    samples = sample_ground_track(ramp, POS, EAST, ahead_for(500.0), LOOKAHEAD_SAMPLES, R)
    assert len(samples) - (LOOKAHEAD_SAMPLES + 1) == REFINE_MAX_EXTRA


def test_samples_come_back_in_distance_order():
    terrain = ridge_terrain(3000.0, 300.0, 200.0)
    samples = sample_ground_track(terrain, POS, EAST, ahead_for(200.0), LOOKAHEAD_SAMPLES, R)
    distances = [s[0] for s in samples]
    assert distances == sorted(distances)
    assert distances[0] == pytest.approx(0.0)
    assert distances[-1] == pytest.approx(ahead_for(200.0))


def test_the_blind_spot_that_remains_is_a_quarter_gap_ridge():
    """A ridge half the width of the finest sample spacing still hides. This is the documented limit:
    the terminal phase flies the last metres on its own altitude reading, not on this sweep."""
    ahead = ahead_for(300.0)
    spacing = ahead / LOOKAHEAD_SAMPLES
    terrain = ridge_terrain(spacing * 6.25, spacing / 40.0, 120.0)  # very thin, quarter-gap offset
    refined = sample_ground_track(terrain, POS, EAST, ahead, LOOKAHEAD_SAMPLES, R)
    assert peak(refined) < 0.5 * 120.0
