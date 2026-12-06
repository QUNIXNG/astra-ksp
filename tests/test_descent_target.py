"""Targeted landings (ZEM/ZEV divert) and minimum-throttle engines in the descent reflex.

Two features, one file, because both live in DescentGuidance and both are checked offline:

* Targeted landing: with a target (lat, lon) the height-first brake and the terminal phase steer
  their horizontal thrust by a minimum-energy ZEM/ZEV command toward the target instead of only
  killing drift. The math is pinned analytically here; the closed-loop behaviour is pinned in the
  simulator (tests/descent_sim.py), including that a target near the natural touchdown costs almost
  nothing and that the pre-check refuses a target the stage cannot reach.
* Minimum throttle: an engine with minThrust > 0 produces minThrust + throttle·(maxThrust−minThrust)
  when lit, so throttle is not proportional to thrust. The guidance searches in acceleration space
  and maps back through the real line; the simulator flies the real line so the loops see it.

No target means the old behaviour: the regression test at the bottom flies the same scene with and
without the new code paths and compares the results.
"""

import math

import pytest

from astra.errors import AstraError
from astra.reflex import vec
from astra.reflex.descent import (
    great_circle_m,
    solve_tgo,
    zem_zev_accel,
)
from tests.descent_sim import Body, Lander, Sim, guidance

MUN = dict(radius_m=200_000.0, surface_g=1.63)
APPROACH = dict(altitude_m=14_000.0, lon_deg=0.0, horizontal_mps=565.0, vertical_mps=-69.0)
R = 200_000.0


def flat(lon: float) -> float:
    return 1850.0


def rising(lon: float) -> float:
    x = min(1.0, max(0.0, (-lon - 18.0) / 10.0))
    return 1850.0 + 300.0 * (3 * x * x - 2 * x ** 3) + 40.0 * math.sin(lon * 7.0)


def lander(**overrides) -> Lander:
    args = dict(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=6_770.0 * 0.55)
    args.update(overrides)
    return Lander(**args)


def fly_to(terrain, target, **guide_overrides):
    """Fly the standard Mun approach to `target`; returns (result, guide, sim)."""
    body = Body(terrain=terrain, **MUN)
    sim = Sim(body, lander(), **APPROACH)
    guide = guidance(target=target, max_divert_m=150_000.0, **guide_overrides)
    return sim.run(guide), guide, sim


def natural_touchdown_lon(terrain) -> float:
    """Where the untargeted guidance puts the lander: the reference the target offsets are measured from."""
    body = Body(terrain=terrain, **MUN)
    sim = Sim(body, lander(), **APPROACH)
    sim.run(guidance())
    return sim.lon()


def offset_target(base_lon: float, along_m: float) -> tuple[float, float]:
    """A target `along_m` metres past the natural touchdown along the westward ground track."""
    return (0.0, base_lon - math.degrees(along_m / R))


# -- the guidance math ------------------------------------------------------------------------


def test_zem_zev_matches_the_constant_acceleration_solution():
    """The profile a·(t) = u0 + u1·t that arrives at the target at rest: integrating it must land on
    the target with zero velocity. This pins the derivation, not just the algebra."""
    r, v, r_d, g, T = (300.0, 0.0, -50.0), (40.0, 0.0, -25.0), (0.0, 0.0, 60.0), (0.0, -1.63, 0.0), 90.0
    u0 = zem_zev_accel(r, v, r_d, g, T)
    u1 = vec.scale(vec.add(vec.add(v, vec.scale(g, T)), vec.scale(u0, T)), -2.0 / (T * T))
    r_end = vec.add(vec.add(r, vec.scale(v, T)), vec.scale(g, 0.5 * T * T))
    r_end = vec.add(r_end, vec.scale(u0, 0.5 * T * T))
    r_end = vec.add(r_end, vec.scale(u1, T ** 3 / 6.0))
    v_end = vec.add(vec.add(vec.add(v, vec.scale(g, T)), vec.scale(u0, T)), vec.scale(u1, 0.5 * T * T))
    assert vec.norm(vec.sub(r_end, r_d)) < 1e-6
    assert vec.norm(v_end) < 1e-6


def test_zem_zev_closed_form_matches_the_definition():
    r, v, r_d, g, T = (1.0, 2.0, 3.0), (4.0, 5.0, 6.0), (7.0, 8.0, 9.0), (0.0, -1.63, 0.0), 41.0
    zem = vec.sub(vec.sub(vec.sub(r_d, r), vec.scale(v, T)), vec.scale(g, 0.5 * T * T))
    zev = vec.scale(vec.add(v, vec.scale(g, T)), -1.0)
    from_definition = vec.sub(vec.scale(zem, 6.0 / T ** 2), vec.scale(zev, 2.0 / T))
    closed = vec.sub(vec.sub(vec.scale(vec.sub(r_d, r), 6.0 / T ** 2), vec.scale(v, 4.0 / T)), g)
    assert vec.norm(vec.sub(from_definition, closed)) < 1e-9


def test_the_command_decays_to_hover_and_points_at_the_target():
    r, v, g = (R + 1000.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, -1.63, 0.0)
    r_d = (0.0, 0.0, R + 1850.0)  # 90 deg of longitude away: along +z in this frame
    far = zem_zev_accel(r, v, r_d, g, 20_000.0)
    near = zem_zev_accel(r, v, r_d, g, 200.0)
    assert vec.norm(far) < vec.norm(near)  # time-to-go buys thrust budget
    assert far[2] > 0.0 and near[2] > 0.0  # pointed at the target, not away from it
    assert vec.norm(far) == pytest.approx(1.63, abs=0.01)  # that far out it is the hover command −g


def test_solve_tgo_is_monotone_and_reports_infeasibility():
    r, v, g = (R + 2000.0, 0.0, 0.0), (0.0, 0.0, -300.0), (0.0, -1.63, 0.0)
    r_d = (0.0, 0.0, R + 1850.0)
    for a_lim in (2.0, 5.0, 20.0):
        T, feasible = solve_tgo(r, v, r_d, g, a_lim)
        assert feasible
        assert vec.norm(zem_zev_accel(r, v, r_d, g, T)) <= a_lim * 1.000001
    # a target that is already unreachable within the horizon: feasible False, command still usable
    T, feasible = solve_tgo(r, v, r_d, g, 0.05)
    assert not feasible and T > 0.0


def test_great_circle_distance_hits_quarter_circumference():
    assert great_circle_m(0.0, 0.0, 0.0, 90.0, R) == pytest.approx(math.pi * R / 2.0, rel=1e-9)
    assert great_circle_m(10.0, 20.0, 10.0, 20.0, R) == pytest.approx(0.0, abs=1e-6)
    # small offsets round-trip the arc the simulator uses
    d = 300.0
    assert great_circle_m(0.0, 0.0, 0.0, math.degrees(d / R), R) == pytest.approx(d, rel=1e-6)


# -- minimum throttle (P3) --------------------------------------------------------------------


def test_throttle_for_inverts_the_real_thrust_line():
    g = guidance()
    g.a_min = 2.0  # 2 m/s² floor, 8.86 m/s² max: the line is 2 + thr·6.86
    a_max = 60_000.0 / 6_770.0
    assert g.throttle_for(0.0, a_max) == 0.0  # off stays off
    assert g.throttle_for(1.0, a_max) == pytest.approx(g.a_min / a_max)  # below the floor: lit at the floor
    for accel in (2.5, 4.0, 6.0, 8.0):
        thr = g.throttle_for(accel, a_max)
        assert g.accel_of(thr, a_max) == pytest.approx(accel, rel=1e-9)
    assert g.throttle_for(a_max, a_max) == pytest.approx(1.0)


def test_zero_min_thrust_is_exactly_the_old_linear_law():
    g = guidance()
    a_max = 8.0
    for accel in (0.0, 1.0, 4.0, 8.0, 12.0):
        assert g.throttle_for(accel, a_max) == pytest.approx(max(0.0, min(1.0, accel / a_max)))


def test_start_refuses_engines_whose_floor_beats_gravity():
    m = {"available_thrust": 60_000.0, "mass": 6_770.0, "local_g": 1.63, "vertical_speed": -60.0,
         "situation": "flying", "periapsis_altitude": -1.0, "surface_altitude": 800.0,
         "horizontal_speed": 10.0, "stage_dv": 900.0, "altitude": 800.0,
         "min_thrust": 13_540.0, "ut": 0.0}  # 2.0 m/s² floor: above surface g, cannot hold height
    with pytest.raises(AstraError, match="minimum thrust"):
        guidance().start(_StubCtx(), m)


def test_start_notes_a_large_minimum_throttle():
    g = guidance()
    m = {"available_thrust": 150_000.0, "mass": 6_770.0, "local_g": 9.81, "vertical_speed": -60.0,
         "situation": "flying", "periapsis_altitude": -1.0, "surface_altitude": 800.0,
         "horizontal_speed": 10.0, "stage_dv": 3_000.0, "altitude": 800.0,
         "min_thrust": 27_080.0, "ut": 0.0}  # 4.0 of 22.2 m/s² is 18 % of the band: flyable, but coarse
    g.start(_StubCtx(), m)
    assert g.min_thrust_note and "minimum throttle" in g.min_thrust_note


class _StubCtx:
    """Just enough context for start(): no terrain, no vessel box."""

    class body:
        equatorial_radius = R

        @staticmethod
        def surface_height(lat, lon):  # noqa: ARG004 - terrain unused by these pre-checks
            return 0.0


def test_simulated_lander_with_a_thrust_floor_still_lands_soft():
    """A floor of 13 % of the thrust band leaves the loops less room to work with: the descent must
    still be soft, and it must cost more propellant than the same lander without a floor."""
    def run(min_thrust_n: float):
        body = Body(terrain=flat, **MUN)
        sim = Sim(body, lander(min_thrust_n=min_thrust_n), **APPROACH)
        return sim.run(guidance())

    floored = run(8_000.0)
    free = run(0.0)
    assert floored.soft, floored
    assert floored.propellant_used_kg > free.propellant_used_kg


# -- targeted closed-loop landings ------------------------------------------------------------


@pytest.mark.parametrize("along_m", [0.0, 300.0, 2_000.0, -500.0])
def test_lands_on_the_target_along_the_ground_track(along_m):
    base = natural_touchdown_lon(flat)
    r, guide, _ = fly_to(flat, offset_target(base, along_m))
    assert r.contact and r.soft, (along_m, r.vertical_mps, r.horizontal_mps)
    offset = r.touchdown_reported["target_offset_m"]
    assert offset <= 5.0, (along_m, offset)


def test_lands_on_a_target_that_needs_braking_earlier():
    """A target before the natural touchdown needs lateral authority, not just a harder burn: the
    brake is reworked to height-first when the ZEM/ZEV demand passes DIVERT_REWORK_FRAC."""
    base = natural_touchdown_lon(flat)
    r, guide, _ = fly_to(flat, offset_target(base, -2_000.0))
    assert r.soft, r
    assert r.touchdown_reported["target_offset_m"] <= 5.0
    phases = [p for _, p in r.phase_log]
    assert "brake" in phases and "terminal" in phases


def test_over_rising_terrain_the_target_is_still_hit():
    base = natural_touchdown_lon(rising)
    r, guide, _ = fly_to(rising, offset_target(base, 500.0))
    assert r.soft, r
    assert r.touchdown_reported["target_offset_m"] <= 5.0


def test_a_target_the_stage_cannot_reach_is_refused_before_flying():
    g = guidance(target=(0.0, 0.0), max_divert_m=1_000.0)
    m = {"available_thrust": 60_000.0, "mass": 6_770.0, "local_g": 1.63, "vertical_speed": -69.0,
         "situation": "flying", "periapsis_altitude": -1.0, "surface_altitude": 14_000.0,
         "horizontal_speed": 565.0, "stage_dv": 3_000.0, "altitude": 14_000.0,
         "latitude": 0.0, "longitude": -28.0, "min_thrust": 0.0, "ut": 0.0}
    with pytest.raises(AstraError, match="beyond max_divert_m"):
        g.start(_StubCtx(), m)


def test_a_target_beyond_max_divert_says_how_far_the_stage_can_actually_divert():
    """The refusal carries a reachable distance, so the caller picks a target that works instead of
    guessing a smaller max_divert_m. Same scene as above: 3 000 m/s of Δv does reach the point, so the
    hint's number is larger than the rejected distance — the setting, not the Δv, is what refused it."""
    g = guidance(target=(0.0, 0.0), max_divert_m=1_000.0)
    m = {"available_thrust": 60_000.0, "mass": 6_770.0, "local_g": 1.63, "vertical_speed": -69.0,
         "situation": "flying", "periapsis_altitude": -1.0, "surface_altitude": 14_000.0,
         "horizontal_speed": 565.0, "stage_dv": 3_000.0, "altitude": 14_000.0,
         "latitude": 0.0, "longitude": -28.0, "min_thrust": 0.0, "ut": 0.0}
    with pytest.raises(AstraError) as err:
        g.start(_StubCtx(), m)
    hint = str(err.value)
    assert "can divert about" in hint and "after the brake" in hint
    reach = float(hint.split("can divert about ")[1].split(" m")[0])
    # the same model the Δv check uses: √d = Δv_left·√a_net / (2(a_net + g)), with g at the surface
    g_s = g._surface_g(m)
    a_net = (1.0 - g.reserve) * 60_000.0 / 6_770.0 - g_s
    speed = math.hypot(69.0, 565.0)
    left = 3_000.0 - (speed + g_s * speed / a_net)
    assert reach == pytest.approx(left * left * a_net / (4.0 * (a_net + g_s) ** 2), rel=0.01)
    assert reach > 1_000.0  # beyond the setting, so raising max_divert_m is the honest advice


def test_a_stage_that_cannot_even_stop_its_descent_says_so():
    g = guidance(target=(0.0, 0.0), max_divert_m=1_000.0)
    m = {"available_thrust": 60_000.0, "mass": 6_770.0, "local_g": 1.63, "vertical_speed": -69.0,
         "situation": "flying", "periapsis_altitude": -1.0, "surface_altitude": 14_000.0,
         "horizontal_speed": 565.0, "stage_dv": 400.0, "altitude": 14_000.0,
         "latitude": 0.0, "longitude": -28.0, "min_thrust": 0.0, "ut": 0.0}
    with pytest.raises(AstraError) as err:
        g.start(_StubCtx(), m)
    assert "cannot even stop its" in str(err.value)


def test_a_target_beyond_the_stage_dv_is_refused():
    g = guidance(target=(0.0, -28.0), max_divert_m=500_000.0)
    m = {"available_thrust": 60_000.0, "mass": 6_770.0, "local_g": 1.63, "vertical_speed": -69.0,
         "situation": "flying", "periapsis_altitude": -1.0, "surface_altitude": 14_000.0,
         "horizontal_speed": 565.0, "stage_dv": 700.0, "altitude": 14_000.0,
         "latitude": 0.0, "longitude": 0.0, "min_thrust": 0.0, "ut": 0.0}
    with pytest.raises(AstraError, match="target|Δv"):
        g.start(_StubCtx(), m)


# -- no-target regression ---------------------------------------------------------------------


def test_without_a_target_the_flight_is_unchanged():
    """The default path must stay exactly what it was: the untargeted Mun approach keeps its profile,
    its touchdown and its fuel burn (recorded from the pre-target guidance)."""
    body = Body(terrain=flat, **MUN)
    sim = Sim(body, lander(), **APPROACH)
    guide = guidance()
    r = sim.run(guide)
    assert r.soft and r.contact
    assert r.vertical_mps == pytest.approx(-1.5, abs=0.05)
    assert r.horizontal_mps <= 0.05
    assert r.propellant_used_kg == pytest.approx(1_205.5, abs=1.0)
    assert guide.target is None and guide.target_tgo is None
    phases = [p for _, p in r.phase_log]
    assert phases[:3] == ["coast", "brake", "terminal"]
    assert "target_offset_m" not in (r.touchdown_reported or {})


def test_target_steering_costs_little_when_the_target_is_the_natural_point():
    body = Body(terrain=flat, **MUN)
    base = natural_touchdown_lon(flat)
    plain = Sim(body, lander(), **APPROACH).run(guidance())
    targeted = Sim(body, lander(), **APPROACH).run(guidance(target=offset_target(base, 0.0),
                                                           max_divert_m=150_000.0))
    assert targeted.soft
    assert targeted.propellant_used_kg < 2.0 * plain.propellant_used_kg
