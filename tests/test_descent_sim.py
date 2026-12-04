"""Closed-loop landings of the real descent guidance in the offline simulator (tests/descent_sim.py).

The approach reproduces the Mun showcase flights: a retrograde equatorial pass from a ~44 km orbit
deorbited to a -10 km periapsis, handed to fly_descent at 14 km (565 m/s horizontal, -69 m/s
vertical), over terrain that rises under the braking zone.
"""

import math

import pytest

from astra.errors import AstraError
from tests.descent_sim import Atmosphere, Body, Lander, Sim, guidance


def rising(lon: float) -> float:
    """1850 m plains rising 300 m across the braking zone (westward travel), with 40 m bumps."""
    x = min(1.0, max(0.0, (-lon - 18.0) / 10.0))
    return 1850.0 + 300.0 * (3 * x * x - 2 * x ** 3) + 40.0 * math.sin(lon * 7.0)


def ridge(lon: float) -> float:
    """Plains with a 700 m ridge right under the late braking path."""
    return 1850.0 + 700.0 * math.exp(-((lon + 26.0) / 1.2) ** 2)


MUN = dict(radius_m=200_000.0, surface_g=1.63)
APPROACH = dict(altitude_m=14_000.0, lon_deg=0.0, horizontal_mps=565.0, vertical_mps=-69.0)


def fly(terrain, mass_kg: float, **guide_overrides):
    body = Body(terrain=terrain, **MUN)
    lander = Lander(mass_kg=mass_kg, thrust_n=60_000.0, propellant_kg=mass_kg * 0.55)
    return Sim(body, lander, **APPROACH).run(guidance(**guide_overrides))


@pytest.mark.parametrize("mass_kg, label", [
    (4_465.0, "Lander 2, TWR ~8"),
    (6_770.0, "Lander 3, TWR ~5.4 (crashed with the constant-deceleration model)"),
    (9_000.0, "heavy lander, TWR ~4.1"),
])
def test_soft_landing_over_rising_terrain(mass_kg, label):
    r = fly(rising, mass_kg)
    assert r.contact, label
    assert abs(r.vertical_mps) <= 2.5, (label, r)
    assert r.horizontal_mps <= 1.0, (label, r)
    phases = [p for _, p in r.phase_log]
    assert phases[:3] == ["coast", "brake", "terminal"], (label, r.phase_log)


def test_soft_landing_over_a_ridge():
    r = fly(ridge, 6_770.0)
    assert r.soft, r


def test_more_reserve_starts_braking_higher():
    early = fly(rising, 6_770.0, reserve=0.35)
    late = fly(rising, 6_770.0, reserve=0.10)
    t_brake = lambda r: next(t for t, p in r.phase_log if p == "brake")  # noqa: E731
    assert t_brake(early) < t_brake(late)
    assert early.soft and late.soft


def flat(lon: float) -> float:
    return 0.0


@pytest.mark.parametrize("altitude_m, hs, vs, mass_kg", [
    (2_000.0, 450.0, -69.0, 6_770.0),    # late hand-off at TWR ~5.4
    (10_000.0, 565.0, -120.0, 15_000.0),  # steep, heavy: TWR ~2.45
    (2_000.0, 565.0, 0.0, 15_000.0),      # grazing level pass, TWR ~2.45
])
def test_late_or_low_twr_handoff_lands_height_first(altitude_m, hs, vs, mass_kg):
    """Regression (adversarial review, 2026-09-30): when even a full-thrust retrograde burn cannot hold
    the gate, surface-retrograde braking crashed with most of the propellant left; the brake must fly
    height-first and hand over to the terminal law only once it is slow."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=mass_kg, thrust_n=60_000.0, propellant_kg=mass_kg * 0.55)
    r = Sim(body, lander, altitude_m=altitude_m, lon_deg=0.0, horizontal_mps=hs, vertical_mps=vs).run(guidance())
    assert r.soft, r


def test_duna_like_entry_handoff():
    """A Duna-weight lander (TWR ~3 at g 2.94) handed over at 6 km and 260 m/s after aerobraking."""
    body = Body(terrain=flat, radius_m=320_000.0, surface_g=2.94)
    lander = Lander(mass_kg=6_800.0, thrust_n=60_000.0, propellant_kg=3_500.0)
    r = Sim(body, lander, altitude_m=6_000.0, lon_deg=0.0, horizontal_mps=200.0, vertical_mps=-160.0).run(guidance())
    assert r.soft, r


def late_handoff(slew_dps, pointing_off_deg, **guide_overrides):
    """2 km, 450 m/s, -69 m/s over flat ground at TWR ~5.4: braking must start at once."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=6_770.0 * 0.55, slew_dps=slew_dps)
    sim = Sim(body, lander, altitude_m=2_000.0, lon_deg=0.0, horizontal_mps=450.0, vertical_mps=-69.0,
              pointing_off_deg=pointing_off_deg)
    guide = guidance(**guide_overrides)
    return sim.run(guide), guide


@pytest.mark.parametrize("slew_dps, pointing_off_deg", [(15.0, 180.0), (10.0, 120.0)])
def test_mispointed_late_handoff_holds_the_brake_until_turned(slew_dps, pointing_off_deg):
    """Regression (review 2026-09-30): handed over still in its deorbit attitude, the lander lit the
    brake at once and burned the wrong way while the autopilot turned it (impact at -116 m/s from
    180 deg at 15 deg/s). The brake now waits for the turn."""
    r, guide = late_handoff(slew_dps, pointing_off_deg)
    assert r.soft, r
    assert r.wrong_way_throttle_s == 0.0, r
    assert guide.brake_held_s > 1.0  # the gate did the work: the guidance wanted full thrust at once


@pytest.mark.parametrize("slew_dps", [10.0, 15.0, 30.0])
def test_pointing_gate_does_not_starve_an_aligned_lander(slew_dps):
    """A slow-turning lander lags the braking command as it swings; once aligned it keeps full thrust
    (gating on that lag crashed aligned landers in the slew-limited simulator)."""
    r, _ = late_handoff(slew_dps, 0.0)
    assert r.soft, r
    body = Body(terrain=rising, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=6_770.0 * 0.55, slew_dps=slew_dps)
    r = Sim(body, lander, pointing_off_deg=180.0, **APPROACH).run(guidance())
    assert r.soft, r  # a high hand-off turns while it coasts


def test_mispointed_handover_does_not_coast_through_the_turn():
    """Regression (lander 7, 2026-12-01): the coast relied on a stop the pointing gate could not yet
    fly, so a hand-over 120 deg off retrograde at 3 deg/s coasted 35 s of its 44 s fall with the
    throttle gated to nothing and hit Kerbin at -600 m/s having burned 9 kg. The coast now waits for
    the pointing, so the brake phase starts at once and any recoverable hand-over lands."""
    body = Body(terrain=flat, radius_m=600_000.0, surface_g=9.81)
    lander = Lander(mass_kg=16_641.0, thrust_n=747_921.0, propellant_kg=16_000.0, slew_dps=3.0)
    approach = dict(altitude_m=17_308.0, lon_deg=0.0, horizontal_mps=302.0, vertical_mps=-194.0)
    r = Sim(body, lander, pointing_off_deg=90.0, **approach).run(
        guidance(touchdown_mps=6.0, reserve=0.05, terminal_alt_m=150.0, terminal_rate=0.15,
                 max_tilt_deg=30.0, tilt_gain_deg_per_mps=10.0, sink_gain=0.8, legs_alt_m=100.0,
                 drift_max_mps=3.0))
    assert r.contact and abs(r.vertical_mps) <= 6.5 and r.horizontal_mps <= 3.5, r  # touchdown 6 m/s
    assert r.phase_log[1][1] == "brake" and r.phase_log[1][0] < 1.0, r.phase_log  # no coasting through the turn


def test_start_refuses_dry_stage():
    """#1 (2026-12-03, mission 20261203-223623): the deorbit stage was handed over with ~841 m/s of
    Δv left, kept burning through the coast and ran dry before the brake; the descent then fell with
    no fuel. The hand-off now refuses when the current stage's Δv cannot cover the brake."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=120.0, isp_s=345.0)  # ~39 m/s of Δv
    sim = Sim(body, lander, altitude_m=10_000.0, lon_deg=0.0, horizontal_mps=200.0, vertical_mps=-150.0)
    with pytest.raises(AstraError, match="cannot cover the braking"):
        sim.run(guidance(reserve=0.05))


def test_start_warns_on_thin_stage_dv():
    """Enough Δv to brake but thin for the terminal hover: do not refuse, set the warning note."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=175.0, isp_s=345.0)  # ~92 m/s of Δv
    sim = Sim(body, lander, altitude_m=1_200.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-60.0)
    guide = guidance(reserve=0.05)
    m = sim.metrics()
    guide._check_stage_dv(None, m, a_max=60_000.0 / 6_770.0, g_s=m["local_g"])  # ctx=None: chutes not in play
    assert guide.stage_dv_note and "thin fuel margin" in guide.stage_dv_note, guide.stage_dv_note


def test_start_skips_stage_dv_check_when_unknown():
    """No stage_dv in the metrics (older callers): the pre-check stays silent instead of guessing."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=120.0)
    sim = Sim(body, lander, altitude_m=700.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-60.0)
    m = sim.metrics()
    m.pop("stage_dv")
    guide = guidance(reserve=0.05)
    guide._check_stage_dv(None, m, a_max=9.0, g_s=1.63)  # ctx=None, no chutes: no refusal, no note
    assert guide.stage_dv_note is None


def test_start_refuses_a_hopeless_sink():
    """#3 (2026-12-01): fly_descent started happily on a descent its engines could not arrest and
    only reported the crash 53 s later; the kinematic floor now refuses the hand-over at once."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=3_700.0)
    sim = Sim(body, lander, altitude_m=700.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-250.0)
    with pytest.raises(AstraError, match="beyond braking capability"):
        sim.run(guidance())


def test_touchdown_settles_on_sas_with_the_engine_off():
    r = fly(rising, 6_770.0, legs_alt_m=40.0)
    assert r.soft, r
    assert r.touchdown_reported is not None
    assert r.touchdown_reported["vertical_mps"] == pytest.approx(r.vertical_mps)
    assert r.throttle_after_contact == 0.0
    settle_s = guidance().settle_s
    assert r.done_s is not None and settle_s <= r.done_s - r.time_s < settle_s + 0.2, r
    assert r.done_detail.startswith("touchdown")
    assert not r.autopilot_engaged and r.sas
    assert "SAS holding the settled attitude" in r.attitude_report
    assert r.legs_h_m is not None and 39.0 < r.legs_h_m <= 40.0


def test_chute_assist_turns_a_hopeless_sink_into_a_landing():
    """#2 (2026-12): the engines cannot arrest the sink and pre-chutes there was nothing to do but
    refuse and crash. With chutes=True the refusal deploys the parachutes instead; drag brakes and
    the descent law cushions the terminal phase, so the lander still touches down soft."""
    body = Body(terrain=flat, **MUN)
    # drag tuned so the chute alone settles at ~8 m/s: k = m * g / v_term
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=3_700.0,
                    chute_drag_n=6_770.0 * 1.63 / 5.5)
    sim = Sim(body, lander, altitude_m=1_200.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-250.0)
    guide = guidance(reserve=0.05, terminal_alt_m=40.0, chutes=True)
    r = sim.run(guide)
    assert sim.chutes_deployed, "the hopeless sink must deploy the chutes"
    assert guide.chute_assisted and guide.chute_note, guide.chute_note
    assert r.contact and abs(r.vertical_mps) <= 6.5, r  # the engines still cushion the touchdown
    assert r.soft, r


def test_watch_deploys_chutes_when_the_engines_are_out_and_the_stage_dv_is_nan():
    """Unit-level: kRPC reports NaN stage Δv once the engines flame out (real flight
    20261205-014236-2, not the sim's 0.0), and with a_max=0 the guidance never latches height_first,
    so the watch's dry-engine branch must catch NaN + no thrust and deploy on its own."""
    guide = guidance(reserve=0.05, chutes=True)
    guide._deploy_chutes = lambda ctx: 1
    guide._chutes_open = lambda ctx: 0
    m = {"vertical_speed": -180.0, "horizontal_speed": 5.0, "surface_speed": 180.1,
         "stage_dv": float("nan"), "stage_propellant": 0.0}
    guide._watch_fuel(ctx=None, m=m, speed=180.1, vs=-180.0, g=1.63, a_max=0.0, now=100.0)
    assert guide.chute_assisted, guide.chute_note
    assert "engines are out" in guide.chute_note, guide.chute_note


def test_fuel_watch_deploys_chutes_when_the_handoff_skipped_the_precheck():
    """#1 (2026-12-04, mission 20261204-153046 flight #1): handed over still climbing (vs >= 0, a
    far-point deorbit hand-off), the stage-Δv pre-check was skipped entirely and chutes=True never
    fired — the brake burned dry at 2.9 km and the lander hit at 180 m/s. The fuel watch now re-checks
    while the descent runs and deploys the chutes as drag on its own."""
    body = Body(terrain=flat, **MUN)
    # ~60 m/s of stage Δv against ~700 m/s of braking Δv: clearly short, but the pre-check
    # (which would refuse or assist at hand-off) is skipped because the vessel still climbs
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=120.0, isp_s=345.0,
                    chute_drag_n=6_770.0 * 1.63 / 4.0)  # chute alone settles at ~4 m/s
    sim = Sim(body, lander, altitude_m=2_000.0, lon_deg=0.0, horizontal_mps=480.0, vertical_mps=5.0)
    guide = guidance(reserve=0.05, terminal_alt_m=40.0, chutes=True)
    r = sim.run(guide)
    assert sim.chutes_deployed, "the fuel watch must deploy the chutes the pre-check could not judge"
    assert guide.chute_assisted and "parachute(s) deployed" in guide.chute_note, guide.chute_note
    assert r.contact and abs(r.vertical_mps) <= 6.5, r  # drag carried the landing the engines could not


def test_fuel_watch_deploys_chutes_when_the_stage_dv_is_unknown_and_height_first():
    """No readable stage Δv (hidden from the metrics, like older kRPC payloads): the watch falls back
    to the height-first signal — once full retrograde cannot hold the stop, the chutes deploy instead
    of the lander falling height-first with no fuel plan."""
    body = Body(terrain=flat, **MUN)
    # weak engines: full retrograde cannot hold the stop from a ~730 m/s hand-off (height-first),
    # but the kinematic floor at hand-off passes (the sink itself is shallow)
    lander = Lander(mass_kg=6_770.0, thrust_n=30_000.0, propellant_kg=3_700.0,
                    chute_drag_n=6_770.0 * 1.63 / 2.0)
    sim = Sim(body, lander, altitude_m=14_000.0, lon_deg=0.0, horizontal_mps=700.0, vertical_mps=-200.0)
    # the sim always fills stage_dv; hide it to reproduce the older/unknown payload the pre-check skips
    orig_metrics = sim.metrics
    sim.metrics = lambda: {k: v for k, v in orig_metrics().items() if k != "stage_dv"}
    guide = guidance(reserve=0.05, terminal_alt_m=40.0, chutes=True)
    r = sim.run(guide)
    assert sim.chutes_deployed and guide.chute_assisted, guide.chute_note
    assert "height-first" in guide.chute_note, guide.chute_note
    assert r.contact, r


def test_chute_assist_requires_the_craft_to_carry_chutes():
    """chutes=True on a craft without parachutes: the refusal must still fire, not pretend."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=3_700.0)  # chute_drag_n 0: no chutes
    sim = Sim(body, lander, altitude_m=700.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-250.0)
    with pytest.raises(AstraError, match="beyond braking capability"):
        sim.run(guidance(reserve=0.05, chutes=True))


def test_chute_assist_covers_a_dry_stage():
    """A hand-off whose current stage cannot cover the braking Δv deploys the chutes instead of
    refusing, when the caller opted in."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=120.0, isp_s=345.0,  # ~39 m/s of Δv
                    chute_drag_n=6_770.0 * 1.63 / 8.0)
    sim = Sim(body, lander, altitude_m=10_000.0, lon_deg=0.0, horizontal_mps=200.0, vertical_mps=-150.0)
    guide = guidance(reserve=0.05, chutes=True)
    sim.run(guide)
    assert sim.chutes_deployed and guide.chute_assisted, guide.chute_note


def chute_drag_for(mass_kg: float, g: float, v_term: float) -> float:
    """Total linear drag (N per m/s) whose terminal velocity is v_term: k = m*g/v_term."""
    return mass_kg * g / v_term


def chute_fly(thrust_n: float, mass_kg: float, g: float, chute_drag_n: float, chute_count: int = 1,
              **sim_overrides):
    """A chute-assisted hand-off the engines cannot make: the pre-check deploys the canopies and the
    drag flies the rest (zero or sub-gravity thrust, any body gravity — the sim has no atmosphere
    model, so different atmospheric densities are represented by different chute drag budgets)."""
    body = Body(terrain=flat, radius_m=200_000.0, surface_g=g)
    lander = Lander(mass_kg=mass_kg, thrust_n=thrust_n, propellant_kg=0.0,
                    chute_drag_n=chute_drag_n, chute_count=chute_count)
    start = dict(altitude_m=5_000.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-120.0)
    start.update(sim_overrides)
    sim = Sim(body, lander, **start)
    guide = guidance(reserve=0.05, terminal_alt_m=40.0, chutes=True)
    r = sim.run(guide)
    return r, guide


@pytest.mark.parametrize("thrust_n, label", [
    (0.0, "truly dead engines: drag only, no terminal cushion (review 2026-12)"),
    (4_000.0, "TWR 0.6 < 1: thrust helps but cannot hold alone"),
])
def test_chute_only_landing_without_thrust(thrust_n, label):
    r, guide = chute_fly(thrust_n, 6_770.0, 1.63, chute_drag_for(6_770.0, 1.63, 8.0))
    assert guide.chute_assisted, (label, guide.chute_note)
    assert r.contact, (label, r)
    # the canopies alone settle the sink at the terminal velocity of the drag law
    assert abs(r.vertical_mps) <= 8.5, (label, r)


@pytest.mark.parametrize("g, v_term, label", [
    (0.17, 8.0, "Duna-thin atmosphere: weak drag still settles at the terminal velocity"),
    (3.0, 8.0, "Eve-dense case budgeted for the same terminal velocity"),
    (1.63, 6.0, "Mun-like g with a stronger drag budget: slower touchdown"),
])
def test_chute_terminal_velocity_tracks_the_drag_budget(g, v_term, label):
    # Thin atmospheres (low surface-g budget in this airless sim) decelerate slowly: give the
    # canopies room to actually settle before the ground — like deploying high on Duna.
    alt = 8_000.0 if g < 1.0 else 5_000.0
    r, guide = chute_fly(0.0, 6_770.0, g, chute_drag_for(6_770.0, g, v_term),
                         altitude_m=alt, vertical_mps=-120.0)
    assert guide.chute_assisted, (label, guide.chute_note)
    assert r.contact and abs(r.vertical_mps) <= v_term + 0.5, (label, r)


def test_chute_assist_reports_multiple_canopies():
    """Several parachutes: every chute in the kRPC list is told and every canopy counts."""
    drag = chute_drag_for(6_770.0, 1.63, 8.0)
    r, guide = chute_fly(0.0, 6_770.0, 1.63, drag, chute_count=3)  # total drag unchanged: 3 canopies share it
    assert guide.chute_assisted and r.contact, guide.chute_note
    assert "3 parachute(s) deployed" in guide.chute_note, guide.chute_note


def test_weak_chutes_do_not_promise_a_soft_landing():
    """chutes=True is an assist attempt, not a guarantee: a drag budget that cannot settle below a
    dangerous sink still counts as assisted, and the result's touchdown speed tells the truth."""
    r, guide = chute_fly(0.0, 6_770.0, 1.63, chute_drag_for(6_770.0, 1.63, 25.0))  # settles at ~25 m/s
    assert guide.chute_assisted, guide.chute_note
    assert r.contact and abs(r.vertical_mps) > 10.0, (r, guide.chute_note)  # hard landing, reported honestly
    assert not r.soft


def test_chute_list_empty_reports_a_mod_chute_hint():
    """No chute visible to kRPC (e.g. a RealChute craft): the note must say why, not just 'no chutes'."""
    body = Body(terrain=flat, **MUN)
    lander = Lander(mass_kg=6_770.0, thrust_n=0.0, propellant_kg=0.0)  # no chute drag: empty parts.parachutes
    sim = Sim(body, lander, altitude_m=5_000.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-120.0)
    guide = guidance(reserve=0.05, chutes=True)
    with pytest.raises(AstraError):
        sim.run(guide)
    assert guide.chute_note and "RealChute" in guide.chute_note, guide.chute_note


KERBIN_AIR = Atmosphere()  # sea level 1.225 kg/m3, 5 600 m scale height
CHUTE_SEMI_CD_A = 20.0  # combined Cd*A of the semi-deployed canopies: ~30 m/s terminal at sea level
CHUTE_FULL_CD_A = 200.0  # ...fully deployed: ~9.5 m/s terminal, so the staging decides the landing


def chute_drop(semi_cd_a: float, full_cd_a: float, *, full_deploy_s: float = 1.0):
    """Free fall from 5 km with no engine in a Kerbin-like atmosphere, chutes deployed at once."""
    body = Body(terrain=flat, radius_m=200_000.0, surface_g=1.63, atmosphere=KERBIN_AIR)
    lander = Lander(mass_kg=6_770.0, thrust_n=0.0, propellant_kg=0.0, chute_semi_cd_a_m2=semi_cd_a,
                    chute_full_cd_a_m2=full_cd_a, chute_full_deploy_s=full_deploy_s)
    sim = Sim(body, lander, altitude_m=5_000.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-120.0)
    for chute in sim.chutes:
        chute.deploy()
    return sim.freefall(), sim


def test_semi_deployed_chute_cannot_brake_but_the_full_canopy_can():
    """2.9.0 Known limits: the sim braked parachutes with one linear k*v budget. The canopies now
    stage like real ones — a tiny semi-deployed area, the full area only after the deployment delay —
    and brake quadratically on dynamic pressure (½ρv²·Cd·A), so the fall speed depends on which
    stage is out: semi-deployed still arrives as a crash, fully deployed as a survivable sink."""
    semi, _ = chute_drop(CHUTE_SEMI_CD_A, CHUTE_FULL_CD_A, full_deploy_s=math.inf)  # never finishes deploying
    full, _ = chute_drop(CHUTE_SEMI_CD_A, CHUTE_FULL_CD_A, full_deploy_s=0.0)
    assert semi.contact and full.contact, (semi, full)
    assert abs(semi.vertical_mps) > 25.0, semi  # semi-deployed: hardly brakes, a crash
    assert abs(full.vertical_mps) < 11.0, full  # fully deployed: a survivable sink
    assert abs(semi.vertical_mps) > 3.0 * abs(full.vertical_mps), (semi, full)


def test_chutes_stage_from_semi_to_full_deployment():
    """deploy() puts a canopy into the airflow at once (semi-deployed, small area) and the full area
    follows after the stock ~1 s semi-deployment; the sim's drag area has to follow that staging."""
    body = Body(terrain=flat, radius_m=200_000.0, surface_g=1.63, atmosphere=KERBIN_AIR)
    lander = Lander(mass_kg=6_770.0, thrust_n=0.0, propellant_kg=0.0, chute_semi_cd_a_m2=CHUTE_SEMI_CD_A,
                    chute_full_cd_a_m2=CHUTE_FULL_CD_A)
    sim = Sim(body, lander, altitude_m=5_000.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-120.0)
    assert sim.chutes[0].state.name == "STOWED"
    assert sim._chute_cd_area() == 0.0  # stowed: no area in the airflow at all
    sim.chutes[0].deploy()
    assert sim.chutes[0].state.name == "SEMI_DEPLOYED"
    assert sim._chute_cd_area() == pytest.approx(CHUTE_SEMI_CD_A)
    sim.t = 0.5
    assert sim.chutes[0].state.name == "SEMI_DEPLOYED"
    sim.t = 1.0
    assert sim.chutes[0].state.name == "DEPLOYED"
    assert sim._chute_cd_area() == pytest.approx(CHUTE_FULL_CD_A)


def test_chute_assist_lands_soft_in_an_atmosphere():
    """The Mun showcase chute assist, flown in a Kerbin-like exponential atmosphere: no linear drag
    budget standing in for air — the canopies brake on dynamic pressure and the descent law cushions
    the terminal phase to a soft landing (2.9.0 Known limits)."""
    body = Body(terrain=flat, **MUN, atmosphere=KERBIN_AIR)
    lander = Lander(mass_kg=6_770.0, thrust_n=60_000.0, propellant_kg=3_700.0,
                    chute_semi_cd_a_m2=CHUTE_SEMI_CD_A, chute_full_cd_a_m2=CHUTE_FULL_CD_A)
    sim = Sim(body, lander, altitude_m=1_200.0, lon_deg=0.0, horizontal_mps=0.0, vertical_mps=-250.0)
    guide = guidance(reserve=0.05, terminal_alt_m=40.0, chutes=True)
    r = sim.run(guide)
    assert sim.chutes_deployed, "the hopeless sink must deploy the chutes"
    assert guide.chute_assisted and guide.chute_note, guide.chute_note
    assert r.contact and abs(r.vertical_mps) <= 6.5, r  # the engines still cushion the touchdown
    assert r.soft, r


def test_stall_guard_counts_to_the_lowest_point():
    """A tall lander whose bottom is near the ground while the CoM is still high: the stall guard
    must compute time-to-impact from height() (CoM + bottom), not from the CoM altitude — the abort
    deadline near the ground is shorter than the CoM-based number would suggest (review 2026-12)."""
    guide = guidance(reserve=0.05)
    guide.bottom = -80.0  # CoM 80 m above the lowest point
    m = dict(surface_altitude=100.0, vertical_speed=-10.0)
    # via height(): 20 m to impact; via raw surface_altitude: 10 s — the guard must see the shorter one
    assert guide.height(m) == pytest.approx(20.0)
    assert guide.height(m) < m["surface_altitude"]
