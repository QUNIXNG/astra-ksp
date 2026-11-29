"""Interplanetary (or inter-moon) transfer windows.

Split out of astra.tools.compute; the public surface is re-exported there.
"""
from astra.ksp import KSP
from astra.physics import lambert
from astra.physics import orbits
from astra.physics.orbits import vdot
from astra.physics.orbits import vnorm
from astra.physics.orbits import vscale
from astra.physics.orbits import vsub
from astra.physics.orbits import vunit
from astra.registry import tool
from pydantic import Field
from typing import Annotated
from typing import Any
from typing import Literal
import math
from astra.tools.slide_rule.bodies import Body, KERBIN_DAY_S, _DEG, _bodies, _finite, _need, _physics, _terrain_warning
from astra.tools.slide_rule.planning import _kepler_of, _krpc_axes


# ---------------------------------------------------------------------------------------------
# interplanetary (or inter-moon) transfer window


@tool("compute", needs_game=False)
def compute_transfer_window(
    origin: Annotated[str, Field(description="Body you depart from (the craft parks around it), e.g. 'Kerbin'.")],
    target: Annotated[str, Field(description="Destination body; must share origin's parent (e.g. 'Duna' from 'Kerbin', 'Minmus' from 'Mun').")],
    parking_alt_m: Annotated[float, Field(description="Altitude of your circular parking orbit around origin, m (sets the ejection Δv).")],
    minimize: Annotated[Literal["departure", "arrival", "total"], Field(description="departure = ejection Δv; arrival = capture Δv (or arrival v_inf without arrival_alt_m); total = both.")],
    earliest_ut: Annotated[float | None, Field(description="Earliest departure UT, s. Omit to start now (needs the game).")] = None,
    search_days: Annotated[float | None, Field(description="Length of the departure search, in 6-hour Kerbin days (21,600 s). Omit for one synodic period (every geometry once).")] = None,
    tof_range_days: Annotated[tuple[float, float] | None, Field(description="[min, max] time of flight in Kerbin days. Omit for 0.5-1.5x the Hohmann transfer time.")] = None,
    arrival_alt_m: Annotated[float | None, Field(description="Periapsis altitude at the target for a circular capture, m; adds capture Δv. Omit for arrival v_inf only (flyby/aerocapture).")] = None,
    include_porkchop: Annotated[bool, Field(description="Also return a coarse departure x time-of-flight cost grid.")] = False,
) -> dict:
    """Find the cheapest departure window with a Lambert porkchop over the bodies' exact Kepler orbits.

    Ephemerides come from each body's orbital elements (live from kRPC when reachable, else cached;
    exact for KSP's on-rails bodies). Every Lambert arc is the prograde branch judged against the
    origin's own orbital angular momentum, which is correct in kRPC's y-up, left-handed frames.
    Returns departure/arrival UT, time of flight, v_inf at both ends, C3, ejection Δv and ejection
    angle for the parking orbit, capture Δv, phase angles, the Hohmann reference, and, when the active
    vessel orbits ``origin``, an ejection-node seed (UT + prograde) to refine with compute_node_search.
    """
    _finite(parking_alt_m=parking_alt_m, earliest_ut=earliest_ut, search_days=search_days,
            tof_range_days=tof_range_days, arrival_alt_m=arrival_alt_m)
    with _bodies() as book:
        o_b, t_b = book.get(origin), book.get(target)
        _need(o_b.name != t_b.name, "origin and target are the same body", "name the destination body as target")
        _need(o_b.parent is not None and o_b.parent == t_b.parent,
              f"{o_b.name} orbits {o_b.parent} but {t_b.name} orbits {t_b.parent}",
              "a transfer window needs two bodies with the same parent; plan legs through the common parent")
        par = book.get(o_b.parent)
        link, live = book.link, book.live
        source = book.source()
    now = link.sc.ut if live else None
    t_start = earliest_ut if earliest_ut is not None else now
    _need(t_start is not None, "earliest_ut is required when the game is not reachable (no clock offline)")
    if now is not None:
        _need(t_start >= now, f"earliest_ut {t_start:.0f} is in the past (now {now:.0f})",
              "omit earliest_ut to search from now")
    ko, kt = o_b.kepler(par.mu), t_b.kepler(par.mu)
    eph_o, eph_t = _krpc_axes(ko), _krpc_axes(kt)
    t_h = orbits.hohmann(par.mu, ko.a, kt.a).tof
    synodic = orbits.synodic_period(ko.period, kt.period)
    _need(search_days is None or 0 <= search_days < math.inf, "search_days must be a finite number >= 0")
    span = search_days * KERBIN_DAY_S if search_days is not None else synodic
    _need(math.isfinite(span), "the two orbits have the same period (no synodic period): pass search_days")
    tof_lo, tof_hi = ((tof_range_days[0] * KERBIN_DAY_S, tof_range_days[1] * KERBIN_DAY_S)
                      if tof_range_days is not None else (0.5 * t_h, 1.5 * t_h))
    r_park = o_b.radius + parking_alt_m
    _need(r_park < o_b.soi, "the parking orbit is outside the origin's SOI")
    r_cap = t_b.radius + arrival_alt_m if arrival_alt_m is not None else None

    def dep_cost(v_inf: float) -> float:
        return orbits.ejection_dv(o_b.mu, r_park, v_inf)

    def arr_cost(v_inf: float) -> float:
        return orbits.capture_dv(t_b.mu, r_cap, v_inf, r_cap) if r_cap is not None else v_inf

    cost = {"departure": lambda d, a: dep_cost(d), "arrival": lambda d, a: arr_cost(a),
            "total": lambda d, a: dep_cost(d) + arr_cost(a)}[minimize]
    ws = _physics(lambert.search_transfer_window, par.mu, eph_o, eph_t, t_start=t_start, t_end=t_start + span,
                  tof_min=tof_lo, tof_max=tof_hi, cost=cost, hint="widen search_days or tof_range_days")
    best = ws.best
    vd, va = best.v_inf_departure_mag, best.v_inf_arrival_mag
    h_hat = vunit(best.departure_normal)
    prograde_hat = vunit(best.origin_velocity)
    in_plane = vsub(best.v_inf_departure, vscale(h_hat, vdot(best.v_inf_departure, h_hat)))
    nu_inf = orbits.asymptote_true_anomaly(o_b.mu, r_park, vd)
    ejection_angle = (orbits.signed_angle(prograde_hat, in_plane, best.departure_normal) - nu_inf) % math.tau
    out: dict[str, Any] = {
        "origin": o_b.name, "target": t_b.name, "parent": par.name,
        "departure_ut": best.departure_ut, "arrival_ut": best.arrival_ut, "tof_s": best.tof,
        "tof_days": best.tof / KERBIN_DAY_S, "v_inf_departure_mps": vd, "c3_m2ps2": vd * vd,
        "ejection_dv_mps": dep_cost(vd), "v_inf_arrival_mps": va,
        "ejection": {
            "burn_angle_from_origin_prograde_deg": _DEG(orbits.wrap_pi(ejection_angle)),
            "asymptote_true_anomaly_deg": _DEG(nu_inf),
            "v_inf_declination_deg": _DEG(math.asin(max(-1.0, min(1.0, vdot(best.v_inf_departure, h_hat) / vd)))),
            "note": "where to burn in a prograde parking orbit lying in the origin's orbital plane: the angle from the "
                    "origin's prograde direction to the burn point, + ahead / - behind along your motion; the "
                    "declination is how far v_inf leaves that plane (an in-plane burn cannot supply it)"},
        "phase_angle_at_departure_deg": _DEG(orbits.wrap_pi(orbits.signed_angle(best.origin_position, eph_t(best.departure_ut)[0], best.departure_normal))),
        "phase_angle_at_start_deg": _DEG(orbits.wrap_pi(orbits.signed_angle(eph_o(t_start)[0], eph_t(t_start)[0], best.departure_normal))),
        "hohmann_reference": {"tof_s": t_h, "phase_angle_deg": _DEG(orbits.phase_angle_for_transfer(par.mu, kt.a, t_h))},
        "synodic_period_s": synodic, "search": {"start_ut": t_start, "span_s": span, "tof_range_s": [tof_lo, tof_hi],
                                                "evaluations": ws.evaluations, "minimize": minimize},
        "source": source,
    }
    if r_cap is not None:
        out["capture_dv_mps"] = arr_cost(va)
        out["capture_alt_m"] = arrival_alt_m
    if best.departure_ut - t_start < 1.0 or span - (best.departure_ut - t_start) < 1.0:
        out["warning"] = "the optimum lies on the edge of the searched span: widen search_days to be sure"
    alt_warnings = [w for w in (_terrain_warning(o_b, parking_alt_m, "parking orbit altitude"),
                                _terrain_warning(t_b, arrival_alt_m, "arrival periapsis") if arrival_alt_m is not None
                                else None) if w]
    if alt_warnings:
        out["altitude_warnings"] = alt_warnings
    if include_porkchop:
        out["porkchop"] = _porkchop(ws, t_start)
    if live:
        out.update(_live_ejection_extras(link, o_b, t_b, eph_o, eph_t, best))
    return out


def _porkchop(ws: lambert.WindowSearch, t_start: float, max_rows: int = 24, max_cols: int = 12) -> dict:
    ri = sorted({round(i * (len(ws.grid_departure_ut) - 1) / (max_rows - 1)) for i in range(max_rows)})
    ci = sorted({round(j * (len(ws.grid_tof) - 1) / (max_cols - 1)) for j in range(max_cols)})
    return {"departure_days_from_start": [(ws.grid_departure_ut[i] - t_start) / KERBIN_DAY_S for i in ri],
            "tof_days": [ws.grid_tof[j] / KERBIN_DAY_S for j in ci],
            "cost_mps": [[ws.grid_cost[i][j] for j in ci] for i in ri],
            "note": "rows = departure, columns = time of flight; null = no valid arc"}


def _live_ejection_extras(k: KSP, o_b: Body, t_b: Body, eph_o, eph_t, best: lambert.Transfer) -> dict:
    extras: dict[str, Any] = {}
    try:
        par = k.sc.bodies[o_b.parent]
        frame = par.non_rotating_reference_frame
        err = max(vnorm(vsub(eph_o(best.departure_ut)[0], k.sc.bodies[o_b.name].orbit.position_at(best.departure_ut, frame))),
                  vnorm(vsub(eph_t(best.arrival_ut)[0], k.sc.bodies[t_b.name].orbit.position_at(best.arrival_ut, frame))))
        extras["ephemeris_check_m"] = err
        v = k.sc.active_vessel if k.scene() == "flight" else None
        if v is not None and v.orbit.body.name == o_b.name:
            floor = o_b.atmosphere_depth if o_b.has_atmosphere else 0.0
            if v.orbit.eccentricity >= 1 or v.orbit.periapsis_altitude <= floor:
                extras["ejection_note"] = f"the active vessel is not in a stable orbit around {o_b.name}: no ejection seed"
            else:
                craft = _krpc_axes(_kepler_of(v.orbit))
                plan = orbits.plan_ejection(o_b.mu, craft, best.v_inf_departure, best.departure_ut, o_b.soi)
                now = k.sc.ut
                if plan["ut"] < now:
                    extras["ejection_note"] = (
                        f"the ejection burn for this window would have been at UT {plan['ut']:.0f}, before now "
                        f"({plan['escape_time']:.0f} s of escape precede the departure): pass a later earliest_ut")
                    return extras
                extras["ejection_node_seed"] = {
                    "ut": plan["ut"], "prograde_mps": plan["prograde_dv"], "normal_mps": 0.0, "radial_mps": 0.0,
                    "escape_time_s": plan["escape_time"], "out_of_plane_deg": _DEG(plan["out_of_plane"]),
                    "note": "in-plane seed for the active vessel; refine with compute_node_search "
                            f"(objective encounter_body='{t_b.name}') and correct mid-course"}
    except Exception as exc:  # noqa: BLE001 — extras are best effort; the window itself stands
        extras["live_extras_error"] = f"{type(exc).__name__}: {exc}"
    return extras
