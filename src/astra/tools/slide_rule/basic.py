"""Free-form math, orbits, and Hohmann transfers (no live planning).

Split out of astra.tools.compute; the public surface is re-exported there.
"""
from astra.errors import AstraError
from astra.physics import calc
from astra.physics import orbits
from astra.registry import tool
from pydantic import Field
from typing import Annotated
from typing import Any
import math
from astra.tools.slide_rule.bodies import _DEG, _bodies, _finite, _need, _physics, _terrain_warning


# ---------------------------------------------------------------------------------------------
# free-form math


@tool("compute", needs_game=False)
def compute_calc(
    expression: Annotated[str, Field(description=(
        "Math to evaluate. One expression, or statements separated by ';' or newlines where "
        "'name = expr' stores a value for later statements; the last statement is the result. "
        "Functions: sqrt cbrt sin cos tan asin acos atan atan2 sinh cosh tanh asinh acosh atanh exp "
        "log(x[, base]) log10 log2 radians degrees hypot floor ceil abs min max copysign. Constants: "
        "pi e tau inf g0 (=9.80665). Trig works in radians; '^' means power."))],
    variables: Annotated[dict[str, float] | None, Field(description=(
        "Named numbers used by the expression, e.g. {\"m0\": 12.5, \"isp\": 320}. Keep units consistent."))] = None,
) -> dict:
    """Evaluate free-form math safely: a calculator for anything the other compute tools do not cover.

    Returns {value, assigned}: the last statement's value and every variable assigned along the way.
    Only numbers, names, arithmetic (+ - * / // % **), comparisons, and/or/not, 'a if cond else b'
    and the listed functions are allowed; attribute access, strings, imports and lambdas are rejected.
    """
    try:
        return calc.evaluate(expression, variables)
    except calc.CalcError as exc:
        raise AstraError(f"calc: {exc}", "fix the expression; only the listed functions and constants exist") from exc


# ---------------------------------------------------------------------------------------------
# orbit / Hohmann


BodyArg = Annotated[str, Field(description="Celestial body name as KSP spells it, e.g. 'Kerbin', 'Mun', 'Duna' (case-insensitive).")]


@tool("compute", needs_game=False)
def compute_orbit(
    body: BodyArg,
    periapsis_alt_m: Annotated[float, Field(description="Periapsis altitude above the body's sea level (datum), m.")],
    apoapsis_alt_m: Annotated[float, Field(description="Apoapsis altitude above sea level, m (equal to periapsis for a circular orbit).")],
    at_alt_m: Annotated[float | None, Field(description="Optional altitude (between the apsides) at which to also report speed, flight-path angle and timing.")] = None,
) -> dict:
    """Vis-viva calculator for an orbit given by its apsis altitudes: speeds, period, energy.

    Returns semi-major axis, eccentricity, period, and at each apsis the orbital speed plus the
    circular and escape speeds there. With ``at_alt_m`` also the speed, flight-path angle (+ climbing
    on the outbound leg) and time after periapsis where the orbit crosses that altitude. Warns about an
    apoapsis beyond the SOI and a periapsis inside the atmosphere, below the datum, or below the highest
    sampled terrain.
    """
    _finite(periapsis_alt_m=periapsis_alt_m, apoapsis_alt_m=apoapsis_alt_m, at_alt_m=at_alt_m)
    with _bodies() as book:
        b = book.get(body)
    _need(apoapsis_alt_m >= periapsis_alt_m, "apoapsis_alt_m is below periapsis_alt_m", "swap the two values")
    r_pe, r_ap = b.radius + periapsis_alt_m, b.radius + apoapsis_alt_m
    _need(r_pe > 0, "periapsis radius must be positive (altitude above -radius)")
    a = orbits.semi_major_axis(r_pe, r_ap)
    e = orbits.eccentricity(r_pe, r_ap)

    def apsis(r: float) -> dict:
        return {"altitude_m": r - b.radius, "radius_m": r, "speed_mps": orbits.vis_viva_speed(b.mu, r, a),
                "circular_speed_mps": orbits.circular_speed(b.mu, r), "escape_speed_mps": orbits.escape_speed(b.mu, r)}

    out: dict[str, Any] = {
        "body": b.name, "semi_major_axis_m": a, "eccentricity": e, "period_s": orbits.orbital_period(b.mu, a),
        "specific_energy_jpkg": orbits.specific_energy(b.mu, a), "periapsis": apsis(r_pe), "apoapsis": apsis(r_ap),
    }
    if at_alt_m is not None:
        r = b.radius + at_alt_m
        _need(r_pe - 1e-6 <= r <= r_ap + 1e-6, f"at_alt_m {at_alt_m} m is outside the orbit's altitude range "
              f"[{periapsis_alt_m}, {apoapsis_alt_m}]")
        nu = orbits.true_anomaly_at_radius(a, e, min(max(r, r_pe), r_ap)) if e > 1e-12 else 0.0
        t = orbits.time_between_anomalies(b.mu, a, e, 0.0, nu) if e > 1e-12 else 0.0
        out["at_altitude"] = {
            "altitude_m": at_alt_m, "speed_mps": orbits.vis_viva_speed(b.mu, r, a),
            "flight_path_angle_deg": _DEG(orbits.flight_path_angle(e, nu)), "true_anomaly_deg": _DEG(nu),
            "time_after_periapsis_s": t, "time_before_periapsis_s": out["period_s"] - t,
            "note": "outbound crossing; the inbound crossing mirrors it (negative flight-path angle)"}
    warnings = [w for w in (_terrain_warning(b, periapsis_alt_m, "periapsis"),) if w]
    if r_ap > b.soi:
        warnings.append(f"apoapsis radius {r_ap:.0f} m is beyond the SOI ({b.soi:.0f} m): the craft escapes {b.name}")
    out["warnings"] = warnings
    out["source"] = book.source()
    return out


@tool("compute", needs_game=False)
def compute_hohmann(
    body: Annotated[str, Field(description="The body both orbits go around (e.g. 'Kerbin' for LKO -> Mun).")],
    from_alt_m: Annotated[float, Field(description="Altitude of the starting circular orbit above sea level, m.")],
    to_alt_m: Annotated[float | None, Field(description="Altitude of the destination circular orbit, m. Omit when target_body is given.")] = None,
    target_body: Annotated[str | None, Field(description="A moon/planet orbiting `body` to transfer to; its orbit radius becomes the destination and arrival v_inf is reported.")] = None,
    capture_alt_m: Annotated[float | None, Field(description="With target_body: periapsis altitude above the target at which you would capture into a circular orbit; adds the capture burn.")] = None,
) -> dict:
    """Two-burn Hohmann transfer between circular orbits: Δv of both burns, transfer time, phase angle.

    An estimate on a circular, coplanar model, not the transfer that gets flown: ask `mj_maneuver` for
    the real one (operation 'hohmann', with targetBody) and use this to know what it should cost.

    Burns are signed (+ prograde, - retrograde). ``phase_angle_deg`` is how far the destination must
    LEAD you at the first burn (negative: trail). With ``target_body`` the second burn is replaced by
    the arrival excess speed relative to the target and, with ``capture_alt_m``, the Oberth capture burn
    into a circular orbit there. Circular, coplanar model: use compute_maneuver for the live burn.
    """
    _finite(from_alt_m=from_alt_m, to_alt_m=to_alt_m, capture_alt_m=capture_alt_m)
    with _bodies() as book:
        b = book.get(body)
        tgt = book.get(target_body) if target_body else None
    r1 = b.radius + from_alt_m
    if tgt is not None:
        _need(to_alt_m is None, "give either to_alt_m or target_body, not both")
        _need(tgt.parent == b.name, f"{tgt.name} orbits {tgt.parent}, not {b.name}",
              f"use body='{tgt.parent}' or compute_transfer_window for bodies with different parents")
        r2 = tgt.orbit["sma_m"]
    else:
        _need(to_alt_m is not None, "to_alt_m is required without target_body")
        _need(capture_alt_m is None, "capture_alt_m needs target_body")
        r2 = b.radius + to_alt_m
    _need(r1 > 0 and r2 > 0, "orbit radii must be positive")
    h = orbits.hohmann(b.mu, r1, r2)
    out: dict[str, Any] = {
        "body": b.name, "from_radius_m": r1, "to_radius_m": r2,
        "departure_burn_mps": h.dv1, "transfer_time_s": h.tof,
        "transfer_orbit": {"periapsis_alt_m": min(r1, r2) - b.radius, "apoapsis_alt_m": max(r1, r2) - b.radius,
                           "semi_major_axis_m": h.a_transfer},
        "phase_angle_deg": _DEG(orbits.phase_angle_for_transfer(b.mu, r2, h.tof)),
        "synodic_period_s": orbits.synodic_period(orbits.orbital_period(b.mu, r1), orbits.orbital_period(b.mu, r2)),
    }
    if tgt is None:
        out.update(arrival_burn_mps=h.dv2, total_dv_mps=h.total)
        out["math"] = "a_t=(r1+r2)/2; dv1=v_vis(r1,a_t)-sqrt(mu/r1); dv2=sqrt(mu/r2)-v_vis(r2,a_t); t=pi*sqrt(a_t^3/mu)"
    else:
        v_inf = abs(h.dv2)
        arrival: dict[str, Any] = {"target": tgt.name, "v_inf_mps": v_inf,
                                   "note": "target orbit taken as circular at its semi-major axis; v_inf = |v_target - v_transfer| at r2"}
        if capture_alt_m is not None:
            rc = tgt.radius + capture_alt_m
            cap = _physics(orbits.capture_dv, tgt.mu, rc, v_inf, rc)
            arrival.update(capture_alt_m=capture_alt_m, capture_dv_mps=cap,
                           periapsis_speed_mps=math.sqrt(v_inf ** 2 + 2 * tgt.mu / rc),
                           total_with_capture_mps=abs(h.dv1) + cap)
            if rc > tgt.soi:
                arrival["warning"] = "capture altitude is outside the target's SOI"
        out["arrival"] = arrival
        out["math"] = ("Hohmann to the target's orbit radius; capture dv = sqrt(v_inf^2 + 2 mu_t/r) - sqrt(mu_t/r) at "
                       "the capture periapsis r (patched conics)")
    out["source"] = book.source()
    return out
