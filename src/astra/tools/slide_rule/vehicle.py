"""Rocket equation, braking distance, and the ascent estimate.

Split out of astra.tools.compute; the public surface is re-exported there.
"""
from astra.errors import AstraError
from astra.physics import orbits
from astra.physics import rocket
from astra.registry import tool
from pydantic import Field
from typing import Annotated
from typing import Any
import math
from astra.tools.slide_rule.basic import BodyArg
from astra.tools.slide_rule.bodies import _DEG, _bodies, _finite, _need, _physics, _terrain_warning


# ---------------------------------------------------------------------------------------------
# rocket equation, braking, ascent


@tool("compute", needs_game=False)
def compute_rocket(
    isp_s: Annotated[float | None, Field(description="Specific impulse, s, at the ambient pressure where the burn happens (vacuum Isp in space).")] = None,
    mass_start_t: Annotated[float | None, Field(description="Mass before the burn, t.")] = None,
    mass_end_t: Annotated[float | None, Field(description="Mass after the burn (e.g. stage dry mass + everything above), t.")] = None,
    dv_mps: Annotated[float | None, Field(description="Δv of the burn, m/s.")] = None,
    thrust_kn: Annotated[float | None, Field(description="Thrust at that ambient pressure, kN (sum of the engines that burn).")] = None,
    body: Annotated[str | None, Field(description="Body whose gravity sets TWR/hover (with altitude_m, else at the surface).")] = None,
    altitude_m: Annotated[float | None, Field(description="Altitude above sea level for the gravity used in TWR, m.")] = None,
    g_mps2: Annotated[float | None, Field(description="Explicit local gravity for TWR, m/s² (overrides body).")] = None,
) -> dict:
    """Rocket equation both ways, burn duration, and thrust-to-weight: give what you know, get the rest.

    Computes everything derivable from the inputs:
    isp + start + end mass -> Δv and propellant; isp + Δv + one mass -> the other mass and propellant;
    Δv + both masses -> required Isp; thrust + start mass + Δv -> burn time (mass loss included when
    isp is known) and the time at which half the Δv is delivered (start that long before a node);
    thrust + mass + gravity -> TWR and hover throttle at start and end mass. Masses in t, thrust in kN.
    """
    _finite(isp_s=isp_s, mass_start_t=mass_start_t, mass_end_t=mass_end_t, dv_mps=dv_mps, thrust_kn=thrust_kn,
            altitude_m=altitude_m, g_mps2=g_mps2)
    m0 = mass_start_t * 1000 if mass_start_t is not None else None
    m1 = mass_end_t * 1000 if mass_end_t is not None else None
    thrust = thrust_kn * 1000 if thrust_kn is not None else None
    out: dict[str, Any] = {}
    notes: list[str] = []
    try:
        if isp_s is not None:
            out["exhaust_velocity_mps"] = rocket.exhaust_velocity(isp_s)
            if m0 is not None and m1 is not None:
                out["dv_mps"] = rocket.delta_v(isp_s, m0, m1)
                if dv_mps is not None and abs(out["dv_mps"] - dv_mps) > 1e-6 * max(1.0, dv_mps):
                    notes.append(f"the masses give {out['dv_mps']:.1f} m/s, not the {dv_mps} m/s you passed")
            elif dv_mps is not None and m0 is not None:
                m1 = rocket.final_mass(isp_s, dv_mps, m0)
                out["mass_end_t"] = m1 / 1000
            elif dv_mps is not None and m1 is not None:
                m0 = rocket.initial_mass(isp_s, dv_mps, m1)
                out["mass_start_t"] = m0 / 1000
            if m0 is not None and m1 is not None:
                out["propellant_t"] = (m0 - m1) / 1000
                out["mass_ratio"] = m0 / m1
            if thrust is not None:
                out["mass_flow_kgps"] = rocket.mass_flow(thrust, isp_s)
        elif dv_mps is not None and m0 is not None and m1 is not None:
            _need(m0 > m1, "mass_start_t must exceed mass_end_t")
            out["isp_required_s"] = dv_mps / (rocket.G0 * math.log(m0 / m1))
        dv = out.get("dv_mps", dv_mps)
        if thrust is not None and m0 is not None and dv is not None:
            out["burn_time_s"] = rocket.burn_time(dv, m0, thrust, isp_s)
            out["half_dv_time_s"] = rocket.half_dv_time(dv, m0, thrust, isp_s)
            if isp_s is None:
                notes.append("no isp: burn time uses constant mass (an overestimate)")
        if thrust is not None and (m0 is not None or m1 is not None):
            if g_mps2 is not None:
                g, g_src = g_mps2, "given"
                if body is not None or altitude_m is not None:
                    notes.append("g_mps2 given: body/altitude_m were not used for gravity")
            elif body is not None:
                with _bodies() as book:
                    b = book.get(body)
                g = rocket.gravity_at(b.mu, b.radius + (altitude_m or 0.0))
                g_src = f"{b.name} at {altitude_m or 0.0:.0f} m ({book.source()})"
            else:
                g = None
                notes.append("pass body or g_mps2 to get TWR and hover throttle")
            if g is not None:
                out["gravity_mps2"] = g
                out["gravity_source"] = g_src
                for label, m in (("start", m0), ("end", m1)):
                    if m is not None:
                        out[f"twr_{label}"] = rocket.twr(thrust, m, g)
                        out[f"hover_throttle_{label}"] = rocket.hover_throttle(thrust, m, g)
    except ValueError as exc:
        raise AstraError(str(exc), "check masses (t), thrust (kN), isp (s) and dv (m/s)") from exc
    if not out:
        raise AstraError("nothing to compute from these inputs",
                         "give isp_s with two of (mass_start_t, mass_end_t, dv_mps); and/or thrust_kn with a mass "
                         "and Δv (burn time) or a mass and body/g_mps2 (TWR)")
    out["notes"] = notes
    return out


@tool("compute", needs_game=False)
def compute_descent(
    body: BodyArg,
    altitude_m: Annotated[float | None, Field(description="Height above the terrain directly below, m (telemetry surface_altitude minus your CoM-to-landing-legs offset).")] = None,
    vertical_speed_mps: Annotated[float | None, Field(description="Vertical speed, m/s, positive UP (descending = negative), as telemetry reports it.")] = None,
    horizontal_speed_mps: Annotated[float | None, Field(description="Surface-relative horizontal speed, m/s.")] = None,
    mass_t: Annotated[float | None, Field(description="Current mass, t.")] = None,
    thrust_kn: Annotated[float | None, Field(description="Full thrust of the engines you will brake with, kN, at the local pressure.")] = None,
    isp_s: Annotated[float | None, Field(description="Isp of those engines, s; include to account for mass loss (else constant mass, conservative).")] = None,
    throttle: Annotated[float | None, Field(description="Fraction of full thrust you plan to brake with (your control margin), 0-1. Omit for full thrust: the physical limit.")] = None,
    reaction_time_s: Annotated[float | None, Field(description="Seconds of lag you allow between deciding and full thrust (added as fall distance). Omit for zero.")] = None,
    terrain_height_m: Annotated[float | None, Field(description="Height of the terrain below you above sea level, m (telemetry altitude minus surface altitude); sets the local gravity. Omit to take gravity at sea level + altitude_m (slightly high over high ground, i.e. conservative).")] = None,
    from_telemetry: Annotated[bool, Field(description="Read the measured inputs off the live vessel instead of the call. Anything you pass explicitly still wins, and `inputs` echoes every number used with where it came from.")] = False,
) -> dict:
    """Braking calculator for a powered landing: suicide-burn height and timing, hover throttle, feasibility.

    Returns local gravity, TWR and hover throttle; ``vertical_only`` (1-D constant-mass stop of the
    vertical speed alone); ``retrograde_burn`` (a simulated burn held retrograde to the surface
    velocity until at rest: altitude and ground distance consumed, time, Δv); ``burn_start_altitude_m``
    (altitude consumed plus reaction allowance); ``margin_m`` (altitude_m minus that; negative = too
    late); ``time_to_burn_start_s`` (free-fall coast until the burn must begin); and free-fall impact
    time. Flat ground, no drag, uniform gravity: add your own terrain and control margins.
    """
    with _bodies() as book:
        b = book.get(body)
    fields: dict[str, Any] = {"altitude_m": altitude_m, "vertical_speed_mps": vertical_speed_mps,
                              "horizontal_speed_mps": horizontal_speed_mps, "mass_t": mass_t, "thrust_kn": thrust_kn,
                              "isp_s": isp_s, "terrain_height_m": terrain_height_m}
    given = dict(fields)
    sources = {name: "call" for name, val in given.items() if val is not None}
    snap_ut = None
    if from_telemetry:
        from astra import telemetry

        snap = telemetry.snapshot("brief")
        snap_ut = snap.get("ut")
        pos, vel, prop = snap["position"], snap["velocity"], snap["propulsion"]
        alt, s_alt = pos.get("altitude_m"), pos.get("surface_altitude_m")
        measured = {"altitude_m": s_alt, "vertical_speed_mps": vel.get("vertical_mps"),
                    "horizontal_speed_mps": vel.get("horizontal_mps"), "mass_t": prop.get("mass_t"),
                    "thrust_kn": prop.get("available_thrust_kn"), "isp_s": prop.get("isp_s"),
                    "terrain_height_m": None if alt is None or s_alt is None else alt - s_alt}
        for name, val in fields.items():
            if val is None and measured.get(name) is not None:
                fields[name] = measured[name]
                sources[name] = "telemetry"
        altitude_m, vertical_speed_mps, horizontal_speed_mps = fields["altitude_m"], fields["vertical_speed_mps"], fields["horizontal_speed_mps"]
        mass_t, thrust_kn = fields["mass_t"], fields["thrust_kn"]
        isp_s, terrain_height_m = fields["isp_s"], fields["terrain_height_m"]
    missing = [name for name in ("altitude_m", "vertical_speed_mps", "horizontal_speed_mps", "mass_t", "thrust_kn")
               if fields[name] is None]
    _need(not missing, f"missing {', '.join(missing)}",
          "pass them, or from_telemetry=True to read them off the live vessel")
    for name, val in (("altitude_m", altitude_m), ("vertical_speed_mps", vertical_speed_mps),
                      ("horizontal_speed_mps", horizontal_speed_mps), ("mass_t", mass_t), ("thrust_kn", thrust_kn),
                      ("isp_s", isp_s), ("reaction_time_s", reaction_time_s), ("terrain_height_m", terrain_height_m)):
        _need(val is None or math.isfinite(val), f"{name} must be a finite number")
    _need(0 < (throttle if throttle is not None else 1.0) <= 1.0, "throttle must be in (0, 1]")
    _need(altitude_m >= 0, "altitude_m must be >= 0 (height above terrain)")
    _need(mass_t > 0 and thrust_kn > 0, "mass_t and thrust_kn must be positive",
          "thrust_kn is the full thrust of the engines you will brake with (vessel_stages shows it per stage)")
    _need(isp_s is None or isp_s > 0, "isp_s must be positive")
    _need(reaction_time_s is None or reaction_time_s >= 0, "reaction_time_s must be >= 0")
    frac = throttle if throttle is not None else 1.0
    lag = reaction_time_s or 0.0
    m = mass_t * 1000.0
    f_full = thrust_kn * 1000.0
    f = f_full * frac
    r_craft = b.radius + (terrain_height_m or 0.0) + altitude_m
    _need(r_craft > 0, "terrain_height_m + altitude_m lies below the body's centre")
    g = rocket.gravity_at(b.mu, r_craft)
    twr_full = rocket.twr(f_full, m, g)
    out: dict[str, Any] = {"body": b.name, "gravity_mps2": g, "twr_full": twr_full, "twr_planned": twr_full * frac,
                           "hover_throttle": rocket.hover_throttle(f_full, m, g),
                           "inputs": {**{name: fields[name] for name in ("altitude_m", "vertical_speed_mps",
                                                                         "horizontal_speed_mps", "mass_t", "thrust_kn",
                                                                         "isp_s", "terrain_height_m")},
                                      "sources": sources, "from_telemetry": from_telemetry, "telemetry_ut": snap_ut}}
    descending = -min(0.0, vertical_speed_mps)
    if descending > 0:
        try:
            vs = rocket.vertical_stop(descending, f / m, g)
            out["vertical_only"] = {"stop_distance_m": vs.distance_m, "stop_time_s": vs.time_s,
                                    "net_decel_mps2": vs.net_decel_mps2}
        except ValueError as exc:
            out["vertical_only"] = {"feasible": False, "reason": str(exc)}

    def need_alt(vz: float, steps: int) -> float:
        rb = rocket.retro_burn(horizontal_speed_mps, vz, m, f, g, isp_s, steps=steps)
        return rb.altitude_lost_m + lag * max(0.0, -vz)

    out["assumptions"] = [
        "flat ground at the height given, no drag, uniform gravity at this altitude"
        + ("" if terrain_height_m is not None else " (taken above sea level: no terrain_height_m given)"),
        "thrust held exactly retrograde to the surface velocity" + ("" if isp_s else "; constant mass (conservative)"),
        f"braking thrust {frac:.0%} of full; reaction allowance {lag:.1f} s",
    ]
    relief = horizontal_speed_mps ** 2 / r_craft
    if relief > 0.05 * g:  # flat-ground model: say how far from the truth it is at orbital-ish speeds
        out["assumptions"].append(
            f"centrifugal relief v_h²/r = {relief:.2f} m/s² ({relief / g:.0%} of gravity) and the ground curving away "
            "are ignored: conservative, so the burn start and free-fall impact come earlier than in reality")
    out["source"] = book.source()
    try:
        rb = rocket.retro_burn(horizontal_speed_mps, vertical_speed_mps, m, f, g, isp_s)
    except ValueError as exc:
        out.update(feasible=False, reason=str(exc))
        return out
    start_alt = rb.altitude_lost_m + lag * descending
    out["retrograde_burn"] = {"altitude_consumed_m": rb.altitude_lost_m, "ground_distance_m": rb.downrange_m,
                              "burn_time_s": rb.time_s, "dv_used_mps": rb.dv_used_mps,
                              "mass_after_t": rb.final_mass_kg / 1000, "stops": rb.stopped}
    out["burn_start_altitude_m"] = start_alt
    out["margin_m"] = altitude_m - start_alt
    out["feasible"] = rb.stopped and out["margin_m"] >= 0
    if not rb.stopped:
        out["reason"] = "the braking thrust cannot hold the craft against gravity at the end of the burn"
    elif out["margin_m"] < 0:
        out["reason"] = "too late at this throttle: the burn needs more altitude than there is"
    impact = (vertical_speed_mps + math.sqrt(vertical_speed_mps ** 2 + 2 * g * altitude_m)) / g
    out["free_fall_impact_s"] = impact
    if out["margin_m"] > 0 and rb.stopped:
        lo, hi = 0.0, impact
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            vz = vertical_speed_mps - g * mid
            h = altitude_m + vertical_speed_mps * mid - 0.5 * g * mid * mid
            if h - need_alt(vz, 800) > 0:
                lo = mid
            else:
                hi = mid
            if hi - lo < 0.02:
                break
        out["time_to_burn_start_s"] = lo
    return out


@tool("compute", needs_game=False)
def compute_ascent_estimate(
    body: BodyArg,
    orbit_alt_m: Annotated[float, Field(description="Altitude of the circular orbit to reach, m above sea level.")],
    launch_latitude_deg: Annotated[float | None, Field(description="Launch site latitude, deg (omit for the equator).")] = None,
    inclination_deg: Annotated[float | None, Field(description="Target inclination, deg (omit to launch due east into the lowest inclination the latitude allows).")] = None,
    liftoff_twr: Annotated[float | None, Field(description="Your vehicle's liftoff thrust-to-weight on this body; narrows the loss band. Omit to see a spread of TWRs.")] = None,
) -> dict:
    """ESTIMATE of the Δv to reach orbit from the surface: exact ideal part plus a labeled loss RANGE.

    ``ideal_dv_mps`` is exact and a hard lower bound: an impulsive burn at the surface into an ellipse
    reaching the orbit, credited with the surface rotation, plus circularization. Losses are MODELS
    with stated assumptions (see ``assumptions``): gravity loss of a level acceleration burn at the
    given TWR, plus, on bodies with air, a vertical climb through 1-3 pressure scale heights (or, on
    airless bodies, up to the highest sampled terrain). Drag is NOT included. Use the band for sizing
    and read the real cost from telemetry in flight.
    """
    _finite(orbit_alt_m=orbit_alt_m, launch_latitude_deg=launch_latitude_deg, inclination_deg=inclination_deg,
            liftoff_twr=liftoff_twr)
    with _bodies() as book:
        b = book.get(body)
    _need(b.has_solid_surface, f"{b.name} has no solid surface to launch from")
    _need(orbit_alt_m > 0, "orbit_alt_m must be positive")
    _need(launch_latitude_deg is None or -90 < launch_latitude_deg < 90, "launch_latitude_deg must be within (-90, 90)")
    _need(inclination_deg is None or 0 <= inclination_deg <= 180, "inclination_deg must be within 0-180")
    warnings = [w for w in (_terrain_warning(b, orbit_alt_m, "orbit altitude"),) if w]
    if b.radius + orbit_alt_m > b.soi:
        warnings.append(f"orbit radius is beyond {b.name}'s SOI ({b.soi:.0f} m): no such orbit exists")
    lat = math.radians(launch_latitude_deg or 0.0)
    inc = math.radians(inclination_deg) if inclination_deg is not None else abs(lat)
    r_s, r_o = b.radius, b.radius + orbit_alt_m
    az = _physics(rocket.launch_azimuth, lat, inc, hint="choose an inclination >= |launch latitude|")
    v_rot = b.equator_speed * math.cos(lat) * (1 if b.rotational_period > 0 else -1)
    a_t = orbits.semi_major_axis(r_s, r_o)
    v_pe = orbits.vis_viva_speed(b.mu, r_s, a_t)
    circ = orbits.circular_speed(b.mu, r_o) - orbits.vis_viva_speed(b.mu, r_o, a_t)
    ideal = rocket.rotation_assisted_dv(v_pe, v_rot, az) + circ
    v_c_surface = orbits.circular_speed(b.mu, r_s)
    g = b.mu / r_s ** 2
    assumptions = [
        "ideal: impulsive burn at the surface into a transfer ellipse to the orbit altitude, then circularize",
        "gravity loss: level burn with constant thrust acceleration TWR*g tilted to cancel gravity minus centrifugal "
        "relief (mass loss ignored: conservative)",
        "drag not included (depends on the craft's drag cubes and your trajectory)",
    ]
    if b.has_atmosphere and len(b.atmosphere) >= 2:
        prof = [(h, p) for h, p, _ in b.atmosphere]
        climb = (rocket.altitude_at_pressure_fraction(prof, math.exp(-1)),
                 rocket.altitude_at_pressure_fraction(prof, math.exp(-3)))
        assumptions.append(f"vertical climb before pitching over: {climb[0]:.0f}-{climb[1]:.0f} m "
                           "(pressure down to e^-1..e^-3 of the surface value)")
    elif b.has_atmosphere:
        climb = (0.0, 0.0)
        assumptions.append("no cached pressure profile for this atmosphere: vertical climb not modelled")
    else:
        climb = (0.0, b.max_terrain_m or 0.0)
        assumptions.append(f"vertical climb to clear terrain: 0-{climb[1]:.0f} m"
                           + ("" if b.max_terrain_m is not None else " (max terrain not sampled yet: body_info or a whole-body compute_terrain samples it)"))
    if climb[1] <= climb[0]:
        assumptions.append("no climb range known: each band runs from the loss-free ideal up to the model")
    twrs = [liftoff_twr] if liftoff_twr is not None else [1.3, 1.5, 2.0, 3.0, 5.0]
    table = []
    for n in twrs:
        _need(n > 1, "liftoff_twr must exceed 1 to leave the ground")
        level = rocket.level_burn_dv(0.0, v_c_surface, n) - v_c_surface
        lo = ideal + level + rocket.vertical_climb_gravity_loss(g, n, climb[0])
        hi = ideal + level + rocket.vertical_climb_gravity_loss(g, n, climb[1])
        table.append({"twr": n, "band_mps": [lo if climb[1] > climb[0] else ideal, hi]})
    return {
        "label": "ESTIMATE (models with the assumptions below; drag excluded)",
        "body": b.name, "orbit_alt_m": orbit_alt_m, "orbital_speed_mps": orbits.circular_speed(b.mu, r_o),
        "surface_rotation_speed_mps": v_rot, "launch_azimuth_deg": _DEG(az),
        "rotation_assist_mps": v_pe + circ - ideal, "ideal_dv_mps": ideal,
        "estimate_band_mps": [min(t["band_mps"][0] for t in table), max(t["band_mps"][1] for t in table)],
        "by_twr": table, "assumptions": assumptions, "warnings": warnings, "source": book.source(),
    }
