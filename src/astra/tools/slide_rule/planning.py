"""Live orbit helpers and the maneuver planners.

Split out of astra.tools.compute; the public surface is re-exported there.
"""
from astra import plans
from astra.errors import AstraError
from astra.ksp import KSP
from astra.ksp import closest_approach
from astra.physics import orbits
from astra.physics import rocket
from astra.physics.orbits import KeplerOrbit
from astra.physics.orbits import Vec3
from astra.physics.orbits import vdot
from astra.physics.orbits import vnorm
from astra.physics.orbits import vscale
from astra.physics.orbits import vunit
from astra.registry import tool
from dataclasses import dataclass
from pydantic import Field
from typing import Annotated
from typing import Any
from typing import Iterator
from typing import Literal
import contextlib
import math
import time
from astra.tools.slide_rule.bodies import BodyBook, _DEG, _finite, _need, _node_args, _physics, _terrain_warning
from astra.tools.slide_rule import bodies


# ---------------------------------------------------------------------------------------------
# live orbit helpers


def _kepler_of(o: Any) -> KeplerOrbit:
    return KeplerOrbit(o.body.gravitational_parameter, o.semi_major_axis, o.eccentricity, o.inclination,
                       o.longitude_of_ascending_node, o.argument_of_periapsis, o.mean_anomaly_at_epoch, o.epoch)


def _krpc_axes(kep: KeplerOrbit):
    """State function in kRPC axes (the parent's non-rotating frame): KSP elements map (x, y, z) -> (x, z, y)."""
    def state(ut: float) -> tuple[Vec3, Vec3]:
        r, v = kep.state_at(ut)
        return (r[0], r[2], r[1]), (v[0], v[2], v[1])
    return state


def _patches(orbit: Any, now: float, limit: int = 5) -> list[dict]:
    out, o = [], orbit
    while o is not None and len(out) < limit:
        e = o.eccentricity
        t_soi = o.time_to_soi_change
        out.append({"body": o.body.name, "periapsis_alt_m": o.periapsis_altitude,
                    "apoapsis_alt_m": o.apoapsis_altitude if e < 1 else None, "eccentricity": e,
                    "inclination_deg": _DEG(o.inclination),
                    "soi_change_ut": now + t_soi if math.isfinite(t_soi) else None})
        if not math.isfinite(t_soi):
            break
        o = o.next_orbit
    return out


def _burn(vessel: Any, dv: float) -> dict:
    thrust, isp, mass = vessel.available_thrust, vessel.specific_impulse, vessel.mass
    if thrust > 0 and isp > 0:
        return {"burn_time_s": rocket.burn_time(dv, mass, thrust, isp),
                "half_dv_time_s": rocket.half_dv_time(dv, mass, thrust, isp),
                "burn_basis": f"engines active now: {thrust / 1000:.1f} kN, Isp {isp:.0f} s, mass {mass / 1000:.3f} t "
                              "(wrong if the burn spans a staging event)"}
    return {"burn_time_s": None, "half_dv_time_s": None,
            "burn_basis": "no active engine can thrust now (available_thrust = 0): activate/stage engines, or use "
                          "compute_rocket with the stage's thrust and Isp"}


class _Trial:
    """One temporary maneuver node: asks KSP's patched-conic solver 'what if', then is removed.

    Editing the node while the game is paused is enough to update ``node.orbit``: kRPC's
    ``Control.add_node`` and every ``Node`` setter end in ``PatchedConicSolver.UpdateFlightPlan()``,
    whose ``CheckNextManeuver`` rebuilds the node's ``nextPatch`` from the burn
    (``Orbit.UpdateFromFixedVectors``) and its SOI transitions (``PatchedConics.CalculatePatch``)
    inside the RPC itself. Only the solver's per-frame ``Update()`` stops while paused (it returns on
    ``Planetarium.Pause`` / ``timeScale == 0``), and that pass re-solves the vessel's own patches, which
    cannot change while paused anyway (node edits never touch them). Each update assigns the node a NEW
    ``nextPatch`` object, so an Orbit proxy read before an edit is stale: always read ``node.orbit``
    after the latest ``set``. (Read from the IL of KRPC.SpaceCenter.dll and KSP 1.12.5's
    Assembly-CSharp.dll; not yet exercised live.)

    Edits before ``check_before_ut`` (the current patch's end or the first existing node, whichever is
    earlier) are still cross-checked: KSP's post-burn orbital energy must equal the model's. Should a
    future KSP/kRPC defer that update to a frame, the check fails; the sim is then allowed to tick
    briefly (``ksp().running()``, which restores the pause) and the check repeats before giving up.
    ``ticked_s`` reports how long the game ran for that (normally 0)."""

    REFRESH_S = 0.5  # real seconds of sim time allowed for a deferred solver update

    def __init__(self, k: Any, vessel: Any, craft: KeplerOrbit, check_before_ut: float):
        self.k, self.vessel, self.craft, self.check_before = k, vessel, craft, check_before_ut
        self.node = None
        self._sent: tuple[float, float, float, float] | None = None  # values last sent to the node
        self.ticked_s = 0.0
        self.recreated = 0  # how many times KSP deleted the trial node and it had to be re-created

    def set(self, ut: float, pro: float, nor: float, rad: float) -> Any:
        want = (ut, pro, nor, rad)
        if self.node is None:
            self.node = self.vessel.control.add_node(ut, prograde=pro, normal=nor, radial=rad)
        else:
            # Each setter is one RPC plus one full flight-plan update: send only what changed (a
            # pattern search moves one variable at a time).
            n, sent = self.node, self._sent or (None,) * 4
            for name, value, old in zip(("ut", "prograde", "normal", "radial"), want, sent):
                if value != old:
                    try:
                        setattr(n, name, value)
                    except Exception as exc:  # noqa: BLE001 — KSP dropped the node out from under us
                        # "ObjectDestroyedException: The maneuver node no longer exists": KSP deletes a node it
                        # judges invalid (its UT reached, the orbit was replaced by a save load, the solver dropped
                        # the plan). Re-create it and keep searching; a node the game removed is not an answer.
                        if "no longer exists" not in str(exc):
                            raise
                        self.node = self.vessel.control.add_node(ut, prograde=pro, normal=nor, radial=rad)
                        self.recreated += 1
                        self._sent = want
                        self._confirm(ut, pro, nor, rad)
                        return self.node
        self._sent = want
        self._confirm(ut, pro, nor, rad)
        return self.node

    def _stale(self, ut: float, pro: float, nor: float, rad: float) -> bool:
        """True if KSP's post-burn energy disagrees with the model (a prediction not yet updated).
        Burns beyond ``check_before`` cannot be modelled here and count as fresh."""
        if ut >= self.check_before:
            return False
        mu = self.craft.mu
        r, v = self.craft.state_at(ut)
        rn, vn = vnorm(r), vnorm(v)
        energy = ((vn + pro) ** 2 + nor ** 2 + rad ** 2) / 2 - mu / rn
        # Control.add_node takes the Δv components as 32-bit floats (the Node setters take doubles), so
        # a component sent only at creation is rounded by up to 2^-24 of itself: allow for that.
        v_after = math.sqrt(max(0.0, 2.0 * (energy + mu / rn)))
        f32 = 1.2e-7 * (abs(pro) + abs(nor) + abs(rad)) * (v_after + 1.0)
        sma = self.node.orbit.semi_major_axis
        got = -mu / (2 * sma) if sma else 0.0
        return not abs(got - energy) <= 1e-6 * mu / rn + f32

    def _confirm(self, ut: float, pro: float, nor: float, rad: float) -> None:
        if not self._stale(ut, pro, nor, rad):
            return
        t0 = time.monotonic()
        try:
            with self.k.running():
                while time.monotonic() - t0 < self.REFRESH_S:
                    time.sleep(0.05)
                    if not self._stale(ut, pro, nor, rad):
                        break
        finally:
            self.ticked_s += time.monotonic() - t0
        if self._stale(ut, pro, nor, rad):
            raise AstraError("KSP's predicted orbit did not match the trial node, even after letting the game "
                             f"run {self.REFRESH_S:.1f} s to refresh it",
                             "call game_status (the flight scene may be changing, or the craft is under thrust or "
                             "drag); retry once it is stable, or plan without the KSP prediction")

    def remove(self) -> None:
        if self.node is None:
            return
        node, self.node = self.node, None
        try:
            node.remove()
        except Exception as exc:  # noqa: BLE001 — a node left behind must be reported, not hidden
            raise AstraError(f"the temporary planning node could not be removed ({type(exc).__name__}: {exc})",
                             "list nodes with node_list and delete the extra one with node_delete before flying") from exc


@contextlib.contextmanager
def _paused(k: KSP) -> Iterator[None]:
    """Hold the game paused for the block and restore the previous pause state however it exits."""
    was = k.paused
    if not was:
        k.set_paused(True)
    try:
        yield
    finally:
        if not was:
            k.set_paused(False)


@dataclass
class _Live:
    k: KSP
    vessel: Any
    orbit: Any
    body: Any
    mu: float
    radius: float
    now: float
    patch_end: float  # UT of the current patch's SOI change (inf if none)
    existing_node_uts: list[float]
    craft: KeplerOrbit
    trial: _Trial

    def state(self, ut: float) -> tuple[Vec3, Vec3]:
        return _krpc_axes(self.craft)(ut)


@contextlib.contextmanager
def _planning() -> Iterator[_Live]:
    """Pause, snapshot the active vessel's orbit, and guarantee the trial node is removed."""
    k = bodies.ksp()
    vessel = k.vessel()
    with _paused(k):
        o = vessel.orbit
        now = k.sc.ut
        t_soi = o.time_to_soi_change
        patch_end = now + t_soi if math.isfinite(t_soi) else math.inf
        existing = sorted(n.ut for n in vessel.control.nodes)
        craft = _kepler_of(o)
        _need(all(math.isfinite(x) for x in (craft.mu, craft.a, craft.e, craft.inc, craft.lan, craft.argpe,
                                             craft.mean_anomaly_at_epoch, craft.epoch)) and craft.a != 0,
              "KSP reports no defined orbit for the active vessel (non-finite orbital elements)",
              "this happens landed, on the pad or mid-scene-change: check telemetry; plan once the craft is flying")
        trial = _Trial(k, vessel, craft, min([patch_end] + existing))
        live = _Live(k, vessel, o, o.body, o.body.gravitational_parameter, o.body.equatorial_radius, now,
                     patch_end, existing, craft, trial)
        try:
            yield live
        except BaseException as exc:
            try:
                trial.remove()
            except AstraError as cleanup:  # keep the original failure and add the leftover node to it
                if isinstance(exc, Exception):
                    raise AstraError(f"{exc}\nALSO: {cleanup.message}", cleanup.hint) from exc
            raise
        trial.remove()


def _resolve_target(k: KSP, name: str) -> tuple[str, Any]:
    """('body'|'vessel', object) for a body or vessel name (case-insensitive; vessel prefix match)."""
    for n, b in k.sc.bodies.items():
        if n.lower() == name.strip().lower():
            return "body", b
    vessels = k.sc.vessels
    want = name.strip().lower()
    for pred in (lambda s: s == want, lambda s: s.startswith(want)):
        hits = [v for v in vessels if pred(v.name.strip().lower())]
        if len(hits) == 1:
            return "vessel", hits[0]
    raise AstraError(f"no body or unique vessel named {name!r}", "check names with game_list_vessels / body_info")


# ---------------------------------------------------------------------------------------------
# maneuver planner

_KINDS = Literal["circularize", "set_apsis", "deorbit_to_periapsis", "plane_change", "hohmann_to_body",
                 "return_from_moon", "capture_at_periapsis"]
_AT = Literal["apoapsis", "periapsis", "ut", "ascending_node", "descending_node", "nearest_node", "cheapest_node"]
_KIND_RULES: dict[str, tuple[set[str], set[str], set[str]]] = {
    # kind: (required args, optional args, allowed `at` values)
    "circularize": ({"at"}, {"ut", "earliest_ut"}, {"apoapsis", "periapsis", "ut"}),
    "set_apsis": ({"at", "target_alt_m"}, {"ut", "earliest_ut"}, {"apoapsis", "periapsis", "ut"}),
    "deorbit_to_periapsis": ({"at", "target_alt_m"}, {"ut", "earliest_ut"}, {"apoapsis", "periapsis", "ut"}),
    "plane_change": ({"at"}, {"target", "target_inclination_deg", "earliest_ut"},
                     {"ascending_node", "descending_node", "nearest_node", "cheapest_node"}),
    "hohmann_to_body": ({"target"}, {"earliest_ut"}, set()),
    "return_from_moon": ({"target_alt_m"}, {"earliest_ut"}, set()),
    "capture_at_periapsis": ({"target_alt_m"}, {"target"}, set()),
}


def _node_components(r: Vec3, v: Vec3, dv_vec_rt: tuple[float, float, float]) -> tuple[float, float, float]:
    """Map a Δv given as (radial-out, horizontal-along-track, normal) into node (prograde, normal, radial)."""
    fpa = orbits.fpa_of(r, v)
    d_r, d_t, d_n = dv_vec_rt
    return (d_r * math.sin(fpa) + d_t * math.cos(fpa), d_n, d_r * math.cos(fpa) - d_t * math.sin(fpa))


@tool("compute")
def compute_maneuver(
    kind: Annotated[_KINDS, Field(description=(
        "circularize (at apoapsis|periapsis|ut); set_apsis (burn at apoapsis|periapsis|ut, move the OPPOSITE "
        "side of the orbit to target_alt_m); deorbit_to_periapsis (retrograde at apoapsis|periapsis|ut to lower "
        "periapsis to target_alt_m, may be negative = impact); plane_change (at a node: match `target`'s orbit "
        "plane, or reach target_inclination_deg); hohmann_to_body (moon/planet `target` in your SOI: phasing + "
        "prograde transfer burn); return_from_moon (escape your moon onto a parent orbit with periapsis "
        "target_alt_m); capture_at_periapsis (retrograde at the periapsis of the patch around `target`, or the "
        "current one, to an apoapsis of target_alt_m; equal to the periapsis altitude = circular)."))],
    at: Annotated[_AT | None, Field(description=(
        "Where to burn: apoapsis|periapsis|ut (with `ut`) for circularize/set_apsis/deorbit; "
        "ascending_node|descending_node|nearest_node|cheapest_node (slowest point) for plane_change."))] = None,
    target_alt_m: Annotated[float | None, Field(description="Target altitude above the relevant body's sea level, m (meaning depends on kind).")] = None,
    target: Annotated[str | None, Field(description="Body or vessel name: plane_change (match its plane), hohmann_to_body (the body), capture_at_periapsis (the body whose SOI patch to use).")] = None,
    target_inclination_deg: Annotated[float | None, Field(description="plane_change: wanted inclination relative to the body's equator, deg (0-180).")] = None,
    ut: Annotated[float | None, Field(description="Burn UT when at='ut' (game seconds).")] = None,
    earliest_ut: Annotated[float | None, Field(description="Plan the first opportunity at or after this UT (omit for now).")] = None,
) -> dict:
    """Estimate one burn from the active vessel's live orbit and return the node parameters (no node created).

    An estimate, not the maneuver that gets flown: the default way to change an orbit is `mj_maneuver`,
    which lets MechJeb plan and fly it. Use this to know roughly what a move costs before asking for it,
    or to check MechJeb's answer against a second number — the two will differ, and knowing which one you
    trust is the point. `fly_burn` on a node from here is for the case where the exact node matters.

    Returns {ut, time_to_s, prograde_mps, normal_mps, radial_mps, dv_mps, burn_time_s, half_dv_time_s,
    predicted: {model, ksp}, math, notes}. ``predicted.ksp`` is KSP's own patched-conic result for the
    burn (a temporary node is placed, read, and removed; the game is paused meanwhile); plane_change
    adds ``predicted.ksp_check`` (KSP's inclination, or relative inclination to `target`, after the
    burn). Burn time uses
    the engines active now; null with a reason if none can thrust. Create the node yourself with
    node_create, then verify with orbit_info. Existing nodes before this UT are included in KSP's
    prediction (see notes).
    """
    required, optional, at_values = _KIND_RULES[kind]
    given = {n for n, v in (("at", at), ("target_alt_m", target_alt_m), ("target", target),
                            ("target_inclination_deg", target_inclination_deg), ("ut", ut),
                            ("earliest_ut", earliest_ut)) if v is not None}
    missing, extra = required - given, given - required - optional
    _need(not missing, f"{kind} needs {sorted(missing)}", f"{kind} takes {sorted(required)} and optionally {sorted(optional)}")
    _need(not extra, f"{kind} does not use {sorted(extra)}", f"{kind} takes {sorted(required)} and optionally {sorted(optional)}")
    if at is not None:
        _need(at in at_values, f"{kind} cannot burn at '{at}'", f"choose one of {sorted(at_values)}")
    _need((at == "ut") == (ut is not None), "pass `ut` exactly when at='ut'")
    if kind == "plane_change":
        _need((target is None) != (target_inclination_deg is None),
              "plane_change needs exactly one of target or target_inclination_deg")
    _finite(target_alt_m=target_alt_m, target_inclination_deg=target_inclination_deg, ut=ut, earliest_ut=earliest_ut)

    with _planning() as lv:
        if ut is not None:  # before any trial node exists: KSP silently deletes nodes placed in the past
            _need(ut >= lv.now, f"ut {ut:.1f} is in the past (now {lv.now:.1f})", "choose a future burn time")
            _need(ut < lv.patch_end, f"ut {ut:.1f} falls after the SOI change at UT {lv.patch_end:.0f}",
                  "plan it from the next patch, or burn earlier")
        t0 = max(lv.now, earliest_ut if earliest_ut is not None else lv.now)
        planner = {"circularize": _plan_circularize, "set_apsis": _plan_set_apsis,
                   "deorbit_to_periapsis": _plan_set_apsis, "plane_change": _plan_plane_change,
                   "hohmann_to_body": _plan_hohmann_to_body, "return_from_moon": _plan_return_from_moon,
                   "capture_at_periapsis": _plan_capture}[kind]
        plan = planner(lv, kind=kind, at=at, t0=t0, ut=ut, target_alt_m=target_alt_m, target=target,
                       target_inclination_deg=target_inclination_deg)
        p_ut, pro, nor, rad = plan.pop("ut"), plan.pop("prograde"), plan.pop("normal", 0.0), plan.pop("radial", 0.0)
        _need(p_ut >= lv.now, "the planned burn time is in the past")
        if kind != "capture_at_periapsis":
            _need(p_ut < lv.patch_end, f"the burn would fall after the SOI change at UT {lv.patch_end:.0f}",
                  "plan it from the next patch, or burn earlier")
        notes = plan.pop("notes", [])
        encounter_target = plan.pop("encounter_target", None)
        verify = plan.pop("verify", None)
        notes += _existing_node_notes(lv, p_ut, p_ut)
        ksp_pred: list[dict] | None = None
        ksp_check: dict | None = None
        try:
            node = lv.trial.set(p_ut, pro, nor, rad)
            ksp_pred = _patches(node.orbit, lv.now)
            if encounter_target is not None:
                plan["encounter"] = _encounter(node.orbit, ksp_pred, encounter_target)
            if verify is not None:
                ksp_check = verify(node)
        except AstraError:
            raise
        except Exception as exc:  # noqa: BLE001 — e.g. node editing unavailable in career mode
            notes.append(f"could not read KSP's prediction ({type(exc).__name__}: {exc}); model values only")
        if lv.trial.ticked_s > 0:
            notes.append(f"the game ran {lv.trial.ticked_s:.2f} s (real time) to refresh KSP's prediction; "
                         "the pause state was restored")
        dv = math.sqrt(pro * pro + nor * nor + rad * rad)
        pid = plans.remember(kind, p_ut, pro, nor, rad, dv_mps=round(dv, 4))
        return {"kind": kind, "plan": pid, "node_create_args": _node_args(p_ut, pro, nor, rad),
                "ut": p_ut, "time_to_s": p_ut - lv.now, "prograde_mps": pro, "normal_mps": nor,
                "radial_mps": rad, "dv_mps": dv, **_burn(lv.vessel, dv),
                "predicted": {"model": plan.pop("model", {}), "ksp": ksp_pred,
                              **({"ksp_check": ksp_check} if ksp_check is not None else {})},
                "math": plan.pop("math", ""), **plan, "notes": notes,
                "current_orbit": _patches(lv.orbit, lv.now, limit=1)[0]}


def _existing_node_notes(lv: _Live, ut_first: float, ut_last: float) -> list[str]:
    """How the crew's own nodes interact with the trial node placed in [ut_first, ut_last]."""
    notes = []
    before = [u for u in lv.existing_node_uts if u < ut_first]
    after = [u for u in lv.existing_node_uts if u > ut_last]
    inside = [u for u in lv.existing_node_uts if ut_first <= u <= ut_last]
    if before:
        notes.append(f"{len(before)} existing node(s) before this burn are included in KSP's prediction")
    if inside:
        notes.append(f"{len(inside)} existing node(s) inside the burn-time window: KSP's prediction changes with "
                     "which side of them the trial burn falls")
    if after:
        notes.append(f"{len(after)} existing node(s) after this burn (first at UT {after[0]:.0f}) cut or alter KSP's "
                     "predicted trajectory beyond them: delete them (node_delete) for a clean prediction")
    return notes


def _encounter(post_burn: Any, patches: list[dict], tgt: Any) -> dict:
    """Did KSP's prediction enter ``tgt``'s SOI? Else its closest-approach estimate."""
    hit = next((p for p in patches if p["body"] == tgt.name), None)
    if hit is not None:
        return {"found": True, "periapsis_alt_m": hit["periapsis_alt_m"], "inclination_deg": hit["inclination_deg"]}
    o = post_burn
    while o is not None and o.body != tgt.orbit.body:
        o = o.next_orbit if math.isfinite(o.time_to_soi_change) else None
    if o is None:
        return {"found": False}
    return {"found": False, "closest_approach_m": closest_approach(o, tgt.orbit),
            "note": "KSP single-conic closest-approach estimate; refine with compute_node_search"}


def _apsis_ut(lv: _Live, at: str, t0: float) -> float:
    if at == "apoapsis":
        _need(lv.craft.e < 1, "a hyperbolic orbit has no apoapsis", "burn at periapsis or at a chosen ut")
    return _physics(lv.craft.next_ut_at, math.pi if at == "apoapsis" else 0.0, t0,
                    hint="the periapsis of this escape trajectory is behind you; plan at a chosen ut")


def _ksp_pick_sign(lv: _Live, t: float, pro: float, nor: float, rad: float, which: str,
                   score) -> tuple[float, float, str | None]:
    """Try the ``which`` ('normal' | 'radial') component with both signs on the trial node and keep
    the one KSP's own prediction scores lower, instead of trusting a node-frame sign convention.
    Returns (normal, radial, note)."""
    def comps(sign: float) -> tuple[float, float]:
        return (sign * nor, rad) if which == "normal" else (nor, sign * rad)

    try:
        first = score(lv.trial.set(t, pro, *comps(1.0)))
        flipped = score(lv.trial.set(t, pro, *comps(-1.0)))
    except AstraError:
        raise
    except Exception as exc:  # noqa: BLE001 — e.g. no maneuver nodes in this career save
        return nor, rad, f"could not cross-check the {which} sign with KSP ({type(exc).__name__}: {exc})"
    if flipped < first:
        return *comps(-1.0), f"{which} sign chosen by KSP's prediction (the geometric convention guessed the other way)"
    if flipped == first:
        return nor, rad, (f"KSP's prediction did not distinguish the two {which} signs: check predicted.ksp "
                          "before burning")
    return nor, rad, None


def _plan_circularize(lv: _Live, *, at: str, t0: float, ut: float | None, **_: Any) -> dict:
    t = ut if at == "ut" else _apsis_ut(lv, at, t0)
    r, v = lv.state(t)
    rn, vn = vnorm(r), vnorm(v)
    v_c = orbits.circular_speed(lv.mu, rn)
    v_r = vdot(r, v) / rn
    v_h = math.sqrt(max(0.0, vn * vn - v_r * v_r))
    pro, _, rad = _node_components(r, v, (-v_r, v_c - v_h, 0.0))
    notes: list[str] = []
    if abs(rad) > 1e-6 * vn:  # off an apsis the radial part matters: confirm its sign with KSP
        _, rad, note = _ksp_pick_sign(lv, t, pro, 0.0, rad, "radial", lambda node: node.orbit.eccentricity)
        notes += [note] if note else []
    alt = rn - lv.radius
    return {"ut": t, "prograde": pro, "radial": rad, "notes": notes,
            "model": {"periapsis_alt_m": alt, "apoapsis_alt_m": alt},
            "math": "target velocity = horizontal sqrt(mu/r); Δv = target - current, split into prograde/radial "
                    "by the flight-path angle (pure prograde at an apsis)"}


def _plan_set_apsis(lv: _Live, *, kind: str, at: str, t0: float, ut: float | None, target_alt_m: float, **_: Any) -> dict:
    t = ut if at == "ut" else _apsis_ut(lv, at, t0)
    r, v = lv.state(t)
    rn, vn = vnorm(r), vnorm(v)
    rho = lv.radius + target_alt_m
    _need(rho > 0, "target radius must be positive (target_alt_m above -radius)")
    fpa = orbits.fpa_of(r, v)
    v_new = _physics(orbits.speed_for_apsis, lv.mu, rn, fpa, rho,
                     hint="a prograde/retrograde burn here cannot put an apsis at that altitude; try another point")
    dv = v_new - vn
    el = orbits.elements_from_state(lv.mu, r, vscale(vunit(v), v_new))
    notes: list[str] = []
    model = {"periapsis_alt_m": el["r_pe"] - lv.radius,
             "apoapsis_alt_m": el["r_ap"] - lv.radius if math.isfinite(el["r_ap"]) else None}
    if kind == "deorbit_to_periapsis":
        _need(dv < 0, "that periapsis is not below the current trajectory's", "use set_apsis to raise an apsis")
        atm = lv.body.atmosphere_depth if lv.body.has_atmosphere else 0.0
        label = "atmosphere_interface_ut" if atm > 0 else "datum_crossing_ut"
        r_x = lv.radius + atm
        if el["r_pe"] < r_x < el["r_ap"] and el["e"] > 1e-9:
            nu_x = -orbits.true_anomaly_at_radius(el["a"], el["e"], r_x)  # inbound crossing
            dt = orbits.time_between_anomalies(lv.mu, el["a"], el["e"], el["nu"], nu_x)
            if dt >= 0:
                model[label] = t + dt
        if rho > lv.radius and not lv.body.has_atmosphere:
            notes.append("periapsis above the datum: this lowers the orbit but does not reach the ground")
    return {"ut": t, "prograde": dv, "model": model, "notes": notes,
            "math": "burn along the velocity keeps the flight-path angle γ; new speed v with an apsis at ρ: "
                    "v² = 2μ(1/ρ - 1/r) / ((r cosγ/ρ)² - 1) (vis-viva at an apsis)"}


def _plan_plane_change(lv: _Live, *, at: str, t0: float, target: str | None,
                       target_inclination_deg: float | None, **_: Any) -> dict:
    o, craft = lv.orbit, lv.craft
    notes: list[str] = []
    if target is not None:
        _, obj = _resolve_target(lv.k, target)
        t_orbit = obj.orbit
        _need(t_orbit is not None and t_orbit.body == lv.body,
              f"{target} does not orbit {lv.body.name}", "a plane match needs both orbits around the same body")
        theta = o.relative_inclination(t_orbit)
        nu_an, nu_dn = o.true_anomaly_at_an(t_orbit), o.true_anomaly_at_dn(t_orbit)
        sign_an = -1.0

        def score(node: Any) -> float:
            return abs(node.orbit.relative_inclination(t_orbit))

        def verify(node: Any) -> dict:
            return {"relative_inclination_after_deg": _DEG(node.orbit.relative_inclination(t_orbit))}
        goal = f"relative inclination to {target}: {_DEG(theta):.3f} deg -> 0"
    else:
        i_goal = math.radians(target_inclination_deg)
        _need(0 <= target_inclination_deg <= 180, "target_inclination_deg must be within 0-180")
        delta = i_goal - craft.inc
        theta = abs(delta)
        nu_an, nu_dn = -craft.argpe, math.pi - craft.argpe
        sign_an = 1.0 if delta > 0 else -1.0

        def score(node: Any) -> float:
            return abs(node.orbit.inclination - i_goal)

        def verify(node: Any) -> dict:
            return {"inclination_after_deg": _DEG(node.orbit.inclination)}
        goal = f"inclination {_DEG(craft.inc):.3f} -> {target_inclination_deg:.3f} deg"
    options = []
    for label, nu, sign in (("ascending_node", nu_an, sign_an), ("descending_node", nu_dn, -sign_an)):
        try:
            t = craft.next_ut_at(nu, t0)
        except ValueError:
            continue
        r, v = lv.state(t)
        options.append((label, t, sign, r, v))
    _need(bool(options), "no node ahead on this trajectory")
    if at in ("ascending_node", "descending_node"):
        options = [x for x in options if x[0] == at]
        _need(bool(options), f"the {at.replace('_', ' ')} is not ahead on this trajectory")
    elif at == "nearest_node":
        options = [min(options, key=lambda x: x[1])]
    else:  # cheapest: slowest horizontal speed
        options = [min(options, key=lambda x: vnorm(x[4]) * math.cos(orbits.fpa_of(x[3], x[4])))]
    label, t, sign, r, v = options[0]
    fpa = orbits.fpa_of(r, v)
    v_h = vnorm(v) * math.cos(fpa)
    pro = v_h * (math.cos(theta) - 1.0) * math.cos(fpa)
    rad = v_h * (1.0 - math.cos(theta)) * math.sin(fpa)
    nor = sign * v_h * math.sin(theta)
    # Confirm the normal sign with KSP's own prediction rather than trusting a convention.
    if nor != 0.0:
        nor, rad, note = _ksp_pick_sign(lv, t, pro, nor, rad, "normal", score)
        notes += [note] if note else []
    return {"ut": t, "prograde": pro, "normal": nor, "radial": rad, "burn_point": label, "notes": notes,
            "verify": verify, "model": {"plane_rotation_deg": _DEG(theta), "goal": goal},
            "math": "rotate the horizontal velocity v_h about the radius by θ at the node: |Δv| = 2 v_h sin(θ/2); "
                    "normal = ±v_h sinθ, prograde/radial = v_h(cosθ-1) split by the flight-path angle"}


# Above this eccentricity the burn is pinned to periapsis passages (the 180-degree model needs fpa ~ 0).
_HOHMANN_MAX_ECC = 0.05


def _plan_hohmann_to_body(lv: _Live, *, t0: float, target: str, **_: Any) -> dict:
    kind, tgt = _resolve_target(lv.k, target)
    _need(kind == "body", f"{target} is a vessel", "hohmann_to_body targets a moon or planet; use a node search for vessels")
    _need(tgt.orbit is not None and tgt.orbit.body == lv.body, f"{tgt.name} does not orbit {lv.body.name}",
          "use compute_transfer_window for a body around a different parent")
    moon = _krpc_axes(_kepler_of(tgt.orbit))
    # An elliptical parking orbit is fine as long as the burn sits on an apsis: the transfer then sweeps 180 degrees
    # and the prograde dv follows from the local speed. Off-apsis the sweep is shorter, the phase shifts and the
    # model returns a confidently wrong number, so the search is pinned to periapsis passages instead of refused.
    elliptical = lv.craft.e > _HOHMANN_MAX_ECC
    plan = _physics(orbits.plan_transfer_to_satellite, lv.mu, lv.state, moon, t0, require_apsis=elliptical)
    notes: list[str] = []
    phase_error = plan.get("phase_error", 0.0)
    if elliptical:
        notes.append(f"parking orbit eccentricity {lv.craft.e:.3f}: a prograde burn keeps the flight-path angle, so the "
                     f"transfer arrives {plan.get('sweep_deg', 180.0):.1f} deg from the burn point rather than 180; the "
                     "sweep is solved from the post-burn orbit instead of assumed")
    if abs(_DEG(phase_error)) > 0.5:
        notes.append(f"phase cannot be solved exactly on that grid: residual {abs(_DEG(phase_error)):.1f} deg, i.e. the "
                     "encounter will miss the target centre. Refine the burn point with compute_node_search "
                     "(objective encounter_body + target_periapsis_m), or fly a phasing orbit first")
    rel_inc = orbits.vangle(orbits.vcross(*lv.state(t0)), orbits.vcross(*moon(t0)))
    return {"ut": plan["ut"], "prograde": plan["prograde_dv"], "notes": notes, "encounter_target": tgt,
            "model": {"relative_inclination_deg": _DEG(rel_inc),  # coplanar model: a tilted target can be missed
                      "transfer_time_s": plan["tof"], "phase_angle_now_deg": _DEG(plan["lead_angle_at_start"]),
                      "phase_angle_at_burn_deg": _DEG(plan["lead_angle"]),
                      "required_phase_angle_deg": _DEG(plan["required_lead"]),
                      "phase_error_deg": _DEG(phase_error), "burn_point": plan.get("burn_point", "any"),
                      "transfer_sweep_deg": plan.get("sweep_deg"),
                      "parking_eccentricity": lv.craft.e,
                      "arrival_radius_m": plan["arrival_radius"], "synodic_period_s": plan["synodic_period"]},
            "math": "tof = pi*sqrt(((r1+r2)/2)^3/mu); burn when the target leads by pi minus its sweep during tof; "
                    "the prograde burn puts the apoapsis at the target's radius at arrival. This aims at the target's "
                    "centre: set the encounter periapsis with compute_node_search"}


def _plan_return_from_moon(lv: _Live, *, t0: float, target_alt_m: float, **_: Any) -> dict:
    moon = lv.body
    _need(moon.orbit is not None, f"{moon.name} does not orbit anything", "return_from_moon works from a moon's SOI")
    parent = moon.orbit.body
    _need(lv.craft.e < 1, "the craft must be on a bound orbit around the moon")
    r_pe = parent.equatorial_radius + target_alt_m
    plan = _physics(orbits.plan_escape_from_satellite, parent.gravitational_parameter, lv.mu, lv.state,
                    _krpc_axes(_kepler_of(moon.orbit)), r_pe, t0, moon.sphere_of_influence,
                    hint="check target_alt_m (parent periapsis altitude) and that the orbit around the moon is bound")
    notes = []
    if abs(plan["out_of_plane"]) > math.radians(5):
        notes.append(f"your orbit is tilted {abs(_DEG(plan['out_of_plane'])):.1f} deg from the moon's motion: an "
                     "in-plane burn cannot aim straight back; refine with compute_node_search (normal component)")
    return {"ut": plan["ut"], "prograde": plan["prograde_dv"], "notes": notes,
            "model": {"parent": parent.name, "parent_periapsis_alt_m": plan["parent_periapsis"] - parent.equatorial_radius,
                      "v_inf_mps": plan["v_inf"], "soi_exit_after_s": plan["escape_time"],
                      "out_of_plane_deg": _DEG(plan["out_of_plane"])},
            "math": "patched conics solved exactly: for each Δv the burn time minimizing the parent periapsis is found "
                    "(exit opposite the moon's motion), then Δv is bisected until that periapsis equals the target"}


def _plan_capture(lv: _Live, *, target: str | None, target_alt_m: float, **_: Any) -> dict:
    o, start = lv.orbit, lv.now
    while o is not None:
        if target is None or o.body.name.lower() == target.strip().lower():
            break
        t_soi = o.time_to_soi_change
        _need(math.isfinite(t_soi), f"no patch around {target} on the current trajectory",
              "make an encounter first (hohmann_to_body / compute_node_search)")
        start = lv.now + t_soi
        o = o.next_orbit
    _need(o is not None, f"no patch around {target} on the current trajectory")
    body = o.body
    mu, radius = body.gravitational_parameter, body.equatorial_radius
    kep = _kepler_of(o)
    t_pe = _physics(kep.next_ut_at, 0.0, max(start, lv.now), hint="the periapsis of that patch has passed")
    t_soi = o.time_to_soi_change
    if math.isfinite(t_soi):
        _need(t_pe < lv.now + t_soi, "that patch leaves the SOI before reaching periapsis")
    r_pe = o.periapsis
    rho = radius + target_alt_m
    _need(rho >= r_pe - 1e-6, "target apoapsis is below the periapsis",
          f"target_alt_m must be >= the periapsis altitude {r_pe - radius:.0f} m")
    v_pe = orbits.vis_viva_speed(mu, r_pe, kep.a)
    dv = orbits.vis_viva_speed(mu, r_pe, orbits.semi_major_axis(r_pe, rho)) - v_pe
    book = BodyBook(lv.k)
    notes = [w for w in (_terrain_warning(book.get(body.name), r_pe - radius, "arrival periapsis"),) if w]
    book.save()
    if rho > body.sphere_of_influence:
        notes.append("target apoapsis lies outside the SOI: the craft would not stay captured")
    return {"ut": t_pe, "prograde": dv, "notes": notes,
            "model": {"body": body.name, "periapsis_alt_m": r_pe - radius, "apoapsis_alt_m": target_alt_m,
                      "arrival_speed_mps": v_pe},
            "math": "Δv = v_vis(r_pe, (r_pe+r_ap)/2) - v_vis(r_pe, a_arrival) at the periapsis of the arrival patch"}
