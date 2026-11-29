"""Node search against KSP's own patched conics.

Split out of astra.tools.compute; the public surface is re-exported there.
"""
from astra import plans
from astra.errors import AstraError
from astra.ksp import closest_approach
from astra.physics import orbits
from astra.registry import tool
from pydantic import ConfigDict
from pydantic import Field
from pydantic import with_config
from typing import Annotated
from typing import Any
from typing import Literal
from typing_extensions import TypedDict
import math
import random
from astra.tools.slide_rule.bodies import _DEG, _finite, _need, _node_args
from astra.tools.slide_rule.planning import _Live, _burn, _existing_node_notes, _kepler_of, _krpc_axes, _patches, _planning, _resolve_target


# ---------------------------------------------------------------------------------------------
# node search against KSP's patched conics


# extra="forbid": a misspelled key (say `target_periapsis`) must be an error, never a silently dropped
# target that lets the search report "objective met" for a trajectory into the ground.
@with_config(ConfigDict(extra="forbid"))
class NodeObjective(TypedDict, total=False):
    encounter_body: Annotated[str, Field(description="Require the trajectory after the burn to enter this body's SOI; the first patch around it is scored.")]
    target_periapsis_m: Annotated[float, Field(description="Wanted periapsis altitude (m above that body's datum) of the scored patch.")]
    target_apoapsis_m: Annotated[float, Field(description="Wanted apoapsis altitude of the scored patch, m.")]
    target_inclination_deg: Annotated[float, Field(description="Wanted inclination of the scored patch, deg.")]
    periapsis_floor_m: Annotated[float, Field(description="Hard minimum periapsis altitude of the scored patch, m (your terrain/atmosphere clearance).")]
    tolerance_m: Annotated[float, Field(description="Altitude error that counts as met, m. Required with an altitude target.")]
    tolerance_deg: Annotated[float, Field(description="Inclination error that counts as met, deg. Required with target_inclination_deg.")]
    minimize: Annotated[Literal["dv", "error"], Field(description="'dv': cheapest node meeting every target within tolerance; 'error': closest to the targets whatever it costs.")]


@with_config(ConfigDict(extra="forbid"))
class NodeBounds(TypedDict, total=False):
    prograde: Annotated[tuple[float, float], Field(description="[min, max] prograde Δv, m/s.")]
    normal: Annotated[tuple[float, float], Field(description="[min, max] normal Δv, m/s.")]
    radial: Annotated[tuple[float, float], Field(description="[min, max] radial Δv, m/s.")]


@with_config(ConfigDict(extra="forbid"))
class NodeSeed(TypedDict, total=False):
    ut: Annotated[float, Field(description="Seed burn UT, s (clamped into [ut_min, ut_max]).")]
    prograde: Annotated[float, Field(description="Seed prograde Δv, m/s (clamped into bounds.prograde).")]
    normal: Annotated[float, Field(description="Seed normal Δv, m/s (clamped into bounds.normal).")]
    radial: Annotated[float, Field(description="Seed radial Δv, m/s (clamped into bounds.radial).")]


_COMPONENTS = ("prograde", "normal", "radial")


@tool("compute")
def compute_node_search(
    objective: Annotated[NodeObjective, Field(description="What the burn must achieve and what to minimize (see fields).")],
    ut_min: Annotated[float, Field(description="Earliest burn UT to consider, s.")],
    ut_max: Annotated[float, Field(description="Latest burn UT to consider, s (equal to ut_min to fix the time).")],
    bounds: Annotated[NodeBounds, Field(description="Search range per component; a component left out stays at the seed value (or 0).")],
    max_evals: Annotated[int, Field(description="Budget of trial evaluations (each ~5-20 ms of game-side work while paused).", ge=1, le=5000)],
    seed: Annotated[NodeSeed | None, Field(description="Starting node {ut, prograde, normal, radial}, e.g. from compute_maneuver. Omit to seed analytically (Hohmann phasing for a moon encounter) or at the range centres.")] = None,
) -> dict:
    """Search node parameters against KSP's own patched conics until the objective is met.

    Each evaluation edits one temporary node and reads KSP's predicted patch chain (encounter body,
    periapsis, apoapsis, inclination); a missed encounter is scored by KSP's closest-approach estimate
    so the search can find its way in. Coarse sampling (only when the seed misses) is followed by a
    shrinking compass search. The game is paused for the duration and the previous pause state
    restored; the temporary node is always removed. Returns the best node evaluated, whether every
    target is met, the scored patch, the patch chain, the evaluation count, and notes (e.g. how your
    existing nodes affect the prediction). Create the node with node_create.
    """
    obj = dict(objective)
    minimize = obj.get("minimize")
    _need(minimize in ("dv", "error"), "objective.minimize must be 'dv' or 'error'")
    alt_targets = [k for k in ("target_periapsis_m", "target_apoapsis_m", "periapsis_floor_m") if k in obj]
    _need(not alt_targets or obj.get("tolerance_m", 0) > 0, "objective.tolerance_m (> 0) is required with altitude targets")
    _need("target_inclination_deg" not in obj or obj.get("tolerance_deg", 0) > 0,
          "objective.tolerance_deg (> 0) is required with target_inclination_deg")
    _need(minimize == "dv" or any(k in obj for k in ("target_periapsis_m", "target_apoapsis_m", "target_inclination_deg")),
          "minimize='error' needs at least one target_* value")
    _need(any(k in obj for k in ("encounter_body", "target_periapsis_m", "target_apoapsis_m", "target_inclination_deg",
                                 "periapsis_floor_m")),
          "the objective has nothing to achieve, so the cheapest answer is no burn at all",
          "give encounter_body, a target_* value and/or periapsis_floor_m")
    _finite(ut_min=ut_min, ut_max=ut_max, **{f"objective.{k}": v for k, v in obj.items() if not isinstance(v, str)},
            **{f"bounds.{k}": v for k, v in bounds.items()}, **{f"seed.{k}": v for k, v in (seed or {}).items()})
    _need(ut_max >= ut_min, "ut_max must be >= ut_min")
    for name, rng in bounds.items():
        _need(len(rng) == 2 and rng[1] >= rng[0], f"bounds.{name} must be [min, max]")

    with _planning() as lv:
        _need(ut_min >= lv.now, "ut_min is in the past", f"current UT is {lv.now:.1f}")
        enc = None
        if obj.get("encounter_body"):
            kind, enc = _resolve_target(lv.k, obj["encounter_body"])
            _need(kind == "body", "encounter_body must be a celestial body")
        free = [("ut", ut_min, ut_max)] if ut_max > ut_min else []
        free += [(c, *bounds[c]) for c in _COMPONENTS if c in bounds and bounds[c][1] > bounds[c][0]]
        start, seed_source = _search_seed(lv, seed, enc, ut_min, ut_max, bounds)
        dv_scale = sum(hi - lo for name, lo, hi in free if name != "ut") or 1.0
        search = _NodeSearch(lv, obj, enc, start, free, dv_scale, max_evals)
        try:
            x, result = search.run()
        except AstraError:
            raise
        except Exception as exc:  # noqa: BLE001 — kRPC refusing the node (e.g. a career save without nodes)
            raise AstraError(f"placing or reading the trial maneuver node failed ({type(exc).__name__}: {exc})",
                             "call game_status; career saves need the upgraded Tracking Station / Mission Control "
                             "for maneuver nodes. Without nodes, plan with compute_maneuver's model values") from exc
        vals = search.values(x)
        dv = math.sqrt(sum(vals[c] ** 2 for c in _COMPONENTS))
        notes = _existing_node_notes(lv, ut_min, ut_max)
        if lv.trial.ticked_s > 0:
            notes.append(f"the game ran {lv.trial.ticked_s:.2f} s (real time) to refresh KSP's predictions; "
                         "the pause state was restored")
        if lv.trial.recreated:
            notes.append(f"KSP deleted the trial node {lv.trial.recreated}x mid-search (invalid UT or a dropped plan) and "
                         "it was re-created; the search continued from the same point")
        pid = plans.remember("node_search", vals["ut"], vals["prograde"], vals["normal"], vals["radial"],
                             dv_mps=round(dv, 4))
        return {
            "plan": pid,
            "node_create_args": _node_args(vals["ut"], vals["prograde"], vals["normal"], vals["radial"]),
            "best": {"ut": vals["ut"], "time_to_s": vals["ut"] - lv.now,
                     **{f"{c}_mps": vals[c] for c in _COMPONENTS}, "dv_mps": dv, **_burn(lv.vessel, dv)},
            "objective_met": result["met"], "scored_patch": result.get("scored"), "encounter": result.get("encounter"),
            "closest_approach_m": result.get("closest_approach_m"), "errors_in_tolerances": result.get("errors"),
            "patches": result.get("patches"), "evaluations": search.evals, "stopped_by": search.stopped_by,
            "seed": {"source": seed_source, **start}, "notes": notes,
            "note": "the temporary node was removed; create this node with node_create",
        }


def _search_seed(lv: _Live, seed: NodeSeed | None, enc: Any, ut_min: float, ut_max: float,
                 bounds: NodeBounds) -> tuple[dict, str]:
    """Starting node: the given seed, else Hohmann phasing toward a moon, else the range centres.
    Components outside ``bounds`` keep the seed value (or 0); every value is clamped into range."""
    def clamp(name: str, x: float) -> float:
        lo, hi = (ut_min, ut_max) if name == "ut" else bounds.get(name, (x, x))
        return min(max(x, lo), hi)

    given = dict(seed or {})
    base = {"ut": given.get("ut", 0.5 * (ut_min + ut_max)),
            **{c: given.get(c, 0.5 * sum(bounds[c]) if c in bounds else 0.0) for c in _COMPONENTS}}
    if seed:
        return {k: clamp(k, v) for k, v in base.items()}, "given"
    if (enc is not None and enc.orbit is not None and enc.orbit.body == lv.body and "prograde" in bounds
            and ut_min < lv.patch_end):  # the phasing model only knows the current patch
        try:
            plan = orbits.plan_transfer_to_satellite(lv.mu, lv.state, _krpc_axes(_kepler_of(enc.orbit)), ut_min)
            if plan["ut"] <= ut_max:
                base.update(ut=plan["ut"], prograde=plan["prograde_dv"])
                return {k: clamp(k, v) for k, v in base.items()}, "Hohmann phasing"
        except ValueError:
            pass
    return {k: clamp(k, v) for k, v in base.items()}, "range centres"


class _NodeSearch:
    """Scores trial nodes with KSP's patched conics and runs a bounded Hooke-Jeeves pattern search
    over the free variables, normalized to [0, 1] across their ranges."""

    MISS = 1e6  # every encounter scores below this; misses score above it

    def __init__(self, lv: _Live, obj: dict, enc: Any, base: dict, free: list[tuple[str, float, float]],
                 dv_scale: float, max_evals: int):
        self.lv, self.obj, self.enc, self.base, self.free = lv, obj, enc, base, free
        self.dv_scale, self.max_evals = dv_scale, max_evals
        self.evals, self.stopped_by = 0, "converged"
        self._memo: dict[tuple, dict] = {}
        self.best: tuple[tuple[float, ...], float] | None = None  # lowest-cost point evaluated so far

    def values(self, x: tuple[float, ...]) -> dict:
        vals = dict(self.base)
        for (name, lo, hi), u in zip(self.free, x):
            vals[name] = lo + (hi - lo) * u
        return vals

    def cost(self, x: tuple[float, ...]) -> float:
        return self.evaluate(x)["cost"]

    def evaluate(self, x: tuple[float, ...]) -> dict:
        key = tuple(round(u, 12) for u in x)
        if key in self._memo:
            return self._memo[key]
        self.evals += 1
        v = self.values(x)
        node = self.lv.trial.set(v["ut"], v["prograde"], v["normal"], v["radial"])
        chain, o = [], node.orbit
        while o is not None and len(chain) < 6:
            chain.append(o)
            if not math.isfinite(o.time_to_soi_change):
                break
            o = o.next_orbit
        res: dict[str, Any] = {"dv": math.sqrt(sum(v[c] ** 2 for c in _COMPONENTS))}
        scored = chain[0]
        if self.enc is not None:
            scored = next((p for p in chain if p.body == self.enc), None)
            res["encounter"] = scored is not None
            if scored is None:
                res.update(self._miss(chain), met=False)
        if scored is not None:
            res.update(self._score(scored, res["dv"]))
        self._memo[key] = res
        if self.best is None or res["cost"] < self.best[1]:
            self.best = (tuple(x), res["cost"])
        return res

    def _miss(self, chain: list) -> dict:
        """Guide toward an encounter: KSP's closest approach in the target's parent SOI, or, before
        reaching that SOI, how far the apoapsis is from leaving the current one."""
        parent = self.enc.orbit.body if self.enc.orbit is not None else None  # None: the star itself
        around = next((p for p in chain if p.body == parent), None) if parent is not None else None
        if around is not None:
            miss = closest_approach(around, self.enc.orbit)
            return {"cost": self.MISS + miss / self.enc.sphere_of_influence, "closest_approach_m": miss}
        last = chain[-1]
        ap = last.apoapsis if last.eccentricity < 1 else math.inf
        shortfall = max(0.0, 1.0 - ap / last.body.sphere_of_influence)
        return {"cost": self.MISS * 2 + 1e3 * shortfall}

    def _score(self, p: Any, dv: float) -> dict:
        e = p.eccentricity
        pe, inc = p.periapsis_altitude, _DEG(p.inclination)
        ap = p.apoapsis_altitude if e < 1 else math.inf
        tol_m, tol_deg = self.obj.get("tolerance_m", 1.0), self.obj.get("tolerance_deg", 1.0)
        errors: dict[str, float] = {}
        if "target_periapsis_m" in self.obj:
            errors["periapsis"] = (pe - self.obj["target_periapsis_m"]) / tol_m
        if "target_apoapsis_m" in self.obj:
            errors["apoapsis"] = (ap - self.obj["target_apoapsis_m"]) / tol_m if math.isfinite(ap) else 1e5
        if "target_inclination_deg" in self.obj:
            errors["inclination"] = (inc - self.obj["target_inclination_deg"]) / tol_deg
        err = math.sqrt(sum(min(abs(x), 1e5) ** 2 for x in errors.values()))
        floor = max(0.0, (self.obj["periapsis_floor_m"] - pe) / tol_m) if "periapsis_floor_m" in self.obj else 0.0
        if self.obj["minimize"] == "error":
            cost = err + 100.0 * floor
        else:  # lexicographic: meet every target first, then spend as little as possible
            cost = 1000.0 * (max(0.0, err - 1.0) + floor) + dv / self.dv_scale
        return {"cost": min(cost, 0.9 * self.MISS), "met": err <= 1.0 and floor == 0.0, "errors": errors,
                "scored": {"body": p.body.name, "periapsis_alt_m": pe, "apoapsis_alt_m": ap if math.isfinite(ap) else None,
                           "inclination_deg": inc, "eccentricity": e}}

    def _budget_left(self) -> bool:
        if self.evals >= self.max_evals:
            self.stopped_by = "max_evals"
            return False
        return True

    def run(self) -> tuple[tuple[float, ...], dict]:
        x = tuple((self.base[name] - lo) / (hi - lo) for name, lo, hi in self.free)
        fx = self.cost(x)
        if not self.free:
            self.stopped_by = "nothing free to vary"
            return self._final(x)
        if fx >= self.MISS:  # the seed misses: sample the box to find a way in
            rng = random.Random(0)
            for _ in range(max(1, self.max_evals // 3)):
                if not self._budget_left():
                    break
                y = tuple(rng.random() for _ in self.free)
                fy = self.cost(y)
                if fy < fx:
                    x, fx = y, fy
        step = 0.05
        while step > 1e-6 and self._budget_left():
            y, fy = self._explore(x, fx, step)
            if fy < fx:
                while self._budget_left():  # pattern move: keep going the way that worked
                    z = tuple(min(1.0, max(0.0, 2 * b - a)) for a, b in zip(x, y))
                    x, fx = y, fy
                    z, fz = self._explore(z, self.cost(z), step)
                    if fz >= fx:
                        break
                    y, fy = z, fz
            else:
                step *= 0.5
        # The pattern loop can stop on the budget right after an improvement it has not adopted yet:
        # report the best point actually evaluated, never a worse one.
        return self._final(self.best[0] if self.best is not None else x)

    def _explore(self, x: tuple[float, ...], fx: float, step: float) -> tuple[tuple[float, ...], float]:
        x = list(x)
        for i in range(len(x)):
            for sgn in (1.0, -1.0):
                if not self._budget_left():
                    return tuple(x), fx
                y = list(x)
                y[i] = min(1.0, max(0.0, y[i] + sgn * step))
                if y[i] == x[i]:
                    continue
                fy = self.cost(tuple(y))
                if fy < fx:
                    x, fx = y, fy
                    break
        return tuple(x), fx

    def _final(self, x: tuple[float, ...]) -> tuple[tuple[float, ...], dict]:
        v = self.values(x)
        node = self.lv.trial.set(v["ut"], v["prograde"], v["normal"], v["radial"])
        return x, {**self.evaluate(x), "patches": _patches(node.orbit, self.lv.now)}
