"""Powered descent to touchdown: the astronaut's landing reflex. The AI sets every parameter.

Braking phase: every tick a suicide-burn predictor integrates a surface-retrograde burn at the
usable acceleration (1 - reserve) * a_max under gravity (minus the centrifugal relief v^2/r of the
horizontal speed) until the speed is down to the terminal speed, and reports the height that burn
would lose. Coast engine-off while the predicted stop is above `terminal_alt_m` over the *terrain
floor*; then brake surface-retrograde with the lowest throttle whose predicted stop still holds that
gate (bisection), so the burn tracks a stop at the gate with the reserve kept for errors. When even
a full-thrust retrograde burn cannot hold the gate (late or steep hand-off, low thrust), or when the
gate is reached with more horizontal speed than the terminal law can cancel, the brake flies
height-first: the vertical thrust component tracks a stoppable sink toward a hold height and the
rest of the thrust kills horizontal speed. The terrain floor is the highest ground under the path
ahead, sampled every game second along the great circle of the horizontal velocity out past the
predicted stopping point; peaks already seen are remembered until the lander has passed them.
Terminal phase (below terminal_alt_m over that floor, horizontal speed small): hold a sink rate
proportional to the height above the ground below (never faster than a terminal speed the engine can
stop, never slower than the touchdown speed), tilting up to `max_tilt_deg` against horizontal drift
without giving up the vertical thrust it needs. A few metres up, while the drift is still above
`drift_max`, it holds height above the ground (hover) until the drift is cancelled, then sets down
upright: a lander that touches down sliding sideways on a slope lands on one leg and can tip over.
Heights are measured from the vessel's lowest point in its current attitude (re-measured every
second, so it is right once the lander is upright and its legs are out), not its centre of mass.
Braking thrust is gated on pointing: until the vessel's forward axis first comes within
ALIGN_FULL_DEG of the braking direction, the brake fades to nothing by PRE_ALIGN_ZERO_DEG (a lander
handed over in its deorbit attitude would otherwise burn prograde); the terminal phase is never
gated. After contact the engine is off, the laws run `settle_s` more game seconds, and the attitude
is handed from the autopilot to SAS. All cadences and timers run on game time (metric `ut`).
"""

from __future__ import annotations

import math
import time

from astra.errors import AstraError
from astra.ksp import autopilot_disengage, autopilot_engage
from astra.reflex import vec
from astra.reflex.context import Ctx
from astra.reflex.laws import AttitudeLaw, ThrottleLaw
from astra.telemetry import vessel_box

LOOKAHEAD_SAMPLES = 16
REFINE_STEP_M = 20.0  # a stretch of ground track whose ends differ by this much gets bisected
REFINE_ROUNDS = 2  # bisection depth below the mandatory midpoints (up to 4 more per coarse gap)
REFINE_MAX_EXTRA = 32  # cap on extra samples per sweep: LOOKAHEAD_SAMPLES midpoints + 16 bisections
PEAK_MEMORY = 64  # remembered terrain peaks ahead (the floor forgets a peak once it is passed)
PREDICT_DT_S = 0.25
PREDICT_MAX_S = 3600.0  # safety cap; hopeless integrations end on the height budget instead
PREDICT_COARSE_AFTER_S = 180.0  # after this much burn time the predictor steps 1 s at a time
ALIGN_FULL_DEG = 10.0  # until the vessel first points this close to the braking command, the brake...
PRE_ALIGN_ZERO_DEG = 45.0  # ...fades from full at ALIGN_FULL_DEG to none at this pointing error
WRONG_WAY_DEG = (90.0, 135.0)  # once aligned, only thrust aimed against the command fades (full, none)
ZEV_T_TERMINAL_S = 3.0  # time-to-go of the terminal lateral position loop (a PD controller in disguise)
DIVERT_REWORK_FRAC = 0.7  # a brake-phase ZEM/ZEV demand above this fraction of the budget reworks the brake
HOVER_MAX_S = 4.0  # a hover that cannot kill the drift in this long sets down anyway (it never will
DEBUG_DT_S = 0.25  # per-tick debug sampling: 600 rows then cover 150 s, not the first 12 s
COAST_MARGIN_FRAC = 0.9  # with this much of the height budget still unexploited no burn is needed yet
COAST_HYSTERESIS = 0.8  # leave the air hold well before dropping back to an engine-off coast
AIR_CONTROL_Q_PA = 250.0  # coasting is engine-off only below this dynamic pressure: above it the
# thrust vector is what holds a tail-first fall steady (the reaction wheel alone loses to the airflow)
STALL_MAX_S = 240.0  # stall abort ceiling when the time to impact is not the binding constraint
STALL_MIN_S = 20.0  # stall budget floor far from the ground (only binds when half the fall exceeds it)
SAS_Q_LIMIT_PA = 20000.0  # above this dynamic pressure SAS cannot out-turn the airflow: do not pretend


def _f(x) -> bool:
    return isinstance(x, (int, float)) and not math.isnan(x) and not math.isinf(x)


def stop_prediction(speed: float, vs: float, hs: float, g: float, accel: float, v_end: float,
                    radius_m: float = math.inf, max_drop: float = math.inf) -> tuple[float, float, float]:
    """Integrate a surface-retrograde burn at constant `accel` (m/s²) from the current velocity
    (vertical `vs`, up positive; horizontal `hs`) under gravity `g` less the centrifugal relief of the
    horizontal speed (hs²/radius), until the speed is down to `v_end`.

    Returns (height lost m, ground distance m, time s); the height is inf if the burn loses more than
    `max_drop` or cannot bring the speed down within PREDICT_MAX_S (thrust too weak against gravity)."""
    vx, vz = max(0.0, hs), vs
    if math.hypot(vx, vz) <= v_end:
        return 0.0, 0.0, 0.0
    if accel <= 0:
        return math.inf, 0.0, 0.0
    x = z = t = 0.0
    while t < PREDICT_MAX_S:
        v = math.hypot(vx, vz)
        if v <= v_end:
            return -z, x, t
        if -z > max_drop:
            return math.inf, x, t
        dt = PREDICT_DT_S if t < PREDICT_COARSE_AFTER_S else 1.0
        dt = min(dt, 0.5 * v / accel)  # keep the explicit step stable near the end speed
        k = accel / v
        vx = max(0.0, vx - k * vx * dt)
        vz += (-k * vz - g + vx * vx / radius_m) * dt
        x += vx * dt
        z += vz * dt
        t += dt
    return math.inf, x, t


def _track_point(pos: vec.Vec, horiz: vec.Vec, distance_m: float, ground_r: float, r: float,
                 h: float) -> tuple[float, float]:
    """(lat, lon) in degrees `distance_m` along the great circle from `pos` toward `horiz`.

    `r` is |pos|, `h` is |horiz| and `ground_r` the radius the ground distance is measured on; they
    are passed in so a sweep does not re-normalise the same vectors for every sample."""
    theta = distance_m / ground_r if h > 1e-6 else 0.0
    q = vec.add(vec.scale(pos, math.cos(theta)), vec.scale(horiz, r * math.sin(theta) / max(h, 1e-9)))
    rq = vec.norm(q)
    return (math.degrees(math.asin(max(-1.0, min(1.0, q[1] / rq)))), math.degrees(math.atan2(q[2], q[0])))


def ground_track_points(pos: vec.Vec, horiz: vec.Vec, distance_m: float, n: int,
                        radius_m: float | None = None) -> list[tuple[float, float]]:
    """(lat, lon) in degrees of n+1 points from `pos` along the great circle toward the horizontal
    velocity `horiz`, out to `distance_m` over the ground (measured on a sphere of `radius_m`, the
    body radius; default |pos|). Body-fixed kRPC frame: x toward lat 0 / lon 0, y toward the north
    pole, z toward lat 0 / lon 90 E."""
    r = vec.norm(pos)
    ground_r = radius_m if radius_m and math.isfinite(radius_m) else r
    h = vec.norm(horiz)
    return [_track_point(pos, horiz, distance_m * i / n, ground_r, r, h) for i in range(n + 1)]


def sample_ground_track(surface_height, pos: vec.Vec, horiz: vec.Vec, distance_m: float, n: int,
                        radius_m: float | None) -> list[tuple[float, float, float, float]]:
    """(distance m along the track, lat, lon, height m) for the ground under the path ahead.

    Evenly spaced samples alone miss a ridge narrower than the gap between them, and the gap grows
    with the stopping distance: 20 m at 30 m/s but ~740 m at 300 m/s, which is exactly where a
    missed ridge turns into an impact. Height *differences* cannot be the only trigger: a ridge thin
    enough to hide between two samples produces no difference at all, so the midpoints are taken
    unconditionally, which halves the gap and lets the ridge show up at all. Only then does the
    sweep bisect further, and only into the stretches that moved or that already sit on high ground
    (REFINE_STEP_M against the lowest ground the sweep has seen): a symmetric peak between two
    samples leaves both ends equally raised and no difference at all.

    The cost is bounded by REFINE_MAX_EXTRA samples, because each one is a kRPC call made once a
    second, and what this still cannot see (a ridge narrower than half the gap, in the worst place)
    is why the terminal phase flies the last metres on its own altitude reading."""
    r = vec.norm(pos)
    ground_r = radius_m if radius_m and math.isfinite(radius_m) else r
    h = vec.norm(horiz)
    out: list[tuple[float, float, float, float]] = []
    coarse: list[tuple[float, float]] = []
    for i in range(n + 1):
        d = distance_m * i / n
        lat, lon = _track_point(pos, horiz, d, ground_r, r, h)
        z = surface_height(lat, lon)
        out.append((d, lat, lon, z))
        coarse.append((d, z))

    def sample_at(d: float) -> float:
        lat, lon = _track_point(pos, horiz, d, ground_r, r, h)
        z = surface_height(lat, lon)
        out.append((d, lat, lon, z))
        return z

    budget = REFINE_MAX_EXTRA
    # 1. the midpoints, always: this is what gives a hidden ridge any signal at all
    spans: list[tuple[float, float, float, float]] = []
    for i in range(n):
        (d0, z0), (d1, z1) = coarse[i], coarse[i + 1]
        dm = 0.5 * (d0 + d1)
        zm = sample_at(dm)
        budget -= 1
        spans.append((d0, z0, dm, zm))
        spans.append((dm, zm, d1, z1))

    # 2. then bisect the half-gaps that moved, or that sit on already-high ground: a symmetric peak
    # between two samples leaves both ends equally raised and no difference at all, so the spread alone
    # would never find it. The height reference is the lowest ground the sweep has seen.
    def refine(d0: float, z0: float, d1: float, z1: float, depth: int) -> None:
        nonlocal budget
        if depth <= 0 or budget <= 0:
            return
        low = min(z for _, _, _, z in out)
        if abs(z1 - z0) < REFINE_STEP_M and min(z0, z1) - low < REFINE_STEP_M:
            return
        dm = 0.5 * (d0 + d1)
        zm = sample_at(dm)
        budget -= 1
        refine(d0, z0, dm, zm, depth - 1)
        refine(dm, zm, d1, z1, depth - 1)

    for span in spans:
        refine(*span, REFINE_ROUNDS - 1)
    out.sort(key=lambda s: s[0])
    return out


def zem_zev_accel(r: vec.Vec, v: vec.Vec, r_d: vec.Vec, g: vec.Vec, T: float) -> vec.Vec:
    """Thrust acceleration (m/s²) of the minimum-energy powered-descent feedback (ZEM/ZEV, the
    E-guidance family) toward the target point `r_d` under constant gravity `g` (a vector). With the
    plant r̈ = a_thrust + g, the linear-in-time thrust profile u(t) = u0 + u1·t that ends at rest on
    the target starts at u0 = 6·ZEM/T² − 2·ZEV/T, with ZEM = r_d − (r + v·T + ½gT²) and ZEV =
    −(v + g·T); in closed form u0 = 6(r_d − r)/T² − 4v/T − g, so as T grows the command decays toward
    −g (hover) and |u0| decreases in T, which is what lets a time-to-go be bisected. Coriolis and
    centrifugal terms of the rotating frame are ignored: over a landing-length divert they are small
    fractions of g on Kerbin and are absorbed by the reserve."""
    zem = vec.sub(vec.sub(vec.sub(r_d, r), vec.scale(v, T)), vec.scale(g, 0.5 * T * T))
    zev = vec.scale(vec.add(v, vec.scale(g, T)), -1.0)
    return vec.sub(vec.scale(zem, 6.0 / (T * T)), vec.scale(zev, 2.0 / T))


def solve_tgo(r: vec.Vec, v: vec.Vec, r_d: vec.Vec, g: vec.Vec, a_lim: float, t_lo: float = 2.0,
              t_hi: float | None = None) -> tuple[float, bool]:
    """Smallest time-to-go whose ZEM/ZEV command stays within the thrust budget `a_lim` (m/s²), by
    bisection on |u0(T)| (decreasing in T, tending to |g|). Returns (T, feasible): feasible False means
    even the horizon bound still exceeds the budget, so the caller clamps the command instead of
    pretending the target is reachable in one manoeuvre."""
    if t_hi is None:
        d = vec.norm(vec.sub(r_d, r))
        t_hi = max(60.0, 4.0 * math.sqrt(max(d, 1.0) / max(a_lim - vec.norm(g), 0.05)))

    def mag(T: float) -> float:
        return vec.norm(zem_zev_accel(r, v, r_d, g, T))

    if mag(t_lo) <= a_lim:
        return t_lo, True
    if mag(t_hi) > a_lim:
        return t_hi, False
    lo, hi = t_lo, t_hi
    for _ in range(25):
        mid = 0.5 * (lo + hi)
        if mag(mid) <= a_lim:
            hi = mid
        else:
            lo = mid
    return hi, True


def great_circle_m(lat1: float, lon1: float, lat2: float, lon2: float, radius_m: float) -> float:
    """Surface distance (m) between two (lat, lon) points on a sphere of `radius_m`."""
    la1, la2, dlon = math.radians(lat1), math.radians(lat2), math.radians(lon2 - lon1)
    a = (math.sin(0.5 * (la2 - la1)) ** 2
         + math.cos(la1) * math.cos(la2) * math.sin(0.5 * dlon) ** 2)
    return 2.0 * radius_m * math.asin(min(1.0, math.sqrt(a)))


def _unit_of(lat: float, lon: float) -> vec.Vec:
    la, lo = math.radians(lat), math.radians(lon)
    return (math.cos(la) * math.cos(lo), math.sin(la), math.cos(la) * math.sin(lo))


class DescentGuidance:
    """Shared state for the descent throttle and attitude laws."""

    def __init__(self, touchdown_mps: float, reserve: float, terminal_alt_m: float, terminal_rate: float,
                 max_tilt_deg: float, tilt_gain_deg_per_mps: float, sink_gain: float, legs_alt_m: float | None,
                 drift_max_mps: float, chutes: bool = False,
                 target: tuple[float, float] | None = None, max_divert_m: float = 5000.0):
        if touchdown_mps <= 0 or terminal_alt_m <= 0 or drift_max_mps <= 0:
            raise AstraError("touchdown_mps, terminal_alt_m and touchdown_drift_mps must be positive")
        if not 0 <= reserve < 0.9:
            raise AstraError("throttle_reserve must be in [0, 0.9)")
        if max_tilt_deg <= 0 or tilt_gain_deg_per_mps <= 0:
            raise AstraError("max_tilt_deg and tilt_gain_deg_per_mps must be positive",
                             "without tilt the terminal phase can never cancel drift and would hover until "
                             "the tank is empty")
        self.vt, self.reserve, self.h_term = touchdown_mps, reserve, terminal_alt_m
        self.chutes = chutes  # parachute-assisted: when the engines cannot make the landing, deploy them
        self.chute_assisted = False  # set when a refusal was turned into a chute deployment
        self.chute_note: str | None = None
        self.rate, self.max_tilt, self.k_tilt = terminal_rate, max_tilt_deg, tilt_gain_deg_per_mps
        self.k_sink, self.legs_alt = sink_gain, legs_alt_m
        self.drift_max = drift_max_mps
        # hold height here until the drift is cancelled; at least the distance the sink loop needs to
        # arrest a touchdown-speed sink (vt / sink_gain) plus 2 m
        self.hover_h = max(3.0, 2.0 * touchdown_mps, touchdown_mps / sink_gain + 2.0)
        self.hold_h = max(self.hover_h + 2.0, 0.25 * terminal_alt_m)  # height-first brake levels off here
        self.flare_h = 1.5  # below this, stand up straight for contact
        self.hovered_s = 0.0
        self.brake_held_s = 0.0  # game seconds the brake was held back (weighted by how much) while turning
        self._hover_at: float | None = None
        self.bottom = 0.0
        self._bottom_at = float("-inf")
        self.floor: float | None = None  # highest terrain ahead, m above the datum
        self.floor_ahead_m = 0.0
        self.brake_ready = True  # the throttle law knows the pointing: False until the vessel first
        # points close to the braking command (a brake handed over misaligned cannot be applied on a
        # dime, so the coast must not rely on a stop the gated throttle cannot yet fly)
        self.brake_used = False  # the burn is due and under way: after it the brake is sticky
        self.brake_thrust_flowed = False  # diagnostics: a gated-open brake actually pushed (fly report)
        # and never returns to the coast (a return at the stop-prediction boundary would chatter)
        self._peaks: list[tuple[vec.Vec, float]] = []  # remembered peaks ahead: (unit vector, height)
        self.stop_ahead_m = 0.0  # predicted ground distance of the braking burn
        self.radius_m = math.inf  # body radius (centrifugal relief in the predictor)
        self._floor_at = float("-inf")
        self.stage_dv_note: str | None = None  # thin-fuel warning from the hand-off pre-check
        self.phase = "coast"
        self.height_first = False  # braking height-first (the retrograde burn cannot hold the gate)
        self.legs_done = legs_alt_m is None
        self.touchdown: dict | None = None
        self.touchdown_at: float | None = None  # game time of contact; the lander settles after it
        self.settle_s = 4.0
        self.v_term_max = max(touchdown_mps, terminal_rate * terminal_alt_m)
        self.v_term = self.v_term_max
        self._terr: tuple[float, float] | None = None  # (terrain height below, game time)
        self.terr_rate = 0.0  # rate the ground below rises under the lander, m/s
        self._fuel_watch_at = float("-inf")  # last game time the fuel watch ran (rate-limited)
        self.watch_n = 0  # diagnostic: how many times the watch evaluated
        self.watch_dbg: dict | None = None  # diagnostic: last watch evaluation snapshot
        # Targeted landing (2026-12): with a target (lat, lon), the height-first brake and the
        # terminal phase steer their horizontal thrust by a ZEM/ZEV command toward the target point
        # instead of only killing the drift; the vertical laws are untouched. max_divert_m bounds
        # what the pre-check accepts.
        if target is not None and max_divert_m <= 0:
            raise AstraError("max_divert_m must be positive when a target is given")
        self.target = target
        self.max_divert = max_divert_m
        self.target_note: str | None = None
        self._target_pos: vec.Vec | None = None
        self.target_tgo: float | None = None  # diagnostic: last time-to-go of the divert loop
        self.tgo_s = 0.0  # the horizon the divert is planned over (0: fall back to a bisected stop)
        self.last_tilt = 0.0  # diagnostic: deg of the last commanded thrust tilt (terminal law)
        self.last_hn = 0.0  # diagnostic: |horizontal command| (m/s²) of the last terminal tick
        self.dbg_dh = 0.0  # diagnostic: |horizontal distance to the target| (m)
        self.dbg_vh = 0.0  # diagnostic: |horizontal velocity| in the body-fixed frame (m/s)
        self.dbg_cos = 0.0  # diagnostic: cos between the horizontal command and the target bearing
        # Minimum-throttle engines (2026-12): an engine with minThrust > 0 produces
        # minThrust + throttle·(maxThrust−minThrust) when lit, so throttle 0.5 no longer means half
        # thrust. a_min is the minimum-thrust acceleration at the current mass; 0 = fully throttleable.
        self.a_min = 0.0
        self.min_thrust_note: str | None = None
        # Hand-over honesty (2026-12, real flight 20261206): a descent ordered while the vessel is
        # still climbing skips both the kinematic floor and the stage-Δv pre-check, so the caller is
        # told nothing was verified. Informational only: refusing would be worse than trying.
        self.handover_note: str | None = None
        # The fuel watch's read-only verdict when chutes=False: what it would have deployed on.
        self.fuel_note: str | None = None

    def _a_min_of(self, m: dict, a_max: float) -> float:
        mt, mass = m.get("min_thrust"), m.get("mass")
        if _f(mt) and _f(mass) and mass > 0 and a_max > 0:
            return min(mt / mass, a_max)
        return 0.0

    def throttle_for(self, accel: float, a_max: float) -> float:
        """Throttle that best delivers `accel` m/s² of thrust acceleration, honouring the engine's
        minimum thrust: below a_min the engine simply runs at its floor (a throttle of 0 would cut it
        off entirely), above it the requested acceleration is mapped through the real
        minThrust + throttle·(maxThrust−minThrust) line instead of assuming thrust = throttle·max."""
        if a_max <= 0 or accel <= 0:
            return 0.0
        a_min = self.a_min
        if a_min >= a_max:
            return 1.0  # cannot modulate (e.g. a solid booster): lit means full
        if accel <= a_min:
            return a_min / a_max
        return max(0.0, min(1.0, (accel - a_min) / (a_max - a_min)))

    def _target_position(self, ctx) -> vec.Vec | None:
        """The target point in the body-fixed frame: unit(lat, lon) at the ground there. None when
        there is no target, the body radius is unknown, or the terrain reading fails."""
        if self.target is None or not math.isfinite(self.radius_m):
            return None
        if self._target_pos is None:
            lat, lon = self.target
            try:
                ground = ctx.body.surface_height(lat, lon)
            except Exception:  # noqa: BLE001 — no terrain reading: aim at the datum
                ground = 0.0
            self._target_pos = vec.scale(_unit_of(lat, lon), self.radius_m + ground)
        return self._target_pos

    def _target_distance(self, m: dict) -> float:
        """Great-circle distance (m) from the vessel to the target (needs latitude/longitude in m)."""
        if self.target is None:
            return math.inf
        return great_circle_m(m["latitude"], m["longitude"], self.target[0], self.target[1],
                              self.radius_m if math.isfinite(self.radius_m) else 0.0)

    @staticmethod
    def _horiz_of(a: vec.Vec, up: vec.Vec) -> vec.Vec:
        return vec.sub(a, vec.scale(up, vec.dot(a, up)))

    def _target_horizontal(self, ctx, g: float, a_max: float) -> vec.Vec | None:
        """Horizontal ZEM/ZEV command (a body-fixed vector) toward the target. None when there is no
        target or nothing horizontal is asked for. Terrain along the divert is not checked here: an
        arc extrapolated with a constant u0 was tried and false-fired in every regime (far out the
        ZEM/ZEV profile lofts while the sink laws descend; near the ground the arc keeps sinking
        where the hover arrests), disabling diverts that closed-loop flights flew safely. Terrain
        protection stays where it already works: the brake's floor sampling follows the steered
        velocity track, and the vertical laws always keep priority over the horizontal command."""
        r_d = self._target_position(ctx)
        if r_d is None:
            return None
        pos = ctx.stream("pos_brf", ctx.vessel.position, ctx.brf)
        vel = ctx.stream("vel_brf", ctx.vessel.velocity, ctx.brf)
        up = vec.unit(pos)
        g_vec = vec.scale(up, -g)
        a_use = (1.0 - self.reserve) * a_max
        if self.tgo_s > 0.0:
            # The horizon comes from the distance the divert still has to cover (`step` recomputes it every
            # tick), not from the vertical stop: a horizon read off the brake shortens when the brake
            # softens, which weakens the demand, which softens the brake again. A |u0| bisection instead
            # picks the free-fall branch and asks a kilometre inside 2-3 s (2026-12-06 hop test: a 1 km
            # target handed over 1150 m up landed 709 m short).
            T = self.tgo_s
            feasible = True
        else:
            T, feasible = solve_tgo(pos, vel, r_d, g_vec, a_use)
        self.target_tgo = round(T, 1)
        u0 = zem_zev_accel(pos, vel, r_d, g_vec, T)
        if not feasible and self.target_note is None:
            self.target_note = (f"the target needs more thrust than {(1.0 - self.reserve) * a_max:.1f} m/s² "
                                "allows; diverting as far as the budget reaches")
        h = self._horiz_of(u0, up)
        # diagnostic: how far the target still is, how fast the vessel is sliding, and whether the
        # command still points at the target (a negative cosine means the loop is running away)
        dh = self._horiz_of(vec.sub(r_d, pos), up)
        self.dbg_dh = vec.norm(dh)
        self.dbg_vh = vec.norm(self._horiz_of(vel, up))
        self.dbg_cos = (vec.dot(vec.unit(h), vec.unit(dh))
                        if vec.norm(h) > 1e-6 and vec.norm(dh) > 1e-6 else 0.0)
        return h if vec.norm(h) > 1e-6 else None

    def _tilt_toward_target(self, ctx, base: vec.Vec, a_base: float, drift: float, h: float,
                            g: float, a_max: float) -> vec.Vec | None:
        """`base` (a thrust direction) tilted toward the ZEM/ZEV command, by no more than the leftover
        authority allows (None: leave the burn alone).

        The brake used to return no direction at all, so the divert only happened in the terminal
        phase, and from the terminal gate down a 1 km target closes 290 m and no more (2026-12-06
        hop test: handed over 1119 m up 1000 m off, landed 710 m short). The tilt is a *deviation
        from the burn already commanded*, not a replacement for it: the 565 m/s sideways kill of a
        Mun approach must survive, and a target sitting on the natural touchdown point must cost
        nothing. A drift the remaining height cannot kill is not built at all — then the command
        only decelerates, still within that budget.
        """
        if self.target is None or a_base <= 1e-6:
            return None
        h_cmd = self._target_horizontal(ctx, g, a_max)
        if h_cmd is None:
            return None
        _, horiz = self._frame(ctx)
        a_use = (1.0 - self.reserve) * a_max
        cap = min(math.tan(math.radians(self.max_tilt)) * a_base,
                  math.sqrt(max(0.0, a_use * a_use - a_base * a_base)))
        if cap <= 1e-9:
            return None
        room = max(h - self.hover_h, 0.0)
        if drift > 1e-6 and drift * drift > 2.0 * cap * room and vec.norm(horiz) > 1e-6:
            h_used = vec.scale(vec.unit(horiz), -cap)
        else:
            h_used = vec.scale(vec.unit(h_cmd), min(vec.norm(h_cmd), cap))
        if vec.norm(h_used) <= 1e-9:
            return None
        return vec.unit(vec.add(vec.scale(base, a_base), h_used))

    def _brake_steer(self, ctx, thr: float, vs: float, hs: float, h: float, g: float,
                     a_max: float) -> tuple[float, vec.Vec | None]:
        """The brake's (throttle, thrust direction): the gate-holding (or air-holding) throttle and,
        with a target, its direction tilted toward the ZEM/ZEV command — the thrust axis stays the
        anti-velocity one, only deviated by what the vertical duty does not need."""
        if self.target is None or ctx is None:
            return thr, None
        up_now, horiz_now = self._frame(ctx)
        a_use = (1.0 - self.reserve) * a_max
        h_cmd = self._target_horizontal(ctx, g, a_max)
        if h_cmd is None:
            return thr, None
        # Funding: an engine-off coast, or a throttle sized only to hold the sink, leaves tan(max_tilt) of
        # *its own* acceleration for the divert. When the demand needs more sideways acceleration than
        # that, raise the vertical command until the tilted vector delivers it — a harder brake stops
        # sooner and higher, which holds the gate and buys the divert time. The coast has to be funded
        # too: returning no steer at all while the throttle is zero stopped the divert dead in its tracks
        # (2026-12-06 hop test and simulator: 1 km goal, lateral speed stalled at a few m/s).
        a_base = self.accel_of(max(thr, 0.0), a_max)
        a_lat = min(vec.norm(h_cmd), a_use * math.sin(math.radians(self.max_tilt)))
        # Raise the throttle until the vector that carries both duties at once (vertical a_base, lateral
        # a_lat) fits the budget. Not up to the lateral demand's *own* requirement (a_lat / tan(max_tilt)):
        # that lands on a_use itself, and at full vertical authority there is no tilt left for the divert
        # at all — the two duties then cancel each other (2026-12-06 simulator: full throttle, zero tilt).
        mag = min(0.999 * a_use, math.hypot(a_base, a_lat))
        if mag > a_base:
            thr = max(thr, self.throttle_for(mag, a_max))
            a_base = self.accel_of(thr, a_max)
        if thr <= 0.0:
            return thr, None
        base = vec.unit(vec.scale(vec.add(vec.scale(up_now, vs), horiz_now), -1.0))  # the plain burn
        steer = self._tilt_toward_target(ctx, base, a_base, hs, h, g, a_max)
        if steer is None:
            return thr, None
        cos_t = max(math.cos(math.radians(atan_tilt(steer, base))), 0.2)
        return max(thr, self.throttle_for(
            min((1.0 - self.reserve) * a_max, a_base / cos_t), a_max)), steer

    def _divert_needs_height_first(self, ctx, m: dict, g: float, a_max: float, gate: float, h: float,
                                   speed: float, hs: float, vs: float, radius: float,
                                   budget: float) -> bool:
        """Whether the target is out of reach of the brake's own lateral budget.

        Retrograde braking can only stop long, never short, and the gate-holding throttle leaves just
        tan(max_tilt) of *its own* acceleration for the divert — a few hundred metres, not a kilometre.
        Compare the distance left with what that budget covers in the time the brake still has, and
        hand a farther descent to the height-first brake, which thrusts at full authority and tilts
        whatever it is not using to brake (2026-12-06 hop test: a 1 km target handed over 1150 m up
        landed 709 m short with the plain brake, and the divert never fired in air because the
        air-holding branch returned before the steer).
        """
        thr = self._brake_throttle(gate, speed, vs, hs, g, a_max, radius)
        if thr is None:
            return False
        h_cmd = self._target_horizontal(ctx, g, a_max)
        if h_cmd is None:
            return False
        a_base = self.accel_of(thr, a_max)
        coverable = (math.tan(math.radians(self.max_tilt)) * a_base
                     * min(stop_prediction(speed, vs, hs, g, a_base, self.v_term, radius,
                                           budget + 1.0)[2], PREDICT_MAX_S) ** 2 / 4.0)
        _, horiz_b = self._frame(ctx)
        behind = vec.dot(h_cmd, horiz_b) < 0.0
        return (behind and vec.norm(h_cmd) > DIVERT_REWORK_FRAC * (1.0 - self.reserve) * a_max) \
            or self._target_distance(m) > coverable

    def _check_target(self, ctx, m: dict, a_max: float, g_s: float) -> None:
        """Pre-check a targeted descent: the target must be within max_divert_m, and the current
        stage's Δv must plausibly cover the brake plus the divert (accelerate half the way, decelerate
        the other half, and pay gravity while doing it)."""
        dist = self._target_distance(m)
        a_net = (1.0 - self.reserve) * a_max - g_s
        if dist > self.max_divert:
            raise AstraError(
                f"the target is {dist:.0f} m away, beyond max_divert_m ({self.max_divert:.0f} m)",
                self._divert_hint(m, a_net, g_s))
        if a_net <= 0.1 or m["vertical_speed"] >= 0:
            return
        T_div = 2.0 * math.sqrt(dist / a_net)  # accelerate half the way, decelerate the other half
        dv_div = a_net * T_div + g_s * T_div
        stage_dv = m.get("stage_dv")
        if not (_f(stage_dv) and stage_dv > 0):
            return
        speed = math.hypot(m["vertical_speed"], m.get("horizontal_speed") or 0.0)
        needed = speed + g_s * speed / a_net + dv_div
        if stage_dv < needed:
            why = (f"the current stage's remaining Δv ({stage_dv:.0f} m/s) cannot cover the brake plus "
                   f"the {dist:.0f} m divert (~{needed:.0f} m/s)")
            if not self._can_assist_with_chutes(ctx, why, m):
                raise AstraError(why, "deorbit closer to the target, stage to a fuller tank, or use "
                                      "fly_descent with chutes=True")

    def _divert_hint(self, m: dict, a_net: float, g_s: float) -> str:
        """The hint for an out-of-range target, with how far this stage can actually divert.

        Same model as the Δv check below: accelerate half the way, decelerate the other half, pay gravity
        throughout — √d = Δv·√a_net / (2(a_net + g)), so the reach is Δv²·a_net / (4(a_net + g)²). When the
        stage's Δv is unreadable the hint stays generic rather than guessing.
        """
        base = ("pick a closer target, or raise max_divert_m if the stage can genuinely divert that far")
        stage_dv = m.get("stage_dv")
        speed = math.hypot(m["vertical_speed"], m.get("horizontal_speed") or 0.0)
        if not (_f(stage_dv) and stage_dv > 0) or a_net <= 0.1 or m["vertical_speed"] >= 0:
            return base
        brake = speed + g_s * speed / a_net  # stopping the current descent comes before steering
        left = stage_dv - brake
        if left <= 0.0:
            return (f"this stage cannot even stop its {speed:.0f} m/s descent (~{brake:.0f} m/s needed of "
                    f"{stage_dv:.0f} m/s); deorbit slower or stage to a fuller tank before aiming at a point")
        reach = left * left * a_net / (4.0 * (a_net + g_s) ** 2)
        return (f"this stage can divert about {reach:.0f} m (~{left:.0f} m/s left after the brake); pick a "
                "target within that, or raise max_divert_m only if the Δv is really there")

    @staticmethod
    def _now(m: dict) -> float:
        ut = m.get("ut")
        return ut if _f(ut) else time.monotonic()

    def _measure_bottom(self, ctx: Ctx, now: float) -> None:
        """Lowest point below the CoM along local up, in the current attitude (surface frame x is up)."""
        if now - self._bottom_at < 1.0:
            return
        self._bottom_at = now
        try:
            box = vessel_box(ctx.vessel, ctx.srf)
        except Exception:  # noqa: BLE001 — keep the last measurement
            box = None
        if box is not None:
            self.bottom = min(0.0, box[0][0])

    def _measure_floor(self, ctx: Ctx, a_use: float, now: float) -> None:
        """Highest terrain under the path ahead, out past the predicted stopping point, together with
        every peak seen earlier that the lander has not passed yet."""
        if ctx is None or now - self._floor_at < 1.0:
            return
        self._floor_at = now
        try:
            pos = ctx.stream("pos_brf", ctx.vessel.position, ctx.brf)
            vel = ctx.stream("vel_brf", ctx.vessel.velocity, ctx.brf)
            up = vec.unit(pos)
            horiz = vec.sub(vel, vec.scale(up, vec.dot(vel, up)))
            hs = vec.norm(horiz)
            ahead = 200.0 + 1.3 * max(self.stop_ahead_m, hs * hs / (2.0 * max(a_use, 0.1)))
            points = sample_ground_track(ctx.body.surface_height, pos, horiz, ahead,
                                         LOOKAHEAD_SAMPLES, self.radius_m)
            i = max(range(len(points)), key=lambda j: points[j][3])
            self._peaks.append((_unit_of(points[i][1], points[i][2]), points[i][3]))
            if hs > 1e-3:
                hhat = vec.scale(horiz, 1.0 / hs)
                r = vec.norm(pos)
                # forget a peak once passed, or once it lies far beyond any stop the lander can still make
                self._peaks = [(u, z) for u, z in self._peaks if -20.0 <= vec.dot(u, hhat) * r <= 2.0 * ahead]
            self._peaks = self._peaks[-PEAK_MEMORY:]
            self.floor = max(max(p[3] for p in points), max(z for _, z in self._peaks))
            self.floor_ahead_m = ahead
        except Exception:  # noqa: BLE001 — keep the last floor
            pass

    def _surface_g(self, m: dict) -> float:
        g = m["local_g"]
        if math.isfinite(self.radius_m) and _f(m.get("altitude")):
            g *= ((self.radius_m + m["altitude"]) / self.radius_m) ** 2
        return g

    def _cap_v_term(self, m: dict, a_max: float) -> None:
        """Terminal speed the sink profile can actually fly: following vs = -rate*h from v_term needs
        rate*v_term of net deceleration at the gate."""
        a_net = (1.0 - self.reserve) * a_max - self._surface_g(m)
        self.v_term = max(self.vt, min(self.v_term_max, a_net / self.rate)) if a_net > 0 else self.vt

    def _hs_handover(self, m: dict) -> float:
        """Largest horizontal speed the terminal tilt law can bring below drift_max within about one sink
        time constant (1/terminal_rate): constant deceleration g*tan(max_tilt) above the saturation drift
        max_tilt/tilt_gain, exponential decay at rate g*tilt_gain (per radian) below it."""
        g = self._surface_g(m)
        t_avail = 1.0 / self.rate
        d_sat = self.max_tilt / self.k_tilt
        lam = g * math.radians(self.k_tilt)  # 1/s, small-angle decay rate of the drift
        if d_sat <= self.drift_max:
            return max(self.drift_max, self.drift_max + t_avail * g * math.tan(math.radians(self.max_tilt)))
        t_lin = math.log(d_sat / self.drift_max) / lam
        if t_lin >= t_avail:
            return self.drift_max * math.exp(lam * t_avail)
        return d_sat + (t_avail - t_lin) * g * math.tan(math.radians(self.max_tilt))

    def _deploy_chutes(self, ctx) -> int:
        """Tell every safely-deployable parachute to deploy; returns how many accepted. A chute is
        only told when kRPC reports its safe_state as SAFE (unsafe would risk tearing it off, NONE
        usually means no atmosphere) and its state still STOWED or ARMED — counting bare deploy()
        calls reported chutes that could never open as deployed (review 2026-12-04)."""
        told = 0
        try:
            for chute in ctx.vessel.parts.parachutes:
                try:
                    safe = getattr(chute.safe_state, "name", str(chute.safe_state)).upper()
                    if safe != "SAFE":
                        continue
                    state = getattr(chute.state, "name", str(chute.state)).upper()
                    if state in ("STOWED", "ARMED"):
                        chute.deploy()
                        told += 1
                except Exception:  # noqa: BLE001 - a chute that refuses is not a reason to crash the loop
                    continue
        except Exception:  # noqa: BLE001 - no parachute list: no chutes to deploy
            pass
        return told

    def _chutes_open(self, ctx) -> int:
        """How many parachutes have actually left the stowed state (semi- or fully deployed).
        deploy() accepting the command is not the same as a canopy in the airflow."""
        try:
            return sum(1 for c in ctx.vessel.parts.parachutes
                       if getattr(c.state, "name", str(c.state)).upper() in ("SEMI_DEPLOYED", "DEPLOYED"))
        except Exception:  # noqa: BLE001 - no readable chutes: nothing confirmed
            return 0

    def _can_assist_with_chutes(self, ctx, why: str, m: dict) -> bool:
        """Chute-assist path (2026-12): when the engines cannot make the landing and the caller opted in,
        deploy the parachutes instead of refusing — drag brakes, the descent law keeps flying, and the
        engines only cushion the terminal phase. Returns False (leaving the refusal to raise) when the
        caller did not opt in, the vessel has no working parachute, or no chute is confirmed open after
        a short wait."""
        if not self.chutes:
            return False
        open_before = self._chutes_open(ctx)  # canopies already in the airflow (e.g. from a previous
        # assist attempt or a staging action): deploy() on them raises, but they still count
        told = self._deploy_chutes(ctx)
        if told <= 0 and open_before <= 0:
            # Distinguish "no chutes at all" from "chutes exist but none deployable": a mod that
            # replaces the stock ModuleParachute (e.g. RealChute) may not appear in kRPC's
            # parachutes list at all, so an empty list is not proof the craft carries none.
            try:
                n = len(ctx.vessel.parts.parachutes)
            except Exception:  # noqa: BLE001 - list unreadable: report the generic case
                n = -1
            if n == 0:
                self.chute_note = ("the engines cannot make this landing ({}) but kRPC reports no "
                                   "parachutes at all — if the craft uses a chute mod (e.g. RealChute) "
                                   "they are invisible to kRPC and cannot be deployed remotely".format(why))
            return False
        # Confirm the canopies actually opened before claiming assistance: poll past the ~1 s
        # semi-deployment. The wait must fit inside the remaining impact budget: when the fall is
        # already shorter than the 0.5 s poll floor there is no time to confirm anything — skip the
        # wait and go straight to the failure path (review 2026-12).
        h = self.height(m)
        vs = m.get("vertical_speed") or 0.0
        t_impact = (h / -vs) if (vs < 0 and h > 0) else None
        open_n = max(open_before, self._chutes_open(ctx))
        if t_impact is not None and t_impact <= 0.5:
            if open_n <= 0:
                self.chute_note = (f"the engines cannot make this landing ({why}); {told} parachute(s) "
                                   "accepted the deploy command but the ground is <0.5 s away — no time "
                                   "to confirm a canopy; do not count on them")
                return False
        else:
            budget = min(3.0, max(0.5, 0.3 * t_impact)) if t_impact is not None else 3.0
            deadline = time.monotonic() + budget
            while open_n == 0 and time.monotonic() < deadline:
                time.sleep(0.2)
                open_n = self._chutes_open(ctx)
            if open_n <= 0:
                self.chute_note = (f"the engines cannot make this landing ({why}); {told} parachute(s) accepted "
                                   "the deploy command but none opened in time — do not count on them")
                return False
        self.chute_assisted = True
        self.chute_note = (f"the engines cannot make this landing ({why}); {open_n} parachute(s) deployed — "
                           "drag brakes, the engines only cushion the terminal phase")
        return True

    def start(self, ctx: Ctx, m: dict) -> None:
        self._measure_bottom(ctx, self._now(m))
        try:
            self.radius_m = float(ctx.body.equatorial_radius)
        except Exception:  # noqa: BLE001 — flat-ground prediction is the conservative fallback
            self.radius_m = math.inf
        a_max = m["available_thrust"] / m["mass"] if m.get("mass") else 0.0
        if a_max <= 0:
            if not self._can_assist_with_chutes(ctx, "no thrust is available", m):
                raise AstraError("no thrust available for the descent", "stage or activate the landing engine first")
        g_s = self._surface_g(m)
        vs0 = m.get("vertical_speed") or 0.0
        if vs0 > 0.0:
            stage_dv = m.get("stage_dv")
            have = (f"this stage's {stage_dv:.0f} m/s of Δv" if _f(stage_dv) and stage_dv > 0
                    else "this stage's Δv (unreadable)")
            self.handover_note = (
                f"handed over at +{vs0:.0f} m/s, still climbing: the brake and fuel pre-checks only run "
                f"once the vessel is descending, so nothing has checked whether {have} can land it — "
                f"watch stage_dv_warning/fuel_watch in the report")
        if (1 - self.reserve) * a_max <= g_s:
            if not self._can_assist_with_chutes(ctx, "thrust cannot even hold against gravity", m):
                raise AstraError(f"usable thrust {(1 - self.reserve) * a_max:.2f} m/s² cannot hold against surface "
                                 f"gravity {g_s:.2f} m/s²", "lower the reserve, drop mass, or use a stronger engine")
        if m.get("situation") in ("orbiting", "escaping") and m.get("periapsis_altitude", 0) > 0:
            raise AstraError("the vessel is not on a descending trajectory (periapsis above the surface)",
                             "deorbit first (compute_maneuver kind=deorbit_to_periapsis), then call fly_descent")
        vs = m["vertical_speed"]
        # Kinematic floor, not the full predictor: a constant-retrograde integration underestimates
        # what the height-first brake can do, so only refuse a hand-over that cannot even arrest the
        # vertical speed before the ground below (vs²/2h of net deceleration; gravity is already off
        # the available term).
        if vs < 0 and self.height(m) > 0:
            needed = vs * vs / (2.0 * self.height(m))
            avail = (1 - self.reserve) * a_max - g_s
            if needed > avail:
                if not self._can_assist_with_chutes(ctx, f"arresting {-vs:.0f} m/s of sink {self.height(m):.0f} m "
                                                         f"above the ground needs {needed:.1f} m/s² net but the "
                                                         f"engines deliver {avail:.1f} m/s² net", m):
                    raise AstraError(f"descent is beyond braking capability: arresting {-vs:.0f} m/s of sink "
                                     f"{self.height(m):.0f} m above the ground needs {needed:.1f} m/s² net, the "
                                     f"engines deliver {avail:.1f} m/s² net",
                                     "burn retrograde to kill speed first, or hand over from a higher altitude")
        self.a_min = self._a_min_of(m, a_max)
        if self.a_min > 0:
            if self.a_min > g_s:
                if not self._can_assist_with_chutes(ctx, f"the engines' minimum thrust ({self.a_min:.2f} m/s²) "
                                                         f"exceeds surface gravity ({g_s:.2f} m/s²): the "
                                                         "lander cannot hold height, let alone hover", m):
                    raise AstraError(f"the engines' minimum thrust ({self.a_min:.2f} m/s²) exceeds surface "
                                     f"gravity ({g_s:.2f} m/s²) — they cannot fly a powered landing",
                                     "stage to throttleable engines, or land on parachutes")
            elif self.a_min >= (1 - self.reserve) * a_max:
                if not self._can_assist_with_chutes(ctx, f"the engines' minimum thrust ({self.a_min:.2f} m/s²) "
                                                         f"leaves no usable throttle range below the "
                                                         f"{(1 - self.reserve) * a_max:.2f} m/s² budget", m):
                    raise AstraError(f"the engines' minimum thrust ({self.a_min:.2f} m/s²) fills the whole "
                                     f"usable thrust budget ({(1 - self.reserve) * a_max:.2f} m/s²)",
                                     "stage to throttleable engines, or lower the reserve")
            elif self.a_min > 0.15 * a_max and self.min_thrust_note is None:
                self.min_thrust_note = (f"minimum throttle {self.a_min / a_max:.0%}: below it the engines "
                                        "cannot throttle, so gentle braking costs more fuel")
        if self.target is not None:
            self._check_target(ctx, m, a_max, self._surface_g(m))
        self._check_stage_dv(ctx, m, a_max, g_s)
        self._cap_v_term(m, a_max)

    def _check_stage_dv(self, ctx: Ctx, m: dict, a_max: float, g_s: float) -> None:
        """Fuel hand-off pre-check (#1, 2026-12-03): the current stage's remaining Δv must plausibly
        cover the braking Δv (kill the speed, plus the gravity lost while braking). During a real
        return (mission 20261203-223623) the deorbit stage was handed over still burning and ran dry
        mid-coast, leaving no fuel for the brake. Unknown or NaN stage Δv is skipped, not guessed."""
        if m["vertical_speed"] >= 0:
            return
        stage_dv = m.get("stage_dv")
        if stage_dv is None or stage_dv != stage_dv or stage_dv <= 0:  # missing or NaN: cannot judge
            return
        speed = math.hypot(m["vertical_speed"], m.get("horizontal_speed") or 0.0)
        if speed <= 0:
            return
        a_net = max((1.0 - self.reserve) * a_max - g_s, 1e-6)
        needed_dv = speed + g_s * speed / a_net  # kill the speed + gravity losses over the brake time
        if stage_dv < needed_dv:
            if self._can_assist_with_chutes(ctx, f"the current stage's remaining Δv ({stage_dv:.0f} m/s) cannot "
                                                 f"cover the braking Δv (~{needed_dv:.0f} m/s)", m):
                self.stage_dv_note = self.chute_note
            else:
                raise AstraError(
                    f"the current stage's remaining Δv ({stage_dv:.0f} m/s) cannot cover the braking Δv "
                    f"(~{needed_dv:.0f} m/s: {speed:.0f} m/s of speed + gravity losses while braking at "
                    f"{a_net:.1f} m/s² net)",
                    "stage to the landing engine first (check its fuel via stage_dv), or land on "
                    "parachutes via fly_until with chutes=True in fly_descent")
        if stage_dv < needed_dv * 1.25 and not self.chute_assisted:  # enough to brake, thin for the terminal hover: warn, don't refuse
            self.stage_dv_note = (
                f"thin fuel margin: the current stage holds {stage_dv:.0f} m/s of Δv, the brake alone "
                f"needs ~{needed_dv:.0f} m/s — the terminal hover may run it dry; consider staging first")
        elif not self.chute_assisted:
            self.stage_dv_note = None

    def _watch_fuel(self, ctx, m: dict, speed: float, vs: float, g: float, a_max: float, now: float) -> None:
        """Fuel watch (#1, 2026-12-04, mission 20261204-153046): the hand-off pre-check runs once and
        is skipped when the vessel is still climbing or the stage Δv is unknown (a far-point hand-off
        with vs >= 0), so chutes=True could never fire there — flight #1 burned the brake dry at
        2.9 km and hit at 180 m/s. Re-checked every few game seconds while the descent runs: when the
        current stage's remaining Δv can no longer cover the braking Δv, or the guidance already fell
        back to the height-first brake, deploy the chutes as drag and keep flying. Deployment is
        accepted even in near vacuum (the canopies semi-deploy once the air thickens), so no immediate
        canopy confirmation is demanded and the refusal never raises mid-descent."""
        if self.chute_assisted or now - self._fuel_watch_at < 5.0:
            self.watch_dbg = {"n": self.watch_n, "skipped": True, "vs": vs, "speed": speed,
                              "stage_dv": m.get("stage_dv"), "prop": m.get("stage_propellant"),
                              "a_max": a_max, "now": now, "chutes": self.chutes,
                              "assisted": self.chute_assisted, "at": self._fuel_watch_at}
            return
        self.watch_n += 1
        self._fuel_watch_at = now
        why: str | None = None
        if vs < 0 and speed > 0:
            stage_dv = m.get("stage_dv")
            if stage_dv is None or stage_dv != stage_dv:  # None/NaN: no fuel information
                if a_max <= 0.0:
                    # kRPC reports NaN stage Δv once the engines flame out, and with a_max=0 the
                    # guidance never sets height_first (mission 20261205-014236-2), so the dry
                    # engines must be caught here: chutes=True is an explicit order, deploy.
                    why = "the engines are out and the stage Δv is unknown — no thrust left to brake with"
            elif stage_dv <= 0.0:
                why = "the current stage has no Δv left (the engines are dry)"
            else:
                a_net = max((1.0 - self.reserve) * a_max - g, 1e-6)
                needed = speed + g * speed / a_net
                if stage_dv < needed:
                    why = (f"the current stage's remaining Δv ({stage_dv:.0f} m/s) cannot cover the "
                           f"braking Δv (~{needed:.0f} m/s)")
        elif self.height_first:
            why = "even full retrograde thrust cannot hold the stop (braking height-first)"
        if why is None:
            self.watch_dbg = {"n": self.watch_n, "why": None, "vs": vs, "speed": speed,
                              "stage_dv": m.get("stage_dv"), "prop": m.get("stage_propellant"),
                              "a_max": a_max, "now": now, "height_first": self.height_first}
            return
        if not self.chutes:
            # No parachute order: report, never act. Deploying would be a state change nobody asked
            # for, but staying silent is how flight #1 of the 2026-12 test burned dry unnoticed.
            self.fuel_note = (f"the fuel watch would deploy the chutes here ({why}), but chutes=False: "
                              "the descent continues on the engines it has left")
            self.watch_dbg = {"n": self.watch_n, "why": why, "acted": False, "vs": vs, "speed": speed,
                              "stage_dv": m.get("stage_dv"), "prop": m.get("stage_propellant"),
                              "a_max": a_max, "now": now, "chutes": False}
            return
        told = self._deploy_chutes(ctx)
        self.watch_dbg = {"n": self.watch_n, "why": why, "told": told, "open": self._chutes_open(ctx),
                          "vs": vs, "speed": speed, "stage_dv": m.get("stage_dv"),
                          "prop": m.get("stage_propellant"), "a_max": a_max, "now": now}
        if told <= 0 and self._chutes_open(ctx) <= 0:
            self.stage_dv_note = (f"{why}; chutes=True was set but no parachute accepted the deploy — "
                                  "the descent continues on engines only and may run dry")
            return  # keep flying: a mid-descent refusal would cut the throttle in the air
        self.chute_assisted = True
        self.chute_note = (f"{why}; parachute(s) deployed as drag brakes — the canopies semi-deploy once "
                           "the air thickens, the engines only cushion the terminal phase")
        self.stage_dv_note = self.chute_note

    def height(self, m: dict) -> float:
        """Height of the vessel's lowest point above the ground directly below."""
        return m["surface_altitude"] + self.bottom

    def gate_height(self, m: dict) -> float:
        """Height above the terrain floor ahead (or the ground below, if that is higher)."""
        h = self.height(m)
        if self.floor is not None and _f(m.get("altitude")):
            h = min(h, m["altitude"] - self.floor + self.bottom)
        return h

    def accel_of(self, thr: float, a_max: float) -> float:
        """Thrust acceleration (m/s²) a commanded throttle produces: 0 when off, otherwise the real
        minThrust + throttle·(maxThrust−minThrust) line at the current mass."""
        if a_max <= 0 or thr <= 0.0:
            return 0.0
        a_min = min(self.a_min, a_max)
        return a_min + max(0.0, min(1.0, thr)) * (a_max - a_min)

    def _air_hold(self, m: dict, speed: float, vs: float, g: float, a_max: float) -> float | None:
        """Throttle that pins the dynamic pressure at AIR_CONTROL_Q_PA, or None in thin air.

        Coasting with the engine off is only safe where the airflow cannot out-turn the reaction
        wheel: a tail-first fall is aerodynamically unstable, and the wheel loses from about 500 Pa
        (probe on the hop craft 2026-12-06: the nose went 83 -> 58 deg in 3 s at q 500-1800 Pa with
        the autopilot asking for retrograde; 0.45 and 0.7 g of thrust did not hold it either). Below
        the limit the engine stays off and the vessel free-falls; above it the thrust vector holds the
        sink at the fastest speed the air allows, which costs g per second instead of the 1 g crawl's
        long slow descent but keeps control.
        """
        q = m.get("dynamic_pressure")
        if not (_f(q) and q > AIR_CONTROL_Q_PA and speed > 1.0):
            return None
        v_hold = speed * math.sqrt(AIR_CONTROL_Q_PA / q)  # fastest sink this air allows
        if self.tgo_s > 0.0 and _f(m.get("surface_altitude")):
            # A divert that needs longer than the fall gives would arrive late: sink only as fast as the
            # divert's own clock allows. It is the vertical channel following the lateral plan instead
            # of the two being planned apart (2026-12-06: a 1 km target lost half its reach to a sink
            # the divert could not keep up with).
            room = max(self.height(m) - self.h_term, 0.0)
            v_hold = min(v_hold, room / self.tgo_s)
        a_hold = g + self.k_sink * (-v_hold - vs)
        return self.throttle_for(min(max(a_hold, self.a_min), a_max), a_max)

    def _brake_throttle(self, gate: float, speed: float, vs: float, hs: float, g: float, a_max: float,
                        radius: float) -> float | None:
        """Lowest throttle whose predicted retrograde stop still ends above the terminal gate; None if
        even full thrust cannot hold it. The search runs in acceleration space (where the predictor
        works) over [a_min, a_max], then maps back through the real throttle line."""
        budget = gate - self.h_term

        def holds(accel: float) -> bool:
            return stop_prediction(speed, vs, hs, g, accel, self.v_term, radius, budget + 1.0)[0] <= budget
        if not holds(a_max):
            return None
        lo, hi = min(self.a_min, a_max), a_max
        for _ in range(10):
            mid = 0.5 * (lo + hi)
            if holds(mid):
                hi = mid
            else:
                lo = mid
        return self.throttle_for(hi, a_max)

    def _frame(self, ctx: Ctx) -> tuple[vec.Vec, vec.Vec]:
        up = vec.unit(ctx.stream("pos_brf", ctx.vessel.position, ctx.brf))
        vel = ctx.stream("vel_brf", ctx.vessel.velocity, ctx.brf)
        return up, vec.sub(vel, vec.scale(up, vec.dot(vel, up)))

    def _height_first(self, ctx: Ctx, m: dict, g: float, a_max: float, gate: float, h: float,
                      radius: float) -> tuple[float, vec.Vec]:
        """Full-authority brake when surface-retrograde cannot do the job: the vertical component tracks
        a sink the engine can stop at hold_h over the floor (and climbs back if below it over the ground
        below), the rest of the thrust kills horizontal speed."""
        vs, hs = m["vertical_speed"], m["horizontal_speed"]
        up, horiz = self._frame(ctx)
        g_eff = g - (hs * hs / radius if math.isfinite(radius) else 0.0)
        a_plan = 0.5 * max(a_max - self._surface_g(m), 0.1)  # plan the vertical stop on half the margin
        # The vertical profile descends over the ground below; the floor ahead only feeds the terminal
        # gate and the stop prediction. Levelling off because that floor sat above hold_h kept the
        # Kerbin hop test hovering 22 m over the grass with the engine lit for 90 s until it ran dry
        # (2026-12-06: a peak 200 m ahead was remembered, so gate was 1 m while the ground was 21 m
        # below the vessel).
        below = min(gate, h)
        room_ahead, room_below = below - self.hold_h, h - self.hold_h
        ff = 0.0
        if room_below < 0.0:
            vs_ref = min(self.v_term, 0.5 * -room_below)
        elif room_ahead <= 0.0:
            vs_ref = 0.0  # the ground below is at the hold height: level off while braking
        else:
            s = math.sqrt(2.0 * a_plan * room_ahead)
            if gate <= self.h_term and s > self.v_term:
                vs_ref = -self.v_term
            else:
                vs_ref = -s
                ff = min(a_max, max(0.0, -a_plan * vs / max(s, 0.1)))  # the profile's own deceleration
        a_v = max(0.0, min(a_max, g_eff + ff + self.k_sink * (vs_ref - vs)))
        budget = math.sqrt(max(0.0, a_max * a_max - a_v * a_v))
        a_h = min(budget, 2.0 * hs)
        h_dir: vec.Vec | None = None  # None: straight against the drift (kill the horizontal speed)
        if self.target is not None:
            h_cmd = self._target_horizontal(ctx, g, a_max)
            if h_cmd is not None:
                a_h = min(budget, vec.norm(h_cmd))
                if a_h > 1e-9:
                    h_dir = vec.unit(h_cmd)
        self.stop_ahead_m = hs * hs / (2.0 * a_max)
        a = math.hypot(a_v, a_h)
        if a < 1e-6:
            return 0.0, up
        d = vec.scale(up, a_v)
        if a_h > 1e-9:
            hd = h_dir if h_dir is not None else vec.scale(horiz, -1.0 / max(hs, 1e-9))
            d = vec.add(d, vec.scale(hd, a_h / vec.norm(hd)))
        return self.throttle_for(a, a_max), vec.unit(d)

    def step(self, ctx: Ctx, m: dict) -> tuple[float, vec.Vec | None]:
        """Return (throttle, desired direction in the body frame or None for surface-retrograde)."""
        now = self._now(m)
        self._measure_bottom(ctx, now)
        speed, vs, hs = m["surface_speed"], m["vertical_speed"], m["horizontal_speed"]
        g = m["local_g"]
        a_max = m["available_thrust"] / m["mass"] if m["mass"] else 0.0
        self.a_min = self._a_min_of(m, a_max)  # mass drops as the descent burns: keep it current
        a_use = (1.0 - self.reserve) * a_max
        if a_max > 0:
            self._measure_floor(ctx, a_use, now)
        h = self.height(m)
        if not self.legs_done and h <= self.legs_alt:
            ctx.vessel.control.legs = True
            self.legs_done = True
        # Contact: the game's situation; the height test only catches a lander already at rest (a
        # commanded sink or a hover must not look like contact, or the engine is cut in the air).
        if self.phase == "down" or m.get("situation") in ("landed", "splashed") or \
                (h < 0.3 and abs(vs) < min(0.3, 0.5 * self.vt) and hs < 0.6 and self._hover_at is None):
            if self.touchdown is None:
                self.touchdown = {"vertical_mps": vs, "horizontal_mps": hs, "height_m": h}
                if self.target is not None:
                    try:
                        self.touchdown["target_offset_m"] = round(self._target_distance(m), 1)
                    except Exception:  # noqa: BLE001 — no position reading: skip the offset
                        pass
                self.touchdown_at = now
            self.phase = "down"
            return 0.0, None
        if a_max <= 0:
            self._watch_fuel(ctx, m, speed, vs, g, a_max, now)  # engines dry: drag is all that is left
            return 0.0, None
        gate = self.gate_height(m)
        radius = self.radius_m + m["altitude"] if _f(m.get("altitude")) else self.radius_m
        self.tgo_s = 0.0
        if self.target is not None and a_use > 0.0:
            # The divert sets the clock: a rest-to-rest move of `dist` under a lateral authority of
            # a_use·sin(max_tilt) takes 2·sqrt(dist/a_lat). Deriving it from the distance (not from the
            # current sink or throttle) keeps the plan stable: a horizon read off the brake shrinks when
            # the brake softens, which weakens the demand, which softens the brake again (2026-12-06
            # simulator: the 1 km demand fell from 11 to 5 m/s² in one second and the landing sat 397 m
            # short).
            a_lat_max = a_use * math.sin(math.radians(self.max_tilt))
            if a_lat_max > 0.05:
                self.tgo_s = min(600.0, max(2.0, 2.0 * math.sqrt(self._target_distance(m) / a_lat_max)))
        self._watch_fuel(ctx, m, speed, vs, g, a_max, now)  # fuel watch above the terminal gate (chutes)
        if self.phase == "terminal" and gate > 2.0 * self.h_term:
            self.phase = "coast"  # the ground fell away (or a far peak was forgotten): brake again from here
        if self.phase != "terminal":
            self._cap_v_term(m, a_max)
        if gate > self.h_term and self.phase != "terminal":
            # Above the terminal gate the only choices are coast or brake, whatever the vertical
            # speed (level or rising at apoapsis counts as a shallow path, not as the terminal phase).
            budget = gate - self.h_term
            a_vert = a_use
            if self.target is not None:
                # Lateral work eats vertical authority: braking on a tilted axis keeps only the cosine
                # of the thrust pointing up, so a divert that uses the full tilt leaves cos(max_tilt)
                # of the stop budget. Predicting the stop on the whole of it made the burn start too
                # late to divert (a 500 m target landed 245 m short, 2026-12-06). The cap is the tilted
                # thrust line, not the raw ZEM/ZEV ask, which runs far past the tilt budget early on.
                h_need = self._target_horizontal(ctx, g, a_max)
                if h_need is not None:
                    ah = min(vec.norm(h_need), a_use * math.sin(math.radians(self.max_tilt)))
                    a_vert = math.sqrt(max(a_use * a_use - ah * ah, (0.3 * a_use) ** 2))
            drop, ground, _ = stop_prediction(speed, vs, hs, g, a_vert, self.v_term, radius)
            self.stop_ahead_m = ground
            # Coast whenever the stop prediction says there is room, once the pointing is there to fly
            # it: the prediction assumes `a_use` (full thrust less the reserve), but a vessel still
            # turning toward the braking direction has its throttle held back by the pointing gate, so
            # while the gate starves the brake (brake_ready False) the guidance must keep the brake
            # phase alive instead of coasting through the turn (a 120 deg hand-over at 3 deg/s fell
            # 17 km while the gate held every brake tick back).
            comfortable = drop < COAST_MARGIN_FRAC * budget
            if comfortable and hs > self.drift_max:
                # Killing a big sideways speed needs burn time, and every second of it is height lost:
                # a 17 km hand-over at 300 m/s sideways that held the engine off until the drop filled
                # the budget landed at 4 m/s of drift instead of 3. Hold off only while that cost fits.
                t_kill = hs / max(a_use, 1e-6)
                fall_while_killing = max(0.0, -vs) * t_kill + 0.5 * g * t_kill * t_kill
                comfortable = drop + fall_while_killing < COAST_MARGIN_FRAC * budget
            air = self._air_hold(m, speed, vs, g, a_max)
            q_now = m.get("dynamic_pressure")
            thin_air = not (_f(q_now) and q_now > COAST_HYSTERESIS * AIR_CONTROL_Q_PA)
            if air is None and thin_air and drop < budget and self.brake_ready and not self.brake_used:
                self.phase = "coast"
                return 0.0, None
            self.phase = "brake"
            if not self.height_first and thin_air and ctx is not None and self.target is not None \
                    and self._divert_needs_height_first(ctx, m, g, a_max, gate, h, speed, hs, vs, radius,
                                                       budget):
                self.height_first = True
                return self._height_first(ctx, m, g, a_max, gate, h, radius)
            if comfortable:
                # Not due yet: hold the brake phase (the turn happens here) with the engine off. The
                # burn is a late hard one — coasting on the ground of "minimum throttle that still
                # stops by the gate" kept the engine lit at ~1 g for the whole descent: the 8-part
                # hop test handed over 1.1 km up burned its 1.9 t of fuel hovering down and crashed
                # (2026-12-06, solved by this rule; brake_used then never latched, so the phase could
                # never go back and the engine never went quiet).
                #
                # In air the engine cannot go off: a tail-first fall has no aerodynamic stability and
                # the reaction wheel loses to the airflow (probe 2026-12-06 on the hop craft: the nose
                # went 83 -> 58 deg in 3 s at q 500-1800 Pa with the autopilot asking for retrograde,
                # and 0.45 / 0.7 g of thrust did not hold it either). Holding the sink the air lets it
                # keep — pins q at AIR_CONTROL_Q_PA — keeps the thrust vector steering while losing
                # far less to gravity than the 1 g crawl did.
                self.stop_ahead_m = ground
                return self._brake_steer(ctx, air if air is not None else 0.0, vs, hs, h, g, a_max)
            if not self.brake_used:
                self.brake_used = True  # the burn is due: sticky from here on
            if self.height_first and drop <= budget and self.brake_ready:
                self.height_first = False  # the reserve retrograde burn holds the gate again
            if not self.height_first:
                thr = self._brake_throttle(gate, speed, vs, hs, g, a_max, radius)
                if thr is not None:
                    if self.target is not None:
                        # The gate-holding throttle is a lower bound, not a ceiling: braking harder
                        # stops sooner and higher, which still holds the gate. Raise it when the
                        # ZEM/ZEV command asks for more braking than the gate minimum delivers.
                        h_cmd = self._target_horizontal(ctx, g, a_max)
                        _, horiz_b = self._frame(ctx)
                        if h_cmd is not None and vec.dot(h_cmd, horiz_b) < 0.0:
                            hn = vec.norm(h_cmd)
                            if hn > self.accel_of(thr, a_max):
                                thr = max(thr, self.throttle_for(hn, a_max))
                    # look ahead as far as the burn actually commanded reaches (a lower throttle stops later)
                    self.stop_ahead_m = max(ground, stop_prediction(speed, vs, hs, g, self.accel_of(thr, a_max),
                                                                    self.v_term, radius, budget + 1.0)[1])
                    return self._brake_steer(ctx, thr, vs, hs, h, g, a_max)
                self.height_first = True
            return self._height_first(ctx, m, g, a_max, gate, h, radius)
        if self.phase != "terminal" and (hs > self._hs_handover(m) or speed > 1.2 * self.v_term):
            # Below the gate but still too fast (a late or low hand-off, a floor that jumped, drift left
            # by the retrograde burn): the terminal law has only ~g*tan(max_tilt) of horizontal
            # authority, so keep braking height-first until the terminal law can finish the job.
            self.phase = "brake"
            self.height_first = True
            return self._height_first(ctx, m, g, a_max, gate, h, radius)
        # Terminal: sink rate proportional to the height above the ground below (capped at the
        # terminal speed), tilt against horizontal drift, heights and rates relative to the ground.
        self.phase = "terminal"
        up, horiz = self._frame(ctx)
        drift = vec.norm(horiz)
        if _f(m.get("altitude")) and _f(m.get("surface_altitude")):
            terr = m["altitude"] - m["surface_altitude"]
            if self._terr is not None and now - self._terr[1] > 1e-3:
                dt = now - self._terr[1]
                self.terr_rate += min(1.0, dt / 0.5) * ((terr - self._terr[0]) / dt - self.terr_rate)
            self._terr = (terr, now)
        vs_rel = vs - self.terr_rate  # rate of change of the height above the ground below
        # Drift-tilt normally: small drift needs no tilt, and hovering with a needless tilt wastes the
        # vertical thrust. With a target the residual *position* error is what the tilt is for, so the
        # budget is the full max_tilt regardless of how still the lander already is (a lander hovering
        # dead-still 200 m short of its target still has to cover those metres) — but only while there
        # is height to spend on it. Over the last few metres a position spring cannot settle (it
        # accelerated past the target, braked, came back: drift 0.0 -> 1.6 -> 5.1 m/s in the 2026-12-06
        # hop test), and the hover it triggers never resolves because the spring keeps pushing again.
        # Below the hover height the target is therefore abandoned for damping only: kill the drift
        # and set down, whatever metres are left.
        chasing = self.target is not None and h > self.hover_h
        tilt = self.max_tilt if chasing else min(self.max_tilt, self.k_tilt * drift)
        # The hover buys time to kill drift, but a limit cycle over the last metres (thrust up to hold
        # the height, tilt to damp, drift comes back) never resolves on its own: the 8-part hop test sat
        # 2.5 m up for 100 s at 0.16 throttle until the tank ran dry (2026-12-06). After HOVER_MAX_S the
        # lander takes the drift it has and sets down, so the hover can never become a parking spot.
        hover = h < self.hover_h and drift > self.drift_max and self.hovered_s < HOVER_MAX_S
        if hover and self._hover_at is not None:
            self.hovered_s += min(1.0, now - self._hover_at)
        self._hover_at = now if hover else None
        if not hover and h < self.flare_h:
            tilt = min(tilt, 3.0)  # set down upright
        if hover:  # hold the hover height above the ground, climbing back if the ground rises
            vs_des, a_ff = max(-self.vt, min(self.vt, 0.5 * (self.hover_h - h))), 0.0
        else:
            vs_des = -min(self.v_term, max(self.vt, self.rate * max(h, 0.0)))
            # on the proportional segment the target itself decelerates at rate*|vs|: feed it forward
            a_ff = -self.rate * vs_rel if self.vt < self.rate * h < self.v_term else 0.0
        a_v = g + a_ff + self.k_sink * (vs_des - vs_rel)
        # vertical first: never tilt away thrust the sink command needs
        if a_v >= a_max:
            tilt = 0.0
        elif a_v > 0:
            tilt = min(tilt, math.degrees(math.acos(a_v / a_max)))
        direction = up
        h_cmd = self._target_horizontal(ctx, g, a_max) if chasing else None
        if h_cmd is not None and a_v > 1e-6:
            # Deliver the horizontal ZEM/ZEV command while keeping the vertical thrust: tilt is
            # atan2(|h|, a_v), bounded by the (already vertical-first-capped) tilt budget; the
            # position loop's velocity-damping term handles the drift, so no tilt_gain here.
            hn = vec.norm(h_cmd)
            if hn > 1e-9:
                hn = min(hn, math.tan(math.radians(tilt)) * a_v)
                # Speed governor (2026-12-06): the loop is right that a 200 m target needs ~10 m/s²
                # of lateral thrust, but nothing stopped it from building 41 m/s of drift over 200 m
                # and then needing 21 m of height to kill the last 41 m/s — it flew through the
                # target at 67 m/s and crashed 203 m past it. What the remaining height cannot stop
                # is not worth starting: past that point the command is pure deceleration.
                room = max(h - self.hover_h, 0.0)
                a_lat = max(a_v, 0.1) * math.tan(math.radians(tilt))
                if drift > 1e-6 and drift * drift > 2.0 * a_lat * room:
                    h_cmd = vec.scale(vec.unit(horiz), -hn)
                else:
                    h_cmd = vec.scale(h_cmd, hn / vec.norm(h_cmd))
                direction = vec.unit(vec.add(vec.scale(up, a_v), h_cmd))
        elif drift > 1e-3 and tilt > 0:
            r = math.radians(tilt)
            direction = vec.add(vec.scale(up, math.cos(r)), vec.scale(vec.unit(horiz), -math.sin(r)))
        thr = self.throttle_for(a_v / max(math.cos(math.radians(atan_tilt(direction, up))), 0.2), a_max)
        self.last_tilt = atan_tilt(direction, up)
        self.last_hn = vec.norm(h_cmd) if h_cmd is not None else 0.0
        return thr, direction


def atan_tilt(direction: vec.Vec, up: vec.Vec) -> float:
    """Angle (deg) between a commanded thrust direction and local up."""
    c = max(-1.0, min(1.0, vec.dot(vec.unit(direction), up)))
    return math.degrees(math.acos(c))


def pointing_gate(err_deg: float, aligned: bool) -> float:
    """Fraction of the braking throttle allowed at a pointing error (deg) between the vessel's forward
    axis and the commanded direction. Before the vessel has first come within ALIGN_FULL_DEG of the
    command in this braking phase, the brake fades from full there to none at 90 deg (thrust past
    retrograde accelerates, never brakes): holding the throttle to nothing through the whole turn
    burned landers into the ground. After that only thrust aimed against the command (WRONG_WAY_DEG)
    is held back: a lander lagging a turning command still brakes usefully, and starving it then
    crashed aligned landers in the slew-limited simulator."""
    full, zero = WRONG_WAY_DEG if aligned else (ALIGN_FULL_DEG, PRE_ALIGN_ZERO_DEG)
    if err_deg <= full:
        return 1.0
    if err_deg >= zero:
        return 0.0
    return (zero - err_deg) / (zero - full)


class DescentThrottle(ThrottleLaw):
    finishes = True

    def __init__(self, guide: DescentGuidance, debug: bool = False):
        self.g = guide
        self.describe = (f"powered descent (touchdown {guide.vt:g} m/s, reserve {guide.reserve:.0%}, "
                         f"terminal below {guide.h_term:g} m)")
        self._dir: vec.Vec | None = None
        self._aligned = False  # pointed at the braking command since this braking phase began
        self._last_now: float | None = None
        self._last_gate = 1.0
        self.debug = debug  # per-tick debug_log is diagnostic ballast on a normal flight: opt in
        self.debug_log: list[list] = []  # per-tick (t, phase, err deg, gate, thr, brake_ready); None err = reading failed
        self._stall_best_err: float | None = None  # smallest brake-phase err seen; stuck autopilot detector
        self._stall_s = 0.0  # grace window since the last sign of progress (or the SAS switch)
        self._stall_total_s = 0.0  # accumulated brake-phase stall time; survives SAS attempts
        self._sas_fallback = False  # handed rotation control to stock SAS retrograde
        self._sas_tried = False  # one-shot: never re-try SAS after a failed switch

    def start(self, ctx, m):
        self.g.start(ctx, m)

    def commanded(self, ctx: Ctx) -> vec.Vec:
        """The direction the attitude law steers toward: the guidance's, else surface retrograde (up
        when nearly at rest)."""
        if self._dir is not None:
            return self._dir
        vel = ctx.stream("vel_brf", ctx.vessel.velocity, ctx.brf)
        if vec.norm(vel) < 0.5:
            return vec.unit(ctx.stream("pos_brf", ctx.vessel.position, ctx.brf))
        return vec.scale(vec.unit(vel), -1.0)

    def update(self, ctx, m):
        thr, self._dir = self.g.step(ctx, m)
        now = self.g._now(m)
        if self._last_now is not None and self._last_gate < 1.0:  # the last tick's gate held until now
            self.g.brake_held_s += max(0.0, min(1.0, now - self._last_now)) * (1.0 - self._last_gate)
        gate = 1.0
        try:
            err = vec.angle_deg(ctx.stream("dir_brf", ctx.vessel.direction, ctx.brf), self.commanded(ctx))
        except Exception:  # noqa: BLE001 — no pointing reading: do not hold the brake back
            err = None  # type: ignore[assignment] — logged as a failed reading, not a zero error
        if getattr(self, "_sas_fallback", False) and err is not None and err <= 2 * ALIGN_FULL_DEG:
            # SAS retrograde got the vessel around: hand steering back to the kRPC autopilot.
            self._sas_fallback = False
            try:
                ctx.vessel.control.sas = False
                ctx.vessel.auto_pilot.engaged = True
            except Exception:  # noqa: BLE001 — re-engage failed: keep the SAS fallback active
                self._sas_fallback = True
        # The pointing reading also tells the guidance whether the brake is usable at all: a vessel
        # still far from the braking command cannot start braking on a dime, so the coast must not
        # lean on a predicted stop the gated throttle cannot yet fly.
        err_val = err
        self.g.brake_ready = self._aligned or (err is not None and err <= ALIGN_FULL_DEG)
        if self.g.phase != "brake":
            self._aligned = False  # the autopilot turns to retrograde while coasting; check again
        elif thr > 0 and err is not None:
            # Braking thrust goes where the vessel points, not where the guidance asks: a lander handed
            # over still holding its deorbit attitude would burn prograde. Hold the brake back until the
            # autopilot has turned it (the terminal phase is never gated: its thrust arrests the sink).
            self._aligned = self._aligned or err <= ALIGN_FULL_DEG
            gate = pointing_gate(err, self._aligned)
            thr *= gate
        if self.g.phase == "brake" and thr > 0.0:
            self.g.brake_thrust_flowed = True  # real braking thrust: diagnostics only, the phase latch
            #                                     lives in the throttle law (a trickle under the gate is
            #                                     not a burn and must not make the brake sticky)
        # Stuck-autopilot guard: in the brake phase with the vessel far off the commanded direction,
        # the autopilot should be turning. If the error barely improves for a long while the descent
        # will end as an unpowered free fall (observed on the ground: err pinned at ~176°), so fail
        # fast with a diagnosis instead of letting the vessel crash. While the vessel still climbs
        # (vs > 0) a tail-first flip fights the airflow, which one reaction wheel cannot win — the
        # flip only becomes aerodynamically stable once the vessel falls, so stall time only counts
        # from there.
        vs = m.get("vertical_speed")  # read_extended is flat; the nested telemetry key does not exist here
        if self.g.phase == "brake" and err is not None and err > 2 * ALIGN_FULL_DEG and (vs is None or vs <= 0):
            if self._stall_best_err is None or err < self._stall_best_err - 2.0:
                self._stall_best_err = err
                self._stall_s = 0.0
                self._stall_total_s *= 0.5  # real progress: halve the accumulated stall debt
            else:
                dt = max(0.0, now - (self._last_now or now))
                self._stall_s += dt
                self._stall_total_s += dt
            # Degrade gracefully before aborting: the kRPC autopilot can report engaged while never
            # actually steering (observed twice: err pinned at ~170 deg for the whole descent). The
            # stock SAS retrograde mode steers without kRPC, so hand it rotation control first and
            # only fail once neither controller turns the vessel. At high dynamic pressure the
            # airflow outruns SAS anyway (one wheel against MN·m of aero torque), so do not pretend
            # it can rescue the descent there.
            q = m.get("dynamic_pressure")
            if self._stall_s >= 8.0 and not self._sas_tried:
                self._sas_tried = True
                self._sas_fallback = False
                if q is not None and q > SAS_Q_LIMIT_PA:
                    pass  # hopeless: SAS cannot out-turn the airflow, go straight to the abort
                else:
                    try:
                        ctx.vessel.auto_pilot.engaged = False
                        ctx.vessel.control.sas = True
                        ctx.vessel.control.sas_mode = ctx.vessel.control.sas_mode.retrograde
                        self._sas_fallback = True
                        self._stall_s = 0.0  # fresh grace window for the SAS to work
                    except Exception:  # noqa: BLE001 — SAS unavailable: let the stall abort below fire
                        pass
            # The abort must fire well before the vessel hits the ground, not after a fixed
            # timeout. Far from the ground: bound the accumulated stall debt by half the
            # estimated time to impact (20 s floor applies only where half the fall is already
            # over 20 s, so the budget can never outlive the fall). Near the ground the debt can
            # include earlier convergence, so judge *recent* progress instead: no improvement for
            # 75% of the remaining fall means the vessel is genuinely stuck — abort while there
            # is still fall left, instead of pretending a 20 s wait fits.
            # Impact time measured to the vessel's lowest point (g.height(), not the CoM
            # surface_altitude): a tall lander can have its bottom nearly down while the CoM is
            # still high, and waiting on the CoM would delay the abort past the real impact.
            h = self.g.height(m)
            t_impact = (h / max(1.0, -vs)) if (vs is not None and vs < 0 and h > 0) else None
            if t_impact is not None and t_impact < 2 * STALL_MIN_S:
                if self._stall_s >= 0.75 * t_impact:
                    raise AstraError(
                        f"descent aborted: attitude error ~{err:.0f} deg with no progress for "
                        f"~{self._stall_s:.0f} s and only ~{t_impact:.0f} s to impact — no time left "
                        f"for an attitude recovery; burn retrograde at full throttle now")
                deadline = math.inf  # near the ground the grace check above is the guard
            elif t_impact is None:
                deadline = 60.0  # no reliable sink reading: conservative default, well under the old 240
            else:
                deadline = max(STALL_MIN_S, min(STALL_MAX_S, 0.5 * t_impact))  # no sink reading: conservative 60, well under the old 240
            if self._stall_total_s >= deadline:
                head = (f"descent aborted: the attitude controller is not turning the vessel toward "
                        f"the braking direction (error stuck at ~{err:.0f} deg for "
                        f"{self._stall_total_s:.0f} s, abort budget {deadline:.0f} s")
                if vs is not None and h > 0:
                    head += f", ~{t_impact:.0f} s to impact"
                if not self._sas_tried:
                    why = "the abort fired before the SAS fallback window elapsed"
                elif q is not None and q > SAS_Q_LIMIT_PA:
                    why = f"SAS cannot steer at q={q:.0f} Pa (>{SAS_Q_LIMIT_PA:.0f}); both controllers failed"
                elif not self._sas_fallback:
                    why = "the SAS retrograde switch itself failed"
                else:
                    why = "SAS retrograde fallback also failed"
                raise AstraError(f"{head}; {why})")
        else:
            self._stall_best_err, self._stall_s, self._stall_total_s = None, 0.0, 0.0
            if getattr(self, "_sas_fallback", False):
                self._sas_fallback = False  # turned again: the fallback served its purpose
        if self.debug and len(self.debug_log) < 600 and (
                not self.debug_log or now - self.debug_log[-1][0] >= DEBUG_DT_S):
            self.debug_log.append([round(now, 1), self.g.phase,
                                   round(err_val, 1) if err_val is not None else None,
                                   round(gate, 2), round(thr, 3), self.g.brake_ready,
                                   round(m.get("horizontal_speed") or 0.0, 2),
                                   round(self.g.h_term, 1), round(self.g.hold_h, 1),
                                   round(self.g.height(m), 1),
                                   round(self.g.floor, 1) if self.g.floor is not None else None,
                                   round(self.g.bottom, 1), self.g.height_first,
                                   round(m.get("altitude") or 0.0, 1),
                                   round(self.g.gate_height(m), 1),
                                   round(self.g.last_tilt, 1), round(self.g.last_hn, 1),
                                   round(self.g.dbg_dh, 1), round(self.g.dbg_vh, 1),
                                   round(self.g.dbg_cos, 2)])
        self._last_now, self._last_gate = now, gate
        return thr

    def done(self, ctx, m):
        g = self.g
        if g.phase == "down" and (g.touchdown_at is None or g._now(m) - g.touchdown_at >= g.settle_s):
            return f"touchdown: {g.touchdown}"
        return None


class DescentAttitude(AttitudeLaw):
    uses_autopilot = True
    describe = "surface retrograde, then up with drift correction"

    def __init__(self, throttle_law: DescentThrottle):
        self.t = throttle_law
        self._frame = None
        self._settling = False
        self._last_now: float | None = None

    def start(self, ctx, m):
        ctx.vessel.control.sas = False
        ap = ctx.vessel.auto_pilot
        ap.reference_frame = ctx.brf
        ap.target_roll = float("nan")
        self.update(ctx, m)
        autopilot_engage(ap)

    def update(self, ctx, m):
        self._last_now = self.t.g._now(m)
        ap = ctx.vessel.auto_pilot
        if self.t.g.phase == "down":
            # Settling on the legs: stop steering toward the last (drift-tilted) direction and let SAS
            # damp the rotation, so the lander does not rock over its downhill legs.
            if not self._settling:
                self._settling = True
                autopilot_disengage(ap)
                ctx.vessel.control.sas = True
            return
        ap.target_direction = self.t.commanded(ctx)

    def finish(self, ctx):
        g = self.t.g
        if g.phase == "down":
            # On the ground a held direction is a torque on the legs: the reaction wheels lean the
            # lander toward the last (drift-tilted) target, and when the pilot leaves on EVA or boards
            # again the legs spring back and can throw the lander over. The autopilot is off; SAS
            # (stability assist) holds the settled attitude, which loads nothing.
            try:
                autopilot_disengage(ctx.vessel.auto_pilot)
                ctx.vessel.control.sas = True
            except Exception:  # noqa: BLE001
                pass
            settled = 0.0
            if g.touchdown_at is not None and self._last_now is not None:
                settled = max(0.0, self._last_now - g.touchdown_at)
            if settled >= g.settle_s:
                return f"autopilot off at touchdown; SAS holding the settled attitude after {settled:.1f} s"
            return (f"autopilot off, SAS on; the reflex stopped {settled:.1f} s after contact, before the "
                    f"{g.settle_s:g} s settle ended")
        return "autopilot holding the last descent direction"
