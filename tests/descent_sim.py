"""Closed-loop landing simulator for the descent reflex (offline; no game).

A point-mass lander in the equatorial plane of a spherical, non-rotating body with terrain given as
a function of longitude, flying the real DescentThrottle and DescentAttitude laws (and the
DescentGuidance they share) at the reflex engine's ~20 Hz and in the engine's order: the laws read
the same metrics the telemetry probe provides, the attitude law steers a stub autopilot, and the
thrust acts along the vessel's actual pointing. By default the pointing follows the autopilot target
at once; with `Lander.slew_dps` it turns toward it at a limited rate, starting `pointing_off_deg`
away from surface retrograde. Mass drops with propellant flow. At ground contact (the lowest point of
the vessel reaches the terrain) the contact speeds are recorded, the lander is clamped to the ground
with the situation 'landed', and the laws keep running until the throttle law finishes (the
post-contact settle) or the time limit.

Bodies are airless by default (the Mun showcase). Giving `Body.atmosphere` an `Atmosphere` puts an
exponential air column on the body, and the parachutes then brake on dynamic pressure
(`F = ½ρv²·Cd·A`) with the real deployment staging: a small semi-deployed canopy area at once, the
full area after `Lander.chute_full_deploy_s`. Airless bodies keep the old linear `chute_drag_n`
budget — there is no air to make dynamic pressure with.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

from astra.reflex import vec
from astra.reflex.descent import DescentAttitude, DescentGuidance, DescentThrottle

G0 = 9.80665


@dataclass
class Atmosphere:
    """Exponential atmosphere, Kerbin-like by default: rho = rho0 * exp(-altitude / scale_height)."""

    sea_level_density_kg_m3: float = 1.225
    scale_height_m: float = 5_600.0

    def density(self, altitude_m: float) -> float:
        return self.sea_level_density_kg_m3 * math.exp(-max(0.0, altitude_m) / self.scale_height_m)


@dataclass
class Body:
    radius_m: float = 200_000.0
    surface_g: float = 1.63
    terrain: Callable[[float], float] = lambda lon_deg: 0.0  # m above the datum at a longitude
    atmosphere: Atmosphere | None = None  # None: airless (no dynamic pressure, chutes use chute_drag_n)

    @property
    def mu(self) -> float:
        return self.surface_g * self.radius_m ** 2

    @property
    def equatorial_radius(self) -> float:  # kRPC always provides it; the predictor's centrifugal relief uses it
        return self.radius_m

    def surface_height(self, lat: float, lon: float) -> float:
        return self.terrain(lon)

    def density(self, altitude_m: float) -> float:
        return self.atmosphere.density(altitude_m) if self.atmosphere is not None else 0.0


@dataclass
class Lander:
    mass_kg: float
    thrust_n: float
    isp_s: float = 345.0
    bottom_m: float = -3.0  # lowest point below the centre of mass when upright
    propellant_kg: float = 4000.0
    min_thrust_n: float = 0.0  # minimum thrust while lit (throttle 0 = off): 0 = fully throttleable
    slew_dps: float | None = None  # attitude turn rate limit (deg/s); None: the pointing follows the autopilot
    chute_drag_n: float = 0.0  # airless bodies: combined drag per m/s of speed once the chutes are out (N per m/s)
    chute_semi_cd_a_m2: float = 0.0  # atmospheres: combined Cd*A of the canopies while semi-deployed (small)
    chute_full_cd_a_m2: float = 0.0  # ...and once fully deployed (large)
    chute_full_deploy_s: float = 1.0  # semi -> full deployment delay (the stock chute's ~1 s)
    chute_count: int = 1  # parachutes exposed via parts.parachutes; the drag budgets are combined
    hull_cd_a_m2: float = 0.0  # Cd*A of the hull itself: air drag whether or not the chutes are out
    aero_arm_m: float = 0.0  # centre of pressure behind the centre of mass: > 0 weathercocks the nose
    inertia_kg_m2: float = 0.0  # rotational inertia about the lateral axis; 0: the pointing is kinematic
    control_torque_nm: float = 0.0  # reaction wheels plus engine gimbal: what may fight the airflow

    @property
    def has_chutes(self) -> bool:
        return self.chute_drag_n > 0.0 or self.chute_semi_cd_a_m2 > 0.0 or self.chute_full_cd_a_m2 > 0.0


@dataclass
class Result:
    contact: bool
    vertical_mps: float
    horizontal_mps: float
    time_s: float
    propellant_used_kg: float
    min_clearance_m: float  # lowest clearance before contact
    phase_log: list[tuple[float, str]] = field(default_factory=list)
    touchdown_reported: dict | None = None
    done_s: float | None = None  # game time at which the throttle law finished (None: it never did)
    done_detail: str | None = None
    throttle_after_contact: float = 0.0  # largest throttle commanded after contact
    wrong_way_throttle_s: float = 0.0  # throttle x seconds while pointed more than 90 deg off the command
    autopilot_engaged: bool = False  # at the end of the run
    sas: bool = False
    legs_h_m: float | None = None  # height of the lowest point when the legs were deployed
    attitude_report: str = ""  # DescentAttitude.finish

    @property
    def soft(self) -> bool:
        return self.contact and abs(self.vertical_mps) <= 2.5 and self.horizontal_mps <= 1.0


class _AutoPilot:
    def __init__(self):
        self.engaged = False
        self.disengaged = 0
        self.reference_frame = None
        self.target_roll = None
        self.target_direction: vec.Vec | None = None


class _Control:
    def __init__(self):
        self.legs = False
        self.sas = False
        self.throttle = 0.0


class _ChuteState:
    """Enum-like stub matching kRPC's named enums (state, safe_state)."""

    def __init__(self, name):
        self.name = name


class _Chute:
    """Parachute stub: a safe, stowed chute accepts deploy() and is soon in the airflow, like the
    real kRPC Parachute reports it. Deployment is staged — SEMI_DEPLOYED at once, DEPLOYED after
    Lander.chute_full_deploy_s — and the state follows sim.t, so the drag area grows on schedule."""

    def __init__(self, sim: "Sim"):
        self.sim = sim
        self.deployed_at: float | None = None
        self.safe_state = _ChuteState("SAFE")

    @property
    def state(self) -> _ChuteState:
        if self.deployed_at is None:
            return _ChuteState("STOWED")
        if self.sim.t - self.deployed_at >= self.sim.lander.chute_full_deploy_s:
            return _ChuteState("DEPLOYED")
        return _ChuteState("SEMI_DEPLOYED")

    def deploy(self) -> None:
        self.deployed_at = self.sim.t
        self.sim.chutes_deployed = True


class _Vessel:
    def __init__(self, sim: "Sim" | None = None):
        self.control = _Control()
        self.auto_pilot = _AutoPilot()
        self.position = self.velocity = self.direction = None  # read through _Ctx.stream

        class _Parts:
            all: list = []

        # chutes live on parts.parachutes, like kRPC exposes them (vessel.parts.parachutes)
        _Parts.parachutes = list(sim.chutes) if sim is not None else []
        self.parts = _Parts()


class _Ctx:
    """What the descent laws read from the reflex context."""

    def __init__(self, sim: "Sim"):
        self.sim = sim
        self.vessel = _Vessel(sim)
        self.brf = self.srf = None
        self.body = sim.body

    def stream(self, key, fn, *args):
        # 2D (x, z) equatorial plane -> kRPC body frame (x toward lon 0, y north, z toward lon 90 E)
        if key == "pos_brf":
            return (self.sim.pos[0], 0.0, self.sim.pos[1])
        if key == "vel_brf":
            return (self.sim.vel[0], 0.0, self.sim.vel[1])
        if key == "dir_brf":
            return (math.cos(self.sim.pointing), 0.0, math.sin(self.sim.pointing))
        raise KeyError(key)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Sim:
    def __init__(self, body: Body, lander: Lander, *, altitude_m: float, lon_deg: float,
                 horizontal_mps: float, vertical_mps: float, retrograde: bool = True,
                 pointing_off_deg: float = 0.0):
        self.body, self.lander = body, lander
        self.chutes_deployed = False  # flipped by the parachute stub when the guidance deploys
        self.chutes = ([_Chute(self) for _ in range(max(1, lander.chute_count))] if lander.has_chutes else [])
        r = body.radius_m + altitude_m
        a = math.radians(lon_deg)
        up = (math.cos(a), math.sin(a))
        # prograde = increasing longitude; retrograde orbits move toward decreasing longitude
        east = (-math.sin(a), math.cos(a))
        sgn = -1.0 if retrograde else 1.0
        self.pos = (r * up[0], r * up[1])
        self.vel = (vertical_mps * up[0] + sgn * horizontal_mps * east[0],
                    vertical_mps * up[1] + sgn * horizontal_mps * east[1])
        # the vessel's forward axis (angle in the x-z plane), pointing_off_deg from surface retrograde
        retro = math.atan2(-self.vel[1], -self.vel[0]) if math.hypot(*self.vel) > 1e-6 else a
        self.pointing = retro + math.radians(pointing_off_deg)
        self.mass = lander.mass_kg
        self.propellant = lander.propellant_kg
        self.situation = "flying"
        self.angle_rate = 0.0  # rad/s, only used when the lander has a torque model
        self.t = 0.0  # game time: the guidance's 1 s cadences and timers run on metrics['ut']

    # -- geometry ------------------------------------------------------------------------------
    def lon(self) -> float:
        return math.degrees(math.atan2(self.pos[1], self.pos[0]))

    def metrics(self) -> dict:
        r = math.hypot(*self.pos)
        up = (self.pos[0] / r, self.pos[1] / r)
        vs = self.vel[0] * up[0] + self.vel[1] * up[1]
        hvec = (self.vel[0] - vs * up[0], self.vel[1] - vs * up[1])
        hs = math.hypot(*hvec)
        alt = r - self.body.radius_m
        m = {"altitude": alt, "surface_altitude": alt - self.body.terrain(self.lon()),
                "vertical_speed": vs, "horizontal_speed": hs, "surface_speed": math.hypot(*self.vel),
                "dynamic_pressure": (0.5 * self.body.density(alt) * (self.vel[0] ** 2 + self.vel[1] ** 2)),
                "local_g": self.body.mu / r ** 2, "mass": self.mass,
                "available_thrust": self.lander.thrust_n if self.propellant > 0 else 0.0,
                "min_thrust": self.lander.min_thrust_n if self.propellant > 0 else 0.0,
                "latitude": 0.0, "longitude": self.lon(),
                "situation": self.situation, "periapsis_altitude": -1.0, "ut": self.t}
        # same rough stage Δv the telemetry probe reports (current stage = the lander's tank)
        prop, isp, mass = self.propellant, self.lander.isp_s, self.mass
        m["stage_propellant"] = prop
        m["stage_dv"] = isp * G0 * math.log(mass / (mass - prop)) if 0 < prop < mass else 0.0
        return m

    # -- dynamics ------------------------------------------------------------------------------
    def _slew(self, target: vec.Vec | None, dt: float) -> None:
        if target is None or vec.norm(target) < 1e-9:
            return
        want = math.atan2(target[2], target[0])
        if self.lander.inertia_kg_m2 > 0.0 and self.lander.control_torque_nm > 0.0:
            self._turn(want, dt)
            return
        if self.lander.slew_dps is None:
            self.pointing = want
            return
        step = math.radians(self.lander.slew_dps) * dt
        self.pointing += max(-step, min(step, _wrap(want - self.pointing)))

    def _turn(self, want: float, dt: float) -> None:
        """Turn the pointing toward `want` with a limited control torque against the airflow, instead of
        snapping it there: q·Cd·A acting at a centre of pressure behind the centre of mass weathercocks
        the nose into the velocity, so holding a commanded tilt at high q is what the control torque has
        to win. Behind the saturation the vessel goes where the air takes it, which is what the airless
        model cannot show (it lets any tilt hold at once)."""
        lander = self.lander
        inertia = lander.inertia_kg_m2
        hold = lander.control_torque_nm
        err = _wrap(want - self.pointing)
        kp = hold / math.radians(5.0)  # ~5 deg of error asks for the whole authority
        kd = 2.0 * math.sqrt(kp * inertia)  # about critically damped
        torque = max(-hold, min(hold, kp * err - kd * self.angle_rate))
        speed = math.hypot(*self.vel)
        if lander.aero_arm_m > 0.0 and speed > 0.01:
            alpha = _wrap(math.atan2(self.vel[1], self.vel[0]) - self.pointing)
            rho = self.body.density(math.hypot(*self.pos) - self.body.radius_m)
            force = 0.5 * rho * speed * speed * lander.hull_cd_a_m2
            torque += lander.aero_arm_m * force * math.sin(alpha)  # the nose follows the airflow
        self.angle_rate += torque / inertia * dt
        self.pointing += self.angle_rate * dt

    def _chute_cd_area(self) -> float:
        """Combined Cd*A of the canopies in the airflow: a small area while semi-deployed, the full
        area once deployed, so 'semi-deployed cannot brake, fully deployed can' falls out of the
        deployment staging instead of a single linear budget."""
        if not self.chutes:
            return 0.0
        total = 0.0
        for chute in self.chutes:
            state = chute.state.name
            if state == "DEPLOYED":
                total += self.lander.chute_full_cd_a_m2
            elif state == "SEMI_DEPLOYED":
                total += self.lander.chute_semi_cd_a_m2
        return total / len(self.chutes)

    def _drag(self, speed: float, altitude_m: float) -> float:
        """Drag force magnitude, opposing the velocity: quadratic dynamic pressure on the hull (and the
        canopy area, in an atmosphere), the old linear chute_drag_n budget on an airless body (no air to
        make dynamic pressure with)."""
        if self.body.atmosphere is not None:
            q_area = 0.5 * self.body.density(altitude_m) * speed * speed
            return q_area * (self.lander.hull_cd_a_m2 + self._chute_cd_area())
        return self.lander.chute_drag_n * speed if self.chutes_deployed else 0.0

    def _advance(self, thr: float, dt: float) -> None:
        if self.propellant > 0:
            frac = max(0.0, min(1.0, thr))
            # throttle 0 cuts the engine; a lit engine with a minimum thrust runs at its floor
            thrust = 0.0 if frac <= 0.0 else (
                self.lander.min_thrust_n + frac * (self.lander.thrust_n - self.lander.min_thrust_n))
        else:
            thrust = 0.0
        r = math.hypot(*self.pos)
        speed = math.hypot(*self.vel)
        drag = self._drag(speed, r - self.body.radius_m) if speed > 0.01 else 0.0
        drag_ax = -drag * self.vel[0] / speed / self.mass if drag else 0.0
        drag_az = -drag * self.vel[1] / speed / self.mass if drag else 0.0
        ax = -self.body.mu * self.pos[0] / r ** 3 + thrust / self.mass * math.cos(self.pointing) + drag_ax
        az = -self.body.mu * self.pos[1] / r ** 3 + thrust / self.mass * math.sin(self.pointing) + drag_az
        self.vel = (self.vel[0] + ax * dt, self.vel[1] + az * dt)
        self.pos = (self.pos[0] + self.vel[0] * dt, self.pos[1] + self.vel[1] * dt)
        burn = min(thrust / (self.lander.isp_s * G0) * dt, self.propellant)
        self.propellant -= burn
        self.mass -= burn

    def _clamp_to_ground(self) -> None:
        a = math.atan2(self.pos[1], self.pos[0])
        r = self.body.radius_m + self.body.terrain(self.lon()) - self.lander.bottom_m
        self.pos = (r * math.cos(a), r * math.sin(a))
        self.vel = (0.0, 0.0)

    # -- run -----------------------------------------------------------------------------------
    def freefall(self, *, dt: float = 0.02, t_max: float = 900.0) -> Result:
        """Drop the lander ballistically under gravity and chute drag only (no engine, no guidance),
        so the drag law can be measured apart from the control laws. The caller deploys the chutes
        first; contact ends the run and the result carries the arrival speeds."""
        prop0 = self.propellant
        while self.t < t_max:
            self._advance(0.0, dt)
            self.t += dt
            m = self.metrics()
            clearance = m["surface_altitude"] + self.lander.bottom_m
            if clearance <= 0.0:
                return Result(True, m["vertical_speed"], m["horizontal_speed"], self.t,
                              prop0 - self.propellant, clearance)
        m = self.metrics()
        return Result(False, m["vertical_speed"], m["horizontal_speed"], self.t,
                      prop0 - self.propellant, math.inf)

    def run(self, guide: DescentGuidance, *, dt: float = 0.05, t_max: float = 900.0) -> Result:
        """Fly the descent laws the way engine.fly does: start both laws and set the first throttle
        before the game runs; then every tick read the metrics, update attitude, then throttle, and
        stop when the throttle law reports it is done."""
        ctx = _Ctx(self)
        ap, control = ctx.vessel.auto_pilot, ctx.vessel.control
        guide.bottom = self.lander.bottom_m
        guide._bottom_at = math.inf  # the simulator's geometry is fixed
        tlaw = DescentThrottle(guide)
        alaw = DescentAttitude(tlaw)
        m = self.metrics()
        tlaw.start(ctx, m)
        alaw.start(ctx, m)
        thr = tlaw.update(ctx, m)
        prop0 = self.propellant
        res = Result(False, m["vertical_speed"], m["horizontal_speed"], 0.0, 0.0, math.inf,
                     [(0.0, guide.phase)])
        t = 0.0
        while t < t_max:
            if not res.contact:  # the game runs one tick under the commanded throttle and attitude
                if ap.engaged:
                    self._slew(ap.target_direction, dt)
                self._advance(thr, dt)
            t += dt
            self.t = t
            m = self.metrics()
            clearance = m["surface_altitude"] + self.lander.bottom_m
            if not res.contact and clearance <= 0.0:
                # contact: the game reports 'landed' with the speeds of the arrival, then the legs hold it
                res.contact, res.vertical_mps, res.horizontal_mps, res.time_s = \
                    True, m["vertical_speed"], m["horizontal_speed"], t
                res.propellant_used_kg = prop0 - self.propellant
                self.situation = m["situation"] = "landed"
                self._clamp_to_ground()
            elif not res.contact:
                res.min_clearance_m = min(res.min_clearance_m, clearance)
            legs_before = control.legs
            alaw.update(ctx, m)
            thr = tlaw.update(ctx, m)
            if control.legs and not legs_before:
                res.legs_h_m = clearance
            if res.phase_log[-1][1] != guide.phase:
                res.phase_log.append((round(t, 2), guide.phase))
            if res.contact:
                res.throttle_after_contact = max(res.throttle_after_contact, thr)
            elif thr > 0.0 and vec.angle_deg(ctx.stream("dir_brf", None), tlaw.commanded(ctx)) > 90.0:
                res.wrong_way_throttle_s += thr * dt
            done = tlaw.done(ctx, m)
            if done:
                res.done_s, res.done_detail = t, done
                break
        if not res.contact:
            m = self.metrics()
            res.vertical_mps, res.horizontal_mps, res.time_s = m["vertical_speed"], m["horizontal_speed"], t
            res.propellant_used_kg = prop0 - self.propellant
        res.touchdown_reported = guide.touchdown
        res.attitude_report = alaw.finish(ctx)
        res.autopilot_engaged, res.sas = ap.engaged, control.sas
        return res


def guidance(**overrides) -> DescentGuidance:
    """The guidance with the parameters the Mun showcase flights used, overridable."""
    args = dict(touchdown_mps=1.5, reserve=0.2, terminal_alt_m=150.0, terminal_rate=0.15, max_tilt_deg=30.0,
                tilt_gain_deg_per_mps=10.0, sink_gain=0.8, legs_alt_m=None, drift_max_mps=0.5, chutes=False,
                target=None, max_divert_m=5000.0)
    args.update(overrides)
    reserve = args.pop("reserve")
    return DescentGuidance(args.pop("touchdown_mps"), reserve, args.pop("terminal_alt_m"), args.pop("terminal_rate"),
                           args.pop("max_tilt_deg"), args.pop("tilt_gain_deg_per_mps"), args.pop("sink_gain"),
                           args.pop("legs_alt_m"), drift_max_mps=args.pop("drift_max_mps"),
                           chutes=args.pop("chutes"), target=args.pop("target"),
                           max_divert_m=args.pop("max_divert_m"))
