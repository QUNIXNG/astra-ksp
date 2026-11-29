"""Body constants, the local cache, and the live-link helper.

Split out of astra.tools.compute; the public surface is re-exported there.
"""
from astra.config import CONFIG
from astra.errors import AstraError
from astra.errors import NotConnected
from astra.ksp import KSP
from astra.ksp import ksp
from astra.physics.orbits import KeplerOrbit
from dataclasses import dataclass
from dataclasses import field
from datetime import datetime
from datetime import timezone
from pathlib import Path
from typing import Any
from typing import Iterator
import contextlib
import json
import math
import os


KERBIN_DAY_S = 21600.0  # the unit of every *_days argument (a 6-hour Kerbin day)
_DEG = math.degrees

# ---------------------------------------------------------------------------------------------
# body constants: live kRPC or the local cache


@dataclass
class Body:
    name: str
    mu: float
    radius: float
    soi: float
    rotational_period: float
    parent: str | None
    satellites: list[str]
    has_atmosphere: bool
    atmosphere_depth: float
    surface_gravity: float
    has_solid_surface: bool
    atmosphere: list[list[float]] = field(default_factory=list)  # [alt_m, pressure_pa, density_kgpm3]
    orbit: dict | None = None
    max_terrain_m: float | None = None
    max_terrain_note: str | None = None
    read_utc: str | None = None

    @property
    def equator_speed(self) -> float:
        return math.tau * self.radius / abs(self.rotational_period) if self.rotational_period else 0.0

    def kepler(self, parent_mu: float) -> KeplerOrbit:
        if not self.orbit:
            raise AstraError(f"{self.name} has no orbit (it is the star)")
        o = self.orbit
        return KeplerOrbit(parent_mu, o["sma_m"], o["eccentricity"], o["inclination_rad"], o["lan_rad"],
                           o["argpe_rad"], o["mean_anomaly_at_epoch_rad"], o["epoch_s"])

    @classmethod
    def from_record(cls, rec: dict, terrain: dict | None = None) -> "Body":
        return cls(
            name=rec["name"], mu=rec["mu_m3ps2"], radius=rec["radius_m"],
            soi=math.inf if rec.get("soi_m") is None else rec["soi_m"],
            rotational_period=rec["rotational_period_s"], parent=rec.get("parent"),
            satellites=list(rec.get("satellites", [])), has_atmosphere=rec["has_atmosphere"],
            atmosphere_depth=rec.get("atmosphere_depth_m", 0.0), surface_gravity=rec["surface_gravity_mps2"],
            has_solid_surface=rec.get("has_solid_surface", True), atmosphere=rec.get("atmosphere_profile", []),
            orbit=rec.get("orbit"), max_terrain_m=terrain["max_m"] if terrain else None,
            max_terrain_note=terrain.get("method") if terrain else None, read_utc=rec.get("read_utc"))


def _read_body(b: Any) -> dict:
    """All constants of one kRPC CelestialBody as a cache record (about 20-50 RPCs)."""
    o = b.orbit
    soi = b.sphere_of_influence
    rec: dict[str, Any] = {
        "name": b.name, "mu_m3ps2": b.gravitational_parameter, "radius_m": b.equatorial_radius,
        "soi_m": soi if math.isfinite(soi) else None, "rotational_period_s": b.rotational_period,
        "parent": o.body.name if o is not None else None, "satellites": [s.name for s in b.satellites],
        "has_atmosphere": b.has_atmosphere, "atmosphere_depth_m": b.atmosphere_depth if b.has_atmosphere else 0.0,
        "surface_gravity_mps2": b.surface_gravity, "has_solid_surface": b.has_solid_surface,
        "read_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    if b.has_atmosphere:
        depth, n = b.atmosphere_depth, 16
        rec["atmosphere_profile"] = [[h, b.pressure_at(h), b.density_at(h)]
                                     for h in (depth * i / (n - 1) for i in range(n))]
    if o is not None:
        rec["orbit"] = {"sma_m": o.semi_major_axis, "eccentricity": o.eccentricity,
                        "inclination_rad": o.inclination, "lan_rad": o.longitude_of_ascending_node,
                        "argpe_rad": o.argument_of_periapsis, "mean_anomaly_at_epoch_rad": o.mean_anomaly_at_epoch,
                        "epoch_s": o.epoch}
    return rec


def _cache_file() -> Path:
    return Path(CONFIG.cache_dir) / "bodies.json"


def _load_cache() -> dict[str, dict]:
    try:
        return json.loads(_cache_file().read_text(encoding="utf-8")).get("bodies", {})
    except (OSError, ValueError):
        return {}


def _write_json(path: Path, data: Any) -> None:
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
        os.replace(tmp, path)
    except OSError:
        pass  # caches are a convenience; never fail a calculation over one


def _merge_cache(records: dict[str, dict]) -> None:
    """Merge freshly read body records into the cache file."""
    _write_json(_cache_file(), {"format": 1, "bodies": {**_load_cache(), **records}})


def _terrain_file() -> Path:
    """Per-body maximum terrain, shared with observe.body_info: {body: {max_m, lat_deg, lon_deg, samples, method}}."""
    return Path(CONFIG.cache_dir) / "terrain.json"


def _load_terrain() -> dict[str, dict]:
    try:
        return json.loads(_terrain_file().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _record_max_terrain(name: str, entry: dict) -> tuple[dict, bool]:
    """Store a sampled body maximum if it beats the cached one (every sampled maximum is a lower
    bound of the true peak, so the higher value is strictly better). Returns (kept entry, updated)."""
    cache = _load_terrain()
    old = cache.get(name)
    if old is not None and old.get("max_m", -math.inf) >= entry["max_m"]:
        return old, False
    cache[name] = entry
    _write_json(_terrain_file(), cache)
    return entry, True


def _live_link() -> KSP | None:
    """The game link if kRPC answers right now, else None. One quick probe (``KSP.try_conn``): never
    retries, never waits for the game to start."""
    k = ksp()
    try:
        return k if k.try_conn(timeout=0.5) is not None else None
    except NotConnected:  # try_conn swallows this today; stay offline-safe if that ever changes
        return None


def _match(name: str, known: list[str]) -> str:
    for k in known:
        if k.lower() == name.strip().lower():
            return k
    raise AstraError(f"unknown body {name!r}", f"known bodies: {', '.join(sorted(known))}")


class BodyBook:
    """Body constants for one tool call: live from kRPC when reachable, else the local cache."""

    def __init__(self, link: KSP | None):
        self.link = link
        self.cache = _load_cache()
        self.terrain = _load_terrain()
        self.fresh: dict[str, dict] = {}
        self._krpc_bodies: dict | None = None
        self.live_error: str | None = None

    @property
    def live(self) -> bool:
        return self.link is not None and self.live_error is None

    def get(self, name: str) -> Body:
        if self.live:
            try:
                if self._krpc_bodies is None:
                    self._krpc_bodies = self.link.sc.bodies
                key = _match(name, list(self._krpc_bodies))
                if key not in self.fresh:
                    self.fresh[key] = _read_body(self._krpc_bodies[key])
                return Body.from_record(self.fresh[key], self.terrain.get(key))
            except AstraError:
                raise
            except Exception as exc:  # noqa: BLE001 — link dropped mid-call: use the cache instead
                self.live_error = f"{type(exc).__name__}: {exc}"
        if not self.cache:
            raise AstraError("no body constants available: the game is not reachable and nothing is cached",
                             "load a save in KSP once (any scene); compute tools then cache every body they read")
        key = _match(name, list(self.cache))
        return Body.from_record(self.cache[key], self.terrain.get(key))

    def source(self) -> str:
        if self.live:
            return "live game (kRPC)"
        why = f" (live read failed: {self.live_error})" if self.live_error else " (game not reachable)"
        return f"cache {_cache_file()}{why}"

    def save(self) -> None:
        if self.fresh:
            _merge_cache(self.fresh)


@contextlib.contextmanager
def _bodies() -> Iterator[BodyBook]:
    book = BodyBook(_live_link())
    yield book
    book.save()


def _terrain_warning(b: Body, alt: float, what: str) -> str | None:
    if alt < 0:
        return f"{what} {alt:.0f} m is below {b.name}'s datum (sea level): the trajectory intersects the body"
    if b.has_atmosphere and alt < b.atmosphere_depth:
        return f"{what} {alt:.0f} m is inside the atmosphere (top at {b.atmosphere_depth:.0f} m): drag will change the orbit"
    if b.max_terrain_m is not None and alt < b.max_terrain_m:
        return f"{what} {alt:.0f} m is below the highest sampled terrain ({b.max_terrain_m:.0f} m): check the ground track with compute_terrain"
    return None


def _need(cond: bool, message: str, hint: str | None = None) -> None:
    if not cond:
        raise AstraError(message, hint)


def _node_args(ut: float, prograde: float, normal: float, radial: float) -> dict:
    """The four numbers node_create takes, returned ready to pass through unchanged.

    Copied out of a result by hand, four floats are four chances to put the burn somewhere else; the
    plan id catches that at ignition, but not retyping it at all is better.
    """
    return {"ut": ut, "prograde_mps": prograde, "normal_mps": normal, "radial_mps": radial}


def _finite(**values: Any) -> None:
    """Reject NaN/inf arguments up front (pydantic accepts them): they would otherwise surface as a
    bare ValueError deep in the physics, or as nonsense such as a node at UT = inf."""
    for name, v in values.items():
        items = v if isinstance(v, (tuple, list)) else (v,)
        _need(all(x is None or math.isfinite(x) for x in items), f"{name} must be finite, got {v!r}",
              "pass ordinary numbers (no NaN or infinity)")


def _physics(fn, *args, hint: str | None = None, **kwargs):
    """Call a physics function, turning its ValueError into an AstraError the crew can act on."""
    try:
        return fn(*args, **kwargs)
    except ValueError as exc:
        raise AstraError(str(exc), hint or "check the inputs against the tool description") from exc
