"""Terrain sampling by region and under the ground track.

Split out of astra.tools.compute; the public surface is re-exported there.
"""
from astra.errors import AstraError
from astra.errors import NotConnected
from astra.registry import tool
from pydantic import Field
from typing import Annotated
from typing import Any
from typing import Literal
import math
from astra.tools.slide_rule.bodies import _finite, _load_terrain, _need, _record_max_terrain
from astra.tools.slide_rule.planning import _paused
from astra.tools.slide_rule import bodies


# ---------------------------------------------------------------------------------------------
# terrain


@tool("compute")
def compute_terrain(
    mode: Annotated[Literal["region", "ground_track"], Field(description="region: a lat/lon box (whole body when the ranges are omitted); ground_track: under the active vessel's predicted path between two UTs.")],
    body: Annotated[str | None, Field(description="Body to sample (region mode). Omit for the active vessel's body.")] = None,
    lat_range_deg: Annotated[tuple[float, float] | None, Field(description="[south, north] latitude, deg (region). Omit for -90..90.")] = None,
    lon_range_deg: Annotated[tuple[float, float] | None, Field(description="[west, east] longitude, deg (region). Omit for -180..180.")] = None,
    step_deg: Annotated[float | None, Field(description="Grid spacing, deg (region); 1 deg = 10.5 km on Kerbin, 3.5 km on the Mun. Omit for ~10,000 samples. Each sample costs ~0.2 ms (Space Center) to ~0.6 ms (flight).", gt=0)] = None,
    ut_start: Annotated[float | None, Field(description="Track start UT (ground_track). Omit for now.")] = None,
    ut_end: Annotated[float | None, Field(description="Track end UT (ground_track); clipped at the next SOI change.")] = None,
    samples: Annotated[int | None, Field(description="Points along the track (ground_track). Omit for one per ~5 s (100-2000).", ge=2, le=20000)] = None,
) -> dict:
    """Sample terrain height (body.surface_height) over a region or under the predicted ground track.

    region: max/min terrain and where, with the sample spacing (true peaks can be higher than the
    sampled maximum). A whole-body scan updates the shared per-body maximum (also used by body_info
    and the other compute tools) when it finds a higher peak; offline, a whole-body request returns
    that cached value. ground_track: the vessel's
    altitude above the terrain along its current conic (body rotation included, no drag), the
    minimum clearance and where, and the first predicted ground contact if the path hits the surface.
    """
    _finite(lat_range_deg=lat_range_deg, lon_range_deg=lon_range_deg, step_deg=step_deg, ut_start=ut_start,
            ut_end=ut_end)
    if mode == "region":
        _need(ut_start is None and ut_end is None and samples is None, "ut_start/ut_end/samples belong to ground_track")
        return _terrain_region(body, lat_range_deg or (-90.0, 90.0), lon_range_deg or (-180.0, 180.0), step_deg,
                               whole=lat_range_deg is None and lon_range_deg is None)
    _need(body is None and lat_range_deg is None and lon_range_deg is None and step_deg is None,
          "body/lat_range_deg/lon_range_deg/step_deg belong to region mode")
    _need(ut_end is not None, "ground_track needs ut_end")
    return _terrain_track(ut_start, ut_end, samples)


def _terrain_region(body: str | None, lat_rng: tuple[float, float], lon_rng: tuple[float, float],
                    step: float | None, whole: bool) -> dict:
    _need(-90 <= lat_rng[0] <= lat_rng[1] <= 90, "lat_range_deg must be [south, north] within -90..90")
    _need(lon_rng[1] >= lon_rng[0] and lon_rng[1] - lon_rng[0] <= 360, "lon_range_deg must be [west, east], at most 360 wide")
    link = bodies._live_link()
    if link is None:
        terrain = {k.lower(): (k, v) for k, v in _load_terrain().items()}
        if whole and body and body.strip().lower() in terrain:
            name, entry = terrain[body.strip().lower()]
            return {"body": name, "max_terrain_m": entry["max_m"],
                    "max_at": {"lat_deg": entry.get("lat_deg"), "lon_deg": entry.get("lon_deg")},
                    "note": entry.get("method"), "source": f"cache {bodies._terrain_file()} (game not reachable)"}
        raise NotConnected("terrain sampling needs the game", "start KSP with a save loaded (game_status)")
    try:
        b = link.body(body) if body else link.body()
    except KeyError as exc:
        raise AstraError(str(exc).strip("'\""), "use a body name as KSP spells it") from exc
    lat_span, lon_span = lat_rng[1] - lat_rng[0], lon_rng[1] - lon_rng[0]
    if step is None:
        step = max(0.01, math.sqrt(max(lat_span, 1e-9) * max(lon_span, 1e-9) / 10_000.0))
    n_lat, n_lon = int(lat_span / step) + 1, int(lon_span / step) + (0 if lon_span >= 360 else 1)
    _need(n_lat * n_lon <= 200_000, f"{n_lat * n_lon} samples is too many", "use a coarser step_deg or a smaller box")
    hi, lo = (-math.inf, 0.0, 0.0), (math.inf, 0.0, 0.0)
    for i in range(n_lat):
        lat = lat_rng[0] + i * step
        for j in range(n_lon):
            lon = lon_rng[0] + j * step
            h = b.surface_height(lat, lon)
            if h > hi[0]:
                hi = (h, lat, lon)
            if h < lo[0]:
                lo = (h, lat, lon)
    spacing = math.radians(step) * b.equatorial_radius
    out = {"body": b.name, "max_terrain_m": hi[0], "max_at": {"lat_deg": hi[1], "lon_deg": hi[2]},
           "min_terrain_m": lo[0], "min_at": {"lat_deg": lo[1], "lon_deg": lo[2]},
           "samples": n_lat * n_lon, "step_deg": step, "spacing_m": spacing,
           "note": "sampled grid: true peaks between samples can be higher; below 0 = below sea level/datum"}
    if whole:
        kept, updated = _record_max_terrain(b.name, {
            "max_m": hi[0], "lat_deg": hi[1], "lon_deg": hi[2], "samples": n_lat * n_lon,
            "method": f"{step:.3g} deg whole-body grid ({spacing:.0f} m spacing, compute_terrain); a lower bound"})
        out["body_max_terrain"] = {**kept, "updated_cache": updated}
    return out


def _terrain_track(ut_start: float | None, ut_end: float, samples: int | None) -> dict:
    k = bodies.ksp()
    v = k.vessel()
    # Paused, so the body cannot turn between the clock read and the samples: the longitude
    # correction below assumes `now` is the orientation position_at uses.
    with _paused(k):
        o = v.orbit
        b = o.body
        now = k.sc.ut
        t0 = now if ut_start is None else ut_start
        _need(ut_end > t0, "ut_end must be after ut_start")
        t_soi = o.time_to_soi_change
        t1 = min(ut_end, now + t_soi) if math.isfinite(t_soi) else ut_end
        _need(t1 > t0, f"the trajectory leaves {b.name}'s SOI at UT {now + t_soi:.0f}, before ut_start",
              "sample a window inside the current SOI")
        n = samples or int(min(2000, max(100, (t1 - t0) / 5.0)))
        frame = b.reference_frame
        period = b.rotational_period
        radius = b.equatorial_radius
        pts: list[dict] = []
        for i in range(n):
            ut = t0 + (t1 - t0) * i / (n - 1)
            x, y, z = o.position_at(ut, frame)
            rn = math.sqrt(x * x + y * y + z * z)
            lat = math.degrees(math.asin(y / rn))
            # the frame is the body's CURRENT orientation; the ground moves east by the rotation since now
            lon = (math.degrees(math.atan2(z, x)) - 360.0 * (ut - now) / period + 180.0) % 360.0 - 180.0
            ground = b.surface_height(lat, lon)
            pts.append({"ut": ut, "lat_deg": lat, "lon_deg": lon, "terrain_m": ground, "altitude_m": rn - radius,
                        "clearance_m": rn - radius - ground})
    worst = min(pts, key=lambda p: p["clearance_m"])
    highest = max(pts, key=lambda p: p["terrain_m"])
    out: dict[str, Any] = {"body": b.name, "ut_start": t0, "ut_end": t1, "samples": n,
                           "max_terrain_m": highest["terrain_m"], "max_terrain_at": highest,
                           "min_clearance_m": worst["clearance_m"], "min_clearance_at": worst}
    if t1 < ut_end:
        out["note"] = "clipped at the SOI change"
    hit = next((i for i, p in enumerate(pts) if p["clearance_m"] < 0), None)
    if hit is not None:
        a = pts[hit - 1] if hit > 0 else pts[hit]
        c = pts[hit]
        f = a["clearance_m"] / (a["clearance_m"] - c["clearance_m"]) if a is not c else 0.0
        out["first_ground_contact"] = {k2: a[k2] + f * (c[k2] - a[k2]) for k2 in ("ut", "lat_deg", "lon_deg", "terrain_m")}
        out["first_ground_contact"]["note"] = "vacuum conic, no drag; interpolated between samples"
    stride = max(1, n // 40)
    out["track"] = [{k2: p[k2] for k2 in ("ut", "lat_deg", "lon_deg", "terrain_m", "clearance_m")} for p in pts[::stride]]
    return out
