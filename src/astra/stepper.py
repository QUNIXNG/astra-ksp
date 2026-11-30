"""Advance the sim in slices, so every stretch of flight ends at a decision point.

Tools already pause the game when they hand control back (see ``KSP.hold_for_deliberation``):
the reply is a decision boundary. This is the same boundary for the stretches no tool covers —
a descent being steered by hand, a coast, a burn whose remaining time is re-estimated every few
seconds.

The shortcut it exists to prevent is sleeping through a long stretch and reading the orbit
afterwards. That is how a circularisation burn once ran past its target into an escape
trajectory: nothing re-read the orbit while it burned, and the trigger it had been given
(``periapsis_altitude >= 78000``) cannot fire while a continuous prograde burn keeps raising the
apoapsis first. One slice, one reading, one decision.
"""

from __future__ import annotations

import time
from typing import Any

from astra.ksp import ksp
from astra.telemetry import probe

MAX_STEP_S = 600.0  # a slice longer than this is a stretch nobody is watching

# The metrics worth reading between slices: where the ship is, what it is doing to get there, and
# how much of the stack is left. Part temperatures and target data are slower and belong to
# telemetry's own call.
ROW_FIELDS = (
    "altitude",
    "surface_altitude",
    "speed",
    "vertical_speed",
    "apoapsis_altitude",
    "periapsis_altitude",
    "eccentricity",
    "stage",
    "mass",
    "throttle",
    "situation",
)


def step(seconds: float = 10.0, *, pause: bool = True, conn: Any = None) -> dict[str, Any]:
    """Let the game run for ``seconds`` of real time, then stop it and read the ship.

    ``pause=False`` leaves the sim running for a slice that is already known to be safe.
    The metrics come back with the reply, so the next slice can be chosen without another call.
    """
    seconds = float(seconds)
    if not 0.0 < seconds <= MAX_STEP_S:
        raise ValueError(f"seconds must be inside (0, {MAX_STEP_S:g}], got {seconds:g}")
    k = conn or ksp()
    k.require_flight()
    if k.paused:
        k.set_paused(False)
    started = time.monotonic()
    try:
        time.sleep(seconds)
    finally:
        if pause:
            k.set_paused(True)
    m = probe().read()
    return {
        "slept_s": round(time.monotonic() - started, 2),
        "paused": k.paused,
        "ut": m.get("ut"),
        "state": {name: m.get(name) for name in ROW_FIELDS},
    }


def _km(value: Any) -> str:
    return "  n/a" if not isinstance(value, (int, float)) or value != value else f"{value / 1000:7.2f}"


def _num(value: Any, width: int = 6) -> str:
    return " " * (width - 3) + "n/a" if not isinstance(value, (int, float)) or value != value else f"{value:{width}.1f}"


def format_line(result: dict[str, Any], index: int = 0) -> str:
    """One line per slice: enough to decide the next one at a glance."""
    s = result.get("state") or {}
    parts = [
        f"#{index + 1} t+{result.get('slept_s', 0):5.1f}s ut {_num(result.get('ut'), 10).strip():>10}",
        f"alt {_km(s.get('altitude'))} km",
        f"sfc {_km(s.get('surface_altitude'))} km",
        f"v {_num(s.get('speed'))}",
        f"vs {_num(s.get('vertical_speed'))}",
        f"apo {_km(s.get('apoapsis_altitude'))}",
        f"peri {_km(s.get('periapsis_altitude'))}",
        f"e {_num(s.get('eccentricity'), 5)}",
        f"st {s.get('stage', '?')}",
    ]
    mass = s.get("mass")
    if isinstance(mass, (int, float)) and mass == mass:
        parts.append(f"{mass / 1000:6.2f} t")
    throttle = s.get("throttle")
    if isinstance(throttle, (int, float)) and throttle == throttle:
        parts.append(f"thr {throttle:4.2f}")
    parts.append(str(s.get("situation") or "?"))
    if result.get("paused"):
        parts.append("[paused]")
    return "  ".join(parts)
