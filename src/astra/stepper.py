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

A slice is measured in **game** seconds, not wall-clock seconds. Under time warp the two differ by
the warp factor, and the slices where the difference matters (a 5 s burn, a final descent) are
exactly the ones where a wall-clock :func:`time.sleep` would overshoot the whole burn.
"""

from __future__ import annotations

import time
from typing import Any

from astra.errors import AstraError
from astra.ksp import ksp
from astra.telemetry import probe

MAX_STEP_S = 600.0  # a slice longer than this is a stretch nobody is watching
POLL_S = 0.05  # how often the slice re-reads the clock while it runs
MIN_POLL_S = 0.02  # never spin faster than this, whatever the warp factor suggests
STALL_S = 3.0  # wall seconds without the clock moving before the slice gives up
MAX_OVERSHOOT = 0.25  # a slice may land this much (fraction) past its target before the warp is called too coarse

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


def _warp(k: Any) -> int:
    """The current time-warp factor.

    Unreadable is refused, not assumed to be 1: the whole point of aiming the poll at `remaining / warp` is
    that a 50 ms nap under warp covers many game seconds, so guessing 1x turns the guard off exactly when it
    matters. Either attribute alone is enough — they are both 0/1 when the corresponding warp is off.
    """
    read: list[int] = []
    for attr in ("rails_warp_factor", "physics_warp_factor"):
        try:
            read.append(int(getattr(k.sc, attr)))
        except Exception:  # noqa: BLE001 - try the other one before giving up
            continue
    if not read:
        raise AstraError(
            "cannot read the time-warp factor, so a slice cannot be sized safely",
            "this is refused rather than assumed to be 1x: drop the warp yourself (space_center.rails_warp_factor "
            "= 0) or check that kRPC still answers /state, then step again",
        )
    return max(1, *read)


def _advance(k: Any, seconds: float, poll_s: float) -> tuple[float, float, int, float]:
    """Run until UT has advanced ``seconds``; returns (ut, game_s, warp seen, overshoot_s)."""
    start_ut = float(k.sc.ut)
    stalled_since = time.monotonic()
    last_ut = start_ut
    warp = 1
    while True:
        ut = float(k.sc.ut)
        elapsed = ut - start_ut
        if elapsed >= seconds - 1e-6:
            over = elapsed - seconds
            tolerated = max(seconds * MAX_OVERSHOOT, 0.5)
            if over > tolerated:
                # One poll ran past the end: the slice is not a decision boundary any more, and continuing from
                # a reading taken this far off is how a correction gets sized for the wrong orbit.
                raise AstraError(
                    f"the slice overshot by {over:.1f} game seconds ({seconds:g} s asked, {elapsed:.1f} s passed) "
                    f"at {warp}x time warp",
                    "the game is paused here: check the orbit before deciding anything, and drop the warp "
                    "(space_center.rails_warp_factor = 0) if the next slice has to be fine",
                )
            return ut, elapsed, warp, over
        now = time.monotonic()
        if ut > last_ut + 1e-9:
            last_ut = ut
            stalled_since = now
        elif now - stalled_since > STALL_S:
            raise AstraError(
                f"the sim stopped advancing {STALL_S:g} s into the slice (UT still {start_ut:.1f})",
                "the game is paused or cannot unpause: check ASTRA_PAUSE_STYLE, and that the bridge "
                "and KSP's pause menu are not fighting over the pause (POST /mj-status is not needed; "
                "GET /pause reports paused and pauseMenuOpen)",
            )
        warp = _warp(k)
        # The warp may also rise *during* the slice. Reporting the overshoot afterwards cannot undo a burn that
        # already ran long, so refuse the moment the poll stops being fine enough — the same bound the caller
        # checked against before the slice started.
        if warp * MIN_POLL_S > seconds * MAX_OVERSHOOT:
            raise AstraError(
                f"time warp rose to {warp}x mid-slice: one poll now covers {warp * MIN_POLL_S:g} game seconds "
                f"of a {seconds:g} s slice",
                "the slice was stopped rather than completed: drop the warp (space_center.rails_warp_factor = 0) "
                "and step again from the current UT",
            )
        remaining = seconds - elapsed
        # Under warp one poll can cover many game seconds, so aim the sleep at what is left.
        nap = min(poll_s, remaining / warp) if warp > 1 else poll_s
        time.sleep(max(nap, MIN_POLL_S))

def step(seconds: float = 10.0, *, pause: bool = True, conn: Any = None, poll_s: float = POLL_S) -> dict[str, Any]:
    """Let the game run for ``seconds`` of **game** time, then stop it and read the ship.

    ``pause=False`` leaves the sim running for a slice that is already known to be safe. With
    ``pause=True`` the game is **always** paused when this returns, whether or not it was running before: a
    slice that ended with the clock moving is useless as a decision boundary.
    The metrics come back with the reply, so the next slice can be chosen without another call.
    """
    seconds = float(seconds)
    if not 0.0 < seconds <= MAX_STEP_S:
        raise ValueError(f"seconds must be inside (0, {MAX_STEP_S:g}], got {seconds:g}")
    k = conn or ksp()
    k.require_flight()
    if k.pause_style == "none":
        raise AstraError(
            "astra step cannot run with ASTRA_PAUSE_STYLE=none: it has to resume the sim and stop it "
            "again, and that policy forbids touching the pause",
            "set ASTRA_PAUSE_STYLE=silent (no menu, ESC does nothing) or menu (KSP's own pause menu)",
        )
    resumed = bool(k.paused)
    # Read the warp *before* letting go of the pause: if it cannot be read, the slice is never started and the
    # game stays exactly as it was found. Reading it after unpausing leaves a running sim behind every raise.
    warp = _warp(k)
    # A slice cannot be finer than one poll: at 1000x the shortest poll already covers 20 game seconds, so a
    # five-second slice would be reported as twenty and quietly overshoot whatever it aimed at.
    if warp * MIN_POLL_S > seconds * MAX_OVERSHOOT:
        raise AstraError(
            f"time warp {warp}x is too coarse for a {seconds:g} s slice: one poll already covers "
            f"{warp * MIN_POLL_S:g} game seconds",
            "drop the warp first (fly_warp, or space_center.rails_warp_factor = 0), or ask for a longer slice",
        )
    if resumed:
        k.set_paused(False)
    started = time.monotonic()
    try:
        ut, game_s, warp, overshoot = _advance(k, seconds, float(poll_s))
    finally:
        if pause and (resumed or not k.paused):
            k.set_paused(True)
    m = probe().read()
    return {
        "slept_s": round(time.monotonic() - started, 2),
        "game_s": round(game_s, 2),
        "overshoot_s": round(overshoot, 2),
        "warp": warp,
        "paused": k.paused,
        "ut": ut,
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
        f"#{index + 1} +{result.get('game_s', 0):5.1f}s game/{result.get('slept_s', 0):5.1f}s wall",
        f"ut {_num(result.get('ut'), 10).strip():>10}",
        f"alt {_km(s.get('altitude'))} km",
        f"sfc {_km(s.get('surface_altitude'))} km",
        f"v {_num(s.get('speed'))}",
        f"vs {_num(s.get('vertical_speed'))}",
        f"apo {_km(s.get('apoapsis_altitude'))}",
        f"peri {_km(s.get('periapsis_altitude'))}",
        f"e {_num(s.get('eccentricity'), 5)}",
        f"st {s.get('stage', '?')}",
    ]
    warp = result.get("warp")
    if isinstance(warp, int) and warp > 1:
        parts.append(f"warp {warp}x")
    over = result.get("overshoot_s")
    if isinstance(over, (int, float)) and over > 0.05:
        parts.append(f"+{over:.1f}s over")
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
