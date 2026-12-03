"""Landing legs: read what they are actually doing, and move them exactly once.

Three things were measured on a live craft, and all three are easy to get wrong:

* `Control.gear` is the gear *action group*, not the legs. A craft on the pad reports
  `control.gear == False` with every leg `Deployed`, and MechJeb lowers legs without touching that
  switch — so it is useless as a state check, and setting it on a craft whose legs are already out
  sends Retract.
* A leg's own state is a `stateString` field on its `ModuleWheelDeployment`, and it passes through
  `Deploying...` before it reads `Deployed`.
* Toggling *one* leg moves *all* of them: they share the action group. Toggling each stowed leg in
  turn therefore deploys the set and immediately retracts it again.
"""

from __future__ import annotations

import time
from typing import Any, Callable

_LEG_MODULE = "ModuleWheelDeployment"
_STATE_FIELD = "stateString"


def _leg_module(part: Any) -> Any:
    for module in getattr(part, "modules", None) or []:
        if getattr(module, "name", None) == _LEG_MODULE:
            return module
    return None


def leg_state(part: Any) -> str | None:
    """`"Deployed"`, `"Retracted"`, an in-between state like `"Deploying..."`, or None if it is not a leg."""
    module = _leg_module(part)
    if module is None:
        return None
    for field in getattr(module, "field_list", None) or []:
        if getattr(field, "name", None) == _STATE_FIELD:
            try:
                value = field.value
            except Exception:  # noqa: BLE001 - a field we cannot read is the same as no field
                return None
            return str(value) if value is not None else None
    return None


def _down(state: str | None) -> bool:
    """Settled down. `Deploying...` is not: an animation in flight has not put the leg anywhere yet."""
    text = str(state or "").lower()
    return text.startswith(("deploy", "extend")) and not _moving(state)


def _moving(state: str | None) -> bool:
    return bool(state) and "ing" in str(state).lower()


_PARTS_CACHE_TTL_S = 5.0  # wall-clock age a cached leg-part sweep may reach before it is redone


def leg_parts(vessel: Any, max_age_s: float = _PARTS_CACHE_TTL_S) -> list[Any]:
    """Every part that *is* a leg, whether or not its state can be read right now.

    Identifying legs by a successful state read would hide a leg whose field throws: the craft would look
    like it has three legs instead of four, or none at all, and `deploy_legs` would happily report "no
    landing legs". Presence is decided by the module; the state is a separate question.

    The sweep costs several RPCs per part, and on a live craft it can outlast a deploy animation
    (~2.2 s): an animation that finishes mid-sweep reads as settled afterwards, the moving-state guard
    misses it and the next toggle reverses the legs. So the result is cached on the vessel object and
    reused while younger than `max_age_s` AND the part count is unchanged (staging/docking invalidates
    it); pass `max_age_s=0` to force a fresh sweep. Callers that already hold leg parts can hand them
    to `deploy_legs` directly.
    """
    cache = getattr(vessel, "_astra_leg_parts", None)
    now = time.monotonic()
    if cache is not None and max_age_s > 0 and now - cache[1] < max_age_s:
        try:
            if len(vessel.parts.all) == cache[2]:
                return cache[0]
        except Exception:  # noqa: BLE001 - a count we cannot read is not worth a cache hit
            pass
    parts = [part for part in getattr(vessel.parts, "all", None) or [] if _leg_module(part) is not None]
    try:
        vessel._astra_leg_parts = (parts, now, len(vessel.parts.all))
    except Exception:  # noqa: BLE001 - caching is an optimization, never a requirement
        pass
    return parts


def legs_down(vessel: Any) -> int:
    """How many legs report themselves extended (0 when the craft has none or none can be read)."""
    return sum(1 for part in leg_parts(vessel) if _down(leg_state(part)))


def _toggle(part: Any) -> bool:
    module = _leg_module(part)
    for event in getattr(module, "event_list", None) or []:
        if getattr(event, "name", None) == "EventToggle":
            event.trigger()
            return True
    return False


def _settle(parts: list[Any], tick: Callable[[float], None] | None, timeout_s: float, poll_s: float) -> list[str | None]:
    """Let an animation already in flight finish; returns the states afterwards."""
    states: list[str | None] = [leg_state(part) for part in parts]
    if tick is None or not any(_moving(state) for state in states):
        return states
    waited = 0.0
    while waited < timeout_s and any(_moving(state) for state in states):
        tick(poll_s)
        waited += poll_s
        states = [leg_state(part) for part in parts]
    return states


def deploy_legs(vessel: Any, tick: Callable[[float], None] | None = None,
                timeout_s: float = 8.0, poll_s: float = 0.4,
                parts: list[Any] | None = None) -> dict[str, Any]:
    """Deploy legs if any are stowed, then report every leg's state.

    Order matters and was measured: an animation already running is allowed to finish **before** anything is
    toggled (one toggle drives the whole set, so toggling mid-animation reverses it), and a leg whose state
    cannot be read stops the whole thing—toggling a set you cannot see is how a craft ends up landing on its
    belly.

    `tick(seconds)` must advance the sim with the game unpaused: the deploy animation needs continuous
    physics time, and a pause mid-animation leaves the legs where they were. Without `tick` the report is
    what the legs say immediately, which is not settled. In that mode pass `parts` (a leg list you
    already hold) or rely on `leg_parts`'s short-lived cache: the fewer RPCs between the call and the
    first state read, the more likely the moving-state guard catches an animation in flight instead of
    toggling a set whose animation just finished behind the sweep.
    """
    parts = leg_parts(vessel) if parts is None else parts
    report: dict[str, Any] = {"legs": len(parts), "down": 0, "toggled": False, "stowed": [], "unknown": []}
    if not parts:
        return report
    names = [getattr(part, "name", "?") for part in parts]
    states = _settle(parts, tick, timeout_s, poll_s)
    unknown = [name for name, state in zip(names, states) if state is None]
    if unknown:
        # A leg we cannot see is not a leg that is missing, and it is not a leg we may move blind either.
        report.update({"down": sum(1 for state in states if _down(state)), "unknown": unknown})
        report["stowed"] = [name for name, state in zip(names, states) if state is not None and not _down(state)]
        report["note"] = (
            f"{len(unknown)} of {len(parts)} legs could not be read ({', '.join(unknown[:4])}), so nothing was "
            "toggled: the legs may already be out, and one toggle drives the whole set"
        )
        return report
    if any(_moving(state) for state in states):
        report.update({"down": sum(1 for state in states if _down(state))})
        report["stowed"] = [name for name, state in zip(names, states) if not _down(state)]
        report["note"] = f"the legs were still moving after {timeout_s:g} s, so nothing was toggled"
        return report
    if any(not _down(state) for state in states):
        # One toggle moves the whole set; toggling per-leg deploys then retracts.
        report["toggled"] = _toggle(parts[0])
        if report["toggled"] and tick is not None:
            waited = 0.0
            while waited < timeout_s:
                tick(poll_s)
                waited += poll_s
                states = [leg_state(part) for part in parts]
                if not any(_moving(state) for state in states):
                    break
    report["down"] = sum(1 for state in states if _down(state))
    report["stowed"] = [name for name, state in zip(names, states) if not _down(state)]
    _mirror_gear(vessel, report, len(parts))
    return report


def _mirror_gear(vessel: Any, report: dict[str, Any], count: int) -> None:
    """Sync the gear action group with the legs' real state.

    EventToggle moves the legs but leaves `control.gear` untouched, so a deployed set still reads
    "gear up" to anything watching the action group. Mirror it: all down -> True, all up -> False.
    """
    if report["down"] == count and count > 0:
        want = True
    elif report["down"] == 0 and report.get("toggled"):
        want = False
    else:
        return
    try:
        control = getattr(vessel, "control", None)
        if control is not None and control.gear != want:
            control.gear = want
            report["gear_synced"] = want
    except Exception:  # noqa: BLE001 - a control surface we cannot write is not worth a crash
        pass
