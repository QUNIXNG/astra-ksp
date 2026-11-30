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


def leg_parts(vessel: Any) -> list[Any]:
    return [part for part in getattr(vessel.parts, "all", None) or [] if leg_state(part) is not None]


def legs_down(vessel: Any) -> int:
    """How many legs report themselves extended (0 when the craft has none)."""
    return sum(1 for part in leg_parts(vessel) if _down(leg_state(part)))


def _toggle(part: Any) -> bool:
    module = _leg_module(part)
    for event in getattr(module, "event_list", None) or []:
        if getattr(event, "name", None) == "EventToggle":
            event.trigger()
            return True
    return False


def deploy_legs(vessel: Any, tick: Callable[[float], None] | None = None,
                timeout_s: float = 8.0, poll_s: float = 0.4) -> dict[str, Any]:
    """Deploy legs if any are stowed, then report every leg's state.

    `tick(seconds)` must advance the sim with the game unpaused: the deploy animation needs continuous
    physics time, and a pause mid-animation leaves the legs where they were. Without `tick` the report
    is what the legs say immediately after the toggle, which is not settled.
    """
    parts = leg_parts(vessel)
    report: dict[str, Any] = {"legs": len(parts), "down": 0, "toggled": False, "stowed": []}
    if not parts:
        return report
    states = [leg_state(part) for part in parts]
    stowed_now = [state for state in states if not _down(state) and not _moving(state)]
    if stowed_now:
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
    report["stowed"] = [getattr(part, "name", "?") for part, state in zip(parts, states) if not _down(state)]
    return report
