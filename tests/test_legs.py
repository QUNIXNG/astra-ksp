"""Landing legs: `Control.gear` is the action group, not the legs, and one toggle moves the set."""

from __future__ import annotations

from types import SimpleNamespace

from astra.legs import deploy_legs, leg_state, legs_down


class _Field:
    def __init__(self, value: str) -> None:
        self.name = "stateString"
        self.value = value


class _Event:
    """One action group: toggling any leg drives every leg, as measured in game."""

    def __init__(self, group: list[_Field]) -> None:
        self.name = "EventToggle"
        self.group = group
        self.fired = 0

    def trigger(self) -> None:
        self.fired += 1
        for field in self.group:
            field.value = "Deploying..."


def _part(name: str, state: str | None = "Deployed", group: list[_Field] | None = None,
          field_raises: bool = False) -> SimpleNamespace:
    if state is None:
        return SimpleNamespace(name=name, modules=[])
    field: _Field
    if field_raises:
        class _Angry(_Field):
            @property
            def value(self):  # noqa: D401 - a field that cannot be read
                raise RuntimeError("InvalidOperationException: part unreadable")

            @value.setter
            def value(self, new: str) -> None:
                self.__dict__["raw"] = new
        field = _Angry(state)
    else:
        field = _Field(state)
    if group is None:
        group = []
    group.append(field)
    module = SimpleNamespace(name="ModuleWheelDeployment", field_list=[field], event_list=[_Event(group)])
    other = SimpleNamespace(name="SomethingElse", field_list=[], event_list=[])
    return SimpleNamespace(name=name, modules=[other, module], _event=module.event_list[0], _field=field)


def _vessel(*parts: SimpleNamespace) -> SimpleNamespace:
    return SimpleNamespace(parts=SimpleNamespace(all=list(parts)))


def test_a_legs_state_comes_from_its_own_module_not_the_gear_switch():
    assert leg_state(_part("landingLeg1-2", "Deployed")) == "Deployed"
    assert leg_state(_part("landingLeg1-2", "Retracted")) == "Retracted"
    assert leg_state(_part("fuelTank", None)) is None, "a part that is not a leg has no state"
    assert leg_state(_part("landingLeg1-2", "Deployed", field_raises=True)) is None


def test_the_whole_set_is_toggled_once_even_when_every_leg_is_stowed():
    group: list[_Field] = []
    legs = [_part("landingLeg1-2", "Retracted", group) for _ in range(4)]
    ticks: list[float] = []

    def tick(seconds: float) -> None:
        ticks.append(seconds)
        for field in group:
            field.value = "Deployed"

    report = deploy_legs(_vessel(*legs), tick=tick)

    assert report["toggled"] is True
    assert sum(leg._event.fired for leg in legs) == 1, "four stowed legs are one toggle, not four"
    assert report["down"] == 4 and report["stowed"] == []
    assert ticks, "the animation is waited for"


def test_legs_already_down_are_left_alone():
    legs = [_part("landingLeg1-2", "Deployed") for _ in range(4)]

    report = deploy_legs(_vessel(*legs))

    assert report["toggled"] is False
    assert all(leg._event.fired == 0 for leg in legs), "toggling deployed legs retracts them"


def test_the_report_waits_for_the_animation_to_settle():
    group: list[_Field] = []
    leg = _part("landingLeg1-2", "Retracted", group)
    calls = {"n": 0}

    def tick(seconds: float) -> None:
        calls["n"] += 1
        if calls["n"] >= 3:
            for field in group:
                field.value = "Deployed"

    report = deploy_legs(_vessel(leg), tick=tick)

    assert calls["n"] == 3, "still Deploying... is not an answer"
    assert report["down"] == 1


def test_an_animation_that_never_finishes_is_reported_not_waited_on_forever():
    group: list[_Field] = []
    leg = _part("landingLeg1-2", "Retracted", group)
    calls = {"n": 0}

    def tick(seconds: float) -> None:
        calls["n"] += 1

    report = deploy_legs(_vessel(leg), tick=tick, timeout_s=2.0, poll_s=0.5)

    assert calls["n"] == 4
    assert report["down"] == 0 and report["stowed"] == ["landingLeg1-2"]


def test_a_craft_without_legs_reports_zero_instead_of_raising():
    assert deploy_legs(_vessel(_part("tank", None))) == {"legs": 0, "down": 0, "toggled": False, "stowed": []}
    assert legs_down(_vessel(_part("tank", None))) == 0
