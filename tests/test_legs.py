"""Landing legs: `Control.gear` is the action group, not the legs, and one toggle moves the set."""

from __future__ import annotations

from types import SimpleNamespace

from astra.legs import deploy_legs, leg_parts, leg_state, legs_down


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
    assert deploy_legs(_vessel(_part("tank", None))) == {
        "legs": 0, "down": 0, "toggled": False, "stowed": [], "unknown": [],
    }
    assert legs_down(_vessel(_part("tank", None))) == 0


def test_a_leg_whose_state_cannot_be_read_is_counted_and_never_toggled_blind():
    """Four legs, three unreadable, must not read as "one leg" or "no legs" — and must not be toggled."""
    group: list[_Field] = []
    legs = [_part("landingLeg1-2", "Retracted", group)]
    legs += [_part("landingLeg1-2", "Deployed", group, field_raises=True) for _ in range(3)]

    report = deploy_legs(_vessel(*legs), tick=lambda seconds: None)

    assert report["legs"] == 4, "presence comes from the module, not from a successful read"
    assert len(report["unknown"]) == 3
    assert report["toggled"] is False, "one toggle drives the set, so an unreadable leg stops it"
    assert "nothing was" in report["note"]
    assert sum(leg._event.fired for leg in legs) == 0


def test_an_animation_already_in_flight_is_waited_for_before_anything_is_toggled():
    group: list[_Field] = []
    legs = [_part("landingLeg1-2", "Deploying...", group) for _ in range(4)]
    fired_at_tick: list[int] = []
    calls = {"n": 0}

    def tick(seconds: float) -> None:
        calls["n"] += 1
        fired_at_tick.append(sum(leg._event.fired for leg in legs))
        if calls["n"] >= 2:
            for field in group:
                field.value = "Deployed"

    report = deploy_legs(_vessel(*legs), tick=tick)

    assert all(count == 0 for count in fired_at_tick), "a toggle mid-deploy would retract the set"
    assert report["toggled"] is False and report["down"] == 4
    assert report["unknown"] == [] and report["stowed"] == []


def test_one_leg_moving_and_another_stowed_settles_first_then_toggles_once():
    group: list[_Field] = []
    moving = _part("landingLeg1-2", "Deploying...", group)
    stowed = _part("landingLeg1-2", "Retracted", group)
    calls = {"n": 0}
    fired: list[int] = []

    def tick(seconds: float) -> None:
        calls["n"] += 1
        fired.append(sum(part._event.fired for part in (moving, stowed)))
        if calls["n"] == 2:
            moving._field.value = "Deployed"
        if calls["n"] >= 3:
            for field in group:
                field.value = "Deployed"

    report = deploy_legs(_vessel(moving, stowed), tick=tick)

    assert fired[0] == 0 and fired[1] == 0, "nothing is toggled while the set is still moving"
    assert report["toggled"] is True
    assert report["down"] == 2


def test_leg_parts_are_cached_within_the_ttl_and_invalidated_by_part_count():
    """Observation mode calls deploy_legs repeatedly; re-enumerating legs over kRPC each time can
    outlast a deploy animation (~2.2 s), so the moving-state guard misses it and the next call
    toggles a set whose animation just finished. The sweep is cached on the vessel object instead."""
    legs = [_part("landingLeg1-2", "Retracted") for _ in range(2)]

    class _CountingParts:
        def __init__(self):
            self._all = list(legs)
            self.reads = 0

        @property
        def all(self):
            self.reads += 1
            return self._all

        @all.setter
        def all(self, value):
            self._all = value

    class _V:
        def __init__(self):
            self.parts = _CountingParts()

    vessel = _V()

    first = leg_parts(vessel)
    assert first == legs
    seed_reads = vessel.parts.reads  # seed: enumerate legs + read the count to remember it

    second = leg_parts(vessel)
    assert second == legs
    assert vessel.parts.reads == seed_reads + 1, "a cache hit costs one cheap count check, not a re-enumerate"

    vessel.parts.all = list(legs) + [_part("fuelTank", None)]  # staging/docking: count changed
    after_change = vessel.parts.reads
    leg_parts(vessel)
    assert vessel.parts.reads > after_change + 1, "a changed part count forces a fresh sweep (count + enumerate)"

    before = vessel.parts.reads
    leg_parts(vessel, max_age_s=0)
    assert vessel.parts.reads > before + 1, "max_age_s=0 forces a fresh sweep even on a fresh cache"


def test_deploy_legs_accepts_a_caller_supplied_part_list():
    """A caller holding fresh leg parts (e.g. from a snapshot just taken) can hand them over, so no
    re-enumeration opens a window for an in-flight animation to finish before the state guard reads."""
    legs = [_part("landingLeg1-2", "Retracted") for _ in range(2)]
    vessel = _vessel()  # deliberately empty: without `parts` this would report no legs at all

    report = deploy_legs(vessel, parts=legs)

    assert report["legs"] == 2 and report["toggled"] is True and report["stowed"] == ["landingLeg1-2"] * 2, report
