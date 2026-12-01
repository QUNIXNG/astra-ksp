"""Stop conditions for reflexes, written by the AI.

A trigger list is any-of. Each entry is either a metric comparison
``{"metric": "apoapsis_altitude", "op": ">=", "value": 80000}`` or an event
``{"event": "flameout"}``. Metric names are those in `astra.telemetry.METRICS`.
"""

from __future__ import annotations

import math
import operator
from dataclasses import dataclass
from typing import Any, Callable

from astra.errors import AstraError
from astra.telemetry import METRICS

OPS: dict[str, Callable[[Any, Any], bool]] = {
    ">=": operator.ge, "<=": operator.le, ">": operator.gt, "<": operator.lt,
    "==": operator.eq, "!=": operator.ne,
}

EVENTS = {
    "flameout": "an active engine ran dry (debounced)",
    "all_engines_out": "every active engine is dry or no engine is producing thrust while throttled up",
    "staged": "a stage was activated (by auto_stage or an autopilot)",
    "part_lost": "parts disappeared without a staging event (breakup, crash)",
    "soi_change": "the vessel entered another body's sphere of influence",
    "situation_change": "the vessel's situation changed (e.g. flying -> sub_orbital)",
    "landed": "situation became landed or splashed",
    "apoapsis_passed": "the vessel passed apoapsis (time_to_apoapsis jumped up)",
    "periapsis_passed": "the vessel passed periapsis",
    "node_passed": "the next maneuver node's time was reached",
}

# Metrics that need slower (RPC-backed) reads; the engine refreshes them only when used.
EXTENDED = {"next_periapsis_altitude", "node_time_to", "node_remaining_dv", "target_distance", "target_speed",
            "part_count", "electric_charge", "stage_propellant", "stage_dv", "max_temp_fraction"}


@dataclass
class Trigger:
    spec: dict
    metric: str | None = None
    op: str | None = None
    value: Any = None
    event: str | None = None

    def describe(self) -> str:
        if self.event:
            return f"event {self.event}"
        return f"{self.metric} {self.op} {self.value}"

    def check(self, m: dict, events: list[dict]) -> str | None:
        if self.event:
            for e in events:
                if e["type"] == self.event or (self.event == "landed" and e["type"] == "landed"):
                    return f"event {self.event}: {e.get('detail', '')}".strip()
            return None
        v = m.get(self.metric)
        if v is None or (isinstance(v, float) and math.isnan(v)):
            return None
        try:
            hit = OPS[self.op](v, self.value)
        except TypeError:
            return None
        return f"{self.metric} {self.op} {self.value} (now {v:.6g})" if hit and isinstance(v, (int, float)) \
            else (f"{self.metric} {self.op} {self.value} (now {v})" if hit else None)


def parse_until(specs: list[dict] | None) -> list[Trigger]:
    out: list[Trigger] = []
    for spec in specs or []:
        if not isinstance(spec, dict):
            raise AstraError(f"trigger must be an object, got {spec!r}",
                             'e.g. {"metric": "apoapsis_altitude", "op": ">=", "value": 75000} or {"event": "flameout"}')
        if "event" in spec:
            ev = spec["event"]
            if ev not in EVENTS:
                raise AstraError(f"unknown event {ev!r}", f"events: {sorted(EVENTS)}")
            out.append(Trigger(spec, event=ev))
            continue
        metric, op, value = spec.get("metric"), spec.get("op"), spec.get("value")
        if metric not in METRICS:
            raise AstraError(f"unknown metric {metric!r}", f"metrics: {sorted(METRICS)}")
        if op not in OPS:
            raise AstraError(f"unknown op {op!r} in trigger on {metric}", f"ops: {sorted(OPS)}")
        if value is None:
            raise AstraError(f"trigger on {metric} needs a value")
        out.append(Trigger(spec, metric=metric, op=op, value=value))
    return out


def needs_extended(triggers: list[Trigger]) -> bool:
    return any(t.metric in EXTENDED for t in triggers if t.metric)


class TriggerWatch:
    """在 reflex 运行期间记录每个 metric 判据的逼近轨迹，超时时解释它为什么一直没触发。

    背景：`fly_until(until=[periapsis >= 78000], attitude=prograde)` 连烧时远点先到无穷大、
    判据永不触发的真实事故——超时退出时 AI 往往只会延长超时再烧一次。这里在超时收尾时对
    每个未触发的判据给一个诊断（verdict）：

    - ``diverged``：指标出现 inf（本段已把轨道烧坏，别再延长超时）；
    - ``away``：曾经更接近过，现在反而更远了（方向烧反）；
    - ``stalled``：整段基本没动（油门没推、姿态不对或指标根本不受当前控制影响）；
    - ``slow``：方向对，但按观测速率剩下的时间远超本段已飞时长。

    只做提示、不做停止决定：hints 附在 stopped_by.criterion_hints，行为不变。
    """

    AWAY_MARGIN = 0.05          # 退步超过初始距离的 5% 才算“远离”，滤掉噪声
    SLOW_FACTOR = 3.0           # 剩余时间超过已飞时长的 3 倍才算“按当前速率够不着”
    STALLED_FRACTION = 0.001    # 整段关闭的 gap 不足初始 gap 的 0.1% 视为停滞（与单位无关）

    def __init__(self, triggers: list[Trigger]):
        self.triggers = [t for t in triggers if t.metric]
        self.rec: dict[str, dict] = {}

    def _signed_gap(self, t: Trigger, v: float) -> float:
        """距触发的有符号距离：>0 表示未满足，越小越接近。==/!= 没有“逼近”概念。"""
        if t.op in (">=", ">"):
            return float(t.value) - v
        if t.op in ("<=", "<"):
            return v - float(t.value)
        return float("nan")

    def note(self, m: dict) -> None:
        for t in self.triggers:
            v = m.get(t.metric)
            if not isinstance(v, (int, float)) or isinstance(v, bool):
                continue
            rec = self.rec.setdefault(t.metric, {"diverged": False, "n": 0, "first": None,
                                                 "best": None, "last": None})
            if math.isinf(v):
                rec["diverged"] = True
                continue
            if math.isnan(v):
                continue
            gap = self._signed_gap(t, float(v))
            if math.isnan(gap):
                continue
            rec["n"] += 1
            rec["first"] = gap if rec["first"] is None else rec["first"]
            rec["last"] = gap
            if rec["best"] is None or abs(gap) < abs(rec["best"]):
                rec["best"] = gap

    def hints(self, game_s: float) -> list[dict]:
        out: list[dict] = []
        if game_s <= 0:
            return out
        for t in self.triggers:
            rec = self.rec.get(t.metric)
            if not rec or rec["n"] < 2 or rec["last"] is None or rec["first"] is None \
                    or rec["best"] is None:
                continue
            hint = {"metric": t.metric, "op": t.op, "value": t.value,
                    "first_gap": rec["first"], "last_gap": rec["last"], "verdict": None,
                    "detail": ""}
            if rec["diverged"]:
                hint["verdict"] = "diverged"
                hint["detail"] = (f"{t.metric} reached infinity during the burn; the orbit left the "
                                  "regime the criterion assumes. Re-plan from the final state.")
            elif rec["last"] > rec["best"] + self.AWAY_MARGIN * max(abs(rec["first"]), 1e-9):
                hint["verdict"] = "away"
                hint["detail"] = (f"{t.metric} was closer at some point (gap {rec['best']:.6g}) than "
                                  f"now (gap {rec['last']:.6g}); the control law is moving it away.")
            else:
                closed = rec["first"] - rec["last"]
                if closed <= self.STALLED_FRACTION * max(rec["first"], 1e-9):
                    hint["verdict"] = "stalled"
                    hint["detail"] = (f"{t.metric} barely moved toward the criterion in "
                                      f"{game_s:.1f} game s; throttle/attitude are not moving it.")
                else:
                    rate = closed / game_s
                    remaining = rec["last"] / rate
                    if remaining > self.SLOW_FACTOR * game_s:
                        hint["verdict"] = "slow"
                        hint["detail"] = (f"{t.metric} is closing at {rate:.6g}/game s, but needs "
                                          f"~{remaining:.0f} more game s — {remaining / game_s:.1f}x "
                                          "this segment. Re-plan instead of just extending the timeout.")
            if hint["verdict"]:
                out.append(hint)
        return out
