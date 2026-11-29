"""KSP FloatCurve (a Unity AnimationCurve) and the raw key helpers around it.

Split out of astra.craft.catalog; that module re-exports it as the public surface.
"""

from __future__ import annotations
from astra.craft.confignode import parse_floats
from dataclasses import dataclass
from dataclasses import field
from typing import Any
import bisect
import math

@dataclass
class FloatCurve:
    """KSP FloatCurve (a Unity AnimationCurve): Hermite segments, clamped at both ends.

    Keys are ``[time, value]`` or ``[time, value, inTangent, outTangent]``. Keys with tangents (the
    live prefab curve from the bridge, or a cfg ``key = t v in out``) are used exactly, as Unity's
    AnimationCurve does: a segment is a cubic Hermite spline, and a segment whose tangent is infinite
    (``None`` here: the bridge writes non-finite numbers as JSON null) is a step holding the left
    key's value. Keys without tangents get Unity's ``AddKey(time, value)`` auto tangents, computed
    once when each key is inserted (in file order): the slope towards the neighbours present at that
    moment; a lone first key stays flat.
    """

    keys: list[list[float]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self._t: list[float] = []
        self._k: list[list[float]] = []  # [t, v, in, out]
        for key in self.keys:
            t, v = float(key[0]), float(key[1])
            i = bisect.bisect_right(self._t, t)
            self._t.insert(i, t)
            if len(key) >= 4:
                self._k.insert(i, [t, v, _tangent(key[2]), _tangent(key[3])])
                continue
            self._k.insert(i, [t, v, 0.0, 0.0])
            n = len(self._k)
            if n < 2:
                continue
            if i == 0:
                m = _slope(self._k[0], self._k[1])
            elif i == n - 1:
                m = _slope(self._k[i - 1], self._k[i])
            else:
                m = 0.5 * _slope(self._k[i - 1], self._k[i]) + 0.5 * _slope(self._k[i], self._k[i + 1])
            self._k[i][2] = self._k[i][3] = m

    def __call__(self, x: float) -> float:
        k = self._k
        if not k:
            return 0.0
        if math.isnan(x):
            return math.nan  # an unknown pressure has no Isp; never index past the keys
        if x <= k[0][0]:
            return k[0][1]
        if x >= k[-1][0]:
            return k[-1][1]
        i = bisect.bisect_right(self._t, x) - 1
        (t0, v0, _, m0), (t1, v1, m1, _) = k[i], k[i + 1]
        if not (math.isfinite(m0) and math.isfinite(m1)):
            return v0  # Unity: an infinite tangent makes the segment a step
        dt = t1 - t0
        s = (x - t0) / dt
        s2, s3 = s * s, s * s * s
        return ((2 * s3 - 3 * s2 + 1) * v0 + (s3 - 2 * s2 + s) * m0 * dt
                + (-2 * s3 + 3 * s2) * v1 + (s3 - s2) * m1 * dt)


def _tangent(x: Any) -> float:
    """A key tangent; JSON null (the bridge's spelling of a non-finite number) means infinite."""
    if x is None:
        return math.inf
    try:
        t = float(x)
    except (TypeError, ValueError):
        return math.inf
    return math.inf if math.isnan(t) else t


def curve_keys(raw: Any) -> list[list[float]]:
    """Normalize curve keys from the bridge or a cache: each key a list ``[t, v]`` or
    ``[t, v, in, out]`` (numbers, numeric strings, or null tangents), or a ``"t v [in out]"`` string.
    Keys without a finite time and value are skipped."""
    out: list[list[float]] = []
    for key in raw if isinstance(raw, (list, tuple)) else []:
        if isinstance(key, str):
            vals: list[Any] = parse_floats(key)
        elif isinstance(key, (list, tuple)):
            vals = list(key)
        else:
            continue
        try:
            t, v = float(vals[0]), float(vals[1])
        except (IndexError, TypeError, ValueError):
            continue
        if not (math.isfinite(t) and math.isfinite(v)):
            continue
        out.append([t, v, _tangent(vals[2]), _tangent(vals[3])] if len(vals) >= 4 else [t, v])
    return out


def _slope(a: list[float], b: list[float]) -> float:
    dt = b[0] - a[0]
    return (b[1] - a[1]) / dt if dt else 0.0
