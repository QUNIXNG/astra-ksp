"""One engine mode of a part: thrust, Isp curve, propellants, gimbal.

Split out of astra.craft.catalog; that module re-exports it as the public surface.
"""

from __future__ import annotations
from dataclasses import dataclass
from typing import Any
from astra.craft.curves import FloatCurve

G0 = 9.80665

@dataclass
class EngineMode:
    id: str
    module: str
    engine_type: str
    thrust_vac_kn: float
    min_thrust_kn: float
    isp_curve: list[list[float]]  # [[pressure_atm, isp_s, (in, out)]...]
    propellants: list[dict[str, Any]]  # [{name, ratio, flow_mode?, ignore_for_isp?}]
    throttle_locked: bool = False
    gimbal_deg: float = 0.0

    def isp(self, pressure_atm: float = 0.0) -> float:
        return FloatCurve(self.isp_curve)(pressure_atm) if self.isp_curve else 0.0

    @property
    def isp_vac(self) -> float:
        return self.isp(0.0)

    @property
    def isp_asl(self) -> float:
        return self.isp(1.0)

    def thrust_kn(self, pressure_atm: float = 0.0) -> float:
        """KSP keeps fuel flow constant, so thrust scales with Isp: F(p) = F_vac * Isp(p) / Isp(0)."""
        vac = self.isp_vac
        return self.thrust_vac_kn * self.isp(pressure_atm) / vac if vac > 0 else 0.0

    @property
    def mass_flow_tps(self) -> float:
        """Propellant mass flow at full throttle, tonnes per second."""
        return self.thrust_vac_kn / (self.isp_vac * G0) if self.isp_vac > 0 else 0.0

    @property
    def propellant_names(self) -> list[str]:
        return [p["name"] for p in self.propellants]

    @property
    def air_breathing(self) -> bool:
        return "IntakeAir" in self.propellant_names
