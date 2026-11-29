"""What a part is: its resources, attach nodes, and the physical model behind PartInfo.

Split out of astra.craft.catalog; that module re-exports it as the public surface.
"""

from __future__ import annotations
from dataclasses import asdict
from dataclasses import dataclass
from dataclasses import field
from typing import Any
import math
import re
from astra.craft.enginemode import EngineMode

ENGINE_MODULES = ("ModuleEngines", "ModuleEnginesFX")
DECOUPLER_MODULES = ("ModuleDecouple", "ModuleAnchoredDecoupler")
STAGED_MODULES = ENGINE_MODULES + DECOUPLER_MODULES + ("ModuleParachute", "ModuleProceduralFairing",
                                                      "LaunchClamp", "ModuleSimpleAdjustableFairing")

ROLES: dict[str, str] = {
    "command_pod": "crewed command pod or cockpit (ModuleCommand, crew > 0)",
    "probe_core": "uncrewed control core (ModuleCommand, no crew)",
    "liquid_engine": "liquid-fuel rocket engine (LF/Ox or LF-only)",
    "solid_booster": "solid rocket motor (burns its own SolidFuel, cannot throttle)",
    "jet_engine": "air-breathing engine (needs IntakeAir)",
    "ion_engine": "electric engine burning XenonGas",
    "monoprop_engine": "engine burning MonoPropellant",
    "decoupler": "stack decoupler or separator",
    "radial_decoupler": "radial decoupler for side-mounted boosters or pods",
    "heat_shield": "ablative heat shield",
    "docking_port": "docking port",
    "parachute": "parachute",
    "fairing": "procedural fairing base",
    "launch_clamp": "launch clamp",
    "landing_leg": "landing leg",
    "wheel": "wheel",
    "rcs_thruster": "RCS thruster block",
    "reaction_wheel": "reaction wheel",
    "control_surface": "active aerodynamic control surface",
    "aero_surface": "fin or wing (lifting surface)",
    "nose_cone": "aerodynamic nose cone",
    "fuel_tank": "liquid-fuel tank (LF/Ox or LF-only)",
    "monoprop_tank": "MonoPropellant tank",
    "xenon_tank": "XenonGas tank",
    "ore_tank": "Ore tank",
    "battery": "battery (ElectricCharge only)",
    "solar_panel": "solar panel",
    "generator": "RTG, fuel cell or converter",
    "antenna": "antenna",
    "science": "science instrument or lab",
    "crew_cabin": "crew cabin without command capability",
    "adapter": "structural adapter between diameters",
    "structural": "structural part",
    "cargo": "cargo bay, service bay or inventory container",
    "fuel_line": "fuel duct (feeds one part from another)",
    "intake": "air intake",
    "avionics": "SAS/avionics unit without command capability",
    "radiator": "radiator",
    "drill": "ore drill",
    "light": "light",
    "ladder": "ladder",
    "robotics": "hinge, piston, rotor or servo",
    "flag": "flag decal part",
    "other": "anything else",
}

PROPELLANT_FAMILIES = {
    "LFO": {"LiquidFuel", "Oxidizer"},
    "LF": {"LiquidFuel"},
    "Solid": {"SolidFuel"},
    "Mono": {"MonoPropellant"},
    "Xenon": {"XenonGas"},
    "Air": {"IntakeAir"},
}

@dataclass
class ResourceDef:
    name: str
    density_t: float  # tonnes per unit
    flow_mode: str
    unit_cost: float = 0.0


@dataclass
class AttachNode:
    id: str
    pos: list[float]  # metres, part-local
    dir: list[float]  # unit vector; stack nodes point away from the part (srf: geometry.srf_target_sign)
    size: int = 1
    known: bool = True  # False: defined by a model transform (NODE{}), position not in the cfg

    @property
    def diameter_m(self) -> float:
        return node_size_diameter(self.size)


@dataclass
class PartInfo:
    name: str  # live AvailablePart name (dotted), as written in .craft files
    cfg_name: str = ""
    title: str = ""
    title_en: str = ""
    category: str = ""
    role: str = "other"
    cost: float = 0.0
    mass_t: float = 0.0  # dry
    crew: int = 0
    bulkhead: list[str] = field(default_factory=list)
    tags: str = ""
    tech_required: str = ""
    nodes: list[AttachNode] = field(default_factory=list)
    srf_node: AttachNode | None = None
    attach_rules: dict[str, bool] = field(default_factory=dict)
    crossfeed: bool = True  # effective default (crossfeed toggle state when the part has one)
    crossfeed_toggle: bool = False
    stageable: bool = False
    staging_icon: str = ""
    resources: dict[str, dict[str, float]] = field(default_factory=dict)  # {name: {amount, max, density_t}}
    engines: list[EngineMode] = field(default_factory=list)
    decoupler: dict[str, Any] | None = None
    parachute: dict[str, Any] | None = None
    command: dict[str, Any] | None = None
    reaction_wheel: dict[str, float] | None = None
    modules: list[str] = field(default_factory=list)  # prefab module order
    wheel_type: str = ""  # ModuleWheelBase wheelType (LEG for landing legs)
    variants: list[dict[str, Any]] = field(default_factory=list)  # [{name, nodes: [AttachNode...]}]
    bounds: dict[str, list[float]] | None = None  # {size: [x,y,z], center: [x,y,z]}, part-local
    outer_face_m: float | None = None  # learned: distance to the outward face of a radially mounted part
    com_offset: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    max_temp: float = 0.0
    skin_max_temp: float = 0.0
    crash_tolerance: float = 0.0
    loaded: bool | None = None  # present in the running game's part list (None: unknown)
    source: str = "cfg"
    cfg_mass_t: float | None = None  # the cfg 'mass' when a live value replaced it

    # -- derived ------------------------------------------------------------------------------

    def node(self, node_id: str) -> AttachNode | None:
        return next((n for n in self.nodes if n.id == node_id), None)

    @property
    def wet_mass_t(self) -> float:
        return self.mass_t + sum(r["amount"] * r["density_t"] for r in self.resources.values())

    @property
    def diameters_m(self) -> list[float]:
        """Distinct stack diameters from the bulkhead profiles (falls back to node sizes)."""
        ds = sorted({d for d in (bulkhead_diameter(b) for b in self.bulkhead) if d})
        if not ds:
            ds = sorted({n.diameter_m for n in self.nodes})
        return ds

    @property
    def radius_m(self) -> float:
        """Best estimate of the body radius about the part's +Y axis."""
        if self.srf_node is not None:
            x, _, z = self.srf_node.pos
            dx, dy, dz = self.srf_node.dir
            if abs(dy) < 0.3 and math.hypot(x, z) > 0.05:
                return math.hypot(x, z)
        if self.bounds:
            sx, _, sz = self.bounds["size"]
            if sx > 0 and sz > 0:
                return max(sx, sz) / 2
        ds = self.diameters_m
        return ds[-1] / 2 if ds else 0.625

    @property
    def surface_attachable(self) -> bool:
        return bool(self.attach_rules.get("srfAttach")) and self.srf_node is not None

    @property
    def propellant_family(self) -> str:
        """LFO / LF / Solid / Mono / Xenon / Air for engines and tanks; '' otherwise."""
        names = set(self.engines[0].propellant_names) if self.engines else set(self.resources)
        for fam in ("Air", "Solid", "Xenon", "LFO", "LF", "Mono"):
            need = PROPELLANT_FAMILIES[fam]
            if fam == "LF" and "Oxidizer" in names:
                continue
            if need <= names:
                return fam
        return ""

    def summary(self) -> dict[str, Any]:
        """Compact row for search results."""
        row: dict[str, Any] = {
            "name": self.name, "title": self.title_en or self.title, "role": self.role,
            "diameters_m": self.diameters_m, "mass_t": self.mass_t, "wet_mass_t": self.wet_mass_t,
            "cost": self.cost,
        }
        if self.title_en and self.title and self.title != self.title_en:
            row["title_local"] = self.title
        if self.crew:
            row["crew"] = self.crew
        caps = {k: v["max"] for k, v in self.resources.items() if v["max"] > 0}
        if caps:
            row["resources"] = caps
        if self.engines:
            e = self.engines[0]
            row.update(thrust_vac_kn=e.thrust_vac_kn, thrust_asl_kn=e.thrust_kn(1.0),
                       isp_vac_s=e.isp_vac, isp_asl_s=e.isp_asl,
                       propellants={p["name"]: p["ratio"] for p in e.propellants})
            if len(self.engines) > 1:
                row["modes"] = [m.id or m.engine_type for m in self.engines]
        row["nodes"] = [n.id for n in self.nodes]
        row["surface_attachable"] = self.surface_attachable
        if self.stageable:
            row["stageable"] = True
        if self.loaded is False:
            row["loaded"] = False
        return row

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> PartInfo:
        d = dict(d)
        d["nodes"] = [AttachNode(**n) for n in d.get("nodes", [])]
        d["srf_node"] = AttachNode(**d["srf_node"]) if d.get("srf_node") else None
        d["engines"] = [EngineMode(**e) for e in d.get("engines", [])]
        d["variants"] = [{"name": v["name"], "nodes": [AttachNode(**n) for n in v.get("nodes", [])]}
                         for v in d.get("variants", [])]
        known = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in d.items() if k in known})


def node_size_diameter(size: int) -> float:
    return 0.625 if size <= 0 else 1.25 * size


def bulkhead_diameter(token: str) -> float | None:
    t = token.strip().lower()
    m = re.fullmatch(r"size(\d+)(?:p(\d+))?", t)
    if m:
        whole = int(m.group(1))
        frac = float("0." + m.group(2)) if m.group(2) else 0.0
        return 0.625 if whole == 0 and not frac else 1.25 * (whole + frac)
    return {"mk2": 1.5, "mk3": 3.75}.get(t)


def live_name(cfg_name: str) -> str:
    """cfg/persistence names use '_' where the loaded AvailablePart name uses '.'."""
    return cfg_name.replace("_", ".")


def classify(p: PartInfo) -> str:
    mods = set(p.modules)
    cat = p.category.lower()
    if "ModuleCommand" in mods:
        return "command_pod" if p.crew > 0 else "probe_core"
    if p.engines:
        names = {n for e in p.engines for n in e.propellant_names}
        primary = set(p.engines[-1].propellant_names) if len(p.engines) > 1 else names
        if "SolidFuel" in names:
            return "solid_booster"
        if "IntakeAir" in primary:
            return "jet_engine"
        if "XenonGas" in names:
            return "ion_engine"
        if names and names <= {"MonoPropellant"}:
            return "monoprop_engine"
        return "liquid_engine"
    if "LaunchClamp" in mods:
        return "launch_clamp"
    if "ModuleAblator" in mods and ("ModuleDecouple" in mods or "heat" in p.name.lower() or cat == "thermal"):
        return "heat_shield"
    if p.decoupler:
        return "radial_decoupler" if p.decoupler["radial"] else "decoupler"
    if "ModuleDockingNode" in mods:
        return "docking_port"
    if "ModuleParachute" in mods:
        return "parachute"
    if "ModuleProceduralFairing" in mods or "ModuleSimpleAdjustableFairing" in mods:
        return "fairing"
    if p.wheel_type == "LEG":
        return "landing_leg"
    if "ModuleWheelBase" in mods:
        return "wheel"
    if mods & {"ModuleRCS", "ModuleRCSFX"}:
        return "rcs_thruster"
    if "ModuleReactionWheel" in mods:
        return "reaction_wheel"
    if mods & {"ModuleControlSurface", "ModuleAeroSurface"}:
        return "control_surface"
    if "ModuleDeployableSolarPanel" in mods:
        return "solar_panel"
    if "ModuleDataTransmitter" in mods and cat == "communication":
        return "antenna"
    if mods & {"ModuleGenerator", "ModuleResourceConverter"}:
        return "generator"
    if mods & {"ModuleScienceExperiment", "ModuleScienceLab", "ModuleScienceConverter", "ModuleOrbitalSurveyor",
                "ModuleScienceContainer", "ModuleResourceScanner"}:
        return "science"
    if "CModuleFuelLine" in mods:
        return "fuel_line"
    if "ModuleResourceIntake" in mods:
        return "intake"
    if "ModuleSAS" in mods:
        return "avionics"
    if "ModuleActiveRadiator" in mods:
        return "radiator"
    if "ModuleResourceHarvester" in mods:
        return "drill"
    if any(m.startswith("ModuleRobotic") for m in mods):
        return "robotics"
    if "RetractableLadder" in mods or "ladder" in p.name.lower():
        return "ladder"
    if "ModuleLight" in mods:
        return "light"
    if "FlagDecalBackground" in mods:
        return "flag"
    res = {k for k, v in p.resources.items() if v["max"] > 0}
    if res & {"LiquidFuel", "Oxidizer"}:
        return "fuel_tank"
    if "MonoPropellant" in res:
        return "monoprop_tank"
    if "XenonGas" in res:
        return "xenon_tank"
    if "Ore" in res:
        return "ore_tank"
    if res == {"ElectricCharge"}:
        return "battery"
    if p.crew > 0:
        return "crew_cabin"
    if "ModuleLiftingSurface" in mods:
        return "aero_surface"
    if cat == "aero" and ("nose" in p.name.lower() or "cone" in p.name.lower()):
        return "nose_cone"
    if cat == "cargo" or "ModuleCargoBay" in mods or "ModuleInventoryPart" in mods:
        return "cargo"
    if len({d for d in (bulkhead_diameter(b) for b in p.bulkhead) if d}) >= 2 and cat in ("structural", "coupling"):
        return "adapter"
    if cat in ("structural", "coupling"):
        return "structural"
    return "other"
