"""Part configs (ModuleManager cache or raw .cfg) to PartInfo and EngineMode.

Split out of astra.craft.catalog; that module re-exports it as the public surface.
"""

from __future__ import annotations
from astra.craft.confignode import ConfigNode
from astra.craft.confignode import parse_bool
from astra.craft.confignode import parse_floats
from typing import Any
from typing import Iterable
import math
from astra.craft.enginemode import EngineMode
from astra.craft.partinfo import AttachNode, DECOUPLER_MODULES, ENGINE_MODULES, PartInfo, ResourceDef, STAGED_MODULES, classify, live_name

# ---------------------------------------------------------------------------------------------
# cfg parsing

_ATTACH_RULE_KEYS = ("stack", "srfAttach", "allowStack", "allowSrfAttach", "allowCollision",
                     "allowDock", "allowRotate", "allowRoot")
_ATTACH_RULE_DEFAULTS = (False, False, False, False, False, False, True, True)

def _f(text: str | None, default: float = 0.0) -> float:
    vals = parse_floats(text)
    return vals[0] if vals else default


def _node_from_floats(node_id: str, vals: list[float], k: float, default_size: int = 1) -> AttachNode | None:
    if len(vals) < 6:
        return None
    d = vals[3:6]
    norm = math.sqrt(sum(c * c for c in d)) or 1.0
    size = int(round(vals[6])) if len(vals) > 6 else default_size
    return AttachNode(node_id, [round(c * k, 6) for c in vals[:3]], [round(c / norm, 6) for c in d], size)


def _stack_nodes(holder: ConfigNode, k: float) -> list[AttachNode]:
    out = []
    for v in holder.values():
        if v.key.startswith("node_stack_"):
            n = _node_from_floats(v.key[len("node_stack_"):], parse_floats(v.value), k)
            if n:
                out.append(n)
    return out


def english_title(title: Any) -> str:
    """'#autoLOC_500820 //#autoLOC_500820 = TT-70 Radial Decoupler' style values -> English text."""
    value, comment = (title.value, title.comment) if hasattr(title, "value") else (str(title or ""), None)
    if not value.startswith("#"):
        return value
    if comment and "=" in comment:
        return comment.split("=", 1)[1].strip()
    return ""


def part_from_cfg(node: ConfigNode, resource_defs: dict[str, ResourceDef]) -> PartInfo | None:
    cfg_name = (node.get("name") or "").strip()
    if not cfg_name:
        return None
    scale = _f(node.get("scale"), 1.0) or 1.0
    k = scale * _f(node.get("rescaleFactor"), 1.25)
    title_v = node.get_value("title")
    p = PartInfo(
        name=live_name(cfg_name), cfg_name=cfg_name,
        title=title_v.value if title_v else "", title_en=english_title(title_v) if title_v else "",
        category=node.get("category", "") or "", cost=_f(node.get("cost")), mass_t=_f(node.get("mass")),
        crew=int(_f(node.get("CrewCapacity"))), tags=node.get("tags", "") or "",
        tech_required=node.get("TechRequired", "") or "",
        bulkhead=[b.strip() for b in (node.get("bulkheadProfiles") or "").split(",") if b.strip()],
        nodes=_stack_nodes(node, k), staging_icon=(node.get("stagingIcon") or "").strip(),
        max_temp=_f(node.get("maxTemp")), skin_max_temp=_f(node.get("skinMaxTemp")),
        crash_tolerance=_f(node.get("crashTolerance")), source="cfg",
    )
    if title_v and p.title.startswith("#") and p.title_en:
        p.title = p.title_en
    for block in node.nodes("NODE"):  # nodes placed on model transforms: learned later if possible
        nid = (block.get("name") or "").strip()
        if nid and p.node(nid) is None:
            down = "bottom" in nid.lower()
            p.nodes.append(AttachNode(nid, [0.0, 0.0, 0.0], [0.0, -1.0 if down else 1.0, 0.0],
                                     int(_f(block.get("size"), 1)), known=False))
    attach = parse_floats(node.get("node_attach"))
    if attach:
        p.srf_node = _node_from_floats("srfAttach", attach, k)
    rules = [int(x) for x in parse_floats(node.get("attachRules"))]
    p.attach_rules = {key: bool(rules[i]) if i < len(rules) else dflt
                      for i, (key, dflt) in enumerate(zip(_ATTACH_RULE_KEYS, _ATTACH_RULE_DEFAULTS))}
    com = parse_floats(node.get("CoMOffset"))
    if len(com) == 3:
        p.com_offset = com
    p.crossfeed = parse_bool(node.get("fuelCrossFeed"), True)

    for res in node.nodes("RESOURCE"):
        name = res.get("name")
        if not name:
            continue
        mx = _f(res.get("maxAmount"))
        amount = _f(res.get("amount"), mx)
        rd = resource_defs.get(name)
        p.resources[name] = {"amount": amount, "max": mx, "density_t": rd.density_t if rd else 0.0}

    gimbal = 0.0
    for mod in node.nodes("MODULE"):
        mname = (mod.get("name") or "").strip()
        if not mname:
            continue
        p.modules.append(mname)
        if mname in ENGINE_MODULES:
            p.engines.append(_engine_from_cfg(mod, mname))
        elif mname == "ModuleGimbal":
            gimbal = max(gimbal, _f(mod.get("gimbalRange")))
        elif mname in DECOUPLER_MODULES:
            explosive = (mod.get("explosiveNodeID") or ("srf" if mname == "ModuleAnchoredDecoupler" else "top")).strip()
            p.decoupler = {"ejection_force": _f(mod.get("ejectionForce")),
                           "is_omni": parse_bool(mod.get("isOmniDecoupler")),
                           "explosive_node": explosive,
                           "radial": mname == "ModuleAnchoredDecoupler" or explosive == "srf"}
        elif mname == "ModuleToggleCrossfeed":
            p.crossfeed_toggle = True
            if mod.has("crossfeedStatus"):
                p.crossfeed = parse_bool(mod.get("crossfeedStatus"))
        elif mname == "ModuleParachute":
            p.parachute = {key: _f(mod.get(key)) for key in (
                "stowedDrag", "semiDeployedDrag", "fullyDeployedDrag", "minAirPressureToOpen",
                "deployAltitude", "chuteMaxTemp", "autoCutSpeed") if mod.has(key)}
        elif mname == "ModuleCommand":
            p.command = {"minimum_crew": int(_f(mod.get("minimumCrew")))}
        elif mname == "ModuleReactionWheel":
            p.reaction_wheel = {"pitch_knm": _f(mod.get("PitchTorque")), "yaw_knm": _f(mod.get("YawTorque")),
                                "roll_knm": _f(mod.get("RollTorque"))}
        elif mname == "ModulePartVariants":
            for var in mod.nodes("VARIANT"):
                nodes_block = var.node("NODES")
                if nodes_block is not None:
                    p.variants.append({"name": var.get("name", ""), "nodes": _stack_nodes(nodes_block, k)})
        elif mname == "ModuleWheelBase":
            p.wheel_type = (mod.get("wheelType") or "").strip().upper()
    for e in p.engines:
        e.gimbal_deg = gimbal
    p.stageable = bool(p.staging_icon) or any(m in STAGED_MODULES for m in p.modules)
    p.role = classify(p)
    return p


def _engine_from_cfg(mod: ConfigNode, module_name: str) -> EngineMode:
    curve = mod.node("atmosphereCurve")
    keys = [parse_floats(v) for v in (curve.get_all("key") if curve else [])]
    props = []
    for pr in mod.nodes("PROPELLANT"):
        entry: dict[str, Any] = {"name": pr.get("name", ""), "ratio": _f(pr.get("ratio"), 1.0)}
        if pr.has("resourceFlowMode"):
            entry["flow_mode"] = pr.get("resourceFlowMode")
        if parse_bool(pr.get("ignoreForIsp")):
            entry["ignore_for_isp"] = True
        props.append(entry)
    return EngineMode(
        id=mod.get("engineID", "") or "", module=module_name,
        engine_type=mod.get("EngineType", "") or "",
        thrust_vac_kn=_f(mod.get("maxThrust")), min_thrust_kn=_f(mod.get("minThrust")),
        isp_curve=[k for k in keys if len(k) >= 2], propellants=props,
        throttle_locked=parse_bool(mod.get("throttleLocked")),
    )

def resource_defs_from(nodes: Iterable[ConfigNode]) -> dict[str, ResourceDef]:
    defs: dict[str, ResourceDef] = {}
    for n in nodes:
        name = n.get("name")
        if name:
            defs[name] = ResourceDef(name, _f(n.get("density")), (n.get("flowMode") or "NO_FLOW").strip(),
                                     _f(n.get("unitCost")))
    return defs
