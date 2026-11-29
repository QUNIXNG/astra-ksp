using System;
using System.Collections.Generic;
using System.Reflection;
using KSP.UI.Screens;
using MechJebLib.FuelFlowSimulation;
using MuMech;
using JObj = System.Collections.Generic.Dictionary<string, object>;

namespace KspAutomationBridge
{
    /// <summary>The MechJeb 2.15.3 calls (compile-verified against the installed MechJeb2.dll).</summary>
    internal static partial class MechJebOps
    {
        // ------------------------------------------------------------------ rendezvous and docking

        private static JObj Rendezvous(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            Vessel target = Util.ResolveVessel(req, "targetPersistentId", "target", true);
            if (target == vessel)
            {
                throw new BridgeException(400, "The target is the active vessel itself.");
            }
            MechJebModuleRendezvousAutopilot ap = core.GetComputerModule<MechJebModuleRendezvousAutopilot>();
            if (ap.Enabled)
            {
                throw new BridgeException(409, "MechJeb's rendezvous autopilot is already engaged.", "POST /mj-abort {modules: rendezvous} first.");
            }
            JObj applied = new JObj();
            double desiredDistance = req.RequireNum("desiredDistance");
            double maxPhasingOrbits = req.RequireNum("maxPhasingOrbits");
            double maxClosingSpeed = req.RequireNum("maxClosingSpeed");
            ap.desiredDistance.Val = desiredDistance;
            ap.maxPhasingOrbits.Val = maxPhasingOrbits;
            ap.maxClosingSpeed.Val = maxClosingSpeed;
            applied["desiredDistance"] = ap.desiredDistance.Val;
            applied["maxPhasingOrbits"] = ap.maxPhasingOrbits.Val;
            applied["maxClosingSpeed"] = ap.maxClosingSpeed.Val;
            bool? rcs = Flag(req, "rcs", applied);
            if (rcs.HasValue)
            {
                vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, rcs.Value);
            }
            SetTarget(core, target);
            if (!core.Target.NormalTargetExists)
            {
                throw new BridgeException(409, "MechJeb did not accept " + target.vesselName + " as a target.");
            }
            ap.Users.Add(core);
            JObj d = new JObj();
            d["enabled"] = ap.Enabled;
            d["target"] = Util.VesselRef(target);
            d["applied"] = applied;
            d["rcsActionGroup"] = vessel.ActionGroups[KSPActionGroup.RCS];
            d["targetInfo"] = TargetInfo(core);
            d["status"] = ap.status;
            return d;
        }

        private static bool PortReady(ModuleDockingNode port)
        {
            return port != null && port.state != null && port.state.StartsWith("Ready", StringComparison.Ordinal);
        }

        private static ModuleDockingNode SinglePort(Vessel v, string role, string idParam)
        {
            List<ModuleDockingNode> ready = new List<ModuleDockingNode>();
            List<string> described = new List<string>();
            foreach (Part p in v.parts)
            {
                ModuleDockingNode port = p.FindModuleImplementing<ModuleDockingNode>();
                if (port == null)
                {
                    continue;
                }
                described.Add(p.persistentId + " (index " + v.parts.IndexOf(p) + ", " + port.nodeType + ", " + port.state + ")");
                if (PortReady(port))
                {
                    ready.Add(port);
                }
            }
            if (ready.Count == 1)
            {
                return ready[0];
            }
            throw new BridgeException(ready.Count == 0 ? 409 : 400,
                (ready.Count == 0 ? "No free (Ready) docking port on " : "Several free docking ports on ") + v.vesselName
                + " (" + role + "): " + (described.Count > 0 ? string.Join("; ", described.ToArray()) : "none") + ".",
                ready.Count == 0 ? null : "Pass " + idParam + " to choose one.");
        }

        private static ModuleDockingNode PortOf(Part p, string what)
        {
            ModuleDockingNode port = p.FindModuleImplementing<ModuleDockingNode>();
            if (port == null)
            {
                throw new BridgeException(400, what + " part " + Util.PartTitle(p) + " (" + p.persistentId + ") is not a docking port.");
            }
            if (!PortReady(port))
            {
                throw new BridgeException(409, what + " port " + p.persistentId + " is not free (state '" + port.state + "').");
            }
            return port;
        }

        private static JObj Dock(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            MechJebModuleDockingAutopilot dock = core.GetComputerModule<MechJebModuleDockingAutopilot>();
            if (dock.Enabled)
            {
                throw new BridgeException(409, "MechJeb's docking autopilot is already engaged.", "POST /mj-abort {modules: dock} first.");
            }

            // Ports: an explicit id wins; otherwise the port already chosen in the game (target docking port,
            // control-from part, e.g. set through kRPC); otherwise the vessel's only free port.
            ModuleDockingNode targetPort;
            string targetSource;
            Part targetPart = Util.ResolvePart(req, "targetPortPart", null);
            if (targetPart != null)
            {
                targetPort = PortOf(targetPart, "Target");
                targetSource = "explicit";
            }
            else
            {
                Vessel tv = Util.ResolveVessel(req, "targetPersistentId", "target", false);
                ModuleDockingNode chosen = FlightGlobals.fetch.VesselTarget as ModuleDockingNode;
                if (chosen != null && PortReady(chosen) && chosen.vessel != vessel && (tv == null || chosen.vessel == tv))
                {
                    targetPort = chosen;
                    targetSource = "game target";
                }
                else if (tv != null)
                {
                    if (!tv.loaded)
                    {
                        throw new BridgeException(409, tv.vesselName + " is not loaded (out of physics range); close in with /mj-rendezvous first.");
                    }
                    targetPort = SinglePort(tv, "target", "targetPortPartId");
                    targetSource = "only free port";
                }
                else
                {
                    throw new BridgeException(400, "Missing target: pass targetPortPartId, or targetPersistentId/target (vessel), or set a docking port as the game target.");
                }
            }
            if (targetPort.vessel == vessel)
            {
                throw new BridgeException(400, "The target port is on the active vessel.");
            }
            ModuleDockingNode ownPort;
            string ownSource;
            Part ownPart = Util.ResolvePart(req, "ownPortPart", vessel);
            Part controlPart = vessel.GetReferenceTransformPart();
            ModuleDockingNode controlPort = controlPart != null ? controlPart.FindModuleImplementing<ModuleDockingNode>() : null;
            if (ownPart != null)
            {
                ownPort = PortOf(ownPart, "Own");
                ownSource = "explicit";
            }
            else if (controlPort != null && PortReady(controlPort))
            {
                ownPort = controlPort;
                ownSource = "control-from part";
            }
            else
            {
                ownPort = SinglePort(vessel, "own", "ownPortPartId");
                ownSource = "only free port";
            }
            if (ownPort.vessel != vessel)
            {
                throw new BridgeException(400, "ownPortPartId is not on the active vessel.");
            }

            JObj applied = new JObj();
            double speedLimit = req.RequireNum("speedLimit");
            bool forceRoll = req.RequireBool("forceRoll");
            bool overrideSafe = req.RequireBool("overrideSafeDistance");
            bool overrideSize = req.Bool("overrideTargetSize", false);
            double roll = forceRoll ? req.RequireNum("roll") : 0;
            double safeDistance = overrideSafe ? req.RequireNum("safeDistance") : 0;
            double targetSize = overrideSize ? req.RequireNum("targetSize") : 0;
            dock.speedLimit.Val = speedLimit;
            dock.forceRol = forceRoll;
            if (forceRoll)
            {
                dock.rol.Val = roll;
            }
            dock.overrideSafeDistance = overrideSafe;
            if (overrideSafe)
            {
                dock.overridenSafeDistance.Val = safeDistance;
            }
            dock.overrideTargetSize = overrideSize;
            if (overrideSize)
            {
                dock.overridenTargetSize.Val = targetSize;
            }
            dock.drawBoundingBox = false;
            applied["speedLimit"] = speedLimit;
            applied["forceRoll"] = forceRoll;
            applied["overrideSafeDistance"] = overrideSafe;
            applied["overrideTargetSize"] = overrideSize;
            bool? rcs = Flag(req, "rcs", applied);
            if (rcs.HasValue)
            {
                vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, rcs.Value);
            }

            List<object> warnings = new List<object>();
            if (ownPort.nodeType != targetPort.nodeType)
            {
                warnings.Add("Port types differ (own " + ownPort.nodeType + ", target " + targetPort.nodeType + "): they may not couple.");
            }
            if (!vessel.ActionGroups[KSPActionGroup.RCS])
            {
                warnings.Add("The RCS action group is off; MechJeb docks on RCS translation.");
            }

            Part previousControl = vessel.GetReferenceTransformPart();
            ownPort.MakeReferenceTransform(); // control from our port so MechJeb aligns the right axis
            SetTarget(core, targetPort);
            if (!core.Target.NormalTargetExists)
            {
                if (previousControl != null && previousControl != ownPort.part)
                {
                    vessel.SetReferenceTransform(previousControl, false); // a refused call leaves control-from as it was
                }
                throw new BridgeException(409, "MechJeb did not accept the target port.");
            }
            int partsBefore = vessel.parts.Count;
            dock.Users.Add(core);

            JObj eff = new JObj();
            eff["speedLimit"] = dock.speedLimit.Val;
            eff["forceRoll"] = dock.forceRol;
            eff["roll"] = dock.rol.Val;
            eff["overrideSafeDistance"] = dock.overrideSafeDistance;
            eff["safeDistance"] = dock.overridenSafeDistance.Val;
            eff["overrideTargetSize"] = dock.overrideTargetSize;
            eff["targetSize"] = dock.overridenTargetSize.Val;
            JObj d = new JObj();
            d["enabled"] = dock.Enabled;
            d["ownPort"] = Util.PartRef(ownPort.part);
            d["targetPort"] = Util.PartRef(targetPort.part);
            JObj sources = new JObj();
            sources["own"] = ownSource;
            sources["target"] = targetSource;
            d["portSelection"] = sources;
            d["targetVessel"] = Util.VesselRef(targetPort.vessel);
            d["previousControlFrom"] = previousControl != null ? Util.PartRef(previousControl) : null;
            d["partCountBefore"] = partsBefore;
            d["applied"] = applied;
            d["effective"] = eff;
            d["status"] = dock.status;
            d["warnings"] = warnings;
            d["note"] = "The autopilot also switches itself off on success: confirm docking by the own port state 'Docked' or a jump in part count (GET /mj-status).";
            return d;
        }
    }
}
