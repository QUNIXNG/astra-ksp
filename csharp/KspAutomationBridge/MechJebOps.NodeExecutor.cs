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
        // ------------------------------------------------------------------ node executor

        private static JObj ExecuteNode(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            if (vessel.patchedConicSolver == null || vessel.patchedConicSolver.maneuverNodes.Count == 0)
            {
                throw new BridgeException(409, "The active vessel has no maneuver node.", "Create one first (node_create or POST /mj-plan place=true).");
            }
            MechJebModuleNodeExecutor ex = core.Node;
            if (ex.Enabled)
            {
                throw new BridgeException(409, "MechJeb's node executor is already running.", "POST /mj-abort {modules: node} first.");
            }
            bool all = req.RequireBool("all");
            bool autowarp = req.RequireBool("autowarp");
            JObj applied = new JObj();
            ex.Autowarp = autowarp;
            applied["all"] = all;
            applied["autowarp"] = ex.Autowarp;
            Set(req, "leadTime", ex.LeadTime, applied);
            bool? b;
            if ((b = Flag(req, "rcsOnly", applied)).HasValue) ex.RCSOnly = b.Value;
            if ((b = Flag(req, "killRollRotation", applied)).HasValue) ex.KillRollRotation = b.Value;
            List<object> warnings = new List<object>();
            if (req.Has("tolerance"))
            {
                warnings.Add("tolerance is not a setting of MechJeb 2.15.3's node executor (it ends the burn itself); ignored.");
            }
            bool? autostage = Flag(req, "autostage", applied);
            if (autostage.HasValue)
            {
                if (autostage.Value)
                {
                    // Claimed in the executor's name and released by Tick() once it goes idle: MechJeb
                    // itself never releases the autostager after a burn, and a stager left on fires
                    // decouplers during later burns (a lost heat shield in the old project).
                    core.Staging.Users.Add(ex);
                    if (!NodeStagingClaims.Contains(core))
                    {
                        // The vessel's saved AutostageLimit (e.g. left by an earlier ascent) forbids
                        // staging below that stage: the claimed stager would then refuse to fire at
                        // exactly the burnout autostage=true exists to cross (stages_fired stays 0 and
                        // the node dies unflown at the first flameout). Run the claim at limit 0.
                        SaveAndZeroAutostageLimit(core);
                        NodeStagingClaims.Add(core);
                    }
                }
                else
                {
                    core.Staging.Users.Clear();
                }
            }
            else if (core.Staging.Enabled)
            {
                warnings.Add("MechJeb's autostager is enabled and will stage during this burn; pass autostage=false to release it.");
            }

            if (all)
            {
                ex.ExecuteAllNodes(core);
            }
            else
            {
                ex.ExecuteOneNode(core);
            }
            ManeuverNode first = vessel.patchedConicSolver.maneuverNodes[0];
            JObj d = new JObj();
            d["executing"] = ex.Enabled;
            d["applied"] = applied;
            JObj eff = new JObj();
            eff["autowarp"] = ex.Autowarp;
            eff["leadTime"] = ex.LeadTime.Val;
            eff["rcsOnly"] = ex.RCSOnly;
            eff["killRollRotation"] = ex.KillRollRotation;
            eff["autostage"] = core.Staging.Enabled;
            eff["autostageReleasedAfterBurn"] = autostage.HasValue && autostage.Value;
            d["effective"] = eff;
            d["state"] = ex.State.ToString();
            d["nodes"] = Nodes(vessel);
            d["timeToNode_s"] = first.UT - Planetarium.GetUniversalTime();
            if (ex.Autowarp)
            {
                warnings.Add("MechJeb does not rails-warp while it is still turning toward the node; for a distant node warp to shortly before it first.");
            }
            d["warnings"] = warnings;
            return d;
        }
    }
}
