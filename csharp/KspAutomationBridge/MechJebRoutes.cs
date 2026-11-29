using System;
using System.Collections.Generic;
using System.Reflection;
using KSP.UI.Screens;
using MechJebLib.FuelFlowSimulation;
using MuMech;
using JObj = System.Collections.Generic.Dictionary<string, object>;

namespace KspAutomationBridge
{
    /// <summary>
    /// Registers the /mj-* routes. This class references no MechJeb type, so the plugin loads and the
    /// other routes keep working when MechJeb is missing; each route checks MechJebInfo first and only
    /// then enters MechJebOps (where the MechJeb types live).
    /// </summary>
    internal static class MechJebRoutes
    {
        public static void Register(Router r)
        {
            Add(r, "POST", "/mj-ascent", 15000, "ascent", "Configure (every setting explicit, echoed back) and engage MechJeb's ascent autopilot.");
            Add(r, "POST", "/mj-execute-node", 15000, "execute-node", "Execute the next (or all) maneuver node(s) with MechJeb's node executor.");
            Add(r, "POST", "/mj-land", 15000, "land", "Engage MechJeb's landing autopilot (targeted or not); touchdown speed is required.");
            Add(r, "GET", "/mj-landing-prediction", 15000, "landing-prediction", "MechJeb's landing prediction (enables the predictor; poll while pending).");
            Add(r, "POST", "/mj-landing-prediction", 15000, "landing-prediction", "Landing prediction with predictor settings {deployChutes, limitChutesStage}.");
            Add(r, "POST", "/mj-rendezvous", 15000, "rendezvous", "Engage MechJeb's rendezvous autopilot toward a target vessel.");
            Add(r, "POST", "/mj-dock", 15000, "dock", "Engage MechJeb's docking autopilot between explicit (or unambiguous) ports.");
            Add(r, "POST", "/mj-plan", 60000, "plan", "Compute maneuver nodes with a MechJeb planner operation; place=false is a dry run.");
            Add(r, "POST", "/mj-abort", 15000, "abort", "Really disable MechJeb modules (ascent, landing, node, rendezvous, dock, staging, smartass, predictor).");
            Add(r, "GET", "/mj-status", 15000, "status", "Every MechJeb module's enabled flag and status, target, nodes, ports (NaN-safe).");
            Add(r, "GET", "/mj-stage-stats", 15000, "stage-stats", "MechJeb per-stage delta-v/TWR/burn time (flight or editor); poll while pending.");
            Add(r, "POST", "/mj-stage-stats", 15000, "stage-stats", "Stage stats with editor options {body, altitude, mach}.");
        }

        private static void Add(Router r, string method, string path, int timeoutMs, string op, string summary)
        {
            r.Main(method, path, timeoutMs, delegate(BridgeRequest req)
            {
                MechJebInfo.Require();
                return MechJebOps.Invoke(op, req);
            }, summary);
        }
    }
}
