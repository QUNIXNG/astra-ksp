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
        // ------------------------------------------------------------------ stage stats

        private static JObj StageStats(BridgeRequest req)
        {
            MechJebCore core = null;
            CelestialBody gravityBody;
            string scene;
            if (HighLogic.LoadedSceneIsFlight && FlightGlobals.ActiveVessel != null)
            {
                Vessel vessel;
                core = RequireCore(out vessel);
                gravityBody = vessel.mainBody;
                scene = "flight";
            }
            else if (HighLogic.LoadedSceneIsEditor && EditorLogic.fetch != null && EditorLogic.fetch.ship != null)
            {
                foreach (Part p in EditorLogic.fetch.ship.parts)
                {
                    core = p.FindModuleImplementing<MechJebCore>();
                    if (core != null)
                    {
                        break;
                    }
                }
                if (core == null)
                {
                    throw new BridgeException(409, "The editor ship has no MechJeb core (needs a command part with MechJebCore).");
                }
                gravityBody = null;
                scene = "editor";
            }
            else
            {
                throw new BridgeException(409, "Stage stats need the flight scene or an editor with a ship (scene " + HighLogic.LoadedScene + ").");
            }

            MechJebModuleStageStats stats = core.GetComputerModule<MechJebModuleStageStats>();
            if (scene == "editor")
            {
                string bodyName = req.Str("body");
                if (bodyName != null)
                {
                    stats.EditorBody = Util.RequireBody(bodyName);
                }
                double? alt = req.Num("altitude");
                if (alt.HasValue)
                {
                    stats.AltSLT = alt.Value;
                }
                double? mach = req.Num("mach");
                if (mach.HasValue)
                {
                    stats.Mach = mach.Value;
                }
                gravityBody = stats.EditorBody ?? FlightGlobals.GetHomeBody();
            }
            stats.RequestUpdate();
            double g = gravityBody != null ? gravityBody.GeeASL : 1.0;
            JObj d = new JObj();
            d["scene"] = scene;
            d["pending"] = stats.VacStats.Count == 0 && stats.AtmoStats.Count == 0;
            d["body"] = gravityBody != null ? gravityBody.bodyName : null;
            d["atmoAltitude_m"] = stats.AltSLT;
            d["mach"] = stats.Mach;
            d["vac"] = StageList(stats.VacStats, g);
            d["atmo"] = StageList(stats.AtmoStats, g);
            if ((bool)d["pending"])
            {
                d["note"] = "MechJeb simulates asynchronously; poll again in a moment.";
            }
            return d;
        }

        private static JObj StageList(List<FuelStats> list, double geeAsl)
        {
            List<object> stages = new List<object>();
            double dv = 0;
            double time = 0;
            for (int i = 0; i < list.Count; i++)
            {
                FuelStats f = list[i];
                JObj o = new JObj();
                o["index"] = i;
                o["kspStage"] = f.KSPStage;
                o["deltaV_mps"] = f.DeltaV;
                o["burnTime_s"] = f.DeltaTime;
                o["startMass_t"] = f.StartMass;
                o["endMass_t"] = f.EndMass;
                o["stagedMass_t"] = f.StagedMass;
                o["resourceMass_t"] = f.ResourceMass;
                o["thrust_kn"] = f.Thrust;
                o["isp_s"] = f.Isp;
                o["maxAccel_mps2"] = f.MaxAccel;
                o["startTwr"] = f.StartTWR(geeAsl);
                o["maxTwr"] = f.MaxTWR(geeAsl);
                stages.Add(o);
                dv += f.DeltaV;
                time += f.DeltaTime;
            }
            JObj d = new JObj();
            d["stages"] = stages;
            d["totalDeltaV_mps"] = dv;
            d["totalBurnTime_s"] = time;
            return d;
        }
    }
}
