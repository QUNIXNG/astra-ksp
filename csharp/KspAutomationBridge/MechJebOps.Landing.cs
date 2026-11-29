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
        // ------------------------------------------------------------------ landing

        private static JObj Land(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            MechJebModuleLandingAutopilot land = core.Landing;
            if (land.Enabled)
            {
                throw new BridgeException(409, "MechJeb's landing autopilot is already engaged.", "POST /mj-abort {modules: landing} first.");
            }
            JObj applied = new JObj();
            bool targeted = req.RequireBool("targeted");
            double lat = 0;
            double lon = 0;
            if (targeted)
            {
                lat = req.RequireNum("lat");
                lon = req.RequireNum("lon");
            }
            double touchdownSpeed = req.RequireNum("touchdownSpeed");
            bool deployGears = req.RequireBool("deployGears");
            bool deployChutes = req.RequireBool("deployChutes");
            land.TouchdownSpeed.Val = touchdownSpeed;
            land.DeployGears = deployGears;
            land.DeployChutes = deployChutes;
            applied["targeted"] = targeted;
            applied["touchdownSpeed"] = land.TouchdownSpeed.Val;
            applied["deployGears"] = land.DeployGears;
            applied["deployChutes"] = land.DeployChutes;
            Set(req, "limitGearsStage", land.LimitGearsStage, applied);
            Set(req, "limitChutesStage", land.LimitChutesStage, applied);
            bool? b;
            if ((b = Flag(req, "rcsAdjustment", applied)).HasValue) land.RCSAdjustment = b.Value;

            if (targeted)
            {
                core.Target.SetPositionTarget(vessel.mainBody, lat, lon);
                land.LandAtPositionTarget(core);
            }
            else
            {
                land.LandUntargeted(core);
            }
            JObj eff = new JObj();
            eff["touchdownSpeed"] = land.TouchdownSpeed.Val;
            eff["deployGears"] = land.DeployGears;
            eff["limitGearsStage"] = land.LimitGearsStage.Val;
            eff["deployChutes"] = land.DeployChutes;
            eff["limitChutesStage"] = land.LimitChutesStage.Val;
            eff["rcsAdjustment"] = land.RCSAdjustment;
            eff["landAtTarget"] = land.LandAtTarget;
            JObj d = new JObj();
            d["landing"] = land.Enabled;
            d["applied"] = applied;
            d["effective"] = eff;
            d["target"] = TargetInfo(core);
            d["status"] = land.Status;
            d["rcsActionGroup"] = vessel.ActionGroups[KSPActionGroup.RCS];
            return d;
        }

        private static JObj LandingPrediction(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            MechJebModuleLandingPredictions pred = core.GetComputerModule<MechJebModuleLandingPredictions>();
            if (pred == null)
            {
                throw new BridgeException(503, "MechJeb has no landing predictions module.");
            }
            bool? b = req.Bool("deployChutes");
            if (b.HasValue)
            {
                pred.deployChutes = b.Value;
            }
            int? stage = req.Int("limitChutesStage");
            if (stage.HasValue)
            {
                pred.limitChutesStage = stage.Value;
            }
            pred.Users.Add(core); // the predictor only simulates while it has a user
            JObj d = new JObj();
            d["enabled"] = pred.Enabled;
            d["deployChutes"] = pred.deployChutes;
            d["limitChutesStage"] = pred.limitChutesStage;
            ReentrySimulation.Result r = pred.Result;
            if (r == null)
            {
                d["pending"] = true;
                d["note"] = "The first simulation runs in the background; poll again (the game must be unpaused for it to progress).";
                return d;
            }
            double now = Planetarium.GetUniversalTime();
            d["pending"] = false;
            d["outcome"] = r.Outcome.ToString();
            d["body"] = r.Body != null ? r.Body.bodyName : null;
            d["endUT"] = r.EndUT;
            d["timeToEnd_s"] = r.EndUT - now;
            d["latitude"] = r.EndPosition.Latitude;
            d["longitude"] = r.EndPosition.Longitude;
            d["endAltitudeASL_m"] = r.EndASL;
            d["maxDragGees"] = r.MaxDragGees;
            d["deltaVExpended_mps"] = r.DeltaVExpended;
            d["aerobrake"] = r.AeroBrake;
            d["simulatedAtUT"] = r.InputUT;
            d["note"] = "The predictor keeps simulating while enabled; POST /mj-abort {modules: predictor} stops it.";
            return d;
        }
    }
}
