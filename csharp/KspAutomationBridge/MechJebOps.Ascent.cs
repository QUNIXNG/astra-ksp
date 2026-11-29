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
        // ------------------------------------------------------------------ ascent

        private static bool AscentEngaged(MechJebCore core)
        {
            MechJebModuleAscentClassicAutopilot classic = core.GetComputerModule<MechJebModuleAscentClassicAutopilot>();
            return classic != null && classic.Enabled;
        }

        private static JObj Ascent(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            MechJebModuleAscentSettings s = core.AscentSettings;
            MechJebModuleStagingController st = core.Staging;
            if (AscentEngaged(core))
            {
                throw new BridgeException(409, "MechJeb's ascent autopilot is already engaged.",
                    "POST /mj-abort {modules: ascent} first, then configure and engage again.");
            }
            JObj applied = new JObj();
            List<object> warnings = new List<object>();
            string type = req.Choice("ascentType", new[] { "classic", "pvg" }, null); // guidance is the caller's choice
            if (type == "pvg")
            {
                throw new BridgeException(503, "MechJeb 2.16 replaced the PVG ascent autopilot with PSG.",
                    "Pass ascentType=classic; this bridge does not drive PSG.");
            }
            MechJebModuleAscentClassicAutopilot classic = core.GetComputerModule<MechJebModuleAscentClassicAutopilot>();
            if (classic == null)
            {
                throw new BridgeException(503, "MechJeb has no classic ascent autopilot module.",
                    "MechJeb 2.16 ships MechJebModuleAscentClassicAutopilot; check that the part carries a MechJebCore.");
            }
            double altitude = req.RequireNum("altitude");
            double inclination = req.RequireNum("inclination");
            bool autostage = req.RequireBool("autostage");
            s.AscentType = AscentType.CLASSIC;
            applied["ascentType"] = type;
            s.DesiredOrbitAltitude.Val = altitude;
            s.DesiredInclination.Val = inclination;
            s.Autostage = autostage; // must precede engaging: OnModuleEnabled reads it
            applied["altitude"] = s.DesiredOrbitAltitude.Val;
            applied["inclination"] = s.DesiredInclination.Val;
            applied["autostage"] = s.Autostage;

            // MechJeb 2.16 moved the whole gravity-turn block off AscentSettings and onto the classic
            // autopilot module; the members themselves are unchanged, only their owner is.
            bool? b;
            if ((b = Flag(req, "autoPath", applied)).HasValue) classic.AutoPath = b.Value;
            double? f;
            if ((f = req.Num("autoTurnPercent")).HasValue) { classic.AutoTurnPerc = (float)f.Value; applied["autoTurnPercent"] = f.Value; }
            if ((f = req.Num("autoTurnSpeedFactor")).HasValue) { classic.AutoTurnSpdFactor = (float)f.Value; applied["autoTurnSpeedFactor"] = f.Value; }
            Set(req, "turnStartAltitude", classic.TurnStartAltitude, applied);
            Set(req, "turnStartVelocity", classic.TurnStartVelocity, applied);
            Set(req, "turnEndAltitude", classic.TurnEndAltitude, applied);
            Set(req, "turnEndAngle", classic.TurnEndAngle, applied);
            Set(req, "turnShapeExponent", classic.TurnShapeExponent, applied);
            if ((b = Flag(req, "limitAoA", applied)).HasValue) classic.LimitAoA = b.Value;
            Set(req, "maxAoA", classic.MaxAoA, applied);
            Set(req, "aoaFadeoutPressure", classic.AOALimitFadeoutPressure, applied);
            if ((b = Flag(req, "correctiveSteering", applied)).HasValue) classic.CorrectiveSteering = b.Value;
            Set(req, "correctiveSteeringGain", classic.CorrectiveSteeringGain, applied);
            if ((b = Flag(req, "forceRoll", applied)).HasValue) s.ForceRoll = b.Value;
            Set(req, "verticalRoll", s.VerticalRoll, applied);
            Set(req, "turnRoll", s.TurnRoll, applied);
            Set(req, "rollAltitude", s.RollAltitude, applied);
            if ((b = Flag(req, "skipCircularization", applied)).HasValue) classic.SkipCircularization = b.Value;
            Set(req, "launchLanDifference", s.LaunchLANDifference, applied);
            if (req.Has("desiredLan"))
            {
                warnings.Add("desiredLan is gone in MechJeb 2.16; ignored.");
            }
            if (req.Has("launchPhaseAngle"))
            {
                warnings.Add("launchPhaseAngle is gone in MechJeb 2.16; ignored.");
            }
            if ((b = Flag(req, "autodeploySolarPanels", applied)).HasValue) s.AutoDeploySolarPanels = b.Value;
            if ((b = Flag(req, "autoDeployAntennas", applied)).HasValue) s.AutoDeployAntennas = b.Value;
            if (req.Has("limitQaEnabled") || req.Has("limitQa"))
            {
                warnings.Add("limitQa and limitQaEnabled are gone in MechJeb 2.16 (thrust limits replaced them); ignored.");
            }
            ApplyStaging(req, st, applied, warnings);

            bool engage = req.Bool("engage", true);
            IAscentAutopilot ap = s.AscentAutopilot;
            if (engage)
            {
                if (ap == null)
                {
                    throw new BridgeException(503, "MechJeb has no " + type + " ascent autopilot module.");
                }
                ap.Users.Add(core);
            }

            // The station latitude bounds the cheapest inclination: anything inside it needs a dogleg, which
            // the caller pays for in dV. Say so here rather than letting the ascent silently fly a wider turn.
            double siteLatitude = vessel.latitude;
            if (vessel.situation == Vessel.Situations.PRELAUNCH && Math.Abs(inclination) + 0.5 < Math.Abs(siteLatitude))
            {
                warnings.Add(string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "inclination {0:0.###} is inside the launch site latitude {1:0.###}: MechJeb has to fly a dogleg, "
                    + "which costs extra dV. The cheapest inclination from this pad is {1:0.###}.",
                    inclination, siteLatitude));
            }

            // MechJeb never lights the engines from the pad. Igniting inside this job keeps the first stage and
            // the engage in one main-thread step, so the autopilot cannot see a pad with no thrust.
            bool ignited = false;
            if (req.Bool("ignite", false) && vessel.situation == Vessel.Situations.PRELAUNCH)
            {
                FlightInputHandler.state.mainThrottle = 1f;
                vessel.ctrlState.mainThrottle = 1f;
                StageManager.ActivateNextStage();
                ignited = true;
            }

            JObj d = new JObj();
            d["engaged"] = ap != null && ap.Enabled;
            d["applied"] = applied;
            d["effective"] = AscentSettings(s, classic, st);
            d["status"] = ap != null ? ap.Status : null;
            if (warnings.Count > 0)
            {
                d["warnings"] = warnings;
            }
            d["situation"] = vessel.situation.ToString();
            d["site_latitude_deg"] = Math.Round(siteLatitude, 4);
            if (ignited)
            {
                d["ignited"] = true;
                d["mainThrottle"] = FlightInputHandler.state.mainThrottle;
                d["stage"] = vessel.currentStage;
            }
            else if (engage && vessel.situation == Vessel.Situations.PRELAUNCH)
            {
                d["note"] = "MechJeb does not ignite from PRELAUNCH: set throttle and activate the first stage to start "
                    + "the ascent, or pass ignite=true.";
            }
            return d;
        }

        private static void ApplyStaging(BridgeRequest req, MechJebModuleStagingController st, JObj applied, List<object> warnings)
        {
            bool? b;
            Set(req, "autostagePreDelay", st.AutostagePreDelay, applied);
            Set(req, "autostagePostDelay", st.AutostagePostDelay, applied);
            Set(req, "autostageLimit", st.AutostageLimit, applied);
            Set(req, "clampAutoStageThrustPct", st.ClampAutoStageThrustPct, applied);
            Set(req, "fairingMaxDynamicPressure", st.FairingMaxDynamicPressure, applied);
            Set(req, "fairingMinAltitude", st.FairingMinAltitude, applied);
            Set(req, "fairingMaxAerothermalFlux", st.FairingMaxAerothermalFlux, applied);
            if ((b = Flag(req, "hotStaging", applied)).HasValue) st.HotStaging = b.Value;
            Set(req, "hotStagingLeadTime", st.HotStagingLeadTime, applied);
            if ((b = Flag(req, "dropSolids", applied)).HasValue) st.DropSolids = b.Value;
            if (req.Has("dropSolidsLeadTime"))
            {
                warnings.Add("dropSolidsLeadTime is gone in MechJeb 2.16 (dropSolids is now a TWR curve: DropSolidsTwrPct); ignored.");
            }
        }

        private static JObj AscentSettings(MechJebModuleAscentSettings s, MechJebModuleAscentClassicAutopilot classic, MechJebModuleStagingController st)
        {
            JObj e = new JObj();
            e["ascentType"] = s.AscentType.ToString();
            e["altitude"] = s.DesiredOrbitAltitude.Val;
            e["inclination"] = s.DesiredInclination.Val;
            e["autostage"] = s.Autostage;
            e["autoPath"] = classic.AutoPath;
            e["autoTurnPercent"] = classic.AutoTurnPerc;
            e["autoTurnSpeedFactor"] = classic.AutoTurnSpdFactor;
            e["turnStartAltitude"] = classic.TurnStartAltitude.Val;
            e["turnStartVelocity"] = classic.TurnStartVelocity.Val;
            e["turnEndAltitude"] = classic.TurnEndAltitude.Val;
            e["turnEndAngle"] = classic.TurnEndAngle.Val;
            e["turnShapeExponent"] = classic.TurnShapeExponent.Val;
            try
            {
                // What the classic path will actually use when autoPath is on (computed from the body).
                e["autoTurnStartAltitude"] = classic.AutoTurnStartAltitude;
                e["autoTurnStartVelocity"] = classic.AutoTurnStartVelocity;
                e["autoTurnEndAltitude"] = classic.AutoTurnEndAltitude;
            }
            catch (Exception)
            {
                e["autoTurnStartAltitude"] = null;
            }
            e["limitAoA"] = classic.LimitAoA;
            e["maxAoA"] = classic.MaxAoA.Val;
            e["aoaFadeoutPressure"] = classic.AOALimitFadeoutPressure.Val;
            e["correctiveSteering"] = classic.CorrectiveSteering;
            e["correctiveSteeringGain"] = classic.CorrectiveSteeringGain.Val;
            e["forceRoll"] = s.ForceRoll;
            e["verticalRoll"] = s.VerticalRoll.Val;
            e["turnRoll"] = s.TurnRoll.Val;
            e["rollAltitude"] = s.RollAltitude.Val;
            e["skipCircularization"] = classic.SkipCircularization;
            e["launchLanDifference"] = s.LaunchLANDifference.Val;
            e["autoDeploySolarPanels"] = s.AutoDeploySolarPanels;
            e["autoDeployAntennas"] = s.AutoDeployAntennas;
            e["autostagePreDelay"] = st.AutostagePreDelay.Val;
            e["autostagePostDelay"] = st.AutostagePostDelay.Val;
            e["autostageLimit"] = st.AutostageLimit.Val;
            e["clampAutoStageThrustPct"] = st.ClampAutoStageThrustPct.Val;
            e["fairingMaxDynamicPressure"] = st.FairingMaxDynamicPressure.Val;
            e["fairingMinAltitude"] = st.FairingMinAltitude.Val;
            e["fairingMaxAerothermalFlux"] = st.FairingMaxAerothermalFlux.Val;
            e["hotStaging"] = st.HotStaging;
            e["hotStagingLeadTime"] = st.HotStagingLeadTime.Val;
            e["dropSolids"] = st.DropSolids;
            return e;
        }
    }
}
