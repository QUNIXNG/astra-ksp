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
        // ------------------------------------------------------------------ abort and status

        private static JObj Abort(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            List<string> modules = req.StrList("modules");
            if (modules == null || modules.Count == 0)
            {
                throw new BridgeException(400, "Missing required parameter 'modules' (comma list of: " + string.Join(", ", AbortModules) + ").");
            }
            HashSet<string> wanted = new HashSet<string>();
            foreach (string m in modules)
            {
                string key = m.Trim().ToLowerInvariant();
                if (Array.IndexOf(AbortModules, key) < 0)
                {
                    throw new BridgeException(400, "Unknown module '" + m + "' (allowed: " + string.Join(", ", AbortModules) + ").");
                }
                wanted.Add(key);
            }
            bool all = wanted.Contains("all");
            JObj released = new JObj();
            if (all || wanted.Contains("ascent"))
            {
                bool was = AscentEngaged(core);
                MechJebModuleAscentClassicAutopilot classic = core.GetComputerModule<MechJebModuleAscentClassicAutopilot>();
                if (classic != null)
                {
                    classic.Users.Clear();
                }
                released["ascent"] = Change(was, AscentEngaged(core));
            }
            if (all || wanted.Contains("landing"))
            {
                MechJebModuleLandingAutopilot land = core.Landing;
                bool was = land.Enabled;
                if (was)
                {
                    land.StopLanding();
                }
                land.Users.Clear();
                released["landing"] = Change(was, land.Enabled);
            }
            if (all || wanted.Contains("node"))
            {
                MechJebModuleNodeExecutor ex = core.Node;
                bool was = ex.Enabled;
                ex.Abort();
                ex.Users.Clear();
                released["node"] = Change(was, ex.Enabled);
            }
            if (all || wanted.Contains("rendezvous"))
            {
                MechJebModuleRendezvousAutopilot rv = core.GetComputerModule<MechJebModuleRendezvousAutopilot>();
                bool was = rv.Enabled;
                rv.Users.Clear();
                released["rendezvous"] = Change(was, rv.Enabled);
            }
            if (all || wanted.Contains("dock"))
            {
                MechJebModuleDockingAutopilot dock = core.GetComputerModule<MechJebModuleDockingAutopilot>();
                bool was = dock.Enabled;
                dock.Users.Clear();
                released["dock"] = Change(was, dock.Enabled);
            }
            if (all || wanted.Contains("staging"))
            {
                bool was = core.Staging.Enabled;
                core.Staging.Users.Clear();
                released["staging"] = Change(was, core.Staging.Enabled);
            }
            if (all || wanted.Contains("smartass"))
            {
                MechJebModuleSmartASS smartass = core.GetComputerModule<MechJebModuleSmartASS>();
                if (smartass != null)
                {
                    bool was = smartass.target != MechJebModuleSmartASS.Target.OFF;
                    smartass.target = MechJebModuleSmartASS.Target.OFF;
                    smartass.Engage(true);
                    released["smartass"] = Change(was, false);
                }
            }
            if (all || wanted.Contains("predictor"))
            {
                MechJebModuleLandingPredictions pred = core.GetComputerModule<MechJebModuleLandingPredictions>();
                if (pred != null)
                {
                    bool was = pred.Enabled;
                    pred.Users.Remove(core); // the landing autopilot keeps its own claim while it runs
                    released["predictor"] = Change(was, pred.Enabled);
                }
            }
            if (all)
            {
                core.Attitude.AttitudeDeactivate();
            }
            if (req.Bool("zeroThrottle", false))
            {
                FlightInputHandler.state.mainThrottle = 0f;
                vessel.ctrlState.mainThrottle = 0f;
            }
            JObj d = new JObj();
            d["modules"] = released;
            d["attitudeControllerEnabled"] = core.Attitude.Enabled;
            d["throttleControllerEnabled"] = core.Thrust.Enabled;
            d["mainThrottle"] = FlightInputHandler.state.mainThrottle;
            d["note"] = "MechJeb leaves the throttle where its last command put it; pass zeroThrottle=true or set the throttle yourself.";
            return d;
        }

        private static JObj Change(bool was, bool now)
        {
            JObj o = new JObj();
            o["wasEnabled"] = was;
            o["enabled"] = now;
            return o;
        }

        private static JObj Status(BridgeRequest req)
        {
            JObj d = new JObj();
            bool flight = HighLogic.LoadedSceneIsFlight && FlightGlobals.ActiveVessel != null;
            d["flight"] = flight;
            if (!flight)
            {
                return d;
            }
            Vessel vessel = FlightGlobals.ActiveVessel;
            MechJebCore core = vessel.GetMasterMechJeb();
            d["hasCore"] = core != null;
            JObj v = Util.VesselRef(vessel);
            v["partCount"] = vessel.parts.Count;
            v["apoapsisAlt_m"] = vessel.orbit != null ? vessel.orbit.ApA : double.NaN;
            v["periapsisAlt_m"] = vessel.orbit != null ? vessel.orbit.PeA : double.NaN;
            Part control = vessel.GetReferenceTransformPart();
            v["controlFrom"] = control != null ? Util.PartRef(control) : null;
            d["vessel"] = v;
            List<object> ports = new List<object>();
            foreach (Part p in vessel.parts)
            {
                ModuleDockingNode port = p.FindModuleImplementing<ModuleDockingNode>();
                if (port != null)
                {
                    JObj po = Util.PartRef(p);
                    po["state"] = port.state;
                    po["nodeType"] = port.nodeType;
                    ports.Add(po);
                }
            }
            d["dockingPorts"] = ports;
            d["nodes"] = Nodes(vessel);
            if (core == null)
            {
                return d;
            }
            d["version"] = core.version;

            JObj m = new JObj();
            MechJebModuleAscentSettings s = core.AscentSettings;
            IAscentAutopilot ascent = s != null ? s.AscentAutopilot : null;
            JObj a = new JObj();
            a["enabled"] = AscentEngaged(core);
            a["type"] = s != null ? s.AscentType.ToString() : null;
            a["status"] = ascent != null ? ascent.Status : null;
            m["ascent"] = a;

            MechJebModuleLandingAutopilot land = core.Landing;
            JObj l = new JObj();
            l["enabled"] = land.Enabled;
            l["status"] = land.Enabled ? land.Status : null;
            l["landAtTarget"] = land.LandAtTarget;
            m["landing"] = l;

            MechJebModuleNodeExecutor ex = core.Node;
            JObj n = new JObj();
            n["enabled"] = ex.Enabled;
            n["state"] = ex.State.ToString();
            n["autowarp"] = ex.Autowarp;
            m["node"] = n;

            MechJebModuleRendezvousAutopilot rv = core.GetComputerModule<MechJebModuleRendezvousAutopilot>();
            JObj r = new JObj();
            r["enabled"] = rv.Enabled;
            r["status"] = rv.status;
            m["rendezvous"] = r;

            MechJebModuleDockingAutopilot dock = core.GetComputerModule<MechJebModuleDockingAutopilot>();
            JObj dk = new JObj();
            dk["enabled"] = dock.Enabled;
            dk["status"] = dock.status;
            dk["step"] = dock.dockingStep.ToString();
            m["dock"] = dk;

            JObj sg = new JObj();
            sg["enabled"] = core.Staging.Enabled;
            try
            {
                sg["status"] = core.Staging.AutostageStatus();
            }
            catch (Exception)
            {
                sg["status"] = null;
            }
            m["staging"] = sg;

            MechJebModuleSmartASS smartass = core.GetComputerModule<MechJebModuleSmartASS>();
            JObj sa = new JObj();
            sa["target"] = smartass != null ? smartass.target.ToString() : null;
            sa["mode"] = smartass != null ? smartass.mode.ToString() : null;
            m["smartass"] = sa;

            MechJebModuleLandingPredictions pred = core.GetComputerModule<MechJebModuleLandingPredictions>();
            JObj pr = new JObj();
            pr["enabled"] = pred != null && pred.Enabled;
            m["predictor"] = pr;

            JObj at = new JObj();
            at["enabled"] = core.Attitude.Enabled;
            m["attitude"] = at;
            JObj th = new JObj();
            th["enabled"] = core.Thrust.Enabled;
            m["thrust"] = th;
            d["modules"] = m;
            d["target"] = TargetInfo(core);
            return d;
        }
    }
}
